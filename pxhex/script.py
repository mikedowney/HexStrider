"""Test scripts: a small line-based language that drives the robot from inside the control loop.

parse() turns the text into a program and reports every mistake with its line number before anything moves.
ScriptRunner runs it: Robot.step calls tick() 50 times a second, and the program is a Python generator that yields once per tick, so a
script can never block the control loop. What a script moves directly (feet, single joints, body) is kept here as tracks and handed to the
robot through apply_feet() / apply_joints(); joint limits, the joint speed limiter, E-STOP and the low-voltage limit stay in the robot.
The language is described in web/docs.html, section Scripts."""
import ast
import math
import os
import random
import re
import threading
import time

from .gait import GAITS
from .kinematics import BodyPose, IKError

MAX_TEXT = 200000
MAX_LINES = 5000
OVER = 0.5                                       # seconds for a move without "over"
ALIVE_S = 5.0                                    # no page has reported for this long: stop

LEGS = {"lf": ("left_front",), "lm": ("left_middle",), "lb": ("left_back",), "rf": ("right_front",), "rm": ("right_middle",), "rb": ("right_back",),
        "left": ("left_front", "left_middle", "left_back"), "right": ("right_front", "right_middle", "right_back"),
        "front": ("left_front", "right_front"), "middle": ("left_middle", "right_middle"), "back": ("left_back", "right_back"),
        "tripod1": ("left_front", "right_middle", "left_back"), "tripod2": ("right_front", "left_middle", "right_back")}
ROUND = ("left_front", "left_middle", "left_back", "right_back", "right_middle", "right_front")       # legs 1 to 6, once around the robot
LEGS["all"] = ROUND
for _n in ROUND:
    LEGS[_n] = (_n,)
JOINTS = ("coxa", "femur", "tibia")
BODY = {"x": (-40.0, 40.0), "y": (-40.0, 40.0), "height": None, "roll": (-15.0, 15.0), "pitch": (-15.0, 15.0), "yaw": (-20.0, 20.0)}
FOOT = {"x": (-60.0, 60.0), "y": (-60.0, 60.0), "z": (-20.0, 80.0)}
SENSORS = ("volts", "amps", "battery", "temperature", "heading", "tilt_roll", "tilt_pitch", "speed_now", "height_now", "standing", "walking", "on_stand",
           "on_floor", "time", "timed_out")
JOINT_SENSORS = ("angle", "target", "load", "ma", "temp")
DANCES = ("dance", "twist", "hula", "tap")
FOLD_CMDS = ("curl", "sky", "service")
CAMERA_SWITCH = {"on": True, "off": False, "true": True, "false": False}

class ScriptError(Exception):
    def __init__(self, text, line=None):
        Exception.__init__(self, text)
        self.line = line

def _smooth(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)

def _ramp(t, length, edge=0.5):
    """0 at both ends of a move of the given length, 1 in between, with soft edges."""
    return _smooth(min(t, length - t) / max(1e-6, edge))

def _diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0

FUNCS = {"sin": (1, 1, lambda a: math.sin(math.radians(a))), "cos": (1, 1, lambda a: math.cos(math.radians(a))), "tan": (1, 1, lambda a: math.tan(math.radians(a))),
         "asin": (1, 1, lambda a: math.degrees(math.asin(a))), "acos": (1, 1, lambda a: math.degrees(math.acos(a))),
         "atan2": (2, 2, lambda a, b: math.degrees(math.atan2(a, b))), "sqrt": (1, 1, math.sqrt), "abs": (1, 1, abs), "min": (1, 9, min), "max": (1, 9, max),
         "round": (1, 1, lambda a: float(math.floor(a + 0.5))), "floor": (1, 1, lambda a: float(math.floor(a))), "smooth": (1, 1, _smooth), "ramp": (2, 3, _ramp),
         "clamp": (3, 3, lambda v, lo, hi: max(lo, min(hi, v))), "random": (2, 2, random.uniform), "anglediff": (2, 2, _diff)}
RESERVED = set(FUNCS) | set(SENSORS) | set(JOINT_SENSORS) | set(LEGS) | set(JOINTS) | set(BODY) | set(FOOT) | {"t", "pi", "up", "over", "for", "max", "as", "and", "or", "not",
            "true", "false", "forward", "turn", "if", "else", "end", "in", "is", "lambda", "none"}

# ---------------------------------------------------------------------- expressions
class Expr(object):
    """A checked expression. const is its value if it never changes, else None."""
    __slots__ = ("fn", "const", "names", "text")

    def __init__(self, fn, const, names, text):
        self.fn, self.const, self.names, self.text = fn, const, names, text

def compile_expr(text, line):
    src = text.strip()
    if not src:
        raise ScriptError("a value is missing", line)
    if re.search(r"(?<![<>=!])=(?!=)", src):
        raise ScriptError("use == to compare: %s" % src, line)
    try:
        tree = ast.parse(re.sub(r"\b(AND|OR|NOT)\b", lambda m: m.group(1).lower(), src), mode="eval").body
    except (SyntaxError, ValueError, RecursionError, MemoryError):
        raise ScriptError("cannot read the value: %s" % src, line)
    names = set()

    def bad(what):
        raise ScriptError("%s is not allowed in a value: %s" % (what, src), line)

    def walk(n):
        """-> (function of env, is constant)"""
        if isinstance(n, ast.Constant):
            if isinstance(n.value, bool):
                v = 1.0 if n.value else 0.0
            elif isinstance(n.value, (int, float)):
                v = float(n.value)
            else:
                bad("text")
            return (lambda env: v), True
        if isinstance(n, ast.Name):
            k = n.id.lower()
            if k == "pi":
                return (lambda env: math.pi), True
            if k in ("true", "false"):
                v = 1.0 if k == "true" else 0.0
                return (lambda env: v), True
            names.add(k)
            return (lambda env: env.value(k)), False
        if isinstance(n, ast.UnaryOp):
            f, c = walk(n.operand)
            if isinstance(n.op, ast.USub): return (lambda env: -f(env)), c
            if isinstance(n.op, ast.UAdd): return f, c
            if isinstance(n.op, ast.Not): return (lambda env: 0.0 if f(env) else 1.0), c
            bad("this operator")
        if isinstance(n, ast.BinOp):
            a, ca = walk(n.left); b, cb = walk(n.right); op = type(n.op)
            table = {ast.Add: lambda x, y: x + y, ast.Sub: lambda x, y: x - y, ast.Mult: lambda x, y: x * y, ast.Div: lambda x, y: x / y,
                     ast.Mod: lambda x, y: x % y, ast.FloorDiv: lambda x, y: float(x // y), ast.Pow: math.pow}
            if op not in table: bad("this operator")
            o = table[op]
            return (lambda env: o(a(env), b(env))), ca and cb
        if isinstance(n, ast.BoolOp):
            parts = [walk(v) for v in n.values]; fs = [p[0] for p in parts]; c = all(p[1] for p in parts)
            if isinstance(n.op, ast.And): return (lambda env: 1.0 if all(f(env) for f in fs) else 0.0), c
            return (lambda env: 1.0 if any(f(env) for f in fs) else 0.0), c
        if isinstance(n, ast.Compare):
            parts = [walk(v) for v in [n.left] + n.comparators]; fs = [p[0] for p in parts]
            table = {ast.Lt: lambda x, y: x < y, ast.LtE: lambda x, y: x <= y, ast.Gt: lambda x, y: x > y, ast.GtE: lambda x, y: x >= y,
                     ast.Eq: lambda x, y: abs(x - y) < 1e-9, ast.NotEq: lambda x, y: abs(x - y) >= 1e-9}
            if any(type(o) not in table for o in n.ops): bad("this comparison")
            ops = [table[type(o)] for o in n.ops]
            def cmp(env):
                v = [f(env) for f in fs]
                return 1.0 if all(o(v[i], v[i + 1]) for i, o in enumerate(ops)) else 0.0
            return cmp, all(p[1] for p in parts)
        if isinstance(n, ast.Call):
            if not isinstance(n.func, ast.Name) or n.keywords: bad("this call")
            k = n.func.id.lower()
            if k in JOINT_SENSORS:
                a = [x.id.lower() if isinstance(x, ast.Name) else None for x in n.args]
                if len(a) != 2 or len(LEGS.get(a[0], ())) != 1 or a[1] not in JOINTS:
                    raise ScriptError("%s needs one leg and one joint, like %s(RF, femur)" % (k, k), line)
                leg, j = LEGS[a[0]][0], JOINTS.index(a[1])
                return (lambda env: env.joint_value(k, leg, j)), False
            if k not in FUNCS:
                raise ScriptError("unknown function %s" % n.func.id, line)
            lo, hi, f = FUNCS[k]
            if not lo <= len(n.args) <= hi:
                raise ScriptError("%s needs %s" % (k, "%d value%s" % (lo, "" if lo == 1 else "s") if lo == hi else "%d to %d values" % (lo, hi)), line)
            parts = [walk(x) for x in n.args]; fs = [p[0] for p in parts]
            return (lambda env: f(*[g(env) for g in fs])), all(p[1] for p in parts) and k != "random"
        bad("this")

    try: fn, const = walk(tree)
    except (OverflowError, RecursionError): raise ScriptError("cannot read the value: %s" % src[:60], line)
    def safe(env):
        try:
            v = float(fn(env))
        except ZeroDivisionError:
            raise ScriptError("division by zero: %s" % src, line)
        except (ValueError, OverflowError, TypeError, RecursionError):
            raise ScriptError("cannot work out: %s" % src, line)
        if not math.isfinite(v):
            raise ScriptError("the result is not a number: %s" % src, line)
        return v
    return Expr(safe, safe(None) if const else None, names, src)

# ---------------------------------------------------------------------- parser
class Stmt(object):
    __slots__ = ("kind", "line", "a", "body", "other")

    def __init__(self, kind, line, a=None, body=None, other=None):
        self.kind, self.line, self.a, self.body, self.other = kind, line, a or {}, body, other

class Program(object):
    def __init__(self):
        self.body, self.defs, self.uses, self.lines = [], {}, set(), 0

def strip_comment(s):
    q = False
    for i, ch in enumerate(s):
        if ch == '"': q = not q
        elif ch == "#" and not q: return s[:i]
    return s

def split_keys(rest, keys, line):
    """'RF femur -70 over 0.8' -> ('RF', {'femur': '-70', 'over': '0.8'}). Keys inside brackets do not count."""
    marks, depth = [], 0
    for m in re.finditer(r"[()]|[A-Za-z_][A-Za-z_0-9]*", rest):
        w = m.group(0)
        if w == "(": depth += 1
        elif w == ")": depth -= 1
        elif depth == 0 and w.lower() in keys and not (w.lower() in FUNCS and rest[m.end():].lstrip()[:1] == "("): marks.append((w.lower(), m.start(), m.end()))
    if depth: raise ScriptError("brackets do not match", line)
    out = {}
    for i, (k, a, b) in enumerate(marks):
        if k in out: raise ScriptError("%s is given twice" % k, line)
        out[k] = rest[b:marks[i + 1][1] if i + 1 < len(marks) else len(rest)].strip()
    return rest[:marks[0][1] if marks else len(rest)].strip(), out

def split_commas(s, line):
    out, depth, q, cur = [], 0, False, ""
    for ch in s:
        if ch == '"': q = not q
        if not q and ch == "(": depth += 1
        if not q and ch == ")": depth -= 1
        if ch == "," and depth == 0 and not q:
            out.append(cur.strip()); cur = ""
        else:
            cur += ch
    if q: raise ScriptError('a closing " is missing', line)
    if cur.strip() or out: out.append(cur.strip())
    return out

LIVE_OK = {"leg", "foot", "body", "set", "if", "say", "walk", "speed", "tempo", "break", "exit", "repeat", "do", "stop", "show"}
GROUP_OK = {"leg", "foot", "body", "level", "home", "set", "if", "say", "speed", "tempo", "do", "repeat", "show"}

class Parser(object):
    """limits(leg, joint) -> (lo, hi) in degrees; heights = (lo, hi) mm."""
    BLOCKS = ("repeat", "while", "if", "during", "together", "define")
    IN_DURING = LIVE_OK | {"height", "turn"}
    IN_TOGETHER = GROUP_OK | {"height"}

    def __init__(self, limits, heights, max_speed=5.0):
        self.limits, self.heights, self.max_speed = limits, heights, max_speed

    def parse(self, text):
        """-> (Program, [(line, message)...])"""
        self.prog, self.errors, self.exprs, self.calls = Program(), [], [], []
        if len(text) > MAX_TEXT:
            return self.prog, [(1, "the script is too long")]
        lines = text.replace("\r\n", "\n").replace("\r", "\n").replace("\t", " ").replace("\u201c", '"').replace("\u201d", '"').replace("\u2212", "-").split("\n")
        if len(lines) > MAX_LINES:
            return self.prog, [(1, "the script has too many lines")]
        self.prog.lines = len(lines)
        self.src = [(i + 1, strip_comment(s).strip()) for i, s in enumerate(lines)]
        self.src = [x for x in self.src if x[1]]
        self.i = 0; self.sets = set()
        try:
            self.prog.body = self.block(None, 0, [])
        except RecursionError:
            self.errors.append((1, "blocks are nested too deeply"))
        for e, line, inside, params in self.exprs:
            for n in sorted(e.names):
                if n == "t":
                    if "during" not in inside and "define" not in inside: self.errors.append((line, "t only exists inside during (use time for the seconds since the start)"))
                elif n not in SENSORS and n not in self.sets and n not in params:
                    self.errors.append((line, "unknown name %s (set it first, or check the spelling)" % n))
        for name, nargs, line in self.calls:
            if name not in self.prog.defs: self.errors.append((line, "there is no define %s" % name))
            elif len(self.prog.defs[name][0]) != nargs: self.errors.append((line, "%s needs %d value(s), not %d" % (name, len(self.prog.defs[name][0]), nargs)))
        if not self.prog.body and not self.errors:
            self.errors.append((1, "the script is empty"))
        self.errors.sort(key=lambda x: x[0])
        return self.prog, self.errors[:50]

    def block(self, opener, line, inside):
        out = []
        while self.i < len(self.src):
            ln, s = self.src[self.i]
            word = s.split(None, 1)[0].lower()
            if word in ("end", "else"):
                if opener is None:
                    self.errors.append((ln, "%s without a block to close" % word)); self.i += 1; continue
                if word == "else" and opener != "if":
                    self.errors.append((ln, "else only belongs to if")); self.i += 1; continue
                return out
            self.i += 1
            try:
                st = self.statement(ln, s, word, s[len(word):].strip(), inside)
                if st is not None: out.append(st)
            except ScriptError as e:
                self.errors.append((e.line or ln, str(e)))
                if word in self.BLOCKS:                      # read past the block, so that one mistake gives one message
                    keep = len(self.errors); self.finish(word, ln, inside + [word]); del self.errors[keep:]
        if opener is not None:
            self.errors.append((line, "%s has no end" % opener))
        return out

    def finish(self, opener, line, inside):
        """The lines up to 'end' (and an 'else' part)."""
        body, other = self.block(opener, line, inside), None
        if self.i < len(self.src) and self.src[self.i][1].split(None, 1)[0].lower() == "else":
            ln, s = self.src[self.i]; rest = s[4:].strip()
            if rest.lower().startswith("if "):               # else if: one nested if that shares the end
                self.i += 1
                try: cond = self.expr(rest[3:], ln, inside)
                except ScriptError as e: self.errors.append((ln, str(e))); cond = Expr(lambda env: 0.0, 0.0, set(), "")
                b2, o2 = self.finish("if", ln, inside)
                return body, [Stmt("if", ln, {"cond": cond}, b2, o2)]
            if rest: self.errors.append((ln, "nothing may follow else, except if"))
            self.i += 1
            other = self.block("if", ln, inside)
        if self.i < len(self.src): self.i += 1               # the end
        return body, other

    def expr(self, text, line, inside, lo=None, hi=None, what=None):
        e = compile_expr(text, line)
        self.exprs.append((e, line, list(inside), set(getattr(self, "params", ()))))
        if e.const is not None and what: in_range(e.const, lo, hi, what, line)
        return e

    def legs(self, text, line, inside):
        if not text: raise ScriptError("which leg? LF LM LB RF RM RB, all, left, right, front, middle, back, tripod1, tripod2, or a number 1 to 6", line)
        parts = [p.lower() for p in re.split(r"[,\s]+", text) if p]
        if all(p in LEGS for p in parts):
            out = []
            for p in parts: out += [n for n in LEGS[p] if n not in out]
            return tuple(out)
        if re.match(r"^[A-Za-z_]\w*$", text) and text.lower() not in self.sets and text.lower() not in getattr(self, "params", ()): raise ScriptError("unknown leg: %s" % text, line)
        try: return self.expr(text, line, inside, 1, 6, "leg number")
        except ScriptError: raise ScriptError("unknown leg: %s" % text, line)

    def values(self, rest, keys, line, inside, alias=None):
        pre, kv = split_keys(rest, set(keys) | set(alias or ()), line)
        for a, b in (alias or {}).items():
            if a in kv:
                if b in kv: raise ScriptError("%s and %s mean the same" % (a, b), line)
                kv[b] = kv.pop(a)
        return pre, kv

    def over(self, kv, line, inside, st):
        st["over"] = self.expr(kv.pop("over"), line, inside, 0.0, 120.0, "over") if "over" in kv else None

    def none(self, rest, word, line):
        if rest: raise ScriptError("nothing may follow %s: %s" % (word, rest), line)

    def statement(self, ln, s, word, rest, inside):
        w = word
        kind = "leg" if w == "leg" else w
        for blk, ok in (("during", self.IN_DURING), ("together", self.IN_TOGETHER)):
            if blk in inside and (w not in ok or w in ("during", "together")):
                known = w in ok or w in self.known()
                raise ScriptError(("%s cannot be used inside %s" % (w, blk)) if known or w in ("wait", "during", "together") else "unknown command %s" % w, ln)
        if w in self.BLOCKS:
            return self.block_statement(ln, w, rest, inside)
        a = {}
        if w == "set":
            m = re.match(r"^([A-Za-z_][A-Za-z_0-9]*)\s*=\s*(.+)$", rest)
            if not m: raise ScriptError("write it as: set name = value", ln)
            n = m.group(1).lower()
            if n in RESERVED: raise ScriptError("%s is a word of the language: pick another name" % n, ln)
            self.sets.add(n); a = {"name": n, "value": self.expr(m.group(2), ln, inside)}
        elif w == "leg":
            pre, kv = self.values(rest, JOINTS + ("over",), ln, inside)
            a["legs"] = self.legs(pre, ln, inside); self.over(kv, ln, inside, a)
            if not kv: raise ScriptError("which joint? coxa, femur or tibia", ln)
            for k, v in kv.items():
                a[k] = self.expr(v, ln, inside)
                if a[k].const is not None and isinstance(a["legs"], tuple):
                    for n in a["legs"]: in_range(a[k].const, *(self.limits(n, JOINTS.index(k)) + ("%s %s" % (n.replace("_", " "), k), ln)))
            self.prog.uses.add("leg")
        elif w == "foot":
            pre, kv = self.values(rest, ("x", "y", "z", "over"), ln, inside, {"up": "z"})
            a["legs"] = self.legs(pre, ln, inside); self.over(kv, ln, inside, a)
            if not kv: raise ScriptError("where to? x, y or up", ln)
            for k, v in kv.items(): a[k] = self.expr(v, ln, inside, FOOT[k][0], FOOT[k][1], "foot " + k)
        elif w in ("body", "height"):
            if w == "height":
                pre, kv = self.values(rest, ("over",), ln, inside); kv["height"] = pre; pre = ""
            else:
                pre, kv = self.values(rest, tuple(BODY) + ("over",), ln, inside)
            if pre: raise ScriptError("cannot read: %s" % pre, ln)
            self.over(kv, ln, inside, a); kind = "body"
            if not kv: raise ScriptError("which way? x, y, height, roll, pitch or yaw", ln)
            for k, v in kv.items():
                lim = self.heights if k == "height" else BODY[k]
                a[k] = self.expr(v, ln, inside, lim[0], lim[1], k)
        elif w in ("home", "level"):
            pre, kv = self.values(rest, ("over",), ln, inside); self.none(pre, w, ln); self.over(kv, ln, inside, a)
        elif w == "walk" or w == "turn":
            pre, kv = self.values(rest, ("forward", "backward", "left", "right", "turn", "for"), ln, inside)
            if w == "turn":
                kv["turn"] = pre; pre = ""
            if pre: raise ScriptError("cannot read: %s" % pre, ln)
            if "for" in kv:
                if "during" in inside: raise ScriptError("for cannot be used inside during", ln)
                a["for"] = self.expr(kv.pop("for"), ln, inside, 0.0, 600.0, "for")
            if not kv: raise ScriptError("which way? forward, backward, left, right or turn, each with a value from 0 to 1", ln)
            if ("forward" in kv and "backward" in kv) or ("left" in kv and "right" in kv): raise ScriptError("opposite directions in one line", ln)
            for k, v in kv.items(): a[k] = self.expr(v, ln, inside, -1.0, 1.0, k)
            kind = "walk"; self.prog.uses.add("walk")
        elif w in ("speed", "tempo"):
            lo, hi = (0.2, self.max_speed) if w == "speed" else (0.6, 1.5)
            a["value"] = self.expr(rest, ln, inside, lo, hi, w)
        elif w == "gait":
            if rest.lower() not in GAITS: raise ScriptError("unknown gait %s: %s" % (rest, ", ".join(sorted(GAITS))), ln)
            a["name"] = rest.lower()
        elif w in DANCES:
            pre, kv = self.values(rest, ("for",), ln, inside); a["name"] = w; kind = "dance"
            if pre:
                if w != "dance" or pre.lower() not in DANCES: raise ScriptError("unknown dance %s: %s" % (pre, ", ".join(DANCES)), ln)
                a["name"] = pre.lower()
            if "for" in kv: a["for"] = self.expr(kv["for"], ln, inside, 1.0, 60.0, "for")
        elif w == "wait":
            m = re.match(r"^until\b(.*)$", rest, re.I)
            if m:
                pre, kv = split_keys(m.group(1).strip(), {"max"}, ln)
                a["until"] = self.expr(pre, ln, inside)
                if "max" in kv: a["max"] = self.expr(kv["max"], ln, inside, 0.0, 3600.0, "max")
            else: a["value"] = self.expr(rest, ln, inside, 0.0, 3600.0, "wait")
        elif w == "say":
            a["parts"] = []
            for p in split_commas(rest, ln):
                if len(p) > 1 and p[0] == '"' and p[-1] == '"' and '"' not in p[1:-1]: a["parts"].append(p[1:-1])
                else: a["parts"].append(self.expr(p, ln, inside))
            if not a["parts"]: raise ScriptError('say what? For example: say "volts", volts', ln)
        elif w == "record":
            m = re.match(r'^(start|stop)\s*(?:"([^"]*)")?$', rest, re.I)
            if not m or (m.group(1).lower() == "stop" and m.group(2) is not None): raise ScriptError('write it as: record start, record start "name" or record stop', ln)
            a["on"] = m.group(1).lower() == "start"; a["name"] = m.group(2)
            if a["name"] is not None and not re.match(r"^\w[\w .-]{0,50}$", a["name"]): raise ScriptError("a recording name may hold letters, digits, spaces, - and _", ln)
        elif w == "do":
            m = re.match(r"^([A-Za-z_][A-Za-z_0-9]*)\s*(.*)$", rest)
            if not m: raise ScriptError("do what? The name of a define", ln)
            a["name"] = m.group(1).lower(); a["args"] = [self.expr(p, ln, inside) for p in split_commas(m.group(2), ln)]
            self.calls.append((a["name"], len(a["args"]), ln))
        elif w == "camera":
            p = rest.split(None, 1)
            if rest.lower() in ("flip", "reset"): a["msg"] = {"type": "cam_" + rest.lower()}
            elif len(p) == 2:
                from .camera import check
                from .robot import CommandError
                k, v = p[0].lower(), p[1].strip()
                val = CAMERA_SWITCH[v.lower()] if v.lower() in CAMERA_SWITCH else v.lower()
                if isinstance(val, str) and re.match(r"^[-+]?[\d.]+$", val): val = float(val); val = int(val) if val == int(val) else val
                try: a["msg"] = {"type": "cam_set", "values": {k: check(k, val)}}
                except CommandError as e: raise ScriptError(str(e), ln)
            else: raise ScriptError("write it as: camera flip, camera reset or camera setting value", ln)
        elif w == "show":
            m = re.match(r"^(robot|horizon|camera)\s+(on|off)$", rest, re.I)
            if not m: raise ScriptError("write it as: show robot on, show horizon off or show camera on", ln)
            a = {"what": m.group(1).lower(), "on": m.group(2).lower() == "on"}
        elif w in self.PLAIN:
            sub = self.PLAIN[w]
            if sub:
                if rest.lower() not in sub: raise ScriptError("write it as: " + " or ".join("%s %s" % (w, x) for x in sub), ln)
                a["what"] = rest.lower()
            else: self.none(rest, w, ln)
            if w in FOLD_CMDS: self.prog.uses.add(w)
        else:
            raise ScriptError("unknown command %s" % w, ln)
        return Stmt(kind, ln, a)

    PLAIN = {"stand": None, "sit": None, "curl": None, "sky": None, "service": None, "wave": None, "stop": None, "break": None, "exit": None, "estop": None, "autotrim": None,
             "cleartrim": None, "imu": ("zero", "level"), "battery": ("reset",), "lowvoltage": ("clear",)}

    def known(self):
        return set(self.PLAIN) | set(self.BLOCKS) | set(DANCES) | {"set", "leg", "foot", "body", "height", "home", "level", "walk", "turn", "speed", "tempo", "gait", "wait", "say",
                                                                   "record", "do", "camera", "show"}

    def block_statement(self, ln, w, rest, inside):
        a = {}
        if w == "repeat":
            pre, kv = split_keys(rest, {"as"}, ln)
            if "as" in kv:
                n = kv["as"].lower()
                if not re.match(r"^[a-z_][a-z_0-9]*$", n) or n in RESERVED: raise ScriptError("%s cannot be used as a name" % (kv["as"] or "nothing"), ln)
                self.sets.add(n); a["name"] = n
            if pre.lower() != "forever": a["count"] = self.expr(pre, ln, inside, 0, 1000000, "repeat")
        elif w in ("while", "if"): a["cond"] = self.expr(rest, ln, inside)
        elif w == "during": a["for"] = self.expr(rest, ln, inside, 0.0, 600.0, "during")
        elif w == "together": self.none(rest, w, ln)
        elif w == "define":
            if inside: raise ScriptError("define cannot be inside another block", ln)
            p = [x.lower() for x in re.split(r"[,\s]+", rest) if x]
            if not p or any(not re.match(r"^[a-z_][a-z_0-9]*$", x) or x in RESERVED for x in p) or len(set(p)) != len(p):
                raise ScriptError("write it as: define name value1 value2 (and no words of the language)", ln)
            if p[0] in self.prog.defs: raise ScriptError("define %s exists already" % p[0], ln)
            self.params = p[1:]
            try:
                self.prog.defs[p[0]] = (p[1:], [])
                body, _ = self.finish("define", ln, ["define"])
                self.prog.defs[p[0]] = (p[1:], body)
            finally: self.params = ()
            return None
        body, other = self.finish(w, ln, inside + [w])
        return Stmt(w, ln, a, body, other)

def in_range(v, lo, hi, what, line=None):
    if lo is not None and (v < lo - 1e-9 or v > hi + 1e-9):
        raise ScriptError("%s %s is outside %s to %s" % (what, num(v), num(lo), num(hi)), line)
    return v

def num(v):
    return ("%.2f" % v).rstrip("0").rstrip(".") if abs(v) < 1e6 else "%g" % v

# ---------------------------------------------------------------------- moving values
class Track(object):
    """A value on its way: smooth start and end."""
    __slots__ = ("v0", "v1", "t", "dur")

    def __init__(self, v=0.0):
        self.v0 = self.v1 = float(v); self.t = self.dur = 0.0

    def at(self):
        return self.v1 if self.t >= self.dur else self.v0 + (self.v1 - self.v0) * _smooth(self.t / self.dur)

    def go(self, v, over):
        self.v0, self.v1, self.t, self.dur = self.at(), float(v), 0.0, max(0.0, over)
        return self

    def step(self, dt):
        self.t = min(self.dur, self.t + dt)

    @property
    def busy(self):
        return self.t < self.dur

# ---------------------------------------------------------------------- runner
class ScriptRunner(object):
    def __init__(self, robot):
        self.r = robot
        self.hooks = {}                          # "camera", "imu": functions that take a command dict (set by run.py)
        self.state, self.name, self.error, self.line, self.id = "idle", "", None, 0, 0
        self.log, self.log_n, self.ui = [], 0, None
        self.gen, self.closing, self.final = None, False, None
        self.vars, self.locals, self.during = {}, [], []
        self.time, self.dt, self.walk, self.alive_at = 0.0, 0.0, None, 0.0
        self.foot, self.joint, self.blend, self.body = {}, {}, {}, None
        self._over = self._lag = 0.0
        self._imu = None
        self.recording = False
        self.job = None

    # ---- for the robot
    @property
    def running(self):
        return self.gen is not None

    @property
    def layered(self):
        """Feet or joints are away from where the gait would put them."""
        return bool(self.foot or self.joint)

    def limits(self, leg, j):
        """Degrees a script may ask of one joint: the walking limits, widened to what the curl pose uses (3 deg inside the measured stops)."""
        g = self.r.geo
        lo, hi = g.limits_for(leg)[j]
        vals = [lo, hi, g.curl[j], g.sleep[j], g.sky[j], g.service[j]]
        return math.degrees(min(vals)), math.degrees(max(vals))

    def parser(self):
        from .robot import MAX_SPEED
        return Parser(self.limits, tuple(self.r.geo.height_range), MAX_SPEED)

    def check(self, text):
        prog, errors = self.parser().parse(text)
        return {"errors": [[l, m] for l, m in errors], "uses": sorted(prog.uses), "lines": prog.lines}

    def start(self, name, text):
        from .robot import CommandError
        prog, errors = self.parser().parse(text)               # outside the lock: a long script takes a moment
        if errors:
            raise CommandError("line %d: %s" % errors[0])
        r = self.r
        with r.lock:
            if self.running: raise CommandError("a script is running: stop it first")
            if not r.armed: raise CommandError("motion is locked: confirm with YES in the web page first")
            if r.state == "FAULT": raise CommandError("clear the fault first")
            if r.show is not None: raise CommandError("stop the %s first" % r.show["name"])
            if r.terrain is not None: raise CommandError("switch off Uneven terrain first (Body tab)")
            self.id += 1
            self.name, self.error, self.line, self.state = str(name)[:80], None, 0, "running"
            self.log, self.vars, self.locals, self.during, self.time, self.walk = [], {"timed_out": 0.0}, [], [], 0.0, None
            self.rec_foreign = self.rec_full = False
            self.prog, self.closing, self.final, self._over, self._lag, self.ui = prog, False, None, 0.0, 0.0, None
            self.alive_at = time.monotonic()
            self.gen = self._main(prog)
            r._note("script started: %s" % self.name)
            return "running"

    def stop(self, why="stopped"):
        """Leave the script and tidy up: walking stops, feet go home, a recording is saved. Legs posed from sitting stay where they are."""
        if self.running and not self.closing:
            self._close("stopped", None if why == "stopped" else why)

    def alive(self):
        self.alive_at = time.monotonic()

    def status(self):
        return {"id": self.id, "state": self.state, "name": self.name, "line": self.line, "time": round(self.time, 1), "error": self.error, "log": self.log[-20:], "ui": self.ui}

    def tick(self, dt):
        """Called at the start of every control step, with the robot's lock held."""
        r = self.r
        self._imu = None
        if self.gen is not None:
            self.dt = dt; self.time += dt; self.t0 = time.perf_counter()
            try:
                if r.state == "FAULT":
                    self._finish("error", r.fault or "fault")
                else:
                    if not self.closing: self._guard(dt)
                    next(self.gen)
                    if self.walk and r.state == "STANDING": r.cmd, r.cmd_time = self.walk, r.t
            except StopIteration:
                if self.closing: self._finish(*self.final)
                else: self._close("done", None)
            except ScriptError as e:
                self._fail(str(e), e.line)
            except Exception as e:                             # CommandError, IKError and the unexpected: the script ends, the robot goes on
                self._fail(str(e) or e.__class__.__name__, None)
        if r.state == "FAULT":
            self.forget()
        self._advance(dt)

    def _fail(self, text, line):
        if self.closing:                                       # tidying up failed: let go of everything
            self.forget(); self._finish(*self.final); return
        if line: self.line = line
        self._close("error", text)

    def _close(self, state, why):
        self.closing, self.final, self.state = True, (state, why), "stopping"
        self.walk = None
        self.gen = self._tidy()

    def _finish(self, state, why):
        self.gen, self.closing, self.state, self.walk = None, False, state, None
        self.error = ("line %d: %s" % (self.line, why)) if state == "error" and self.line else why
        if self.recording: self._save_recording()
        if why: self.add_log(self.error)
        self.r._note("script %s: %s%s" % ({"done": "finished", "stopped": "stopped", "error": "ERROR"}[state], self.name, " (%s)" % self.error if why else ""))

    def _tidy(self):
        r = self.r
        if r.show is not None:
            r._show_stop()
            while r.show is not None: yield
        r.cmd = (0.0, 0.0, 0.0)
        if self.body: self._body({k: t.at() for k, t in self.body.items()}, 0.0)         # the body stays where it is
        if r.state == "STANDING":
            n = 0.0
            while r.walking and n < 6.0: n += self.dt; yield
            if self.layered:
                self._home(0.8)
                while self.layered: yield
        elif r.state == "SCRIPTED":
            for tr in self.joint.values():
                for t in tr: t.go(t.at(), 0.0)
        if self.job is not None:
            while self.job is not None and self.job.is_alive(): yield
            self.job = None

    def _guard(self, dt):
        r = self.r
        if time.monotonic() - self.alive_at > ALIVE_S:
            raise ScriptError("the page that shows the robot went away")
        if r.ik_message and r.state == "STANDING":
            msg = r.ik_message.replace("_", " ")
            r.pose = r.pose_good.copy(); r.pose_target = r.pose_good.copy(); self.body = None; r.ik_message = None; r.ik_hold_s = 0.0
            raise ScriptError("cannot be reached: " + msg)
        if self.walk and r.state != "STANDING":
            raise ScriptError("not standing any more")
        if self.layered or r.state == "SCRIPTED":
            sv = r.driver.servo_data() if hasattr(r.driver, "servo_data") else {}
            ma, who = max([(abs(v), "%s %s" % (n.replace("_", " "), JOINTS[j])) for n in r.geo.leg_order for j, v in enumerate(sv.get(n, {}).get("cur_ma") or ()) if v is not None] or [(0.0, "")])
            lag, lw = max((abs(a - b), "%s %s" % (n.replace("_", " "), JOINTS[j])) for n in r.geo.leg_order for j, (a, b) in enumerate(zip(r.q_cmd[n], r.q_meas[n])))
            self._over = self._over + dt if ma > r.at_abort_ma else 0.0
            self._lag = self._lag + dt if lag > math.radians(30.0) else 0.0
            if self._over > 0.3: raise ScriptError("%s pushes with %d%% load: is it blocked?" % (who, round(ma / 26.9)))
            if self._lag > 0.4: raise ScriptError("%s is %d degrees behind: is it blocked?" % (lw, math.degrees(lag)))
        else: self._over = self._lag = 0.0

    # ---- tracks
    def _advance(self, dt):
        r = self.r
        for grp in (self.foot, self.joint):
            for trs in grp.values():
                for t in trs: t.step(dt)
        for n in list(self.blend):
            b = self.blend[n]; b.step(dt)
            if not b.busy and b.v1 == 0.0: del self.blend[n]; self.joint.pop(n, None)
        self._purge()
        if r.state == "STANDING" and not self.joint and r.driver.relax is not None: r.driver.relax = None
        if self.body is not None:
            if r.state != "STANDING": self.body = None; return
            for t in self.body.values(): t.step(dt)
            v = {k: t.at() for k, t in self.body.items()}
            p = BodyPose(x=v["x"], y=v["y"], z=v["height"]); p.roll, p.pitch, p.yaw = (math.radians(v[k]) for k in ("roll", "pitch", "yaw"))
            r.pose = p; r.pose_target = p.copy()
            if not any(t.busy for t in self.body.values()): self.body = None

    def _purge(self):
        """Feet that are back at home are the gait's again."""
        for n in list(self.foot):
            if all(not t.busy and abs(t.v1) < 1e-6 for t in self.foot[n]): del self.foot[n]

    def apply_feet(self, feet, stance):
        if not self.foot and not self.joint: return feet, stance
        feet, stance = dict(feet), dict(stance)
        for n, (x, y, z) in self.foot.items():
            f = feet[n]; dz = z.at(); feet[n] = (f[0] + x.at(), f[1] + y.at(), f[2] + dz)
            if dz > 1.0: stance[n] = False
        for n in self.joint: stance[n] = False
        return feet, stance

    def apply_joints(self, q):
        for n, trs in self.joint.items():
            k = self.blend[n].at() if n in self.blend else 1.0
            q[n] = tuple(a + (math.radians(t.at()) - a) * k for a, t in zip(q[n], trs))
        return q

    def forget(self):
        """Drop every track at once (fault, or another movement takes over)."""
        self.foot, self.joint, self.blend, self.body = {}, {}, {}, None

    def busy_tracks(self):
        return any(t.busy for g in (self.foot, self.joint) for trs in g.values() for t in trs) or any(t.busy for t in self.blend.values()) or (self.body is not None and any(t.busy for t in self.body.values()))

    def _body(self, vals, over):
        p = self.r.pose
        if self.body is None:
            self.body = {k: Track(v) for k, v in (("x", p.x), ("y", p.y), ("height", p.z), ("roll", math.degrees(p.roll)), ("pitch", math.degrees(p.pitch)), ("yaw", math.degrees(p.yaw)))}
        for k, v in vals.items(): self.body[k].go(v, over)

    def _home(self, over):
        for trs in self.foot.values():
            for t in trs: t.go(0.0, over)
        for n in self.joint: self.blend[n] = (self.blend.get(n) or Track(1.0)).go(0.0, over)

    def _reach(self):
        """Where the moves end must be reachable; found out before they start."""
        r = self.r
        if r.state != "STANDING": return
        p = r.pose
        if self.body is not None:
            b = self.body; p = BodyPose(x=b["x"].v1, y=b["y"].v1, z=b["height"].v1); p.roll, p.pitch, p.yaw = (math.radians(b[k].v1) for k in ("roll", "pitch", "yaw"))
        feet = {}
        for n in r.geo.leg_order:
            h = r.geo.home_foot(n); d = [t.v1 for t in self.foot[n]] if n in self.foot else (0.0, 0.0, 0.0)
            feet[n] = (h[0] + d[0], h[1] + d[1], h[2] + d[2] + r.trim[n])
        try: r._solve(feet, p)
        except IKError as e: raise ScriptError("cannot be reached: %s: %s" % (e.leg.replace("_", " "), e))

    # ---- values
    def value(self, n):
        for frame in reversed(self.locals):
            if n in frame: return frame[n]
            break
        if n == "t":
            if not self.during: raise ScriptError("t only exists inside during")
            return self.during[-1]
        if n in self.vars: return self.vars[n]
        r = self.r
        if n == "time": return self.time
        if n in ("volts", "amps", "temperature"):
            v = r.supply_a if n == "amps" else r.driver.health().get({"volts": "voltage_v", "temperature": "temp_max_c"}[n])
            if not isinstance(v, (int, float)): raise ScriptError("no reading for %s" % n)
            return float(v)
        if n == "battery":
            b = r.battery.status()
            if not b: raise ScriptError("no battery reading")
            return float(b["pct"])
        if n in ("heading", "tilt_roll", "tilt_pitch"):
            if self._imu is None: self._imu = r.imu.status() if r.imu is not None else {}
            if not self._imu.get("ok"): raise ScriptError("%s needs the IMU, and it gives no data" % n)
            return float(self._imu[{"heading": "heading", "tilt_roll": "roll", "tilt_pitch": "pitch"}[n]])
        if n == "speed_now": return float(r.speed_mm_s)
        if n == "height_now": return float(r.pose.z)
        if n == "standing": return 1.0 if r.state == "STANDING" else 0.0
        if n == "walking": return 1.0 if r.state == "STANDING" and r.walking else 0.0
        if n == "on_stand": return 1.0 if r.feet_loaded is False else 0.0
        if n == "on_floor": return 1.0 if r.feet_loaded is True else 0.0
        raise ScriptError("%s has no value yet: set it first" % n)

    def joint_value(self, what, leg, j):
        r = self.r
        if what == "angle": return math.degrees(r.q_meas[leg][j])
        if what == "target": return math.degrees(r.q_cmd[leg][j])
        v = (r.driver.servo_data().get(leg, {}).get("cur_ma" if what in ("ma", "load") else "temp_c") or [None] * 3)[j]
        if v is None: raise ScriptError("no reading for %s" % what)
        return float(v) / 26.9 if what == "load" else float(v)          # load in % of full drive; ma: the old scale (26.9 per %)

    def add_log(self, text):
        self.log_n += 1
        self.log.append([self.log_n, str(text)[:200]])
        del self.log[:-100]

    # ---- the program
    def _main(self, prog):
        yield
        yield from self._block(prog.body, False)

    def _block(self, stmts, live):
        """live: inside during, where moves are set at once and nothing waits."""
        for s in stmts:
            self.line = s.line
            if live and s.kind not in LIVE_OK: raise ScriptError("%s cannot be used inside during" % s.kind, s.line)
            if self.group and s.kind not in GROUP_OK: raise ScriptError("%s cannot be used inside together" % s.kind, s.line)
            if time.perf_counter() - self.t0 > 0.003: yield            # a long calculation is spread over several ticks
            try: out = yield from getattr(self, "_do_" + s.kind)(s, live)
            except ScriptError as e:
                if e.line is None: e.line = s.line
                raise
            if out: return out
        return None

    def _set(self, name, v):
        if self.locals and name in self.locals[-1]: self.locals[-1][name] = v
        else: self.vars[name] = v

    def _pick(self, s):
        legs = s.a["legs"]
        if isinstance(legs, tuple): return legs
        v = in_range(legs.fn(self), 1, 6, "leg number", s.line)
        return (ROUND[int(round(v)) - 1],)

    def _secs(self, s, live):
        if live: return 0.0
        e = s.a.get("over")
        return OVER if e is None else in_range(e.fn(self), 0.0, 120.0, "over", s.line)

    def _still(self):
        """Walking, if any, comes to a halt."""
        r = self.r; self.walk = None; r.cmd = (0.0, 0.0, 0.0); n = 0.0
        while r.state == "STANDING" and r.walking:
            n += self.dt
            if n > 10.0: raise ScriptError("the robot does not stop walking")
            yield

    def _until(self, ok, secs, what):
        n = 0.0
        while not ok():
            n += self.dt
            if n > secs: raise ScriptError("%s takes too long" % what)
            yield

    def _ready(self):
        """Standing, feet settled, nothing else going on."""
        r = self.r
        if r.state in ("RISING", "SITTING") or r.tr is not None: yield from self._until(lambda: r.tr is None, 40.0, "the last movement")
        if r.state != "STANDING": raise ScriptError("stand first")
        yield from self._still()
        yield from self._until(lambda: r.settle is None and r.autotrim is None and r.show is None, 40.0, "settling")

    def _moved(self, s, live):
        """After starting a move: check where it ends, then wait for it (unless inside during or together)."""
        if live: return
        self._reach()
        if self.group: return
        while self.busy_tracks(): yield

    group = 0

    def _do_set(self, s, live):
        self._set(s.a["name"], s.a["value"].fn(self)); return
        yield

    def _do_say(self, s, live):
        self.add_log(" ".join(p if isinstance(p, str) else num(p.fn(self)) for p in s.a["parts"])); return
        yield

    def _do_if(self, s, live):
        if s.a["cond"].fn(self): return (yield from self._block(s.body, live))
        if s.other: return (yield from self._block(s.other, live))

    def _do_repeat(self, s, live):
        n = int(in_range(s.a["count"].fn(self), 0, 1000000, "repeat", s.line)) if "count" in s.a else None
        i = 0
        while n is None or i < n:
            i += 1
            if "name" in s.a: self._set(s.a["name"], float(i))
            out = yield from self._block(s.body, live)
            if out == "break": break
            if out: return out
            if n is None and not s.body: yield
            self.line = s.line
            if time.perf_counter() - self.t0 > 0.003: yield

    def _do_while(self, s, live):
        while s.a["cond"].fn(self):
            out = yield from self._block(s.body, live)
            if out == "break": break
            if out: return out
            self.line = s.line
            if not s.body or time.perf_counter() - self.t0 > 0.003: yield

    def _do_break(self, s, live):
        return "break"
        yield

    def _do_exit(self, s, live):
        return "exit"
        yield

    def _do_during(self, s, live):
        total = in_range(s.a["for"].fn(self), 0.0, 600.0, "during", s.line)
        t = 0.0
        self.during.append(0.0)
        try:
            while True:
                self.during[-1] = t = min(t, total)
                out = yield from self._block(s.body, True)
                if out == "break": break
                if out: return out
                if t >= total: break
                yield
                t += self.dt
        finally: self.during.pop()

    def _do_together(self, s, live):
        self.group += 1
        try:
            out = yield from self._block(s.body, False)
            if out: return out
        finally: self.group -= 1
        self.line = s.line
        self._reach()
        while self.busy_tracks(): yield

    def _do_do(self, s, live):
        params, body = self.prog.defs[s.a["name"]]
        if len(self.locals) > 20: raise ScriptError("%s calls itself too deeply" % s.a["name"])
        self.locals.append(dict(zip(params, [e.fn(self) for e in s.a["args"]])))
        try: out = yield from self._block(body, live)
        finally: self.locals.pop()
        return "exit" if out == "exit" else None

    def _do_wait(self, s, live):
        n = 0.0
        if "until" in s.a:
            most = s.a["max"].fn(self) if "max" in s.a else None
            self.vars["timed_out"] = 0.0
            while not s.a["until"].fn(self):
                if most is not None and n >= most: self.vars["timed_out"] = 1.0; break
                yield
                n += self.dt
            return
        want = in_range(s.a["value"].fn(self), 0.0, 3600.0, "wait", s.line)
        while True:
            yield
            n += self.dt
            if n >= want - 1e-6: return

    # moves
    def _do_leg(self, s, live):
        r = self.r
        legs = self._pick(s)
        vals = {JOINTS.index(k): s.a[k].fn(self) for k in JOINTS if k in s.a}
        for n in legs:
            for j, v in vals.items(): in_range(v, *(self.limits(n, j) + ("%s %s" % (n.replace("_", " "), JOINTS[j]), s.line)))
        over = self._secs(s, live)
        if r.state != "SCRIPTED":
            if r.state == "STANDING": yield from self._ready()
            else: yield from self._until(lambda: r.tr is None, 40.0, "the last movement")
        if r.state in ("SLEEP", "CURLED", "SKY", "SERVICE"):
            if not r.armed: raise ScriptError("motion is locked")
            r._power_up()
            r.state = "SCRIPTED"
            self.joint = dict((n, [Track(math.degrees(v)) for v in r.q_cmd[n]]) for n in r.geo.leg_order); self.blend = {}
        elif r.state == "STANDING":
            for n in legs:
                if n in self.foot: raise ScriptError("%s was moved with foot: use home first" % n.replace("_", " "))
                if n not in self.joint or n in self.blend: self.joint[n] = [Track(math.degrees(v)) for v in r.q_cmd[n]]; self.blend.pop(n, None)
        elif r.state != "SCRIPTED": raise ScriptError("cannot move the legs now (%s)" % r.state.lower())
        r.driver.relax = dict((n, tuple(tuple(math.radians(v) for v in self.limits(n, j)) for j in range(3))) for n in r.geo.leg_order)
        for n in legs:
            for j, v in vals.items(): self.joint[n][j].go(v, over)
        yield from self._moved(s, live)

    def _do_foot(self, s, live):
        if self.r.state == "SCRIPTED": raise ScriptError("foot works from standing: use leg here, or stand first")
        legs = self._pick(s)
        vals = [(i, in_range(s.a[k].fn(self), FOOT[k][0], FOOT[k][1], "foot " + k, s.line)) for i, k in enumerate(("x", "y", "z")) if k in s.a]
        over = self._secs(s, live)
        yield from self._ready()
        for n in legs:
            if n in self.joint: raise ScriptError("%s was moved with leg: use home first" % n.replace("_", " "))
            trs = self.foot.setdefault(n, [Track(), Track(), Track()])
            for i, v in vals: trs[i].go(v, over)
        yield from self._moved(s, live)

    def _do_body(self, s, live):
        lim = dict(BODY, height=tuple(self.r.geo.height_range))
        vals = dict((k, in_range(s.a[k].fn(self), lim[k][0], lim[k][1], k, s.line)) for k in lim if k in s.a)
        over = self._secs(s, live)
        r = self.r
        if r.state != "STANDING" or r.settle is not None or r.autotrim is not None or r.show is not None: yield from self._ready()      # the body may move while walking
        self._body(vals, over)
        yield from self._moved(s, live)

    def _do_level(self, s, live):
        over = self._secs(s, live)
        if self.r.state != "STANDING": raise ScriptError("stand first")
        self._body({"x": 0.0, "y": 0.0, "height": self.r.geo.home_height, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}, over)
        yield from self._moved(s, live)

    def _do_home(self, s, live):
        if self.r.state == "SCRIPTED": raise ScriptError("home works from standing: use sit or stand here")
        self._home(self._secs(s, live))
        yield from self._moved(s, live)
        if not self.group and not live:
            while self.layered: yield

    def _do_walk(self, s, live):
        r = self.r; v = dict((k, in_range(s.a[k].fn(self), -1.0, 1.0, k, s.line)) for k in ("forward", "backward", "left", "right", "turn") if k in s.a)
        if r.state != "STANDING" or r.settle is not None or r.autotrim is not None or r.show is not None: yield from self._ready()
        self._purge()
        if self.layered: raise ScriptError("the feet are not at home: use home before walking")
        self.walk = (v.get("forward", 0.0) - v.get("backward", 0.0), v.get("left", 0.0) - v.get("right", 0.0), v.get("turn", 0.0))
        if "for" in s.a:
            n, most = 0.0, in_range(s.a["for"].fn(self), 0.0, 600.0, "for", s.line)
            while n < most: yield; n += self.dt
            self.walk = None; r.cmd = (0.0, 0.0, 0.0)

    def _do_stop(self, s, live):
        if live: self.walk = None; self.r.cmd = (0.0, 0.0, 0.0); return
        yield from self._still()

    def _do_stand(self, s, live):
        r = self.r
        if r.state == "STANDING":
            yield from self._ready()
            if self.layered:
                self._home(OVER)
                while self.layered: yield
            return
        yield from self._until(lambda: r.tr is None, 40.0, "the last movement")
        r.cmd_stand()
        yield from self._until(lambda: r.state != "RISING", 40.0, "standing up")
        yield from self._ready()

    def _leave(self):
        """Before sitting or folding from standing: feet home."""
        if self.r.state == "STANDING":
            yield from self._ready()
            if self.layered:
                self._home(OVER)
                while self.layered: yield

    def _do_sit(self, s, live):
        r = self.r
        yield from self._leave()
        yield from self._until(lambda: r.tr is None, 40.0, "the last movement")
        if r.state != "SLEEP": r.cmd_sit()
        yield from self._until(lambda: r.state == "SLEEP", 20.0, "sitting down")

    def _fold(self, name):
        from .robot import FOLDS
        r = self.r
        yield from self._leave()
        yield from self._until(lambda: r.tr is None, 40.0, "the last movement")
        r.cmd_fold(name)
        yield from self._until(lambda: r.tr is None, 40.0, name)
        if r.state != FOLDS[name][1]: raise ScriptError("%s was stopped: a leg met something" % name)

    def _do_curl(self, s, live): return (yield from self._fold("curl"))
    def _do_sky(self, s, live): return (yield from self._fold("sky"))
    def _do_service(self, s, live): return (yield from self._fold("service"))

    def _do_wave(self, s, live):
        yield from self._show("wave", None)

    def _do_dance(self, s, live):
        from .robot import DANCE_S
        name = s.a["name"]
        yield from self._show(name, in_range(s.a["for"].fn(self), 1.0, 60.0, "for", s.line) if "for" in s.a else DANCE_S[name] / self.r.tempo)

    def _show(self, name, secs):
        r = self.r
        yield from self._ready()
        self._purge()
        if self.layered: raise ScriptError("the feet are not at home: use home first")
        r.cmd_show(name)
        n = 0.0
        while r.show is not None:
            yield
            n += self.dt
            if secs is not None and n >= secs - 0.8: r._show_stop()

    # settings and the rest
    def _do_speed(self, s, live):
        from .robot import MAX_SPEED
        self.r.cmd_speed(in_range(s.a["value"].fn(self), 0.2, MAX_SPEED, "speed", s.line)); return
        yield

    def _do_tempo(self, s, live):
        self.r.tempo = in_range(s.a["value"].fn(self), 0.6, 1.5, "tempo", s.line); return
        yield

    def _do_gait(self, s, live):
        yield from self._still()
        self.r.cmd_gait(s.a["name"])

    def _do_autotrim(self, s, live):
        yield from self._ready()
        self.r.cmd_autotrim()
        yield from self._until(lambda: self.r.autotrim is None, 90.0, "auto-trim")

    def _do_cleartrim(self, s, live):
        yield from self._ready()
        self.r.cmd_trim_clear()

    def _do_estop(self, s, live):
        self.r.estop("E-STOP from the script"); return
        yield

    def _do_battery(self, s, live):
        self.r.reset_battery(); return
        yield

    def _do_lowvoltage(self, s, live):
        self.r.cmd_low_voltage_clear(); return
        yield

    def _hook(self, name, msg):
        """Camera and IMU commands may touch files: run them beside the control loop and wait."""
        f = self.hooks.get(name)
        if f is None: raise ScriptError("the %s is off" % ("IMU" if name == "imu" else name))
        out = {}
        def work():
            try: f(msg)
            except Exception as e: out["error"] = str(e)
        yield from self._job(work)
        if "error" in out: raise ScriptError(out["error"])

    def _job(self, fn):
        self.job = threading.Thread(target=fn, daemon=True); self.job.start()
        while self.job.is_alive(): yield
        self.job = None

    def _do_camera(self, s, live): yield from self._hook("camera", s.a["msg"])
    def _do_imu(self, s, live): yield from self._hook("imu", {"type": "imu_" + s.a["what"]})

    def _do_show(self, s, live):
        self.ui = dict((self.ui or {}), **{s.a["what"]: s.a["on"]}); self.ui["n"] = self.ui.get("n", 0) + 1; return
        yield

    def _do_record(self, s, live):
        r = self.r
        if s.a["on"]:
            if r.rec is not None:                          # not worth ending the script for
                if not self.recording: self.rec_foreign = True
                self.add_log("warning: line %d: a recording is running already, it simply goes on" % s.line)
                return
            r.cmd_record(True); self.recording = True; self.rec_name = s.a["name"]; self.rec_full = self.rec_foreign = False
            return
        if r.rec is None:
            if not self.recording and self.rec_full: self.rec_full = False; return       # the time limit saved it already
            self.add_log("warning: line %d: no recording is running" % s.line)
            return
        if self.rec_foreign:
            self.rec_foreign = False
            self.add_log("warning: line %d: the recording was not started by this script, it goes on" % s.line)
            return
        self._save_recording()
        while self.job is not None and self.job.is_alive(): yield
        self.job = None

    def _save_recording(self):
        """Written beside the control loop: the file may be on a slow network share."""
        named = self.rec_name if self.recording else None
        self.recording = False
        rows, self.r.rec = self.r.rec, None
        if not rows: self.add_log("nothing recorded"); return
        path = self.r.record_path
        if named: path = os.path.join(os.path.dirname(path), named.strip().replace(" ", "_") + ".csv")
        def work():
            try: self.add_log(self.r.write_recording(rows, path))
            except Exception as e: self.add_log("the recording could not be saved: %s" % e)
        self.job = threading.Thread(target=work, daemon=True); self.job.start()

    rec_name, rec_full, rec_foreign = None, False, False           # rec_foreign: this script wanted to start a recording, but one was running

# ---------------------------------------------------------------------- files
NAME = re.compile(r"^\w[\w .()\-]{0,60}$")

class ScriptStore(object):
    """Scripts on this computer (read and write), in the shared folder and in the examples (read only)."""
    def __init__(self, own=None, shared=None):
        self.dirs = {"pi": own or os.path.expanduser("~/.pxhex/scripts"), "shared": shared, "examples": os.path.join(os.path.dirname(os.path.abspath(__file__)), "scripts")}

    def path(self, where, name):
        d = self.dirs.get(where)
        if not d: raise ValueError("there is no such place for scripts")
        name = str(name or "").strip()
        if name.lower().endswith(".txt"): name = name[:-4].strip()
        if not NAME.match(name) or ".." in name: raise ValueError("a script name may hold letters, digits, spaces, dots, brackets, - and _ (60 at most)")
        return os.path.join(d, name + ".txt")

    def list(self):
        out = []
        for where in ("pi", "shared", "examples"):
            try: names = sorted(os.listdir(self.dirs[where]), key=str.lower) if self.dirs[where] else []
            except OSError: names = []
            for n in names[:500]:
                if n.lower().endswith(".txt") and NAME.match(n[:-4]): out.append({"where": where, "name": n[:-4]})
        return {"scripts": out, "shared": bool(self.dirs["shared"] and os.path.isdir(self.dirs["shared"]))}

    def read(self, where, name):
        with open(self.path(where, name), "rb") as f: data = f.read(MAX_TEXT + 1)
        if len(data) > MAX_TEXT: raise ValueError("the file is too long for a script")
        return data.decode("utf-8-sig", "replace")

    def save(self, name, text, replace):
        p = self.path("pi", name)
        if not isinstance(text, str) or len(text) > MAX_TEXT or "\0" in text: raise ValueError("this is not a text script, or it is too long")
        if os.path.exists(p) and not replace: raise FileExistsError("exists")
        os.makedirs(self.dirs["pi"], exist_ok=True)
        with open(p + ".tmp", "w", encoding="utf-8", newline="\n") as f: f.write(text)
        os.replace(p + ".tmp", p)
        return os.path.basename(p)[:-4]

    def delete(self, name):
        os.remove(self.path("pi", name))
