import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
with open(os.path.join(ROOT, "config.json")) as f:
    CFG = json.load(f)
