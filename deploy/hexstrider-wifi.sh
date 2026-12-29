#!/bin/bash
# hexstrider-wifi - the robot joins the home Wi-Fi; when that is out of range it starts its own network, and it goes back later.
#   sudo bash hexstrider-wifi.sh install   set it up (asks for a network name and password), and keep this tool as "hexstrider-wifi"
#   sudo hexstrider-wifi test              pretend the home Wi-Fi is gone for 5 minutes (drops SSH), then return to it
#   sudo hexstrider-wifi status            show what is set up and the last events
#   sudo hexstrider-wifi undo              remove everything
# The home Wi-Fi settings are never changed.
set -u
R="${HEX_ROOT:-}"                                      # only for testing off the Pi
CONF="$R/etc/hexstrider-wifi.conf"; RUN="$R/run"; NMDIR="$R/etc/NetworkManager/system-connections"
TOOL="$R/usr/local/sbin/hexstrider-wifi"; UNIT="$R/etc/systemd/system/hexstrider-wifi"
GONE="$RUN/hexstrider-wifi-gone"; IDLE="$RUN/hexstrider-wifi-idle"; SIM="$RUN/hexstrider-wifi-sim"
IP=10.42.0.1
die() { printf 'STOPPED: %s\n' "$*" >&2; exit 1; }
log() { printf '%s\n' "$*"; }                          # the timer's output goes to the journal
[ "$(id -u)" = 0 ] || [ -n "$R" ] || die "run this with sudo"
now() { date +%s; }
up_s() { cut -d. -f1 "${HEX_UPTIME:-/proc/uptime}"; }
forget() { rm -f "${GONE:?}" "${IDLE:?}"; }
HOME_CON=; HOME_SSID=; AP_CON=
[ -f "$CONF" ] && . "$CONF"

current() { nmcli -t -e no -f DEVICE,STATE,CONNECTION device status | awk -F: '$1=="wlan0"{s=$2; sub(/^[^:]*:[^:]*:/,""); print s "|" $0; exit}'; }
in_range() { iw dev wlan0 scan 2>/dev/null | sed -n 's/^[[:space:]]*SSID: //p' | grep -Fxq -- "$HOME_SSID"; }

tick() {                                               # every 30 s: decide which network the robot should be in
  [ -n "$HOME_CON" ] && [ -n "$AP_CON" ] || die "not set up"
  local c st con away=0
  c=$(current); st=${c%%|*}; con=${c#*|}
  if [ -f "$SIM" ]; then
    if [ "$(now)" -ge "$(cat "$SIM")" ]; then
      rm -f "${SIM:?}"; forget; log "test over: returning to the home Wi-Fi"
      nmcli connection up "$HOME_CON" ifname wlan0 >/dev/null || log "could not return to the home Wi-Fi yet"
      return
    fi
    away=1
  fi
  case "$st" in connecting*) return;; esac
  if [ "${st%% *}" = connected ] && [ "$con" != "$AP_CON" ]; then forget; return; fi      # on the home Wi-Fi (or another one)
  if [ "${st%% *}" = connected ]; then                                       # in our own network
    rm -f "${GONE:?}"; [ "$away" = 1 ] && return
    [ "$(iw dev wlan0 station dump 2>/dev/null | grep -c '^Station')" -gt 0 ] && { rm -f "${IDLE:?}"; return; }     # a phone is using it
    [ -f "$IDLE" ] || { now > "$IDLE"; return; }
    [ $(( $(now) - $(cat "$IDLE") )) -lt 300 ] && return                     # give a phone 5 minutes to join
    now > "$IDLE"                                                            # then look for home, at most every 5 minutes
    if in_range; then
      log "home Wi-Fi is back"; nmcli connection up "$HOME_CON" ifname wlan0 >/dev/null || nmcli connection up "$AP_CON" ifname wlan0 >/dev/null
    fi
    return
  fi
  # not connected to anything
  if [ "$away" = 0 ] && in_range; then
    rm -f "${GONE:?}"; nmcli connection up "$HOME_CON" ifname wlan0 >/dev/null && { log "joined the home Wi-Fi"; return; }
    log "the home Wi-Fi is visible but would not connect"
  fi
  if [ ! -f "$GONE" ] && [ "$(up_s)" -gt 180 ]; then now > "$GONE"; return; fi      # a short drop while running: wait one more round
  log "home Wi-Fi not available: starting $AP_CON"
  nmcli connection up "$AP_CON" ifname wlan0 >/dev/null || log "could not start $AP_CON"
  forget
}

install_all() {
  local c st con name p1 p2
  command -v nmcli >/dev/null || die "NetworkManager is missing"
  c=$(current); st=${c%%|*}; con=${c#*|}
  [ "$st" = connected ] && [ "$con" != "$AP_CON" ] || die "connect the Pi to the home Wi-Fi first (wlan0 is: ${c:-missing})"
  HOME_CON=$con; HOME_SSID=$(nmcli -e no -g 802-11-wireless.ssid connection show "$HOME_CON")
  [ -n "$HOME_SSID" ] || die "could not read the home network name"
  echo "home Wi-Fi: $HOME_SSID (always preferred, not changed)"
  apt-get install -y iw dnsmasq-base nftables >/dev/null || die "package install failed"
  read -rp "Name for the robot's own network [Hexapod_Walker]: " name; name=${name:-Hexapod_Walker}
  printf '%s' "$name" | grep -Eq '^[A-Za-z0-9_-]{1,32}$' || die "use only letters, digits, - and _ in the name"
  [ "$name" != "$HOME_SSID" ] || die "it cannot have the same name as the home network"
  read -rsp "Password for $name (8 to 63 characters): " p1; echo
  read -rsp "Again: " p2; echo
  [ "$p1" = "$p2" ] || die "the two passwords differ"
  [ "${#p1}" -ge 8 ] && [ "${#p1}" -le 63 ] || die "the password must be 8 to 63 characters"
  printf '%s' "$p1" | LC_ALL=C grep -Eq '^[!-~]([ -~]*[!-~])$' || die "use plain characters, no space at the start or end"
  case "$p1" in *\\*) die "please avoid the backslash";; esac
  [ -n "$AP_CON" ] && rm -f "${NMDIR:?}/${AP_CON:?}.nmconnection"
  AP_CON=$name
  ( umask 077; cat > "$NMDIR/$AP_CON.nmconnection" <<EOF
[connection]
id=$AP_CON
uuid=$(cat /proc/sys/kernel/random/uuid)
type=wifi
interface-name=wlan0
autoconnect=false

[wifi]
mode=ap
ssid=$AP_CON
band=bg
channel=6

[wifi-security]
key-mgmt=wpa-psk
proto=rsn;
pairwise=ccmp;
group=ccmp;
pmf=1
psk=$p1

[ipv4]
address1=$IP/24
method=shared

[ipv6]
method=ignore
EOF
  ) || die "could not write the network profile"
  unset p1 p2
  printf 'HOME_CON=%q\nHOME_SSID=%q\nAP_CON=%q\n' "$HOME_CON" "$HOME_SSID" "$AP_CON" > "$CONF" || die "could not write $CONF"
  [ "$(readlink -f "$0")" = "$(readlink -f "$TOOL")" ] || install -m 755 "$0" "$TOOL" || die "could not install the tool"
  cat > "$UNIT.service" <<EOF
[Unit]
Description=HexStrider Wi-Fi: home network, or the robot's own when out of range
After=NetworkManager.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/hexstrider-wifi tick
EOF
  cat > "$UNIT.timer" <<EOF
[Unit]
Description=HexStrider Wi-Fi check every 30 seconds

[Timer]
OnBootSec=45s
OnUnitInactiveSec=30s
AccuracySec=2s

[Install]
WantedBy=timers.target
EOF
  nmcli connection reload && systemctl daemon-reload && systemctl enable --now hexstrider-wifi.timer >/dev/null 2>&1 && systemctl start hexstrider-wifi.service || die "could not start the timer"
  nmcli -t -f NAME connection show | grep -Fxq "$AP_CON" || die "NetworkManager did not accept the new network"
  echo; echo "INSTALL OK. Nothing changes while the home Wi-Fi is in range."
  echo "Own network: $AP_CON, page at http://$IP:8080      Try it: sudo hexstrider-wifi test"
}

case "${1:-}" in
  install) install_all;;
  tick) tick;;
  test)
    [ -n "$AP_CON" ] || die "not installed yet"
    systemctl is-active --quiet hexstrider-wifi.timer || die "the timer is not running"
    echo $(( $(now) + 300 )) > "$SIM"
    echo "The home Wi-Fi is now treated as gone for 5 minutes. This SSH session will drop."
    echo "In about a minute: join $AP_CON on the phone and open http://$IP:8080"
    echo "(If anything goes wrong, switching the Pi off and on returns it to the home Wi-Fi.)"
    sleep 1; systemd-run --quiet --no-block nmcli device disconnect wlan0;;
  status)
    [ -n "$AP_CON" ] || die "not installed"
    echo "home: $HOME_SSID   own network: $AP_CON   now: $(current)"
    systemctl is-active hexstrider-wifi.timer; journalctl -u hexstrider-wifi.service -n 200 --no-pager -o short | grep -v systemd | tail -15;;
  undo)
    systemctl disable --now hexstrider-wifi.timer 2>/dev/null
    c=$(current); [ -n "$AP_CON" ] && [ "${c#*|}" = "$AP_CON" ] && nmcli connection up "$HOME_CON" ifname wlan0
    forget; rm -f "${SIM:?}" "${UNIT:?}.service" "${UNIT:?}.timer" "${CONF:?}"
    [ -n "$AP_CON" ] && rm -f "${NMDIR:?}/${AP_CON:?}.nmconnection"
    systemctl daemon-reload; nmcli connection reload; rm -f "${TOOL:?}"; echo "removed.";;
  *) die "use: install, test, status or undo";;
esac
