#!/usr/bin/env bash
# Production hardening of a robot Pi (deployment plan §6.2 S10, acceptance A36). Run ON the Pi, by the operator:
#
#   sudo tools/harden_pi.sh --lab-subnet 192.168.1.0/24            print what would change (default, changes nothing)
#   sudo tools/harden_pi.sh --lab-subnet 192.168.1.0/24 --apply    apply it
#   options: --allow-lan-camera   keep MJPEG :8081 open to the lab subnet (LAN development mode only)
#            --user <name>        the robot's login user (default: the user who ran sudo)
#
# What it does:
#   1. SSH: key login only (PasswordAuthentication / KbdInteractiveAuthentication no, PermitRootLogin no). It refuses
#      to start when the login user has no authorized_keys entry, so it cannot lock the operator out, and validates
#      the config with `sshd -t` before reloading.
#   2. ufw: deny inbound by default, allow outbound. Inbound SSH from the lab subnet and from the address this SSH
#      session comes from; mDNS (5353/udp) and ROS DDS (7400-7700/udp) from the lab subnet only. The camera port
#      stays closed (cloud mode binds it to 127.0.0.1 and relays frames outbound) unless --allow-lan-camera.
#      Nothing is port-forwarded; the robot only makes outbound connections (IoT Core 8883, the Recorder 443, NTP).
#   3. File modes: ~/.config/warotrans 700, its *.env files 600, the IoT directory 700 with keys 600.
# It does NOT change the user's password (interactive): run `passwd` yourself if the image default is still set.
# Motion safety does not depend on any of this: the authority gate and the E-stop stay local.
set -euo pipefail

APPLY=false
LAB_SUBNET=""
ALLOW_LAN_CAMERA=false
TARGET_USER="${SUDO_USER:-}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --apply) APPLY=true ;;
    --lab-subnet) LAB_SUBNET="${2:-}"; shift ;;
    --allow-lan-camera) ALLOW_LAN_CAMERA=true ;;
    --user) TARGET_USER="${2:-}"; shift ;;
    -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
  shift
done

[[ $EUID -eq 0 ]] || { echo "run with sudo"; exit 2; }
[[ -n "$TARGET_USER" && "$TARGET_USER" != root ]] || { echo "give --user <robot login user>"; exit 2; }
[[ "$LAB_SUBNET" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}/([0-9]|[12][0-9]|3[0-2])$ ]] \
  || { echo "give --lab-subnet <IPv4 CIDR>, e.g. 192.168.1.0/24"; exit 2; }
HOME_DIR=$(getent passwd "$TARGET_USER" | cut -d: -f6)
[[ -n "$HOME_DIR" && -d "$HOME_DIR" ]] || { echo "no home for $TARGET_USER"; exit 2; }

run() {
  if $APPLY; then
    "$@"
  else
    printf 'would run:'; printf ' %q' "$@"; printf '\n'
  fi
}

# --- 1. SSH ------------------------------------------------------------------------------------------------------
KEYS="$HOME_DIR/.ssh/authorized_keys"
if ! grep -qE '^(ssh-(ed25519|rsa)|ecdsa-sha2-|sk-)' "$KEYS" 2>/dev/null; then
  echo "refusing: $KEYS has no public key. Install the operator key first (ssh-copy-id), log in with it, then rerun."
  exit 2
fi
SSHD_DROPIN=/etc/ssh/sshd_config.d/10-warotrans-hardening.conf
SSHD_CONF='# WaroTrans production hardening (tools/harden_pi.sh): key login only.
PasswordAuthentication no
KbdInteractiveAuthentication no
PermitRootLogin no
PubkeyAuthentication yes
'
if $APPLY; then
  printf '%s' "$SSHD_CONF" > "$SSHD_DROPIN"
  chmod 644 "$SSHD_DROPIN"
  if ! sshd -t; then
    rm -f "$SSHD_DROPIN"
    echo "sshd -t failed: drop-in removed, SSH unchanged"; exit 1
  fi
  systemctl reload ssh 2>/dev/null || systemctl reload sshd
  echo "ssh: password login off"
else
  echo "would write $SSHD_DROPIN:"; printf '%s' "$SSHD_CONF" | sed 's/^/    /'
fi

# --- 2. ufw ------------------------------------------------------------------------------------------------------
command -v ufw >/dev/null || run apt-get install -y ufw
# sudo may drop SSH_CLIENT; `who -m` still shows where this terminal logged in from.
SESSION_IP="${SSH_CLIENT:-}"; SESSION_IP="${SESSION_IP%% *}"
if [[ -z "$SESSION_IP" ]]; then
  SESSION_IP=$(who -m 2>/dev/null | grep -oE '\(([0-9]{1,3}\.){3}[0-9]{1,3}\)' | tr -d '()' || true)
fi
run ufw --force reset
run ufw default deny incoming
run ufw default allow outgoing
run ufw allow from "$LAB_SUBNET" to any port 22 proto tcp comment 'ssh lab'
if [[ "$SESSION_IP" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
  run ufw allow from "$SESSION_IP" to any port 22 proto tcp comment 'ssh this session'
fi
run ufw allow from "$LAB_SUBNET" to any port 5353 proto udp comment 'mdns lab'
run ufw allow from "$LAB_SUBNET" to any port 7400:7700 proto udp comment 'ros dds lab'
if $ALLOW_LAN_CAMERA; then
  run ufw allow from "$LAB_SUBNET" to any port 8081 proto tcp comment 'camera lan dev'
fi
run ufw --force enable
$APPLY && ufw status verbose

# --- 3. File modes -----------------------------------------------------------------------------------------------
CFG="$HOME_DIR/.config/warotrans"
if [[ -d "$CFG" ]]; then
  run chmod 700 "$CFG"
  while IFS= read -r -d '' f; do run chmod 600 "$f"; done < <(find "$CFG" -maxdepth 1 -type f -name '*.env' -print0)
  IOT="$CFG/iot"
  if [[ -d "$IOT" ]]; then
    run chmod 700 "$IOT"
    while IFS= read -r -d '' f; do run chmod 600 "$f"; done < <(find "$IOT" -maxdepth 1 -type f -name '*.key' -print0)
  fi
else
  echo "no $CFG yet: run again after the cloud / evidence env files are installed"
fi

if $APPLY; then
  echo "done. Check from ANOTHER terminal before closing this one: ssh -o PasswordAuthentication=yes -o PubkeyAuthentication=no $TARGET_USER@<pi> must be refused, key login must work."
  echo "If the image default password is still set: passwd $TARGET_USER"
else
  echo "nothing changed (dry run). Add --apply to apply."
fi
