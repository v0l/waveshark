#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
rules=packaging/linux/60-waveshark.rules
conf=packaging/linux/waveshark-blacklist.conf

grep -qx 'blacklist dvb_usb_rtl28xxu' "$conf" || { echo "$conf does not blacklist dvb_usb_rtl28xxu"; exit 1; }
grep -q 'TAG+="uaccess"' "$rules" || { echo "$rules has no uaccess tag"; exit 1; }

if ! command -v udevadm >/dev/null; then
    echo "udevadm not installed, cannot verify $rules"
    exit 1
fi
udevadm verify --no-style "$rules"
echo "udev rules verified"
