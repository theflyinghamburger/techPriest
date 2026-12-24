#!/bin/sh
# armDisplay-rs on-board bring-up probe (M1b/M2/M3 prerequisite).
#
# Physical access is NOT required — run it over SSH once the Pi is powered:
#   scp scripts/probe.sh pi@<host>:~/ && ssh pi@<host> 'sh ~/probe.sh'
#
# Collects everything the Rust code needs before writing fbdev/evdev ioctls:
# framebuffer nodes + geometry, input device names, BlueZ/dbus availability,
# OS + glibc version (validates the cross-built binary will run).
set -u

echo "== framebuffer devices =="
found=0
for fb in /dev/fb*; do
    [ -e "$fb" ] || continue
    found=1
    echo "-- $fb --"
    python3 - "$fb" <<'PYEOF' 2>/dev/null || echo "  (ioctl probe failed — fbset -i instead?)"
import fcntl, struct, sys
FBIOGET_VSCREENINFO = 0x4600
with open(sys.argv[1], "rb") as f:
    data = fcntl.ioctl(f, FBIOGET_VSCREENINFO, b"\0" * 160)
xres, yres = struct.unpack_from("II", data, 0)
bpp = struct.unpack_from("I", data, 24)[0]   # bits_per_pixel offset in fb_var_screeninfo
print(f"  {xres}x{yres} @ {bpp} bpp")
PYEOF
done
[ "$found" = "0" ] && echo "  no /dev/fb* nodes — display driver not loaded?"

echo "== input devices (touch candidate) =="
cat /proc/bus/input/devices 2>/dev/null | grep -E "^I:|^N:|^P: /devices|event" | head -20 || echo "  no /proc/bus/input/devices"
ls -la /dev/input/ 2>/dev/null || echo "  no /dev/input"

echo "== bluetooth / dbus =="
command -v bluetoothctl >/dev/null && bluetoothctl --version 2>/dev/null | head -1 || echo "  bluetoothctl not found"
command -v dbus-daemon >/dev/null && dbus-daemon --version 2>/dev/null || echo "  dbus-daemon not found"

echo "== environment =="
head -2 /etc/os-release 2>/dev/null
ldd --version 2>/dev/null | head -1

echo "== next steps =="
echo "  M1b: confirm pan support (FBIOPAN_DISPLAY) on the panel node above"
echo "  M2:  identify which input event is the touchscreen, map its axes"
echo "  M3:  bluetoothctl scan for prop names from config.json"