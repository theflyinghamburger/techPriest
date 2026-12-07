#!/bin/sh
# Off-target preview of skitariiVisor.ino.
#
# Compiles the ACTUAL sketch against stub Arduino/NeoPixel headers, drives a
# fake millis(), and paints frames to an MP4 plus one annotated still. Nothing
# here re-implements the animation: the sketch's own channel table and frame
# functions decide what lights up.
#
#   ./render.sh                 10 s preview at 25 fps + annotated still
#   FFMPEG=/path/to/ffmpeg ./render.sh
#
# Change LED counts, pins or brightness in ../skitariiVisor.ino and re-run;
# the render follows the firmware, not a copy of it.
set -e

HERE=$(cd "$(dirname "$0")" && pwd)
SKETCH="$HERE/.."
BIN="$HERE/render"

if [ -z "$FFMPEG" ]; then
  for c in ffmpeg /home/czar/.hermes/tools/ffmpeg-9.0.1-linux-x64/bin/ffmpeg; do
    if command -v "$c" >/dev/null 2>&1; then FFMPEG="$c"; break; fi
  done
fi
[ -n "$FFMPEG" ] || { echo "ffmpeg not found; set FFMPEG=/path/to/ffmpeg" >&2; exit 1; }

g++ -std=c++17 -O2 -Wall -Wextra -I"$HERE/stubs" -I"$SKETCH" -o "$BIN" "$HERE/render.cpp"
echo "built $BIN"

"$BIN" 2>/dev/null | "$FFMPEG" -y -f rawvideo -pix_fmt rgb24 -s 900x620 -r 25 -i - \
  -c:v libx264 -pix_fmt yuv420p -crf 21 -preset medium -movflags +faststart \
  "$SKETCH/visor_preview.mp4"
echo "wrote $SKETCH/visor_preview.mp4"

"$BIN" --still 2100 > "$SKETCH/.frame.ppm" 2>/dev/null

python3 - "$SKETCH/.frame.ppm" "$SKETCH/visor_preview_annotated.png" <<'PY'
import sys
from PIL import Image, ImageDraw, ImageFont

src, dst = sys.argv[1], sys.argv[2]
im = Image.open(src).convert("RGB")
d = ImageDraw.Draw(im)
try:
    big = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 21)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
except Exception:
    big = small = ImageFont.load_default()

BLUE = (90, 190, 255)
RED = (255, 110, 110)
labels = [
    ((108, 424), "LARGE", BLUE),
    ((712, 18),  "TOP", BLUE),
    ((540, 325), "MIDDLE", RED),
    ((706, 422), "BOTTOM", BLUE),
    ((352, 566), "BREATH", BLUE),
]
for (x, y), txt, col in labels:
    d.text((x + 1, y + 1), txt, font=big, fill=(0, 0, 0))
    d.text((x, y), txt, font=big, fill=col)

d.text((24, 18), "Skitarii visor preview - firmware rendered off-target (t=2100 ms)",
       font=small, fill=(150, 160, 180))
d.text((24, 40), "spinning wheels: large 2 groups x 3 LEDs, small 2 x 2 | middle red, left of the trio",
       font=small, fill=(120, 130, 150))
im.save(dst)
print("wrote", dst)
PY

rm -f "$SKETCH/.frame.ppm"
