"""Render the black hole inspiral CSV from black_hole_merger_dump to GIF/WebP."""

import csv
import math
import os
from collections import deque

from PIL import Image, ImageDraw, ImageFont

CSV = os.environ.get("BH_CSV", "target/merge/black_hole_merger_frames.csv")
BASE = os.environ.get("BH_OUT", "target/merge/black_hole_merger")
OUT_GIF = BASE + ".gif"
OUT_WEBP = BASE + ".webp"

G = 6.67430e-11
C = 299792458.0
M_SUN = 1.98847e30
RS1 = 2.0 * G * 36.0 * M_SUN / (C * C) / 1.0e3  # event horizon radius, km
RS2 = 2.0 * G * 29.0 * M_SUN / (C * C) / 1.0e3

W, H, SS = 1000, 760, 2
MAX_FRAMES = 280
TAIL = 36

rows = []
with open(CSV, newline="") as f:
    for row in csv.DictReader(f):
        rows.append({k: float(v) for k, v in row.items()})
if not rows:
    raise SystemExit("no rows in " + CSV)

extent = 0.0
for r in rows:
    extent = max(
        extent,
        abs(r["x1_km"]) + RS1,
        abs(r["x2_km"]) + RS2,
        abs(r["y1_km"]) + RS1,
        abs(r["y2_km"]) + RS2,
    )
extent *= 1.10

scale = (min(W, H) * SS / 2.0 - 26.0 * SS) / extent  # SS pixels per km
cx, cy = W * SS / 2.0, H * SS / 2.0


def screen(x, y):
    return (cx + x * scale, cy - y * scale)


try:
    FONT_BIG = ImageFont.truetype("C:/Windows/Fonts/segoeuib.ttf", 27 * SS)
    FONT_SMALL = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 17 * SS)
except Exception:
    FONT_BIG = ImageFont.load_default()
    FONT_SMALL = ImageFont.load_default()

stride = max(1, math.ceil(len(rows) / MAX_FRAMES))
hist = (deque(maxlen=TAIL), deque(maxlen=TAIL))
colors = ((120, 190, 255), (255, 170, 110))
frames = []

for idx, r in enumerate(rows):
    if idx % stride != 0 and idx != len(rows) - 1:
        continue
    p1 = (r["x1_km"], r["y1_km"])
    p2 = (r["x2_km"], r["y2_km"])
    hist[0].append(p1)
    hist[1].append(p2)

    img = Image.new("RGB", (W * SS, H * SS), (10, 13, 26))
    layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
    ld = ImageDraw.Draw(layer)
    for h, color in zip(hist, colors):
        pts = [screen(x, y) for x, y in h]
        for k in range(1, len(pts)):
            alpha = int(190 * k / len(pts))
            ld.line([pts[k - 1], pts[k]], fill=color + (alpha,), width=2 * SS)
    img = Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")
    d = ImageDraw.Draw(img)

    for pos, radius, color in ((p1, RS1, colors[0]), (p2, RS2, colors[1])):
        sx, sy = screen(pos[0], pos[1])
        rr = max(radius * scale, 4 * SS)
        d.ellipse(
            [sx - rr * 1.25, sy - rr * 1.25, sx + rr * 1.25, sy + rr * 1.25],
            outline=tuple(c // 2 for c in color),
            width=2 * SS,
        )
        d.ellipse([sx - rr, sy - rr, sx + rr, sy + rr], fill=(0, 0, 0), outline=(215, 225, 255), width=2 * SS)

    d.text((26 * SS, 16 * SS), "MPS - black hole inspiral", font=FONT_BIG, fill=(235, 242, 255))
    d.text(
        (27 * SS, 56 * SS),
        "Newtonian gravity + leading-order quadrupole damping (36 + 29 Msun)",
        font=FONT_SMALL,
        fill=(150, 175, 215),
    )
    d.text(
        (27 * SS, H * SS - 96 * SS),
        f"t = {r['t_s']:.3f} s    separation = {r['a_km']:.1f} km    f_gw = {r['f_gw_hz']:.1f} Hz",
        font=FONT_SMALL,
        fill=(200, 215, 240),
    )
    d.text(
        (27 * SS, H * SS - 66 * SS),
        f"strain at 410 Mpc = {r['strain']:.2e}    v_rel = {r['v_rel_kms']:.0f} km/s",
        font=FONT_SMALL,
        fill=(160, 185, 225),
    )
    d.text(
        (27 * SS, H * SS - 36 * SS),
        f"horizon radii: {RS1:.1f} km / {RS2:.1f} km    (cut at the ISCO)",
        font=FONT_SMALL,
        fill=(120, 145, 190),
    )
    frames.append(img.resize((W, H), Image.LANCZOS))

gif = [
    f.resize((800, 608), Image.LANCZOS).convert("P", palette=Image.ADAPTIVE) for f in frames
]
gif[0].save(OUT_GIF, save_all=True, append_images=gif[1:], duration=33, loop=0, optimize=True)
frames[0].save(
    OUT_WEBP, save_all=True, append_images=frames[1:], duration=33, loop=0, quality=88, method=4
)
print("wrote", OUT_GIF, os.path.getsize(OUT_GIF))
print("wrote", OUT_WEBP, os.path.getsize(OUT_WEBP))
