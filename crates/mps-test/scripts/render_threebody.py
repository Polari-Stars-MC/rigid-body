"""Render the figure-eight three-body CSV from three_body_dump to GIF/WebP."""

import csv
import math
import os

from PIL import Image, ImageDraw, ImageFont

CSV = os.environ.get("TB_CSV", "target/merge/three_body_frames.csv")
BASE = os.environ.get("TB_OUT", "target/merge/three_body")
OUT_GIF = BASE + ".gif"
OUT_WEBP = BASE + ".webp"

W, H, SS = 1000, 760, 2
MAX_FRAMES = 280
TAIL = 400
COLORS = ((120, 190, 255), (255, 170, 110), (150, 240, 150))

rows = []
with open(CSV, newline="") as f:
    for row in csv.DictReader(f):
        rows.append({k: float(v) for k, v in row.items()})
if not rows:
    raise SystemExit("no rows in " + CSV)

extent = 0.0
for r in rows:
    for i in (1, 2, 3):
        extent = max(extent, abs(r[f"x{i}_km"]), abs(r[f"y{i}_km"]))
extent *= 1.12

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
history = ([], [], [])
frames = []

for idx, r in enumerate(rows):
    if idx % stride != 0 and idx != len(rows) - 1:
        continue
    current = []
    for i in range(3):
        p = (r[f"x{i + 1}_km"], r[f"y{i + 1}_km"])
        history[i].append(p)
        current.append(p)

    img = Image.new("RGB", (W * SS, H * SS), (10, 13, 26))
    layer = Image.new("RGBA", img.size, (0, 0, 0, 0))
    ld = ImageDraw.Draw(layer)
    for hist, color in zip(history, COLORS):
        pts = [screen(x, y) for x, y in hist[-TAIL:]]
        for k in range(1, len(pts)):
            alpha = int(150 * k / len(pts))
            ld.line([pts[k - 1], pts[k]], fill=color + (alpha,), width=2 * SS)
    img = Image.alpha_composite(img.convert("RGBA"), layer).convert("RGB")
    d = ImageDraw.Draw(img)

    for (x, y), color in zip(current, COLORS):
        sx, sy = screen(x, y)
        rr = 7 * SS
        d.ellipse([sx - rr * 1.5, sy - rr * 1.5, sx + rr * 1.5, sy + rr * 1.5],
                  outline=tuple(c // 2 for c in color), width=2 * SS)
        d.ellipse([sx - rr, sy - rr, sx + rr, sy + rr], fill=color, outline=(240, 248, 255), width=SS)

    hours = r["t_s"] / 3600.0
    d.text((26 * SS, 16 * SS), "MPS - three-body figure-eight", font=FONT_BIG, fill=(235, 242, 255))
    d.text(
        (27 * SS, 56 * SS),
        "3 x 1 Msun, one length unit = 0.01 AU; period 8.8256 h",
        font=FONT_SMALL,
        fill=(150, 175, 215),
    )
    d.text(
        (27 * SS, H * SS - 96 * SS),
        f"t = {hours:.2f} h ({hours / 24.0:.3f} days)",
        font=FONT_SMALL,
        fill=(200, 215, 240),
    )
    d.text(
        (27 * SS, H * SS - 66 * SS),
        "Verlet dt = 5 s; nominal run to 3 periods (19,064 steps)",
        font=FONT_SMALL,
        fill=(160, 185, 225),
    )
    d.text(
        (27 * SS, H * SS - 36 * SS),
        "a twin shifted by 1e-6 length units (1.496 km) ends 55.076 km away",
        font=FONT_SMALL,
        fill=(120, 145, 190),
    )
    frames.append(img.resize((W, H), Image.LANCZOS))

gif = [f.resize((800, 608), Image.LANCZOS).convert("P", palette=Image.ADAPTIVE) for f in frames]
gif[0].save(OUT_GIF, save_all=True, append_images=gif[1:], duration=40, loop=0, optimize=True)
frames[0].save(OUT_WEBP, save_all=True, append_images=frames[1:], duration=40, loop=0, quality=88, method=4)
print("wrote", OUT_GIF, os.path.getsize(OUT_GIF))
print("wrote", OUT_WEBP, os.path.getsize(OUT_WEBP))
