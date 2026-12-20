import csv
import math
import os
from collections import defaultdict

from PIL import Image, ImageDraw, ImageFont

CSV = os.environ.get("VERT_CSV", "target/merge/solid_split_frames.csv")
BASE = os.environ.get("VERT_OUT", "target/merge/official_vertices")
OUT_GIF = BASE + ".gif"
OUT_WEBP = BASE + ".webp"
W, H, SS = 1000, 760, 2

pos = defaultdict(dict)
parent = {}
with open(CSV) as f:
    for row in csv.reader(f):
        if not row:
            continue
        if row[0] == "B":
            parent[int(row[2])] = int(row[3])
        elif row[0] == "P":
            fr, body, idx = int(row[1]), int(row[2]), int(row[3])
            pos[fr][(body, idx)] = tuple(map(float, row[4:7]))

LAST = max(pos) if pos else 0
pts0 = list(pos[0].values())
yaw, pitch = math.radians(28), math.radians(16)
cy, sy = math.cos(yaw), math.sin(yaw)
cp, sp = math.cos(pitch), math.sin(pitch)


def camera(p):
    x, y, z = p
    u = x * cy - z * sy
    w = x * sy + z * cy
    return u, y * cp - w * sp, y * sp + w * cp


proj = [camera(p) for p in pts0]
umin, umax = min(u for u, _, _ in proj), max(u for u, _, _ in proj)
vmin, vmax = min(v for _, v, _ in proj), max(v for _, v, _ in proj)
pad = 44 * SS
scale = min(
    (W * SS - 2 * pad) / max(umax - umin, 1e-6),
    (H * SS - 2 * pad) / max(vmax - vmin, 1e-6),
)
center_u, center_v = (umin + umax) / 2, (vmin + vmax) / 2


def screen(cam):
    u, v, _ = cam
    return (
        (u - center_u) * scale + W * SS / 2,
        -(v - center_v) * scale + H * SS / 2,
    )


COLORS = ((80, 220, 255), (255, 120, 80))
try:
    FONT_BIG = ImageFont.truetype("C:/Windows/Fonts/segoeuib.ttf", 30 * SS)
    FONT_SMALL = ImageFont.truetype("C:/Windows/Fonts/segoeui.ttf", 17 * SS)
except Exception:
    FONT_BIG = ImageFont.load_default()
    FONT_SMALL = ImageFont.load_default()

frames = []
for fr in range(0, LAST + 1):
    img = Image.new("RGB", (W * SS, H * SS), (8, 12, 24))
    d = ImageDraw.Draw(img)
    for i in range(0, H * SS, 8):
        a = int(18 * (1 - i / (H * SS)))
        d.line([(0, i), (W * SS, i)], fill=(8 + a, 12 + a, 24 + a))

    # Draw back-to-front by camera depth so vertices do not look flat.
    items = []
    for (body, idx), p in pos[fr].items():
        cam = camera(p)
        items.append((cam[2], body, idx, cam))
    items.sort(key=lambda x: x[0], reverse=True)
    for _, body, idx, cam in items:
        x, y = screen(cam)
        color = COLORS[parent.get(body, 0) % len(COLORS)]
        # slight depth shading
        depth_shade = 0.65 + 0.35 * (1.0 / (1.0 + math.exp(-cam[2] * 0.15)))
        c = tuple(min(255, int(v * depth_shade)) for v in color)
        r = 2.4 * SS
        d.ellipse([x - r, y - r, x + r, y + r], fill=c)

    d.text(
        (28 * SS, 18 * SS),
        "MPS - Rapier soft-body vertices",
        font=FONT_BIG,
        fill=(235, 242, 255),
    )
    d.text(
        (30 * SS, 62 * SS),
        f"t = {fr / 120.0:5.3f}s    vertices: {len(pos[fr])}    bodies: {len(set(b for b, _ in pos[fr]))}",
        font=FONT_SMALL,
        fill=(170, 195, 230),
    )
    d.text(
        (30 * SS, H * SS - 38 * SS),
        "official Rapier tearing | vertex rendering",
        font=FONT_SMALL,
        fill=(140, 165, 200),
    )
    frames.append(img.resize((W, H), Image.LANCZOS))

os.makedirs("target/merge", exist_ok=True)
gif = [f.resize((800, 608), Image.LANCZOS).convert("P", palette=Image.ADAPTIVE) for f in frames]
gif[0].save(
    OUT_GIF,
    save_all=True,
    append_images=gif[1:],
    duration=33,
    loop=0,
    optimize=True,
)
frames[0].save(
    OUT_WEBP,
    save_all=True,
    append_images=frames[1:],
    duration=33,
    loop=0,
    quality=88,
    method=4,
)
print("wrote", OUT_GIF, os.path.getsize(OUT_GIF))
print("wrote", OUT_WEBP, os.path.getsize(OUT_WEBP))
