#!/usr/bin/env python3
"""Render demo video from the recorded real run (results/demo-run.json)."""
import json, math, os, subprocess
from PIL import Image, ImageDraw, ImageFont

D = json.load(open("results/demo-run.json"))
os.makedirs("/tmp/shelf-frames", exist_ok=True)
def font(n, bold=True):
    p = "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf" % ("-Bold" if bold else "")
    return ImageFont.truetype(p, n)
W, H = 1280, 720
def base(title, sub=""):
    im = Image.new("RGB", (W, H), (7, 17, 31)); d = ImageDraw.Draw(im)
    d.text((48, 36), title, font=font(44), fill=(232, 242, 255))
    if sub: d.text((48, 96), sub, font=font(24, False), fill=(159, 195, 232))
    return im, d

frames = []
# title card x24 (3s @8fps)
for _ in range(24):
    im, d = base("ShelfSentinel", "Warehouse AGV that brakes before contact — and replans around people")
    d.text((48, 220), "Problem: AGVs stop dead or clip people in messy aisles.", font=font(30), fill=(250, 204, 21))
    d.text((48, 290), "Twin: noisy odometry + beacon dropouts + wheel slip,", font=font(28, False), fill=(232, 242, 255))
    d.text((48, 335), "Kalman localization, A*, pure pursuit, predictive safety shield.", font=font(28, False), fill=(232, 242, 255))
    d.text((48, 450), "Real recorded run, seed 42 — sped up. Local simulation, no hardware.", font=font(24, False), fill=(74, 222, 128))
    frames.append(im)
# run replay
sx = lambda x: 48 + x / 30 * 1184
sy = lambda y: 660 - y / 20 * 500
for f in D["frames"]:
    im, d = base("ShelfSentinel — live twin replay",
                 f"t={f['t']}s  picks={f['picks']}/3  v={f['v']} m/s  battery={f['battery']}%  clearance={f['clearance']} m")
    for s in D["shelves"]:
        d.rectangle([sx(s[0]), sy(s[1] + s[3]), sx(s[0] + s[2]), sy(s[1])], fill=(18, 54, 94))
    for p in D["picks"]:
        d.ellipse([sx(p[0]) - 10, sy(p[1]) - 10, sx(p[0]) + 10, sy(p[1]) + 10], fill=(245, 158, 11))
    if len(f["path"]) > 1:
        d.line([(sx(a), sy(b)) for a, b in f["path"]], fill=(56, 189, 248), width=4)
    for hx, hy, kind in f["humans"]:
        r = 16 if kind == "forklift" else 12
        d.ellipse([sx(hx) - r, sy(hy) - r, sx(hx) + r, sy(hy) + r],
                  fill=(239, 68, 68) if kind == "forklift" else (250, 204, 21))
    col = (239, 68, 68) if f["shield"] else (34, 197, 94)
    cx, cy = sx(f["x"]), sy(f["y"])
    d.ellipse([cx - 18, cy - 18, cx + 18, cy + 18], fill=col)
    d.line([cx, cy, cx + 30 * math.cos(f["th"]), cy - 30 * math.sin(f["th"])], fill=(255, 255, 255), width=5)
    d.ellipse([sx(f["ex"]) - 6, sy(f["ey"]) - 6, sx(f["ex"]) + 6, sy(f["ey"]) + 6], outline=(255, 255, 255), width=3)
    d.text((48,678),"green/red = AGV (red = shield braking)   yellow = person   red dot = forklift   orange = pick station   blue = planned path",font=font(20,False),fill=(159,195,232))
    if f["shield"]:
        d.text((48, 140), "SHIELD BRAKE — predicted contact, stopping before it happens", font=font(28), fill=(239, 68, 68))
    frames.append(im)
# results card x40 (5s)
for _ in range(40):
    im, d = base("Measured, not mocked", "50 randomized messy-aisle episodes (python3 sim.py --benchmark 50)")
    lines = ["Safety shield ON : 98% success, 0 collisions",
             "Shield OFF (baseline): 58% success, 25 collisions",
             "Localization RMSE: 5.5 cm under noise + dropouts + slip",
             "Demo run: 3 picks, 74.7 s, 57.4 m, 0 collisions, 4 replans",
             "", "Run it:  python3 sim.py --seed 42"]
    for i, ln in enumerate(lines):
        d.text((48, 220 + i * 52), ln, font=font(30), fill=(74, 222, 128) if i == 0 else (232, 242, 255))
    frames.append(im)

for i, im in enumerate(frames):
    im.save(f"/tmp/shelf-frames/{i:05d}.png")
subprocess.run(["ffmpeg", "-y", "-framerate", "8", "-i", "/tmp/shelf-frames/%05d.png",
                "-f", "lavfi", "-i", "anullsrc=channel_layout=stereo:sample_rate=44100",
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-c:a", "aac", "-shortest",
                "-movflags", "+faststart", "assets/shelfsentinel-demo.mp4"], check=True)
print("frames", len(frames), "seconds", len(frames) / 8)
