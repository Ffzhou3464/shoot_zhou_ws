#!/usr/bin/env python3
"""Generate deterministic clue and competition target textures."""

from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1] / "models"
FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
)


def font(size):
    for path in FONT_CANDIDATES:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def marker_image(marker_id, side=1024):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, "generateImageMarker"):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 720)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 720)
    canvas = np.full((side, side), 255, dtype=np.uint8)
    offset = (side - marker.shape[0]) // 2
    canvas[offset:offset + marker.shape[0], offset:offset + marker.shape[1]] = marker
    return Image.fromarray(canvas).convert("RGB")


def draw_durian(draw, center, scale):
    cx, cy = center
    # Rounded shell with a pale cut face and a green spiky husk.
    outer = (cx - 170 * scale, cy - 125 * scale, cx + 170 * scale, cy + 125 * scale)
    draw.ellipse(outer, fill=(125, 150, 48), outline=(58, 82, 27), width=max(2, int(7 * scale)))
    for angle in range(0, 360, 15):
        import math
        a = math.radians(angle)
        x1 = cx + math.cos(a) * 142 * scale
        y1 = cy + math.sin(a) * 100 * scale
        x2 = cx + math.cos(a) * 184 * scale
        y2 = cy + math.sin(a) * 138 * scale
        draw.line((x1, y1, x2, y2), fill=(64, 92, 31), width=max(2, int(8 * scale)))
    cut = (cx - 115 * scale, cy - 86 * scale, cx + 115 * scale, cy + 86 * scale)
    draw.ellipse(cut, fill=(243, 224, 152), outline=(147, 112, 53), width=max(2, int(6 * scale)))
    for dx, dy in ((-45, -20), (20, -30), (-10, 35)):
        draw.ellipse((cx + (dx - 28) * scale, cy + (dy - 18) * scale,
                      cx + (dx + 28) * scale, cy + (dy + 18) * scale),
                     fill=(255, 247, 200), outline=(211, 181, 112), width=max(1, int(3 * scale)))


def make_clue(path):
    image = Image.new("RGB", (1200, 900), (250, 250, 244))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((30, 30, 1170, 870), radius=42, fill="white", outline=(20, 76, 135), width=12)
    draw.rounded_rectangle((50, 50, 1150, 160), radius=26, fill=(25, 105, 181))
    draw.text((600, 103), "任务线索识别", font=font(52), fill="white", anchor="mm")
    draw.text((600, 260), "盘子里有2个苹果，", font=font(62), fill=(25, 35, 45), anchor="mm")
    draw.text((600, 350), "吃掉1个，还剩几个苹果？", font=font(62), fill=(25, 35, 45), anchor="mm")
    draw.line((120, 425, 1080, 425), fill=(211, 219, 226), width=5)
    draw.text((600, 485), "水果图片", font=font(36), fill=(74, 88, 99), anchor="mm")
    draw_durian(draw, (600, 675), 1.0)
    draw.rounded_rectangle((475, 775, 725, 865), radius=18, fill=(255, 255, 255))
    draw.text((600, 820), "榴莲", font=font(80), fill=(20, 50, 24), anchor="mm")
    image.save(path, quality=95)


def make_ring(path):
    side = 1200
    source = Path(__file__).resolve().parents[4] / "src" / "abot_find" / "shoot_object" / "52.png"
    if source.is_file():
        gray = np.asarray(Image.open(source).convert("L").crop((27, 20, 113, 106)).resize((side, side)), dtype=np.float32)
    else:
        gray = np.full((side, side), 210, dtype=np.float32)
        ImageDraw.Draw(Image.fromarray(gray.astype(np.uint8))).ellipse((80, 80, 1120, 1120), fill=160)
    yy, xx = np.ogrid[:side, :side]
    radius = np.sqrt((xx - side / 2) ** 2 + (yy - side / 2) ** 2) / 520.0
    palette = np.zeros((side, side, 3), dtype=np.float32)
    palette[:] = (31, 60, 103)
    palette[radius <= 0.84] = (215, 53, 54)
    palette[radius <= 0.67] = (239, 238, 228)
    palette[radius <= 0.49] = (37, 91, 154)
    palette[radius <= 0.31] = (24, 27, 30)
    palette[radius <= 0.14] = (250, 204, 49)
    shading = 0.36 + 0.64 * (gray[:, :, None] / 255.0)
    image = np.clip(palette * shading, 0, 255).astype(np.uint8)
    result = Image.fromarray(image)
    draw = ImageDraw.Draw(result)
    center = side // 2
    for radius_px, label, color in ((455, "6", "white"), (355, "7", "#182431"), (255, "8", "white"), (155, "9", "white"), (52, "10", "#26313b")):
        draw.text((center, center-radius_px), label, font=font(50), fill=color, anchor="mm", stroke_width=1, stroke_fill="#111111")
    result.save(path, quality=96)


def make_label(path, text, background):
    image = Image.new("RGB", (900, 600), background)
    draw = ImageDraw.Draw(image)
    draw.rectangle((10, 10, 890, 590), outline=(35, 35, 35), width=16)
    draw.text((450, 300), text, font=font(170), fill=(255, 255, 255), anchor="mm", stroke_width=4, stroke_fill=(20, 20, 20))
    image.save(path, quality=95)


def make_led(path):
    image = Image.new("RGB", (800, 260), (10, 15, 13))
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((8, 8, 792, 252), radius=24, outline=(104, 112, 104), width=12)
    draw.text((400, 132), "888", font=font(190), fill=(255, 187, 37), anchor="mm", stroke_width=2, stroke_fill=(188, 115, 9))
    image.save(path, quality=96)


def main():
    ring = ROOT / "shoot_ring_target" / "materials" / "textures"
    tag_dir = ROOT / "shoot_tag_textures" / "materials" / "textures"
    clue = ROOT / "shoot_clue_board" / "materials" / "textures"
    ring.mkdir(parents=True, exist_ok=True)
    tag_dir.mkdir(parents=True, exist_ok=True)
    clue.mkdir(parents=True, exist_ok=True)
    make_ring(ring / "ring_target.png")
    make_led(ring / "led_screen.png")
    for marker_id in range(1, 9):
        marker_image(marker_id).save(tag_dir / "aruco_{}.png".format(marker_id))
    if not (clue / "clue_board.png").is_file():
        raise FileNotFoundError("The official clue-board texture must be supplied separately")
    make_label(clue / "task_1.png", "1", (173, 49, 45))
    make_label(clue / "task_2.png", "2", (37, 82, 143))
    make_label(clue / "task_3.png", "3", (51, 108, 63))
    make_label(clue / "start.png", "START", (35, 112, 66))
    make_label(clue / "finish.png", "FINISH", (35, 82, 145))
    make_label(clue / "no_entry.png", "禁行线", (190, 36, 34))


if __name__ == "__main__":
    main()
