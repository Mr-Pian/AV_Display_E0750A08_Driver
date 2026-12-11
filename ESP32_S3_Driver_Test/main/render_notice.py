"""Regenerate the packed 800x480 notice for the panel (Pillow and Noto Sans CJK SC)."""

from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def main():
    width, height = 800, 480
    caption = "这是印上去的, 没法被刷新"
    # Collection index 2 is the Simplified Chinese face in the Noto CJK TTC.
    font_path = "/usr/share/fonts/noto-cjk/NotoSansCJK-Bold.ttc"
    image = Image.new("L", (width, height), 0)
    draw = ImageDraw.Draw(image)
    size = 54
    font = ImageFont.truetype(font_path, size, index=2)
    draw.text((160, 303), caption, font=font, fill=255, anchor="lm")

    # Origin at top left; 32 px span approximately 6.46 mm.
    tip_x, tip_y = 66, 414
    outline = [(75, -85), (22, -25), (24, -45), (15, -46), (0, 0),
               (44, -19), (40, -27), (27, -21), (82, -79)]
    draw.polygon([(tip_x + x, tip_y + y) for x, y in outline], fill=255)

    # PIL mode 1 packs the leftmost pixel first. The panel uses 1 for black ink.
    packed = image.point(lambda ink: 255 if ink >= 128 else 0, mode="1").tobytes()
    assert len(packed) == width * height // 8
    Path(__file__).with_name("printed_notice.bin").write_bytes(packed)
    print(f"{width}x{height}, font {size}px, {len(packed)} bytes")


if __name__ == "__main__":
    main()
