"""Generate a simple top-down car sprite (faces +x). Run once if car.png is missing."""

from pathlib import Path

from PIL import Image, ImageDraw

ASSET_PATH = Path(__file__).with_name("car.png")


def generate_car_sprite(path: Path = ASSET_PATH, size=(120, 60)) -> Path:
    w, h = size
    img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img)

    body = (18, 12, w - 10, h - 12)
    draw.rounded_rectangle(body, radius=10, fill=(220, 60, 60, 255), outline=(120, 20, 20, 255), width=2)

    # windshield / cabin (front is +x, on the right)
    draw.rounded_rectangle((w - 42, 16, w - 18, h - 16), radius=6, fill=(70, 120, 200, 230))

    wheel_r = 6
    wheel_y = [10, h - 10]
    wheel_x = [28, w - 28]
    for x in wheel_x:
        for y in wheel_y:
            draw.ellipse((x - wheel_r, y - wheel_r, x + wheel_r, y + wheel_r), fill=(35, 35, 35, 255))

    # headlights
    draw.ellipse((w - 12, h // 2 - 5, w - 4, h // 2 + 5), fill=(255, 240, 120, 255))

    path.parent.mkdir(parents=True, exist_ok=True)
    img.save(path)
    return path


if __name__ == "__main__":
    out = generate_car_sprite()
    print(f"Wrote {out}")
