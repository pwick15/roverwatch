"""Generate the room map (map.pgm) from rectangles given in metres.

The map is an image so both Flatland (walls for physics + LiDAR) and, later,
Nav2's map_server (planning, localisation) read the same file.
Run: python3 worlds/room/make_map.py   (stdlib only)
"""

from pathlib import Path

RESOLUTION = 0.05  # metres per pixel, must match map.yaml
WIDTH_M, HEIGHT_M = 8.0, 6.0
WALL = 0.1  # outer wall thickness

# Obstacles as (x_min, y_min, x_max, y_max) in metres, origin bottom-left.
# The shelf is long enough to hide a person who then steps out (spec fault 4).
OBSTACLES = [
    (3.0, 3.5, 4.5, 3.8),  # shelf
    (5.5, 1.5, 5.9, 1.9),  # pillar
]

FREE, OCCUPIED = 254, 0  # map_server convention: dark = occupied


def main() -> None:
    w = round(WIDTH_M / RESOLUTION)
    h = round(HEIGHT_M / RESOLUTION)
    rects = [
        (0, 0, WIDTH_M, WALL),  # bottom wall
        (0, HEIGHT_M - WALL, WIDTH_M, HEIGHT_M),  # top
        (0, 0, WALL, HEIGHT_M),  # left
        (WIDTH_M - WALL, 0, WIDTH_M, HEIGHT_M),  # right
        *OBSTACLES,
    ]

    pixels = bytearray([FREE] * (w * h))
    for row in range(h):
        # Image rows run top to bottom, map y runs bottom to top.
        y = (h - 1 - row + 0.5) * RESOLUTION
        for col in range(w):
            x = (col + 0.5) * RESOLUTION
            if any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in rects):
                pixels[row * w + col] = OCCUPIED

    out = Path(__file__).with_name("map.pgm")
    out.write_bytes(f"P5\n{w} {h}\n255\n".encode() + bytes(pixels))
    print(f"wrote {out} ({w}x{h} px)")


if __name__ == "__main__":
    main()
