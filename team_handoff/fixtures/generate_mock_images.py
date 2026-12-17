"""Generate tiny synthetic PNG fixtures for offline plumbing tests only."""
from pathlib import Path
import struct
import zlib


WIDTH = 320
HEIGHT = 240
OUTPUT = Path(__file__).resolve().parent / "images"


def png_chunk(name, data):
    payload = name + data
    return struct.pack(">I", len(data)) + payload + struct.pack(">I", zlib.crc32(payload) & 0xFFFFFFFF)


def write_png(path, pixels):
    rows = b"".join(b"\x00" + bytes(channel for pixel in row for channel in pixel) for row in pixels)
    image = b"\x89PNG\r\n\x1a\n"
    image += png_chunk(b"IHDR", struct.pack(">IIBBBBB", WIDTH, HEIGHT, 8, 2, 0, 0, 0))
    image += png_chunk(b"IDAT", zlib.compress(rows))
    image += png_chunk(b"IEND", b"")
    path.write_bytes(image)


def blank_scene():
    return [[(205, 205, 195) for _ in range(WIDTH)] for _ in range(HEIGHT)]


def fill_rect(pixels, x0, y0, x1, y1, color):
    for y in range(y0, y1):
        for x in range(x0, x1):
            pixels[y][x] = color


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)

    visible = blank_scene()
    fill_rect(visible, 140, 150, 188, 202, (220, 20, 30))
    write_png(OUTPUT / "mock-visible-001.png", visible)

    occluded = blank_scene()
    fill_rect(occluded, 140, 150, 188, 202, (220, 20, 30))
    fill_rect(occluded, 132, 143, 197, 211, (105, 110, 115))
    write_png(OUTPUT / "mock-occluded-001.png", occluded)

    clear_empty = blank_scene()
    write_png(OUTPUT / "mock-clear-empty-001.png", clear_empty)

    print(f"Generated simulated PNG fixtures in {OUTPUT}")


if __name__ == "__main__":
    main()
