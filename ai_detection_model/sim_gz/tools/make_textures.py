"""Procedural surface textures for the building worlds (domain randomisation).

Writes PNGs to models/morphobot_textures/materials/textures/, referenced from the worlds as
model://morphobot_textures/materials/textures/<name>.png. NumPy only; deterministic.

    python3 tools/make_textures.py
"""

from __future__ import annotations

import struct
import zlib
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / "models" / "morphobot_textures" / "materials" / "textures"
N = 256


def write_png(path: Path, rgb: np.ndarray):
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[r].tobytes() for r in range(h))

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def fbm(rng, octaves=5):
    """Tileable fractal noise in 0..1 (sum of upsampled random grids)."""
    out = np.zeros((N, N))
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        g = 2 ** (o + 2)
        grid = rng.random((g, g))
        up = np.kron(grid, np.ones((N // g, N // g)))
        # cheap smoothing: average with rolled copies (keeps it tileable)
        k = max(1, N // g // 2)
        up = (up + np.roll(up, k, 0) + np.roll(up, k, 1) + np.roll(np.roll(up, k, 0), k, 1)) / 4
        out += amp * up
        tot += amp
        amp *= 0.55
    out /= tot
    return (out - out.min()) / (np.ptp(out) + 1e-9)


def tint(gray, rgb):
    return np.clip(gray[..., None] * np.array(rgb)[None, None, :], 0, 255).astype(np.uint8)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(42)
    made = []

    for i in range(4):                                     # concrete: mottled grey with pits
        n = 0.55 + 0.35 * fbm(rng) + 0.08 * rng.standard_normal((N, N))
        pits = rng.random((N, N)) < 0.004
        n[pits] *= 0.5
        base = rng.uniform(150, 200)
        made.append((f"concrete_{i}", tint(n, (base, base * 0.98, base * 0.94))))
    for i in range(3):                                     # plaster: light, with water stains
        n = 0.8 + 0.12 * fbm(rng, 3) - 0.25 * (fbm(rng, 2) > 0.75)
        made.append((f"plaster_{i}", tint(n, (230, 226, rng.uniform(205, 222)))))
    for i in range(2):                                     # brick
        img = np.zeros((N, N))
        bh, bw = 16, 48
        for r in range(N // bh):
            off = (r % 2) * bw // 2
            for c in range(-1, N // bw + 1):
                v = rng.uniform(0.55, 0.85)
                x0 = c * bw + off
                img[r * bh + 2:(r + 1) * bh, max(0, x0 + 2):max(0, min(N, x0 + bw))] = v
        img = img * (0.85 + 0.15 * fbm(rng)) + 0.25 * (img == 0)
        made.append((f"brick_{i}", tint(img, (200, 110 + 20 * i, 80))))
    for i in range(2):                                     # floor tiles, dirty
        img = np.ones((N, N)) * 0.85
        t = 64
        img[::t, :] = img[:, ::t] = 0.4
        img = img * (0.75 + 0.25 * fbm(rng))
        made.append((f"tiles_{i}", tint(img, (215, 205, 190) if i else (190, 196, 200))))
    for i in range(2):                                     # wood (beams, furniture)
        y = np.linspace(0, 1, N)[:, None]
        g = 0.6 + 0.25 * np.sin(2 * np.pi * (y * 18 + 2 * fbm(rng, 3))) + 0.1 * fbm(rng)
        made.append((f"wood_{i}", tint(g, (170, 120, 75))))
    for i in range(3):                                     # dust / dirt / rubble speckle
        n = 0.5 + 0.4 * fbm(rng) + 0.15 * rng.standard_normal((N, N))
        col = [(160, 140, 115), (125, 118, 108), (175, 168, 150)][i]
        made.append((f"dust_{i}", tint(n, col)))

    for name, img in made:
        write_png(OUT / f"{name}.png", img)
    (OUT.parents[1] / "model.config").write_text(
        "<?xml version='1.0'?><model><name>morphobot_textures</name><version>1.0</version>"
        "<description>Procedural textures for the building worlds (no geometry).</description></model>\n")
    print(len(made), "textures in", OUT)


if __name__ == "__main__":
    main()
