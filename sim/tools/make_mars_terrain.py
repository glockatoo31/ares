"""Procedural Jezero-flavoured terrain: heightmap PNG (8-bit, 513x513) for Gazebo + a height sampler for placing rocks.
Frame: x = East, y = North (Gazebo ENU), takeoff pad = origin, flat (z=0) within PAD_FLAT m, features fade in to PAD_FADE m.
Heights span Z_RANGE m with pixel P0 meaning z=0 (so Z_MIN = -P0/255*Z_RANGE). Deterministic.
Use as a module (load_height()) or run to (re)generate sim/models/ares_mars_terrain/materials/textures/terrain.png
"""
import os
import numpy as np
from PIL import Image

N = 513                 # heightmap pixels per side (must be 2^n + 1)
SIZE = 256.0            # metres per side
Z_RANGE = 12.75         # metres between pixel 0 and pixel 255
P0 = 80                 # pixel value that means z = 0  (80/255*12.75 = 4.0 m -> terrain spans -4 .. +8.75 m, 5 cm per pixel level)
PAD_FLAT, PAD_FADE = 12.0, 34.0
HERE = os.path.dirname(os.path.abspath(__file__))
OBJ = os.path.join(HERE, "..", "models", "ares_mars_terrain", "meshes", "terrain_collision.obj")
PNG = os.path.join(HERE, "..", "models", "ares_mars_terrain", "materials", "textures", "terrain.png")

def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t)

def fractal(rng, beta, n=N):
    f = np.fft.fftfreq(n); fx, fy = np.meshgrid(f, f); r = np.sqrt(fx**2 + fy**2); r[0, 0] = 1
    z = np.real(np.fft.ifft2((rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / r**(beta / 2)))
    return (z - z.mean()) / z.std()

def build():
    rng = np.random.default_rng(7)
    ax = np.linspace(-SIZE / 2, SIZE / 2, N)
    X, Y = np.meshgrid(ax, ax)          # X[i,j] east, Y[i,j] north; row index i grows with Y (image is flipped on save)
    h = 1.5 * fractal(rng, 5.0) + 0.35 * fractal(rng, 4.0)           # rolling plains
    # delta-like scarp (sinuous escarpment, ~5 m high, with talus slope) to the north-west
    line = 62 + 14 * np.sin(X / 23.0) + 6 * np.sin(X / 9.0 + 1.3) - 0.28 * X
    h += 4.0 * smoothstep(-14, 14, Y - line) + 0.35 * fractal(rng, 4.2) * smoothstep(-14, 14, Y - line)
    # impact craters: (x, y, radius, depth)
    for cx, cy, R, d in [(-31, -15, 9, 1.6), (48, -58, 16, 2.9), (-70, -40, 22, 3.6), (75, 35, 11, 1.9), (20, 90, 14, 2.4), (-95, 80, 8, 1.3)]:
        r = np.hypot(X - cx, Y - cy) / R
        bowl = np.where(r < 1, -d * np.clip(1 - r**2, 0, None) ** 1.5, 0)
        rim = 0.22 * d * np.exp(-((r - 1.05) / 0.22) ** 2) * (1 + 0.3 * fractal(rng, 4.0))
        h += bowl + rim + 0.06 * d * np.exp(-((r - 1.7) / 0.5) ** 2)    # ejecta apron
    # dune ripples: sinuous crests, wavelength ~9 m, only in noisy patches (like the Jezero dune fields)
    warp = 5 * fractal(rng, 4.5)
    ang = 0.55
    u = X * np.cos(ang) + Y * np.sin(ang) + warp
    patch = smoothstep(0.1, 0.9, 0.5 + 0.3 * fractal(rng, 4.5))
    crest = 0.5 * (1 + np.cos(2 * np.pi * u / 9.0))                 # smooth sinuous crests
    h += 0.45 * patch * crest**1.5
    # fade out toward the map edge (edge = z 0 so the flat far-field ring joins seamlessly) and toward the pad
    edge = 1 - smoothstep(SIZE / 2 - 30, SIZE / 2 - 2, np.maximum(np.abs(X), np.abs(Y)))
    r0 = np.hypot(X, Y)
    h = h * edge * smoothstep(PAD_FLAT, PAD_FADE, r0)
    # Gazebo's renderer normalises a heightmap by the image's actual min/max pixel, NOT 0..255, so if the image does not
    # span the full range every height is off (pad was 0.4 m too high). Stretch heights so the image spans exactly 0..255
    # (above-ground heights stretched ~15 %, below-ground ~1 %); z = 0 stays at pixel P0.
    k_pos = (255 - P0) / 255 * Z_RANGE / h.max()
    k_neg = P0 / 255 * Z_RANGE / -h.min()
    return np.where(h > 0, h * k_pos, h * k_neg)

def load_height():
    """Terrain height model exactly as Gazebo will see it (dequantised png). Returns f(x, y) -> z (bilinear)."""
    img = np.array(Image.open(PNG)).astype(float)[::-1]       # undo the save flip: row i <-> north
    z = (img - P0) / 255 * Z_RANGE
    def f(x, y):
        fx = (np.asarray(x) + SIZE / 2) / SIZE * (N - 1); fy = (np.asarray(y) + SIZE / 2) / SIZE * (N - 1)
        i0 = np.clip(np.floor(fy).astype(int), 0, N - 2); j0 = np.clip(np.floor(fx).astype(int), 0, N - 2)
        ty = fy - i0; tx = fx - j0
        return (z[i0, j0] * (1 - tx) * (1 - ty) + z[i0, j0 + 1] * tx * (1 - ty) + z[i0 + 1, j0] * (1 - tx) * ty + z[i0 + 1, j0 + 1] * tx * ty)
    return f

if __name__ == "__main__":
    h = build()
    pix = P0 + h / Z_RANGE * 255
    pix = np.rint(pix + np.random.default_rng(3).uniform(-0.5, 0.5, pix.shape))
    ax = np.linspace(-SIZE / 2, SIZE / 2, N); X, Y = np.meshgrid(ax, ax)
    pix[np.hypot(X, Y) < PAD_FLAT] = P0                                  # exact flat pad
    pix[0, :] = pix[-1, :] = pix[:, 0] = pix[:, -1] = P0                 # exact border
    img = np.clip(pix, 0, 255).astype(np.uint8)[::-1]                    # image row 0 = north (flip)
    Image.fromarray(img, "L").save(PNG)
    # collision mesh: Gazebo/DART's heightmap collision did NOT match the visual heightmap (surface ~4 m too high; see SETUP_LOG
    # Task 3-B), so collision is a triangle mesh built from the same (dequantised) pixels, one vertex per pixel.
    zq = (np.array(Image.fromarray(img, "L"))[::-1].astype(float) - P0) / 255 * Z_RANGE
    with open(OBJ, "w") as fo:
        fo.write("# terrain collision mesh (generated by make_mars_terrain.py)\n")
        np.savetxt(fo, np.column_stack([np.broadcast_to(ax, (N, N)).ravel(), np.repeat(ax, N), zq.ravel()]), fmt="v %.3f %.3f %.3f")
        gyq, gxq = np.gradient(zq, SIZE / (N - 1))          # per-vertex normals (Gazebo's mesh loader discards meshes without them)
        nv = np.stack([-gxq, -gyq, np.ones_like(zq)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
        np.savetxt(fo, nv.reshape(-1, 3), fmt="vn %.4f %.4f %.4f")
        idx = np.arange(N * N).reshape(N, N) + 1
        a, b, c, d = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()
        np.savetxt(fo, np.concatenate([np.column_stack([a, a, b, b, c, c]), np.column_stack([a, a, c, c, d, d])]), fmt="f %d//%d %d//%d %d//%d")
    gy, gx = np.gradient(h, SIZE / (N - 1))
    print("height range %.2f .. %.2f m, max slope %.1f deg, pad ok: %s" % (h.min(), h.max(), np.degrees(np.arctan(np.hypot(gx, gy).max())), (img[::-1][np.hypot(X, Y) < PAD_FLAT] == P0).all()))
