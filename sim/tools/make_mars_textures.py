"""Generate tileable, Mars-like ground textures (albedo + normal map) with numpy/PIL.
Output: sim/models/ares_mars_ground/materials/textures/{mars_albedo,mars_normal}.png (+ rock_albedo.png)
Deterministic (fixed seed). Usage: python3 sim/tools/make_mars_textures.py
"""
import os
import numpy as np
from PIL import Image

N = 2048
OUT = os.path.join(os.path.dirname(__file__), "..", "models", "ares_mars_ground", "materials", "textures")
rng = np.random.default_rng(42)

def periodic_noise(beta, n=N):
    """Tileable noise with power spectrum ~ 1/f^beta (built in the Fourier domain, so it wraps)."""
    f = np.fft.fftfreq(n)
    fx, fy = np.meshgrid(f, f)
    r = np.sqrt(fx**2 + fy**2); r[0, 0] = 1
    spec = (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / r**(beta / 2)
    spec[0, 0] = 0
    z = np.real(np.fft.ifft2(spec))
    return (z - z.mean()) / z.std()

def norm01(z): return np.clip(0.5 + 0.22 * z, 0, 1)

large = norm01(periodic_noise(2.6))      # big patches
mid = norm01(periodic_noise(2.0))
fine = norm01(periodic_noise(1.2))       # grain
height = 0.6 * periodic_noise(2.8) + 0.3 * periodic_noise(2.0) + 0.25 * periodic_noise(1.0)

# pebbles: sparse bright/dark blobs at several sizes
peb = np.zeros((N, N))
for size, count in ((3, 9000), (6, 2500), (12, 500)):
    ys = rng.integers(0, N, count); xs = rng.integers(0, N, count)
    amp = rng.uniform(0.5, 1.0, count)
    yy, xx = np.mgrid[-size:size + 1, -size:size + 1]
    blob = np.clip(1 - (xx**2 + yy**2) / size**2, 0, None)
    for y, x, a in zip(ys, xs, amp):
        for dy in range(-size, size + 1):
            for dx in range(-size, size + 1):
                peb[(y + dy) % N, (x + dx) % N] += a * blob[dy + size, dx + size]
peb = np.clip(peb, 0, 1.5)
height += 1.2 * peb

rust = np.array([0.62, 0.29, 0.17]); dark = np.array([0.33, 0.16, 0.11]); dust = np.array([0.78, 0.50, 0.33])
t = (0.5 + 0.5 * (0.55 * large + 0.45 * mid - 0.5))[..., None]   # halve patch contrast: tile repetition less obvious from the air
col = dark * (1 - t) + rust * t
dustmask = np.clip((large - 0.6) * 1.5, 0, 1)[..., None]
col = col * (1 - 0.6 * dustmask) + dust * 0.6 * dustmask
col *= (0.82 + 0.36 * fine[..., None])
col *= (1 - 0.35 * np.clip(peb, 0, 1)[..., None])       # pebbles darker (with shadow-ish rim from normals)
Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(os.path.join(OUT, "mars_albedo.png"))

# normal map from height (periodic gradients)
k = 1.1
gx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) * k
gy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) * k
nz = np.ones_like(gx); ln = np.sqrt(gx**2 + gy**2 + nz**2)
nrm = np.stack([-gx / ln, gy / ln, nz / ln], -1) * 0.5 + 0.5   # +Y up convention (OpenGL-style)
Image.fromarray((nrm * 255).astype(np.uint8)).save(os.path.join(OUT, "mars_normal.png"))

# rock texture: darker, mottled, 512 px (reuses same generator at smaller size)
n2 = 512; f = np.fft.fftfreq(n2); fx, fy = np.meshgrid(f, f); r = np.sqrt(fx**2 + fy**2); r[0, 0] = 1
z = np.real(np.fft.ifft2((rng.normal(size=(n2, n2)) + 1j * rng.normal(size=(n2, n2))) / r**1.1)); z = (z - z.mean()) / z.std()
v = np.clip(0.5 + 0.3 * z, 0, 1)[..., None]
rock = np.array([0.20, 0.13, 0.11]) * (1 - v) + np.array([0.48, 0.32, 0.25]) * v
Image.fromarray((np.clip(rock, 0, 1) * 255).astype(np.uint8)).save(os.path.join(OUT, "rock_albedo.png"))
print("wrote textures to", os.path.abspath(OUT))
