"""Fill the GENERATED ROCKS block of worlds/ares_mars.sdf with boulders sitting on the heightmap surface.
Run after make_mars_terrain.py:  python3 sim/tools/build_mars_world.py   (deterministic)
Boulder fields cluster on crater rims, scarp base and steep ground, like Jezero; none within 9 m of the takeoff pad."""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import make_mars_terrain as T

WORLD = os.path.join(os.path.dirname(__file__), "..", "worlds", "ares_mars.sdf")
rng = np.random.default_rng(11)
hf = T.load_height()
h = T.build()
gy, gx = np.gradient(h, T.SIZE / (T.N - 1)); slope = np.hypot(gx, gy)
ax = np.linspace(-T.SIZE / 2, T.SIZE / 2, T.N)

def local_slope(x, y):
    j = int(np.clip((x + T.SIZE / 2) / T.SIZE * (T.N - 1), 0, T.N - 1)); i = int(np.clip((y + T.SIZE / 2) / T.SIZE * (T.N - 1), 0, T.N - 1))
    return slope[i, j]

rocks = []; tries = 0
while len(rocks) < 70 and tries < 20000:
    tries += 1
    x, y = rng.uniform(-110, 110, 2)
    if np.hypot(x, y) < 9: continue
    p = 0.12 + 2.5 * local_slope(x, y)                 # steeper ground -> more boulders
    if rng.uniform() > min(p, 1): continue
    r = float(np.clip(0.22 * (1 - rng.uniform()) ** -0.55, 0.2, 1.4))   # power-law-ish size distribution
    a, b, c = r, r * rng.uniform(0.65, 0.95), r * rng.uniform(0.45, 0.7)
    z = float(hf(x, y)) + 0.55 * c                      # half-buried
    roll, pitch, yaw = rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(0, 6.28)
    rocks.append((x, y, z, roll, pitch, yaw, a, b, c))

xml = ""
for k, (x, y, z, ro, pi, ya, a, b, c) in enumerate(rocks):
    xml += (f'    <model name="boulder{k}"><static>true</static><pose>{x:.2f} {y:.2f} {z:.2f} {ro:.2f} {pi:.2f} {ya:.2f}</pose><link name="link">\n'
            f'      <collision name="c"><geometry><ellipsoid><radii>{a:.2f} {b:.2f} {c:.2f}</radii></ellipsoid></geometry></collision>\n'
            f'      <visual name="v"><geometry><ellipsoid><radii>{a:.2f} {b:.2f} {c:.2f}</radii></ellipsoid></geometry>\n'
            f'        <material><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular><pbr><metal><albedo_map>model://ares_mars_ground/materials/textures/rock_albedo.png</albedo_map><roughness>1.0</roughness><metalness>0.0</metalness></metal></pbr></material></visual></link></model>\n')
s = open(WORLD).read()
a = s.index("<!-- BEGIN GENERATED ROCKS"); a = s.index("\n", a) + 1
b = s.index("    <!-- END GENERATED ROCKS")
open(WORLD, "w").write(s[:a] + xml + s[b:])
print(len(rocks), "boulders placed; largest radius %.2f m" % max(r[6] for r in rocks))
