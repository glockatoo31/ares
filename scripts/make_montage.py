#!/usr/bin/env python3
"""Cut a smooth 30 s sales-pitch montage from the recorded ARES sim videos (orbit, delivery chase-cam, delivery drone POV).

The recorder (scripts/record_pov.py) pads the slow sim camera (~10 real frames per sim second) to 30 fps by repeating frames, so playing the clips
sped up still looks choppy. This tool (1) drops the repeated frames, (2) re-times each shot to its target length (speed-up), interpolating (optical flow, motion-compensated) between the two
nearest real frames when it needs an in-between one, (3) adds a slow push-in on every shot, 12-frame cross-dissolves between shots and fades at both ends.
Output: exactly TOTAL frames at 30 fps (30.0 s), H.264 mp4, same size as the source.

  PYTHONNOUSERSITE=1 python3 scripts/make_montage.py [-o ~/ares/videos/ares_montage_30s.mp4]
Needs the system OpenCV (hence PYTHONNOUSERSITE=1: the pip numpy 2 in ~/.local breaks it). No ffmpeg needed. Edit SHOTS to re-cut.
"""
import argparse
import bisect
import os
import sys

import cv2
import numpy as np

V = os.path.expanduser('~/ares/videos')
ORBIT, CHASE, POV = f'{V}/orbit_test.mp4', f'{V}/delivery_test_chase.mp4', f'{V}/delivery_test_pov.mp4'
FPS = 30
OVERLAP = 12                      # frames of cross-dissolve between shots (0.4 s)
# (name, video, source start s, source end s, output frames, push-in amount)
SHOTS = [
    ('takeoff from the base',        CHASE,  0.0, 12.0, 120, 0.06),
    ('orbit around the astronaut',   ORBIT,  9.0, 36.0, 150, 0.05),
    ('flight out to the depot',      CHASE, 12.0, 24.0, 105, 0.06),
    ('POV: descent to the depot',    POV,   20.0, 30.0,  90, 0.04),
    ('pickup and lift-off',          CHASE, 30.0, 40.0, 135, 0.07),
    ('carrying the medpack',         CHASE, 40.5, 45.5, 105, 0.06),   # ends before the braking lurch (the chase cam is rigid: it tilts with the drone)
    ('POV: approaching the patient', POV,   46.0, 52.0,  90, 0.04),
    ('lowering and releasing',       CHASE, 52.0, 58.0, 126, 0.07),
    ('return to the base',           CHASE, 64.5, 74.0,  75, 0.05),   # starts looking at the base, not at the patient (no double-exposure in the dissolve)
]
TOTAL = sum(s[4] for s in SHOTS) - OVERLAP * (len(SHOTS) - 1)      # 900 frames = 30.0 s
assert TOTAL == 30 * FPS, TOTAL


def smooth(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


def unique_frames(path, t0, t1, thr=0.6):
    """Real (non-repeated) frames of the source between t0 and t1 seconds, as [(time_s, frame)]."""
    cap = cv2.VideoCapture(path)
    src_fps = cap.get(cv2.CAP_PROP_FPS) or FPS
    cap.set(cv2.CAP_PROP_POS_FRAMES, int(t0 * src_fps))
    out, prev_small = [], None
    for i in range(int((t1 - t0) * src_fps) + 1):
        ok, f = cap.read()
        if not ok:
            break
        small = cv2.cvtColor(cv2.resize(f, (80, 45), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY).astype(np.float32)
        if prev_small is None or float(np.abs(small - prev_small).mean()) > thr:
            out.append((t0 + i / src_fps, f))
            prev_small = small
    cap.release()
    if len(out) < 4:
        raise RuntimeError(f'{path}: only {len(out)} distinct frames in {t0}-{t1} s (missing or too short?)')
    return out


_dis = None


def interpolate(a, b, alpha, cache, key):
    """Frame at fraction alpha (0 = a, 1 = b) between two real frames, motion-compensated with dense optical flow (DIS), so a shifted camera does not ghost.

    The flow a->b is computed once per pair (half resolution), evaluated at the target pixel: sample a at x - alpha*F and b at x + (1-alpha)*F, then blend.
    If the motion is very large (> 80 px on average) the flow is unreliable and the nearer real frame is returned instead.
    """
    global _dis
    if _dis is None:
        _dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
    if key not in cache:
        ga = cv2.cvtColor(cv2.resize(a, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        gb = cv2.cvtColor(cv2.resize(b, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        fl = _dis.calc(ga, gb, None) * 2.0                       # back to full-resolution pixels
        fl = cv2.resize(fl, (a.shape[1], a.shape[0]), interpolation=cv2.INTER_LINEAR)
        cache[key] = (fl, float(np.hypot(fl[..., 0], fl[..., 1]).mean()))
    fl, mag = cache[key]
    if mag > 80.0:
        return a if alpha < 0.5 else b
    h, w = a.shape[:2]
    gx, gy = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    wa = cv2.remap(a, gx - alpha * fl[..., 0], gy - alpha * fl[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    wb = cv2.remap(b, gx + (1 - alpha) * fl[..., 0], gy + (1 - alpha) * fl[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return cv2.addWeighted(wa, 1 - alpha, wb, alpha, 0)


def render_shot(shot):
    name, path, t0, t1, n, zoom = shot
    uf = unique_frames(path, t0, t1)
    times = [t for t, _ in uf]
    h, w = uf[0][1].shape[:2]
    speed = (t1 - t0) / (n / FPS)
    frames, cache, n_interp = [], {}, 0
    for k in range(n):
        ts = t0 + (k / FPS) * speed                    # source time of this output frame
        j = bisect.bisect_right(times, ts) - 1
        j = min(max(j, 0), len(uf) - 2)
        a, b = uf[j][1], uf[j + 1][1]
        alpha = min(max((ts - times[j]) / max(times[j + 1] - times[j], 1e-6), 0.0), 1.0)
        if alpha < 0.08 or alpha > 0.92:                # (almost) exactly a real frame: use it as it is
            img = a if alpha < 0.5 else b
        else:
            img = interpolate(a, b, alpha, cache, j)
            n_interp += 1
        z = 1.0 + zoom * smooth(k / max(n - 1, 1))      # slow push-in
        cw, ch = w / z, h / z
        x0, y0 = (w - cw) / 2, (h - ch) / 2
        M = np.float32([[z, 0, -x0 * z], [0, z, -y0 * z]])
        frames.append(cv2.warpAffine(img, M, (w, h), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE))
    print(f'  {name}: {len(uf)} real frames in {t1 - t0:.0f} s of {os.path.basename(path)} -> {n} frames ({n_interp} motion-interpolated), speed x{speed:.1f}', flush=True)
    return frames, (w, h)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', '--output', default=f'{V}/ares_montage_30s.mp4')
    args = ap.parse_args()
    for p in (ORBIT, CHASE, POV):
        if not os.path.exists(p):
            sys.exit(f'missing source video {p}')
    writer, written, prev_tail = None, 0, None
    for si, shot in enumerate(SHOTS):
        frames, size = render_shot(shot)
        if writer is None:
            writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*'avc1'), FPS, size)
            if not writer.isOpened():
                writer = cv2.VideoWriter(args.output, cv2.VideoWriter_fourcc(*'mp4v'), FPS, size)
            if not writer.isOpened():
                sys.exit('cannot open an mp4 writer')
            black = np.zeros_like(frames[0])
            for j in range(OVERLAP):                      # fade in from black
                frames[j] = cv2.addWeighted(black, 1 - smooth((j + 1) / OVERLAP), frames[j], smooth((j + 1) / OVERLAP), 0)
        start = 0
        if prev_tail is not None:                         # cross-dissolve with the end of the previous shot
            for j in range(OVERLAP):
                wgt = smooth((j + 1) / (OVERLAP + 1))
                writer.write(cv2.addWeighted(prev_tail[j], 1 - wgt, frames[j], wgt, 0))
                written += 1
            start = OVERLAP
        last = si == len(SHOTS) - 1
        if last:                                          # fade out to black over the final OVERLAP frames
            black = np.zeros_like(frames[0])
            for j in range(OVERLAP):
                k = len(frames) - OVERLAP + j
                wgt = smooth((j + 1) / OVERLAP)
                frames[k] = cv2.addWeighted(frames[k], 1 - wgt, black, wgt, 0)
        body_end = len(frames) if last else len(frames) - OVERLAP
        for f in frames[start:body_end]:
            writer.write(f)
            written += 1
        prev_tail = None if last else frames[len(frames) - OVERLAP:]
    writer.release()
    assert written == TOTAL, (written, TOTAL)
    print(f'wrote {args.output}: {written} frames = {written / FPS:.2f} s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
