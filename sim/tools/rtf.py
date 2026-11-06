"""Average real-time factor over N seconds from /world/<world>/stats (delta sim_time / delta real_time).
Usage: python3 rtf.py [seconds=10] [world=ares_mars]   (needs GZ_IP=127.0.0.1)"""
import re, subprocess, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10
world = sys.argv[2] if len(sys.argv) > 2 else "ares_mars"
def read():
    t = subprocess.run(["gz", "topic", "-e", "-t", f"/world/{world}/stats", "-n", "1"], capture_output=True, text=True, timeout=15).stdout
    g = lambda k: [float(x) for x in re.findall(k + r" \{\s+sec: (\d+)\s+nsec: (\d+)", t)[0]]
    s, r = g("sim_time"), g("real_time")
    return s[0] + s[1] * 1e-9, r[0] + r[1] * 1e-9
s0, r0 = read(); time.sleep(secs); s1, r1 = read()
print("RTF %.2f  (sim %.1f s in real %.1f s)" % ((s1 - s0) / (r1 - r0), s1 - s0, r1 - r0))
