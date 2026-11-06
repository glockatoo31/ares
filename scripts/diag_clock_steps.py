import time
base = time.time() - time.monotonic()
last = base
end = time.monotonic() + 120
events = []
while time.monotonic() < end:
    time.sleep(0.05)
    off = time.time() - time.monotonic()
    if abs(off - last) > 0.05:
        events.append((round(time.monotonic() - (end - 120), 1), round(off - last, 3)))
    last = off
print("wall-clock steps (at_s, delta_s):", events)
print("net drift over 120 s: %.3f s" % (last - base))
