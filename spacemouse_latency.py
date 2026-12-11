"""Measure the interval between SpaceMouse HID reports.

Usage: python3 spacemouse_latency.py [seconds] [max_wait_seconds]
Waits until the cap is first moved, then measures for [seconds] (default 10).
Keep moving / twisting the cap during the measurement. Do not run spacemouse.py at the same time.
"""
import sys, time, statistics
import pyspacemouse

dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
max_wait = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0

dev = pyspacemouse.open()
if not dev:
    sys.exit("open failed")
print(dev.describe_connection(), flush=True)
h = dev.device
h.set_nonblocking(True)

print(f"Waiting for the first movement (max {max_wait:.0f} s)...", flush=True)
t_wait = time.perf_counter()
first = None
while first is None and time.perf_counter() - t_wait < max_wait:
    first = h.read(13) or None
    if first is None:
        time.sleep(0.0002)
    elif first[0] != 1:
        # not a motion report (button, battery/status...): keep waiting for real cap movement
        print(f"(ignored non-motion report id {first[0]})", flush=True)
        first = None
if first is None:
    sys.exit("No report received: the cap was not moved.")

print(f"Measuring for {dur:.0f} s, keep moving the cap...", flush=True)
stamps, peak, buttons_seen = {}, {}, set()
t0 = time.perf_counter()
while time.perf_counter() - t0 < dur:
    d = h.read(13)
    if d:
        stamps.setdefault(d[0], []).append(time.perf_counter())
        dev.process(d)
        s = dev.tuple_state
        for a in ("x", "y", "z", "roll", "pitch", "yaw"):
            peak[a] = max(peak.get(a, 0.0), abs(getattr(s, a)))
        buttons_seen.update(i for i, b in enumerate(s.buttons) if b)
    else:
        time.sleep(0.0002)

for ch, ts in sorted(stamps.items()):
    if len(ts) < 3:
        print(f"report id {ch}: only {len(ts)} reports")
        continue
    dt = sorted((b - a) * 1000 for a, b in zip(ts, ts[1:]))
    print(f"report id {ch}: n={len(ts)} rate={len(ts)/(ts[-1]-ts[0]):.1f} Hz  "
          f"interval ms: median={statistics.median(dt):.2f} p95={dt[int(len(dt)*0.95)]:.2f} max={dt[-1]:.2f}")
if not stamps:
    print("No report at all during the measurement: the cap was not moved after the first touch.")
print("peak |axis| :", {k: round(v, 2) for k, v in peak.items()})
print("button indices pressed:", sorted(buttons_seen))
