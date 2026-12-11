"""SpaceMouse teleoperation test script.

1) Dry run (no robot connection, nothing moves):

    python3 spacemouse_test.py --dry-run

   Reads the SpaceMouse exactly like spacemouse.py does, prints the received input
   live and reports timing, to judge whether the SpaceMouse side causes the delay.

2) Robot mode (THE ROBOT MOVES, same motion as spacemouse.py):

    python3 spacemouse_test.py <robot-hostname>

   Same teleoperation as spacemouse.py (same controller, gains and axis mapping), but
   every 1 kHz tick is recorded: command, controller target q_d, measured q / dq.
   Key 3 closes the gripper, key 4 opens it (logged); no home key. Stop with Ctrl+C. At the end it prints
   the measured delay between command and robot motion, and saves the raw log (.npz).

   Options: --duration S, --stiffness k1..k7, --damping d1..d7 (to compare gains).
            --lead SCALE (0..1) compensates the controller lag; --smooth-ms sets its smoothing.

3) Re-analyse a saved log:

    python3 spacemouse_test.py --analyze spacemouse_test_log_XXXX.npz

Do not run spacemouse.py at the same time: both would read the same device.
"""
import argparse
import statistics
import sys
import threading
import time

import numpy as np
import pyspacemouse

AXES = ("x", "y", "z", "roll", "pitch", "yaw")
VELOCITY_SCALING = 0.10          # same values as spacemouse.py
ACTIVE_GAP_S = 0.10              # reports closer than this belong to one continuous movement
BURST_GAP_S = 0.004              # reports closer than this were queued (backlog being drained)

spacemouse_state = None
arrivals = []                    # time of every read that returned new data (perf_counter)
drained = []                     # number of queued reports found by that read (1 = no backlog)
button_events = []               # (time, index, pressed)
lock = threading.Lock()
KEY_GRASP, KEY_OPEN = 7, 8        # button indices: key "3" closes the gripper, key "4" opens it (as in spacemouse.py)
gripper_request = None            # "grasp" / "open", set by the reader thread on a key press; the newest wins
gripper_log = []                  # (t_start, t_end, is_grasp, success, width_before, width_after)
running = True


def get_spacemouse_state():
    """Reader thread. Unlike spacemouse.py it empties the device queue on every wake-up and keeps only
    the newest report ("latest only"): if this thread is held up, old reports are skipped instead of
    being replayed one by one, which would make the command lag behind the hand."""
    global spacemouse_state, gripper_request
    last_t = None
    last_buttons = None
    while running:
        newest = None
        count = 0
        events = []
        for _ in range(256):
            state = pyspacemouse.read()
            if state is None or state.t == last_t or state.t == -1:
                break                              # queue is empty
            # state.t changes only when a new HID report has been processed
            last_t = state.t
            newest = state
            count += 1
            buttons = list(state.buttons)
            if last_buttons is not None:
                events += [(i, bool(b)) for i, (a, b) in enumerate(zip(last_buttons, buttons)) if a != b]
            last_buttons = buttons
        if newest is not None:
            now = time.perf_counter()
            with lock:
                spacemouse_state = newest
                arrivals.append(now)
                drained.append(count)
                button_events.extend((now, i, pressed) for i, pressed in events)
                for i, pressed in events:          # one request per key press (not repeated while held)
                    if pressed and i == KEY_GRASP:
                        gripper_request = "grasp"
                    elif pressed and i == KEY_OPEN:
                        gripper_request = "open"
        time.sleep(0.001)


def input_report(ts, counts, active_mask=None):
    """Print timing of the SpaceMouse data as seen by the reader thread."""
    ts = np.asarray(ts); counts = np.asarray(counts)
    if len(ts) < 3:
        print("Not enough reports: move the cap during the test.")
        return
    gaps = np.diff(ts)
    moving = gaps < ACTIVE_GAP_S if active_mask is None else active_mask[:-1]
    g = np.sort(gaps[moving] * 1000)
    if len(g) < 3:
        print("Not enough continuous movement to compute timing.")
        return
    print(f"reports received: {int(counts.sum())} in {len(ts)} reads")
    print(f"gap between reads with new data (ms): median={np.median(g):.2f}  p95={np.percentile(g, 95):.2f}  "
          f"p99={np.percentile(g, 99):.2f}  max={g[-1]:.2f}")
    if active_mask is not None:
        print(f"stalls while the cap was deflected: {int((g > 60).sum())} longer than 60 ms, "
              f"{int((g > 100).sum())} longer than 100 ms, {int((g > 200).sum())} longer than 200 ms")
    multi = counts > 1
    print(f"backlog: {int(multi.sum())} reads returned several queued reports "
          f"({100 * multi.mean():.1f} %), largest batch {int(counts.max())} reports")


def cartesian_command(s):
    """Velocity command spacemouse.py would send: [vx, vy, vz, wx, wy, wz] in the base frame."""
    return [
        s.y * VELOCITY_SCALING,
        -s.x * VELOCITY_SCALING,
        s.z * VELOCITY_SCALING,
        s.roll * 0.3,
        s.pitch * 0.3,
        -s.yaw * 0.5,
    ]


def summary(t_start):
    with lock:
        ts = list(arrivals)
        counts = list(drained)
    print("\n\n===== summary =====")
    print(f"duration: {time.perf_counter() - t_start:.1f} s")
    input_report(ts, counts)
    print("how to read this:")
    print("  - median gap around 16 ms, no backlog           -> the SpaceMouse input is fast; the delay is elsewhere")
    print("  - backlog, or p95/p99 far above the median      -> reports arrive late or in batches")
    print("  - also judge by eye: the live values must follow your hand and return to 0 as soon as you let go")


def dry_run(duration):
    global running
    dev = pyspacemouse.open()
    if not dev:
        sys.exit("Failed to open SpaceMouse")
    print(dev.describe_connection())
    print("DRY RUN: no robot connection. Move the cap / press keys. Ctrl+C to stop.\n", flush=True)

    thread = threading.Thread(target=get_spacemouse_state, daemon=True)
    thread.start()

    t_start = time.perf_counter()
    printed_events = 0
    next_print = 0.0
    try:
        while duration is None or time.perf_counter() - t_start < duration:
            now = time.perf_counter()
            with lock:
                s = spacemouse_state
                last_arrival = arrivals[-1] if arrivals else None
                new_events = button_events[printed_events:]
                recent = sum(1 for a in arrivals[-200:] if now - a < 1.0)
            printed_events += len(new_events)

            for t, idx, pressed in new_events:
                print(f"\r{' ' * 150}\r[{t - t_start:8.3f} s] button index {idx} "
                      f"{'PRESSED' if pressed else 'released'}", flush=True)

            if now >= next_print:
                next_print = now + 0.05          # refresh the live line at 20 Hz
                if s is None:
                    line = "waiting for the first report (move the cap)..."
                else:
                    age_ms = (now - last_arrival) * 1000
                    axes = " ".join(f"{a}={getattr(s, a):+.2f}" for a in AXES)
                    pressed = [i for i, b in enumerate(s.buttons) if b]
                    cmd = cartesian_command(s)
                    age = f"{age_ms:6.1f} ms" if age_ms < 1000 else "  idle   "
                    line = (f"{axes} | btn={pressed} | cmd v=[{cmd[0]:+.3f} {cmd[1]:+.3f} {cmd[2]:+.3f}] m/s "
                            f"w=[{cmd[3]:+.2f} {cmd[4]:+.2f} {cmd[5]:+.2f}] rad/s | age={age} | {recent:3d} rep/s")
                print(f"\r{line:<150}", end="", flush=True)

            time.sleep(0.001)                    # 1 kHz, like the robot control loop
    except KeyboardInterrupt:
        pass
    running = False
    summary(t_start)


DEFAULT_STIFFNESS = [600., 600., 600., 600., 250., 150., 50.]   # same as spacemouse.py
DEFAULT_DAMPING = [50., 50., 50., 20., 20., 20., 10.]
CART_NAMES = ("vx", "vy", "vz", "wx", "wy", "wz")


def estimate_lag(cmd, act, dt, max_lag_s=0.6):
    """Delay (s) that best aligns `act` with `cmd`, by cross-correlation. Returns (lag_s, corr, gain)."""
    n = len(cmd)
    max_k = min(int(max_lag_s / dt), n // 2)
    c = cmd - cmd.mean()
    a = act - act.mean()
    best = (0.0, -1.0, 0.0)
    for k in range(0, max_k, 1 if dt > 0.0015 else 2):
        x, y = c[:n - k], a[k:]
        den = np.sqrt((x * x).sum() * (y * y).sum())
        if den <= 0:
            continue
        r = float((x * y).sum() / den)
        if r > best[1]:
            best = (k * dt, r, float((x * y).sum() / (x * x).sum()))
    return best


def analyze(log):
    t = log["t"]; cart_cmd = log["cart_cmd"]; cart_act = log["cart_act"]
    dq_cmd = log["dq_cmd"]; dq = log["dq"]; q = log["q"]; q_d = log["q_d"]
    pos = log["pos"]; age = log["input_age"]
    n = len(t)
    print("\n===== robot test summary =====")
    if "stiffness" in log:
        print("stiffness:", np.round(log["stiffness"], 1).tolist(), " damping:", np.round(log["damping"], 1).tolist())
    if "lead_scale" in log and float(log["lead_scale"][0]) > 0:
        print(f"lead compensation: scale {float(log['lead_scale'][0])}, smoothing {float(log['smooth_ms'][0])} ms "
              "(q_d is deliberately ahead of q, so the q_d - q error below is expected to be larger)")
    if n < 500:
        print(f"Only {n} samples recorded: not enough to analyse.")
        return
    dts = np.diff(t)
    dt = float(np.median(dts))
    print(f"duration {t[-1] - t[0]:.1f} s, {n} samples")
    print(f"control loop: median period {dt * 1e3:.2f} ms ({1 / dt:.0f} Hz), p99 {np.percentile(dts, 99) * 1e3:.2f} ms, "
          f"max {dts.max() * 1e3:.2f} ms")
    if "success_rate" in log:
        print(f"control_command_success_rate (last value): {float(log['success_rate'][-1]):.3f}")

    active = np.abs(cart_cmd).max(axis=1) > 1e-6
    if active.sum() < 300:
        print("The cap was hardly moved: no delay can be computed. Move the robot back and forth during the test.")
        return
    a_age = age[active & np.isfinite(age)]
    if len(a_age):
        print(f"SpaceMouse data age when used (ms): median {np.median(a_age) * 1e3:.1f}, p95 {np.percentile(a_age, 95) * 1e3:.1f}")

    if "arrivals" in log and len(log["arrivals"]) > 3:
        print("\n-- SpaceMouse data as seen by the reader thread --")
        arr = log["arrivals"]
        # a gap counts as "cap deflected" when the command in use at its start was non-zero
        k = np.clip(np.searchsorted(t, arr), 0, n - 1)
        input_report(arr, log["drained"], active_mask=active[k])
        print("   (a stall = no new data although the cap was deflected: the robot keeps the old command meanwhile)")

    if "gripper_log" in log and len(log["gripper_log"]):
        print("\n-- gripper commands --")
        for t0, t1, is_grasp, ok, w0, w1 in log["gripper_log"]:
            m = (t[1:] >= t0) & (t[1:] <= t1)
            worst = dts[m].max() * 1e3 if m.any() else float("nan")
            print(f"   {'grasp' if is_grasp else 'open '} at {t0 - t[0]:6.1f} s: {'ok    ' if ok else 'failed'} "
                  f"{t1 - t0:.2f} s, width {w0 * 1e3:.1f} -> {w1 * 1e3:.1f} mm, "
                  f"longest control-loop period meanwhile {worst:.2f} ms")
        print("   (a control-loop period far above 1 ms during a gripper command means the command blocks the arm loop)")

    print("\n-- delay between commanded and measured velocity (cross-correlation) --")
    print("   (gain = measured / commanded amplitude; corr near 1 = clean measurement)")
    lags = []
    for i, name in enumerate(CART_NAMES):
        thr = 0.005 if i < 3 else 0.02
        if cart_cmd[:, i].std() < thr:
            print(f"   {name}: not excited enough, skipped")
            continue
        lag, corr, gain = estimate_lag(cart_cmd[:, i], cart_act[:, i], dt)
        flag = "" if corr > 0.7 else "  (low correlation: unreliable)"
        print(f"   {name}: delay {lag * 1e3:6.0f} ms   corr {corr:.2f}   gain {gain:.2f}{flag}")
        if corr > 0.7:
            lags.append(lag)
    for j in range(7):
        if dq_cmd[:, j].std() < 0.01:
            continue
        lag, corr, gain = estimate_lag(dq_cmd[:, j], dq[:, j], dt)
        print(f"   joint {j + 1}: delay {lag * 1e3:6.0f} ms   corr {corr:.2f}   gain {gain:.2f}")

    err = np.degrees(np.abs(q_d - q))
    print("\n-- controller target q_d minus measured q, while moving (deg) --")
    print("   mean:", np.round(err[active].mean(axis=0), 2).tolist())
    print("   max :", np.round(err[active].max(axis=0), 2).tolist())

    # coasting after the cap is released
    speed = np.linalg.norm(dq, axis=1)
    hold = int(0.4 / dt); pre = int(0.3 / dt)
    tails, drifts = [], []
    idx = np.where(active[:-1] & ~active[1:])[0] + 1
    for k in idx:
        if k < pre or k + hold >= n or not active[k - pre:k].all() or active[k:k + hold].any():
            continue
        v0 = speed[k]
        if v0 < 0.02:
            continue
        thr = max(0.1 * v0, 0.005)
        below = np.where(speed[k:k + int(2.0 / dt)] < thr)[0]
        if len(below) == 0:
            continue
        e = k + below[0]
        tails.append(t[e] - t[k])
        drifts.append(np.linalg.norm(pos[min(e + hold, n - 1)] - pos[k]) * 1e3)
    print("\n-- after releasing the cap (command back to zero) --")
    if tails:
        print(f"   {len(tails)} releases: robot keeps moving for median {np.median(tails) * 1e3:.0f} ms "
              f"(max {max(tails) * 1e3:.0f} ms), drifting median {np.median(drifts):.1f} mm (max {max(drifts):.1f} mm)")
    else:
        print("   no clean release found (move steadily for >0.3 s, then let go for >0.4 s)")

    print("\nhow to read this:")
    if lags:
        m = float(np.median(lags)) * 1e3
        print(f"  - typical command -> motion delay: about {m:.0f} ms")
    print("  - delay of 50 ms or more with large q_d - q error -> the impedance controller is soft; raise stiffness /")
    print("    lower damping (one change at a time, compare the numbers)")
    print("  - small delay here but the robot still feels late -> look at the input side or the speed scaling")
    print("  - control loop period far above 1 ms or success rate below 1 -> the PC is not keeping up")


def gripper_thread(gripper, t_ref):
    """Executes key 3 / key 4 requests with the same commands as spacemouse.py, and logs every one."""
    global gripper_request
    while running:
        with lock:
            req, gripper_request = gripper_request, None
        if req is not None:
            t0 = time.perf_counter()
            w0 = w1 = float("nan")
            ok = False
            try:
                w0 = gripper.read_once().width
                if req == "grasp":
                    ok = gripper.grasp(0.00, 0.08, 60.0, 0.05, 0.05)
                else:
                    ok = gripper.move(0.08, 0.12)
                w1 = gripper.read_once().width
                msg = f"success={ok}"
            except Exception as e:             # keep the thread alive so the next key press still works
                msg = f"FAILED: {e}"
            t1 = time.perf_counter()
            with lock:
                gripper_log.append((t0, t1, float(req == "grasp"), float(bool(ok)), w0, w1))
            print(f"[{t0 - t_ref:6.1f} s] gripper {req}: {msg}, {t1 - t0:.2f} s, "
                  f"width {w0 * 1e3:.1f} -> {w1 * 1e3:.1f} mm", flush=True)
        time.sleep(0.01)


class LeadCompensator:
    """Cancels the velocity-tracking lag of the IntegratedVelocity controller.

    That controller applies  tau = K (q_d - q) - D dq : the damping acts on the measured velocity, so
    while moving the joint trails its target by about D/K seconds. Sending  v + (D/K) dv/dt  instead of
    v shifts q_d ahead by (D/K) v, which adds exactly D v to the torque (velocity feed-forward).
    The command is first low-pass filtered (smooth_s) so that dv/dt stays bounded.
    """

    def __init__(self, stiffness, damping, scale, smooth_s):
        self.tau = scale * np.asarray(damping, dtype=float) / np.asarray(stiffness, dtype=float)
        self.smooth_s = smooth_s
        self.v_f = np.zeros(7)

    def __call__(self, v, dt):
        dt = min(max(dt, 0.0005), 0.005)
        prev = self.v_f
        self.v_f = prev + (dt / (self.smooth_s + dt)) * (np.asarray(v) - prev)
        return self.v_f + self.tau * (self.v_f - prev) / dt


def robot_mode(host, duration, stiffness, damping, lead_scale=0.0, smooth_ms=20.0, use_gripper=True):
    global running
    import roboticstoolbox as rtb
    import panda_py
    from panda_py import controllers

    dev = pyspacemouse.open()
    if not dev:
        sys.exit("Failed to open SpaceMouse")
    # let the reader thread take over from the busy control loop within 0.5 ms instead of 5 ms
    sys.setswitchinterval(0.0005)
    thread = threading.Thread(target=get_spacemouse_state, daemon=True)
    thread.start()

    print(f"ROBOT MODE: connecting to {host}. The robot will move to its start pose, then follow the SpaceMouse.")
    print("Key 3 = close gripper, key 4 = open gripper. No home key in this test. Ctrl+C to stop.", flush=True)
    lead = LeadCompensator(stiffness, damping, lead_scale, smooth_ms / 1e3) if lead_scale > 0 else None
    if lead is not None:
        print(f"lead compensation ON: scale {lead_scale}, smoothing {smooth_ms} ms, "
              f"per-joint lead (ms): {np.round(lead.tau * 1e3).tolist()}", flush=True)
    prev_now = None
    ctrl = controllers.IntegratedVelocity(stiffness=np.array(stiffness), damping=np.array(damping))
    panda = panda_py.Panda(host)
    panda.move_to_start()
    panda.start_controller(ctrl)
    panda_rtb = rtb.models.Panda()

    rows = []
    success_rate = 1.0
    t_start = time.perf_counter()
    if use_gripper:
        try:
            from panda_py import libfranka
            gripper = libfranka.Gripper(host)
            st = gripper.read_once()
            print(f"gripper connected: width {st.width * 1e3:.1f} mm, max width {st.max_width * 1e3:.1f} mm", flush=True)
            if st.max_width < 0.001:
                print("WARNING: max width is 0 -> the gripper is not homed; grasp / open will fail until it is "
                      "homed (Franka Desk).", flush=True)
            threading.Thread(target=gripper_thread, args=(gripper, t_start), daemon=True).start()
        except Exception as e:
            print(f"gripper not available ({e}): continuing without it", flush=True)
    next_print = t_start + 0.5
    error = None
    try:
        with panda.create_context(frequency=1000, max_runtime=duration or 0.0) as ctx:
            while ctx.ok():
                now = time.perf_counter()
                with lock:
                    s = spacemouse_state
                    last_arrival = arrivals[-1] if arrivals else None
                state = panda.get_state()
                q = np.asarray(state.q)
                dq = np.asarray(state.dq)
                J = panda_rtb.jacob0(q)

                cart = np.array(cartesian_command(s)) if s is not None else np.zeros(6)
                vel = np.linalg.pinv(J) @ cart          # desired joint velocity (this is what gets logged)
                if lead is not None:
                    ctrl.set_control(lead(vel, now - prev_now if prev_now is not None else 0.001))
                else:
                    ctrl.set_control(vel)
                prev_now = now

                success_rate = state.control_command_success_rate
                age = (now - last_arrival) if last_arrival is not None else np.nan
                O_T_EE = state.O_T_EE
                rows.append(np.concatenate(([now, age], cart, J @ dq, vel, dq, q, ctrl.get_qd(),
                                            (O_T_EE[12], O_T_EE[13], O_T_EE[14]))))

                if now >= next_print:
                    next_print = now + 0.5
                    err = np.degrees(np.abs(ctrl.get_qd() - q)).max()
                    hz = 0.0
                    if len(rows) > 200:
                        hz = 199 / (rows[-1][0] - rows[-200][0])
                    print(f"[{now - t_start:6.1f} s] loop {hz:5.0f} Hz | input age {age * 1e3:6.1f} ms | "
                          f"cmd |v| {np.linalg.norm(cart[:3]):.3f} m/s, measured {np.linalg.norm((J @ dq)[:3]):.3f} m/s | "
                          f"max |q_d - q| {err:5.2f} deg | success {success_rate:.2f}", flush=True)
    except KeyboardInterrupt:
        pass
    except Exception as e:                      # e.g. a robot reflex: still analyse what was recorded
        error = e
    running = False
    try:
        panda.stop_controller()
    except Exception:
        pass
    if error is not None:
        print(f"\nControl loop stopped by an error: {error}")

    if not rows:
        print("Nothing recorded.")
        return
    data = np.array(rows)
    log = {
        "t": data[:, 0], "input_age": data[:, 1], "cart_cmd": data[:, 2:8], "cart_act": data[:, 8:14],
        "dq_cmd": data[:, 14:21], "dq": data[:, 21:28], "q": data[:, 28:35], "q_d": data[:, 35:42],
        "pos": data[:, 42:45], "stiffness": np.array(stiffness), "damping": np.array(damping),
        "success_rate": np.array([success_rate]),
        "lead_scale": np.array([lead_scale]), "smooth_ms": np.array([smooth_ms]),
    }
    with lock:
        log["arrivals"] = np.array(arrivals)
        log["drained"] = np.array(drained)
        log["gripper_log"] = np.array(gripper_log).reshape(-1, 6)
    path = time.strftime("spacemouse_test_log_%Y%m%d_%H%M%S.npz")
    np.savez_compressed(path, **log)
    print(f"raw log saved to {path}")
    analyze(log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="SpaceMouse teleoperation test")
    parser.add_argument("host", nargs="?", help="robot hostname / IP (robot mode: the robot moves)")
    parser.add_argument("--dry-run", action="store_true",
                        help="only read and print the SpaceMouse input, never connect to the robot")
    parser.add_argument("--analyze", metavar="LOG.npz", help="re-analyse a log saved by robot mode")
    parser.add_argument("--duration", type=float, default=None,
                        help="stop automatically after this many seconds (default: until Ctrl+C)")
    parser.add_argument("--stiffness", type=float, nargs=7, default=DEFAULT_STIFFNESS,
                        help="joint stiffness, 7 values (robot mode)")
    parser.add_argument("--damping", type=float, nargs=7, default=DEFAULT_DAMPING,
                        help="joint damping, 7 values (robot mode)")
    parser.add_argument("--lead", type=float, default=0.0, metavar="SCALE",
                        help="lead compensation of the controller lag, 0 = off (default), 1 = full (robot mode)")
    parser.add_argument("--smooth-ms", type=float, default=20.0,
                        help="command smoothing used together with --lead, in ms (default 20)")
    parser.add_argument("--no-gripper", action="store_true", help="do not connect to the gripper (robot mode)")
    args = parser.parse_args()
    if not 0.0 <= args.lead <= 1.0:
        parser.error("--lead must be between 0 and 1")
    if args.smooth_ms < 5.0:
        parser.error("--smooth-ms must be at least 5")

    if args.analyze:
        analyze(dict(np.load(args.analyze)))
    elif args.dry_run:
        dry_run(args.duration)
    elif args.host:
        robot_mode(args.host, args.duration, args.stiffness, args.damping, args.lead, args.smooth_ms,
                   use_gripper=not args.no_gripper)
    else:
        parser.error("give a robot hostname, or use --dry-run / --analyze")
