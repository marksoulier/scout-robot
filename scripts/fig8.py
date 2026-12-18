"""Figure-eight around two obstacles at ~6 m and ~8 m down the hall centreline, then back to start.
Pose = wheel distance (odom) + camera gyro heading. Pure pursuit. Safety: pause on obstacle <1 m in +-20 deg
(abort after 10 s), abort on RC takeover / stale scan / timeout. Refuses if hall too narrow."""
import json, math, time, statistics
import rclpy
from hall_lib import T, wrap

ROBOT_HALF = 0.35
OBS = [6.0, 8.0]          # obstacle x positions on the centreline (m)
OBS_R = 0.15              # assumed obstacle radius
V_STRAIGHT, V_CURVE, LOOK = 0.20, 0.18, 0.4
import sys
SKIP_TURN = '--no-turn' in sys.argv
MIN_GAP = 0.05 if '--override' in sys.argv else 0.15


def catmull(pts, step=0.05):
    out = []
    for i in range(len(pts) - 1):
        p0, p1, p2, p3 = pts[max(i - 1, 0)], pts[i], pts[i + 1], pts[min(i + 2, len(pts) - 1)]
        n = max(2, int(math.dist(p1, p2) / step))
        for k in range(n):
            t = k / n
            out.append(tuple(0.5 * ((2 * p1[j]) + (-p0[j] + p2[j]) * t + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t * t
                                    + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t ** 3) for j in (0, 1)))
    out.append(pts[-1])
    return out


def plan(W, c, frac):
    a, b = OBS; m = (a + b) / 2; off = frac * W / 2
    way = [(0, c), (2, c), (a - 1.7, c), (a, c + off), (m, c), (b, c - off), (b + off + 0.1, c), (b, c + off), (m, c),
           (a, c - off), (a - off - 0.1, c), (a - 2, c), (2, c), (0, c), (0, 0)]
    return catmull(way)


def simulate(path, W, c):
    """Kinematic dry run of the same pursuit law; returns (obstacle gap, wall gap, completed)."""
    x = y = th = 0.0; idx = 0; t = 0.0; dt = 0.05; mo = mw = 9.0
    while t < 200:
        while idx < len(path) - 1 and math.dist(path[idx], (x, y)) < LOOK: idx += 1
        if idx >= len(path) - 1 and math.dist(path[-1], (x, y)) < 0.2: break
        al = wrap(math.atan2(path[idx][1] - y, path[idx][0] - x) - th)
        v = V_CURVE if abs(al) > 0.35 else V_STRAIGHT
        if abs(al) > 1.2: v = 0.0
        w = max(-0.6, min(0.6, 2 * max(v, 0.15) * math.sin(al) / LOOK))
        x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th += w * dt; t += dt
        mo = min(mo, min(math.dist((x, y), (o, c)) for o in OBS)); mw = min(mw, W / 2 - abs(y - c))
    return mo - ROBOT_HALF - OBS_R, mw - ROBOT_HALF, idx >= len(path) - 1


def hall_width(n):
    m = n.scan; L, R = [], []
    for i, r in enumerate(m.ranges):
        a = m.angle_min + i * m.angle_increment
        if m.range_min <= r <= m.range_max and abs(math.degrees(a)) > 25:
            (L if a > 0 else R).append(r * math.sin(a))
    if len(L) < 10 or len(R) < 10:
        return None
    return statistics.median(L), -statistics.median(R)


def main():
    rclpy.init(); n = T(); t = time.time()
    while time.time() - t < 3 or n.odom is None or n.scan is None or n.st is None:
        n.spin()
        if time.time() - t > 10: print("no data"); return
    why = n.safe(False)
    if why: print(json.dumps({"refused": why})); return
    res = {"battery_start": round(n.st.battery_voltage, 1)}
    res["turn"] = {"skipped": True} if SKIP_TURN else n.turn(math.pi)
    if "aborted" in res["turn"]: print(json.dumps(res, indent=1)); return
    t = time.time()
    while time.time() - t < 1.5: n.spin()
    hw = hall_width(n)
    if hw is None: res["refused"] = "could not see both walls"; print(json.dumps(res, indent=1)); return
    left, right = hw; W = left + right; c = (left - right) / 2   # hall centre is c to the robot's left
    best = None
    for frac in (0.5, 0.55, 0.6, 0.65, 0.7):
        p = plan(W, c, frac); og, wg, ok = simulate(p, W, c)
        if ok and (best is None or min(og, wg) > min(best[1], best[2])): best = (frac, og, wg, p)
    frac, og, wg, path = best
    res["hall"] = {"width_m": round(W, 2), "robot_offset_from_centre_m": round(-c, 2), "loop_frac": frac,
                   "sim_obstacle_gap_m": round(og, 2), "sim_wall_gap_m": round(wg, 2)}
    if og < MIN_GAP or wg < MIN_GAP:
        res["refused"] = "hall too narrow for the figure eight"; print(json.dumps(res, indent=1)); return
    x = y = 0.0; th0 = n.gyro_yaw; px, py, _ = n.pose(); idx = 0; trace = []; paused = None; t0 = time.time(); stopped = None
    try:
        while True:
            n.spin(0.05)
            ox, oy, _ = n.pose(); ds = math.hypot(ox - px, oy - py); px, py = ox, oy
            v_meas = n.odom.twist.twist.linear.x
            th = n.gyro_yaw - th0
            x += math.copysign(ds, v_meas) * math.cos(th); y += math.copysign(ds, v_meas) * math.sin(th)
            trace.append((round(time.time() - t0, 2), round(x, 3), round(y, 3), round(math.degrees(th), 1)))
            if time.time() - t0 > 200: stopped = "timeout"; break
            why = n.safe(False)
            if why: stopped = why; break
            if n.ahead() < 1.0:
                n.send(0.0, 0.0)
                paused = paused or time.time()
                if time.time() - paused > 10: stopped = "obstacle %.2f m ahead for 10 s" % n.ahead(); break
                continue
            paused = None
            while idx < len(path) - 1 and math.dist(path[idx], (x, y)) < LOOK: idx += 1
            if idx >= len(path) - 1 and math.dist(path[-1], (x, y)) < 0.2: break
            tx, ty = path[idx]
            alpha = wrap(math.atan2(ty - y, tx - x) - th)
            v = V_CURVE if abs(alpha) > 0.35 else V_STRAIGHT
            if abs(alpha) > 1.2: v = 0.0
            w = max(-0.6, min(0.6, 2 * max(v, 0.15) * math.sin(alpha) / LOOK))
            n.send(v, w)
    finally:
        n.stop()
    res["result"] = stopped or "completed"
    res["time_s"] = round(time.time() - t0, 1)
    res["path_progress_pct"] = round(100 * idx / (len(path) - 1))
    res["end_estimate_m"] = {"x": round(x, 2), "y": round(y, 2), "heading_deg": round(math.degrees(wrap(n.gyro_yaw - th0)), 1)}
    res["battery_end"] = round(n.st.battery_voltage, 1)
    print(json.dumps(res, indent=1))
    with open("/home/agilex/fig8_log.json", "w") as f:
        json.dump({"result": res, "planned": path, "trace": trace}, f)


main()
