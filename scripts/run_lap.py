"""Run lap.Lap (full circuit, camera-only) on the real Scout (ROS 2 Foxy). SWB middle = abort (RC mode).
Waits for people indefinitely; aborts on SWB, stale scan, or 10 min. Progress: ~/lap_live.txt, log: ~/lap_log.json."""
import json, math, sys, time
import rclpy
from hall_lib import T
import lap

def main():
    rclpy.init(); n = T(); t = time.time()
    while time.time() - t < 3 or n.odom is None or n.scan is None or n.st is None:
        n.spin()
        if time.time() - t > 10: print("no data"); return
    if n.st.control_mode != 1: print(json.dumps({"refused": "not in CAN mode (SWB)"})); return
    a = [float(v) for v in sys.argv[1:4]]          # optional resume pose: x y yaw_deg (twin frame)
    L = lap.Lap(start=(a[0], a[1]), yaw=math.radians(a[2]), wall_heading=False) if a else lap.Lap(wall_heading=False); px, py, _ = n.pose(); g_prev = n.gyro_yaw; t_prev = time.time()
    t0 = time.time(); trace = []; why = None; st = None; live_t = 0
    try:
        while True:
            while time.time() - t_prev < 0.05:          # fixed 20 Hz control, like the twin
                n.spin(0.01)
            now = time.time(); dt = now - t_prev; t_prev = now
            ox, oy, _ = n.pose(); ds = math.hypot(ox - px, oy - py); px, py = ox, oy
            sgn = 1.0 if n.odom.twist.twist.linear.x >= 0 else -1.0
            g = n.gyro_yaw; wz = (g - g_prev) / dt; g_prev = g
            if n.st.control_mode != 1: why = "SWB / RC takeover"; break
            if now - n.scan_t > 0.5: why = "scan stale"; break
            if now - t0 > 600: why = "timeout 10 min"; break
            m = n.scan
            v, w, st, done = L.step(sgn * ds / dt, wz, (m.angle_min, m.angle_increment, list(m.ranges)), dt)
            trace.append((round(now - t0, 2), round(L.x, 3), round(L.y, 3), round(math.degrees(L.th), 1), L.seg, st))
            if now - live_t > 2:
                live_t = now
                open("/home/agilex/lap_live.txt", "w").write(f"{now - t0:.0f}s {st} leg {L.seg} est ({L.x:.2f},{L.y:.2f}) hdg {math.degrees(L.th):.0f}\n")
            if done: break
            n.send(v, w)
    finally:
        n.stop()
    res = {"result": why or st, "time_s": round(time.time() - t0, 1), "legs_done": L.seg,
           "end_est": {"x": round(L.x, 2), "y": round(L.y, 2), "heading_deg": round(math.degrees(L.th), 1)}, "events": L.log}
    print(json.dumps(res, indent=1, default=float))
    json.dump({"result": res, "trace": trace}, open("/home/agilex/lap_log.json", "w"), default=float)

main()
