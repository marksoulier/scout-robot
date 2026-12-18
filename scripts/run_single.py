"""Run single.SingleAvoid on the real Scout (ROS 2 Foxy). SWB middle = abort (RC mode)."""
import json, math, time
import rclpy
from hall_lib import T, wrap
import single

def main():
    rclpy.init(); n = T(); t = time.time()
    while time.time() - t < 3 or n.odom is None or n.scan is None or n.st is None:
        n.spin()
        if time.time() - t > 10: print("no data"); return
    if n.st.control_mode != 1: print(json.dumps({"refused": "not in CAN mode (SWB)"})); return
    av = single.SingleAvoid(); x = y = 0.0; th0 = n.gyro_yaw; px, py, _ = n.pose()
    t0 = time.time(); trace = []; why = None; estop_since = None; st = None
    try:
        while True:
            n.spin(0.05)
            ox, oy, _ = n.pose(); ds = math.hypot(ox - px, oy - py); px, py = ox, oy
            sgn = 1.0 if n.odom.twist.twist.linear.x >= 0 else -1.0
            th = n.gyro_yaw - th0; x += sgn * ds * math.cos(th); y += sgn * ds * math.sin(th)
            if n.st.control_mode != 1: why = "SWB / RC takeover"; break
            if time.time() - n.scan_t > 0.5: why = "scan stale"; break
            if time.time() - t0 > 60: why = "timeout"; break
            m = n.scan
            v, w, st, done = av.step(x, y, th, (m.angle_min, m.angle_increment, list(m.ranges)))
            trace.append((round(time.time() - t0, 2), round(x, 3), round(y, 3), round(math.degrees(th), 1), st))
            if st == "estop":
                estop_since = estop_since or time.time()
                if time.time() - estop_since > 5: why = "e-stop 5 s"; break
            else:
                estop_since = None
            if done: break
            n.send(v, w)
    finally:
        n.stop()
    res = {"result": why or st, "time_s": round(time.time() - t0, 1), "end_est": {"x": round(x, 2), "y": round(y, 2), "heading_deg": round(math.degrees(th), 1)},
           "decision": av.info, "states": sorted(set(s[-1] for s in trace), key=[s[-1] for s in trace].index)}
    print(json.dumps(res, indent=1))
    json.dump({"result": res, "trace": trace}, open("/home/agilex/single_log.json", "w"))

main()
