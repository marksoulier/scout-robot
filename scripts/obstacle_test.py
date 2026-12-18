"""Hall movement test for the real Scout: 3 m out, 180 deg turn, 3 m back.
Safety: stop on obstacle <1.0 m in +-20 deg, stale scan (>0.5 s), RC takeover (mode!=1), timeouts."""
import math, time, json, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from scout_msgs.msg import ScoutStatus

V, W, DIST, STOP_R, CONE = 0.30, 0.40, 4.0, 1.0, 20.0
ACC = 0.3  # m/s^2


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class T(Node):
    def __init__(s):
        super().__init__("hall_test")
        s.pub = s.create_publisher(Twist, "/cmd_vel", 10)
        s.odom = s.scan = s.st = None
        s.scan_t = 0.0
        s.gyro_yaw = 0.0
        s.imu_t = None
        s.log = []
        s.create_subscription(Odometry, "/odom", lambda m: setattr(s, "odom", m), 10)
        s.create_subscription(ScoutStatus, "/scout_status", lambda m: setattr(s, "st", m), 10)
        s.create_subscription(LaserScan, "/scan", s.on_scan, Q)
        s.create_subscription(Imu, "/camera/imu", s.on_imu, Q)

    def on_scan(s, m):
        s.scan, s.scan_t = m, time.time()

    def on_imu(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if s.imu_t is not None and 0 < t - s.imu_t < 0.1:
            s.gyro_yaw += -m.angular_velocity.y * (t - s.imu_t)  # optical frame: y down -> yaw = -wy
        s.imu_t = t

    def ahead(s):
        m = s.scan
        best = float("inf")
        for i, r in enumerate(m.ranges):
            a = math.degrees(m.angle_min + i * m.angle_increment)
            if abs(a) <= CONE and m.range_min <= r <= m.range_max:
                best = min(best, r)
        return best

    def spin(s, dt=0.05):
        rclpy.spin_once(s, timeout_sec=dt)

    def send(s, v, w):
        m = Twist(); m.linear.x = v; m.angular.z = w; s.pub.publish(m)

    def stop(s, n=10):
        for _ in range(n):
            s.send(0.0, 0.0); s.spin(0.05)

    def safe(s, forward):
        if s.st is None or s.st.control_mode != 1:
            return "RC takeover / not in CAN mode"
        if time.time() - s.scan_t > 0.5:
            return "scan stale"
        if forward and s.ahead() < STOP_R:
            return "obstacle %.2f m ahead" % s.ahead()
        return None

    def pose(s):
        p = s.odom.pose.pose
        return p.position.x, p.position.y, yaw_of(p.orientation)

    def straight(s, name):
        x0, y0, th0 = s.pose(); g0 = s.gyro_yaw; v = 0.0; t0 = time.time()
        while True:
            s.spin(0.05)
            x, y, th = s.pose(); d = math.hypot(x - x0, y - y0)
            why = s.safe(True)
            if why:
                v_at = round(s.odom.twist.twist.linear.x, 2); s.stop(20)
                x, y, th = s.pose()
                return {"leg": name, "aborted": why, "speed_when_triggered": v_at,
                        "dist_travelled": round(math.hypot(x - x0, y - y0), 3),
                        "gap_after_stop_m": round(s.ahead(), 2),
                        "coast_after_trigger_m": round(math.hypot(x - x0, y - y0) - d, 3)}
            if d >= DIST or time.time() - t0 > DIST / V + 8:
                break
            remain = DIST - d
            v = min(V, v + ACC * 0.05, math.sqrt(2 * ACC * max(remain, 0.0)) + 0.05)
            err = s.gyro_yaw - g0
            s.send(v, max(-0.3, min(0.3, -2.0 * err)))
            s.log.append((round(time.time() - t0, 2), name, round(d, 3), round(s.ahead(), 2), s.odom.twist.twist.linear.x))
        s.stop()
        x, y, th = s.pose()
        return {"leg": name, "dist": round(math.hypot(x - x0, y - y0), 3), "time": round(time.time() - t0, 1),
                "odom_heading_change_deg": round(math.degrees(wrap(th - th0)), 2),
                "gyro_heading_change_deg": round(math.degrees(s.gyro_yaw - g0), 2),
                "lateral_drift_odom_m": round(-(x - x0) * math.sin(th0) + (y - y0) * math.cos(th0), 3)}

    def turn(s, ang):
        _, _, th0 = s.pose(); g0 = s.gyro_yaw; t0 = time.time(); acc = 0.0; prev = th0
        while abs(acc) < abs(ang) - math.radians(2):
            s.spin(0.05)
            why = s.safe(False)
            if why: s.stop(); return {"leg": "turn", "aborted": why}
            if time.time() - t0 > abs(ang) / W + 8: break
            _, _, th = s.pose(); prev = th
            acc = s.gyro_yaw - g0
            rem = abs(ang) - abs(acc)
            s.send(0.0, math.copysign(max(0.15, min(W, rem)), ang))
        s.stop()
        return {"leg": "turn", "time": round(time.time() - t0, 1),
                "odom_turn_deg": round(math.degrees(wrap(s.pose()[2] - th0)) % 360, 1),
                "gyro_turn_deg": round(math.degrees(s.gyro_yaw - g0), 1)}


def main():
    rclpy.init(); n = T(); t = time.time()
    while time.time() - t < 3 or n.odom is None or n.scan is None or n.st is None:
        n.spin()
        if time.time() - t > 10: print("no data"); return
    res = {"start": {"battery": round(n.st.battery_voltage, 1), "ahead_m": round(n.ahead(), 2)}}
    why = n.safe(True)
    if why: print(json.dumps({"refused": why})); return
    x0, y0, _ = n.pose(); legs = []
    try:
        for step in (lambda: n.straight("out"),):
            r = step(); legs.append(r)
            if "aborted" in r: break
            n.stop(6)
    finally:
        n.stop()
    x, y, _ = n.pose()
    res["legs"] = legs
    res["return_error_odom_m"] = round(math.hypot(x - x0, y - y0), 3)
    res["battery_end"] = round(n.st.battery_voltage, 1)
    print(json.dumps(res, indent=1))
    with open("/home/agilex/obstacle_test_log.json", "w") as f:
        json.dump({"result": res, "trace": n.log}, f)


main()
