"""Full-circuit lap for the real Scout (camera-only), ported from scout-lab-loop c005 (pure pursuit +
wall compass) to a +-40 deg, 6 m depth fan and walking speed.

Pose: wheel distance + gyro heading (start = twin cp_0 (5, 0) facing +y). Route: twin checkpoints,
counter-clockwise, all left turns. Per leg: follow the leg line; correct the lateral estimate from the
two corridor walls seen in the fan; turn on the spot at each corner (gyro). Anything in the lane ahead:
stop and wait (people walk on); if it stays put WAIT_SIDESTEP s, shift the line into the larger gap
beside it, hold that line until the body is past, then return to the centreline.
Live front e-stop every tick."""
import math

import numpy as np

HALF_L, HALF_W = 0.462, 0.35
CAM_X = 0.25
ROUTE = [(5.0, 0.0), (5.0, 11.75), (-5.0, 11.75), (-5.0, -12.0), (4.7, -12.0), (4.7, -9.0), (5.0, 0.0)]
V_CRUISE, V_SLOW = 0.30, 0.15
W_TURN = 0.45
STOP_AT = 1.0             # stop for anything in the lane within this distance of the bumper
SLOW_AT = 2.2             # slow down for anything in the lane within this distance
ESTOP = 0.15              # live stop: anything this close in front of the bumper, within the body width
WAIT_SIDESTEP = 3.0       # s blocked by something that does not move before trying to go round it
LANE = HALF_W + 0.08      # half width of the lane that must be free
MAX_SHIFT = 0.80          # max lane offset from the leg line
CORR_HALF = 0.75          # max lane offset from the corridor centreline (2.4 m corridor)
OBS_R_MIN = 0.15
MAX_ANGLE = math.radians(25)
CORR_W = (2.0, 2.9)
INIT_T = 1.0              # s standing still at the start for each of the two alignment steps
CORNER_EARLY = 1.3       # blocked this close to a corner: turn there       # accepted corridor width when both walls are seen


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_xy(amin, ainc, ranges, rmax=6.0):
    r = np.asarray(ranges, float); a = amin + ainc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.3) & (r < rmax)
    return CAM_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), a[ok]


class Lap:
    def __init__(self, start=ROUTE[0], yaw=math.pi / 2, wall_heading=True):
        self.use_wall_heading = wall_heading      # off on the robot: real walls are cluttered, the gyro is good
        self.x, self.y, self.th = start[0], start[1], yaw
        self.seg = 0; self.state = "init"; self.init_h = []; self.t0 = 0.0; self.offset = 0.0; self.pass_s = None
        self.blocked_t = 0.0; self.block_s = None; self.t = 0.0; self.log = []
        self.n_lat = 0; self.estop_t = 0.0

    # -- geometry of the current leg --
    def leg(self):
        (ax, ay), (bx, by) = ROUTE[self.seg], ROUTE[self.seg + 1]
        L = math.hypot(bx - ax, by - ay); ux, uy = (bx - ax) / L, (by - ay) / L
        s = (self.x - ax) * ux + (self.y - ay) * uy          # along
        e = -(self.x - ax) * uy + (self.y - ay) * ux         # left of the line (+)
        return L, ux, uy, s, e, math.atan2(uy, ux)

    def centre_e(self, ux, uy):
        """Lateral position of the corridor centreline (x = +-5 or y = +-12) relative to the leg line."""
        ax, ay = ROUTE[self.seg]
        if abs(ux) < 0.1:
            px, py = (5.0 if self.x > 0 else -5.0), self.y
        else:
            px, py = self.x, (12.0 if self.y > 0 else -12.0)
        return -(px - ax) * uy + (py - ay) * ux

    def odom(self, v, wz, dt):
        self.th = wrap(self.th + wz * dt)
        self.x += v * math.cos(self.th) * dt; self.y += v * math.sin(self.th) * dt

    def next_leg(self, why=None):
        if why:
            self.log.append(dict(t=round(self.t, 1), ev=why, seg=self.seg))
        self.seg += 1; self.offset = 0.0; self.pass_s = None; self.blocked_t = 0.0; self.block_s = None
        if self.seg >= len(ROUTE) - 1:
            return 0.0, 0.0, "done", True
        self.state = "turn"
        return 0.0, 0.0, "turn", False

    def wall_heading(self, f, l, hdg):
        """Heading error from the side walls' direction in the fan (walls run along the leg)."""
        c, s = math.cos(hdg), -math.sin(hdg)   # rotate robot frame into the leg frame (by -hdg)
        fa, la = f * c - l * s, f * s + l * c
        m = (fa > 0.8) & (fa < 3.5)
        best = None                                          # (residual, angle): straightest wall wins
        for side in (la > 0.7, la < -0.7):
            k = m & side
            if k.sum() >= 8 and np.ptp(fa[k]) > 1.0:
                slope, icpt = np.polyfit(fa[k], la[k], 1)
                res = float(np.std(la[k] - (slope * fa[k] + icpt)))
                if res < 0.015 and abs(slope) < 0.2 and (best is None or res < best[0]):
                    best = (res, math.atan(slope))
        return None if best is None else best[1]

    def walls(self, f, l, hdg):
        """Lateral offset of the robot from the corridor centre, from wall points seen at |a| > 20 deg.
        Points rotated into the leg frame; left wall = +, right wall = -. None unless both seen."""
        c, s = math.cos(hdg), -math.sin(hdg)   # rotate robot frame into the leg frame (by -hdg)
        fa, la = f * c - l * s, f * s + l * c                # leg-aligned robot frame
        m = (fa > 0.6) & (fa < 3.5)
        L, R = la[m & (la > 0.7)], la[m & (la < -0.7)]
        if len(L) < 4 or len(R) < 4:
            return None
        dl, dr = float(np.median(L)), float(-np.median(R))
        if not (CORR_W[0] < dl + dr < CORR_W[1]):
            return None
        return (dl - dr) / 2, dl, dr                         # >0: centre is to the left

    def step(self, v_meas, gyro_z, scan, dt):
        """scan = (amin, ainc, ranges). Returns (v, w, state, done)."""
        self.t += dt
        self.odom(v_meas, gyro_z, dt)
        if self.seg >= len(ROUTE) - 1:
            return 0.0, 0.0, "done", True
        f, l, a = scan_xy(*scan)
        if self.state == "init":                             # stand still 1 s: heading + offset from the walls
            hc = self.wall_heading(f, l, 0.0) if self.use_wall_heading else None
            if hc is not None:
                self.init_h.append(hc)
            if self.t >= INIT_T:
                if len(self.init_h) >= 5:
                    self.th = wrap(self.th - float(np.median(self.init_h)))
                    self.init_x = 0
                self.state = "init2"; self.t0 = self.t; self.init_h = []
            return 0.0, 0.0, "init", False
        if self.state == "init2":                            # then the lateral offset, now that heading is right
            L, ux, uy, s, e, hdg = self.leg()
            wl = self.walls(f, l, wrap(hdg - self.th))
            if wl is not None:
                self.init_h.append(self.centre_e(ux, uy) - wl[0])
            if self.t - self.t0 >= INIT_T:
                if len(self.init_h) >= 5:
                    de = float(np.median(self.init_h))
                    self.x += de * -uy; self.y += de * ux
                self.log.append(dict(ev="init", th=round(math.degrees(self.th), 1), x=round(self.x, 2), y=round(self.y, 2)))
                self.state = "follow"
            return 0.0, 0.0, "init", False
        L, ux, uy, s, e, hdg = self.leg()
        rel = wrap(hdg - self.th)                            # leg direction in robot frame

        if self.state == "turn":
            if abs(rel) < math.radians(3):
                self.state = "follow"
                return 0.0, 0.0, "turn", False
            return 0.0, float(np.clip(1.5 * rel, -W_TURN, W_TURN)) if abs(rel) > 0.25 else float(np.clip(1.5 * rel, -0.25, 0.25)), "turn", False

        # live e-stop; near a corner, turn now instead; if stuck misaligned, rotate back to the leg heading
        if np.any((f > HALF_L - 0.05) & (f < HALF_L + ESTOP) & (np.abs(l) < HALF_W + 0.02)):
            if L - s < CORNER_EARLY:
                return self.next_leg("early-corner-estop")
            self.estop_t += dt
            if self.estop_t > 1.5 and abs(rel) > math.radians(2):
                return 0.0, float(np.clip(1.5 * rel, -0.25, 0.25)), "estop-realign", False
            return 0.0, 0.0, "estop", False
        self.estop_t = 0.0

        # lateral correction from the two walls (only when roughly aligned and centred on the leg)
        if self.use_wall_heading and abs(rel) < math.radians(12) and s > 0.5:
            hc = self.wall_heading(f, l, rel)
            if hc is not None:
                self.th = wrap(self.th - 0.4 * dt * hc)   # walls appear at (th_est - th_true)
        if abs(rel) < math.radians(12) and self.offset == 0.0 and s > 0.5 and abs(ux) < 0.1:
            wl = self.walls(f, l, rel)
            if wl is not None:
                self.n_lat += 1
                # centre is wl[0] to the left of the robot, i.e. the robot sits at e_true = -wl[0]
                k = 1.0 * dt                        # 1/s: same as 0.05 per tick at 20 Hz
                de = self.centre_e(ux, uy) - wl[0] - e
                self.x += k * de * -uy; self.y += k * de * ux
                L, ux, uy, s, e, hdg = self.leg()

        # corner
        if s >= L - 0.02:
            return self.next_leg()

        # lanes: straight strips along the leg, offset from the leg line, in the leg frame
        c_, s_ = math.cos(rel), -math.sin(rel)
        fa, la = f * c_ - l * s_, f * s_ + l * c_
        to_go = L - s

        def free(o):
            inl = (fa > HALF_L - 0.1) & (np.abs(la - (o - e)) < LANE)
            d = float(fa[inl].min()) - HALF_L if inl.any() else 9.0
            return 9.0 if d > to_go + 0.3 else d          # things past the corner are not in the way

        # back to the centre lane once past whatever we went round (and the centre lane is clear)
        if self.offset != 0.0 and self.pass_s is not None and s > self.pass_s and free(0.0) > SLOW_AT:
            self.offset = 0.0; self.pass_s = None
        ahead = free(self.offset)

        if ahead < STOP_AT:
            if self.block_s is None or abs(self.block_s - (s + ahead)) > 0.3:
                self.block_s = s + ahead; self.blocked_t = 0.0  # new or moving blocker: wait afresh
            self.blocked_t += dt
            if self.blocked_t > WAIT_SIDESTEP:
                ce = self.centre_e(ux, uy)
                cands = [o for o in np.arange(-MAX_SHIFT, MAX_SHIFT + 1e-6, 0.05) if abs(o - ce) <= CORR_HALF]
                good = [o for o in cands if free(o) > STOP_AT + 0.8]
                if good:
                    o = min(good, key=lambda o: (abs(o - self.offset), abs(o)))
                    self.offset = float(o); self.pass_s = s + ahead + HALF_L + 2 * OBS_R_MIN + 0.5
                    self.blocked_t = 0.0; self.block_s = None
                    self.log.append(dict(t=round(self.t, 1), ev="lane", seg=self.seg, offset=round(self.offset, 2)))
                    ahead = free(self.offset)
            if ahead < STOP_AT:
                if to_go < CORNER_EARLY and self.blocked_t > 1.0:
                    return self.next_leg("early-corner")
                return 0.0, 0.0, "wait", False
        self.blocked_t = 0.0; self.block_s = None

        # follow the (offset) line
        err = self.offset - e                                 # >0: line is to the left
        want = float(np.clip(math.atan2(err, 0.7), -MAX_ANGLE, MAX_ANGLE))
        herr = wrap(rel + want)
        w = float(np.clip(2.0 * herr, -0.5, 0.5))
        v = V_CRUISE
        if ahead < SLOW_AT or to_go < 0.8 or abs(err) > 0.15:
            v = V_SLOW
        v *= max(0.0, math.cos(herr)) ** 2
        return v, w, "follow", False
