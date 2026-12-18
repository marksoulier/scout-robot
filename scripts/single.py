"""Single-obstacle hall test for the real Scout (camera-only): cruise, detect, sidestep, pass, stop at GOAL_X.
Frame: start pose = origin, +x down the hall. Pose from wheel distance + gyro heading.
Scan in robot frame (camera CAM_X ahead of base centre). Live front e-stop on every tick."""
import math

import numpy as np

HALF_L, HALF_W = 0.462, 0.35
CAM_X = 0.25
GOAL_X = 4.0
V_CRUISE, V_SHIFT = 0.20, 0.15
DETECT = 2.2               # react to anything in the path within this distance of the bumper
OBS_MARGIN, WALL_MARGIN = 0.20, 0.20
MIN_GAP = 0.12            # required clearance each side when centred in the gap
OBS_R_MIN = 0.15          # camera sees only a sliver of the front face: assume at least this radius
MAX_ANGLE = math.radians(30)
ESTOP = 0.30               # stop if anything within this distance in front of the bumper (live scan)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_xy(amin, ainc, ranges, rmax=6.0):
    r = np.asarray(ranges, float); a = amin + ainc * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.3) & (r < rmax)
    return CAM_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), a[ok]


class SingleAvoid:
    def __init__(self):
        self.state = "cruise"; self.line = 0.0; self.obs_x = None; self.info = {}

    def step(self, x, y, th, scan):
        """scan = (amin, ainc, ranges) latest. Returns (v, w, state, done)."""
        f, l, a = scan_xy(*scan)
        # live e-stop: anything right in front of the bumper
        if np.any((f > HALF_L - 0.05) & (f < HALF_L + ESTOP) & (np.abs(l) < HALF_W + 0.05)):
            return 0.0, 0.0, "estop", False
        if x >= GOAL_X:
            self.state = "done"; return 0.0, 0.0, "done", True
        if self.state == "cruise":
            c, s = math.cos(th), math.sin(th)
            # points in the swept corridor of the current lane, in hall frame
            hx, hy = x + f * c - l * s, y + f * s + l * c
            inpath = (f > HALF_L) & (f < HALF_L + DETECT) & (np.abs(hy - self.line) < HALF_W + OBS_MARGIN) & (np.abs(a) < math.radians(30))
            if inpath.sum() >= 4:
                ox, oy = hx[inpath], hy[inpath]
                side = (np.abs(a) > math.radians(25)) & (f > 0.8)
                wl = np.median(hy[side & (l > 0)]) if np.sum(side & (l > 0)) > 5 else None
                wr = np.median(hy[side & (l < 0)]) if np.sum(side & (l < 0)) > 5 else None
                lo, hi = float(oy.min()), float(oy.max())
                yc, R = (lo + hi) / 2, max(OBS_R_MIN, (hi - lo) / 2)
                lo, hi = yc - R, yc + R
                cands = []                          # (spare each side, line in the middle of the gap)
                if wl is not None and (wl - hi - 2 * HALF_W) / 2 >= MIN_GAP:
                    cands.append(((wl - hi - 2 * HALF_W) / 2, (hi + wl) / 2))
                if wr is not None and (lo - wr - 2 * HALF_W) / 2 >= MIN_GAP:
                    cands.append(((lo - wr - 2 * HALF_W) / 2, (lo + wr) / 2))
                self.info = {"obs_near_x": round(float(ox.min()), 2), "obs_y": (round(lo, 2), round(hi, 2)),
                             "wall_l": None if wl is None else round(float(wl), 2), "wall_r": None if wr is None else round(float(wr), 2)}
                if not cands:
                    self.state = "nogap"; return 0.0, 0.0, "nogap", True
                spare, self.line = max(cands); self.obs_x = float(ox.min())
                self.info.update(line=round(self.line, 2), spare_each_side=round(spare, 2)); self.state = "shift"
        if self.state == "shift" and abs(y - self.line) < 0.04 and abs(wrap(th)) < math.radians(4):
            self.state = "pass"
        # follow the current lane line: heading toward a point ahead on it, limited angle
        ahead = 0.6
        desired = max(-MAX_ANGLE, min(MAX_ANGLE, math.atan2(self.line - y, ahead)))
        err = wrap(desired - th)
        w = max(-0.5, min(0.5, 2.0 * err))
        v = V_SHIFT if self.state == "shift" else V_CRUISE
        if self.state == "shift" and self.obs_x is not None and x + HALF_L > self.obs_x - 0.5 and abs(y - self.line) > 0.04:
            v = 0.05                                 # not settled on the line yet: creep while it converges
        return v, w, self.state, False
