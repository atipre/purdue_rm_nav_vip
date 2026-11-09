"""Independent pose-based stop diagnostic, not an action-acknowledgment proxy."""
import math


class StopObservation:
    def __init__(self, start_sim, start_wall, linear_threshold=.02, angular_threshold=.03, hold=.3):
        self.start_sim, self.start_wall = start_sim, start_wall
        self.linear_threshold, self.angular_threshold, self.hold = linear_threshold, angular_threshold, hold
        self.previous = None; self.quiet_since = None; self.confirmed = False
        self.latency_sim = self.latency_wall = None

    def add(self, stamp, x, y, yaw, wall):
        if not all(math.isfinite(v) for v in (stamp, x, y, yaw, wall)): return
        if stamp < self.start_sim: return
        if self.previous is not None:
            t, px, py, angle = self.previous
            if stamp <= t: return
            dt = stamp-t
            quiet = dt <= .2 and math.hypot(x-px, y-py)/dt <= self.linear_threshold and \
                abs(math.atan2(math.sin(yaw-angle), math.cos(yaw-angle)))/dt <= self.angular_threshold
            if quiet:
                if self.quiet_since is None: self.quiet_since = t
                if stamp-self.quiet_since >= self.hold:
                    self.confirmed = True
                    self.latency_sim = max(0., self.quiet_since-self.start_sim)
                    self.latency_wall = max(0., wall-self.start_wall)
            else:
                self.quiet_since = None; self.confirmed = False
        self.previous = (stamp, x, y, yaw)

    def result(self):
        return dict(stop_confirmed=self.confirmed,
                    stop_latency_simulation_seconds=self.latency_sim if self.confirmed else None,
                    stop_confirmation_wall_seconds=self.latency_wall if self.confirmed else None,
                    stop_method='Ground-truth pose differences; <=0.02 m/s and <=0.03 rad/s held 0.3 sim s; proposed diagnostic')
