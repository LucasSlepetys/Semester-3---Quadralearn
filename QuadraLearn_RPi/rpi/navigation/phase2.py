"""Arena coverage and paper-goal pursuit. Only the operator or arrival ends navigation."""
from __future__ import annotations

import math

import numpy as np

from ..config import CAMERA_X_OFFSET_M
from ..contracts import NavState, OdomPose
from .phase2_final import MarkerTrack
from .phase2_map import ArenaFrame, Footprint, RouteMap, body, world, wrap
from .phase2_settings import Phase2Settings


class Phase2Planner:
    def __init__(self, config, settings=None, *, trot_full_forward_m_s=None):
        self.cfg = config
        self.p = settings or Phase2Settings()
        self.frame = ArenaFrame(self.p)
        self.routes = RouteMap(self.p)
        self.marker = MarkerTrack(self.p, config.entry_debounce_frames)
        self.full_forward = trot_full_forward_m_s
        self.full_yaw = (config.max_turn_rad_s*trot_full_forward_m_s/config.max_forward_m_s
                         if trot_full_forward_m_s and config.max_forward_m_s else 0.)
        self.mode = NavState.SEARCH
        self.scan_time = self.p.scan_s if config.scan_duration_s else 0.
        self.scan_to = None
        self.now = 0.
        self.goal = self.aim = self.arena = None
        self.blocked = False
        self.route_kind = self.phase = "SCANNING"
        self.reason = ""
        self.last = (0., 0.)
        self.next_route = 0.
        self.progress = None
        self.side = self.pivot_side = 0
        self.avoid_until = self.hold_to = 0.
        self.recovery_yaw = None

    def rescan(self):
        # A fresh sensor frame can resume an established map. No new start pose.
        self.last = (0., 0.)
        self.progress = self.aim = None
        self.next_route = 0.

    def report(self):
        goal = self.goal
        return dict(motion_phase=self.phase, reason=self.reason, phase2=True,
                    blocked_in_approach=self.blocked,
                    goal_active=bool(goal), goal_reached=self.mode == NavState.GOAL_REACHED,
                    goal_x_m=goal[0] if goal else None, goal_y_m=goal[1] if goal else None,
                    goal_dist_m=round(math.hypot(*goal), 3) if goal else None,
                    goal_yaw_deg=round(math.degrees(math.atan2(goal[1], goal[0])), 1) if goal else None,
                    goal_age_s=round(self.now-self.marker.stamp, 2) if self.marker.confirmed else None,
                    camera_gap_m=round(self.camera_gap, 4) if goal else None,
                    min_front_dist_m=self.fp.front if math.isfinite(self.fp.front) else None,
                    scan_time_remaining_s=round(max(0., (self.scan_to or 0.)-self.now), 2),
                    visited_cells=int(self.routes.seen.sum()), total_cells=len(self.routes.seen),
                    route=self.route_kind, turn_radius_m=round(self.fp.radius, 3),
                    r_hard_m=round(self.fp.hard, 3), turn_sign=self.side or None)

    @property
    def camera_gap(self):
        return math.hypot(self.goal[0]-CAMERA_X_OFFSET_M, self.goal[1])

    def _output(self, phase, reason, v=0., w=0.):
        if v:
            self.pivot_side = 0
        self.phase, self.reason = phase, reason
        self.last = float(v), float(w)
        if self.frame.origin is not None:
            self.arena = self.routes.overlay(self.fp, self.aim)
        return self.last

    def _progress(self, local):
        """Weak travel changes the route, never the task outcome."""
        now, window = self.now, self.p.progress_window_s
        if not self.last[0] or not window:
            self.progress = None
            return
        if self.progress is None:
            self.progress = now, local, self.camera_gap if self.goal else None
            return
        start, origin, gap = self.progress
        if now-start < window:
            return
        self.progress = None
        if math.hypot(local.x-origin.x, local.y-origin.y) >= .015:
            return
        if self.goal and gap is not None and self.camera_gap < gap-.015:
            return
        self.routes.target = self.aim = None
        self.next_route = 0.
        self.side = self.side or 1
        self.recovery_yaw = wrap(local.yaw + self.side*math.radians(42))
        self.avoid_until = now + 2.5

    def _direct(self):
        # Only real returns can block the path. The floor marker never becomes a hit.
        x, y = self.goal
        distance = math.hypot(x, y)
        if distance < 1.e-6:
            return True
        u, v = x/distance, y/distance
        px, py = self.fp.points.T
        along = px*u + py*v
        side = np.abs(py*u - px*v)
        return not np.any((along > 0) & (along < distance) & (side < self.fp.half))

    def _target(self):
        """A newly clear marker supersedes a detour on the same tick."""
        pose = self.fp.pose
        goal = world(pose, *self.goal) if self.goal else None
        if goal and not self.blocked:
            self.aim, self.route_kind = goal, "DIRECT"
            self.next_route = 0.
        elif self.now >= self.next_route or self.aim is None or (
                math.dist(self.aim, (pose.x,pose.y)) < .105):
            self.aim, self.route_kind = self.routes.route(self.fp, goal)
            self.next_route = self.now+.45
        if self.aim is None:
            return None
        x, y = body(pose, self.aim)
        return math.atan2(y, x)

    def _curve(self, error):
        v, w = self.cfg.max_forward_m_s, self.cfg.max_turn_rad_s
        if (abs(error) <= math.radians(4) or
                (self.route_kind == "DIRECT" and abs(self.goal[1]) < .05) or
                (self.route_kind == "SEARCH" and not self.cfg.enable_yaw_compensation
                 and abs(error) < math.radians(10))):
            return v, 0.
        if self.full_yaw:
            # ESP32 reserves one stride for both axes combined. Keep at least
            # half stride forward unless the user explicitly selected less.
            yaw = min(w, .5*self.full_yaw, abs(error)*1.05)
            v = min(v, self.full_forward*(1.-yaw/self.full_yaw))
        else:
            yaw = min(w, abs(error))
        return v, math.copysign(yaw, error)

    def _pivot(self, sign, reason):
        if self.last[0]:
            self.hold_to = self.now+.45
        if self.now < self.hold_to:
            return self._output("SETTLING", "Landing before turning")
        # Once the shorter turn is blocked, commit to the other way around.
        sign = self.pivot_side or sign
        for direction in (sign, -sign):
            w = direction*self.cfg.max_turn_rad_s
            if self.fp.clear(0., w):
                self.pivot_side = self.side = direction
                return self._output("PIVOTING", reason, w=w)
            if (direction == sign and self.pivot_side and self.recovery_yaw is None
                    and self.fp.clear(self.cfg.max_forward_m_s, 0.)):
                # Do not oscillate between two blocked pivot directions.
                # Take the available exit and plan again from the new position.
                self.routes.target = self.aim = None
                self.next_route = 0.
                return self._output("DRIVING", "Taking the open exit", self.cfg.max_forward_m_s)
        self.next_route = 0.
        self.aim = self.routes.target = None
        return self._output("RECHECK", "No room to move yet. Checking the next sweep")

    def _drive(self, error):
        fp, now = self.fp, self.now
        sign = self.side if self.side and now < self.avoid_until else (1 if error >= 0 else -1)
        if abs(error) > math.radians(155) and self.side:
            sign = self.side
        direct = self.route_kind == "DIRECT"
        # Steer to a reachable patch on the move. Very tight changes of
        # heading need a pivot because the minimum trot curve has a radius.
        if direct:
            reason = ("Approaching paper using camera" if self.marker.live
                      else "Paper out of view. Following last sighting with odometry")
        elif self.route_kind == "DETOUR":
            reason = "Going around obstacle toward marker"
        else:
            reason = "Exploring the next area"
        if abs(error) <= math.radians(68 if not direct else 54):
            v, w = self._curve(error)
            if fp.clear(v, w, previous_speed=self.last[0]):
                if now >= self.avoid_until:
                    self.side = 0
                return self._output("DRIVING", reason, v, w)
            # When the requested track is obstructed, try a tighter arc before
            # asking the feet to land. Keep the chosen side through the bypass.
            for direction in (sign, -sign):
                v, w = self._curve(direction*math.pi/2)
                if fp.clear(v, w, previous_speed=self.last[0]):
                    self.side = direction
                    self.avoid_until = now+1.4
                    self.next_route = 0.
                    return self._output("DRIVING", "Curving around obstruction", v, w)
        # A plate alongside the hip can trap a pivot even though there is
        # room to finish passing it. Clear the side before turning back.
        if not direct and len(fp.points):
            gap = np.hypot(*fp.points.T)
            k = gap.argmin()
            if gap[k] < math.hypot(fp.nose, fp.width):
                # Angle away from the nearer side, accounting for the rear foot.
                v, w = self._curve(-math.copysign(math.pi/2, fp.points[k, 1]))
                if fp.clear(v, w, previous_speed=self.last[0]):
                    self.next_route = 0.
                    return self._output("DRIVING", "Clearing the side before turning", v, w)
        if abs(error) < math.radians(18):
            self.aim = self.routes.target = None
            self.next_route = 0.
            self.avoid_until = now+1.5
        return self._pivot(sign, "Turning toward marker" if direct else "Turning toward next opening")

    def _body_only(self, cloud, obs):
        """Keep the original scan-free, single-frame API for bench callers only."""
        self.mode = NavState.APPROACH
        self.goal = obs.x, obs.y
        origin = OdomPose(0.,0.,0.,0.,0.,0.,self.now)
        self.fp = Footprint(cloud, self.cfg, self.p, origin, self.now)
        x, y = cloud.xy.T
        corridor = (x > self.cfg.min_front_x_m) & (abs(y) <= self.fp.half)
        self.fp.front = float(x[corridor].min(initial=math.inf))
        self.fp.hard = self.cfg.front_edge_offset_m + self.cfg.hard_stop_m
        if not -.05 <= self.now-obs.timestamp <= .65:
            return self._output("WAITING FOR SENSORS", "Waiting for a camera frame")
        self.blocked = self.fp.front <= self.fp.hard
        if self.camera_gap <= self.p.goal_radius_m:
            self.mode = NavState.GOAL_REACHED
            return self._output("DRIVING", "Paper within camera radius")
        if self.blocked or abs(math.atan2(obs.y,obs.x)) > .14:
            return self._output("DRIVING", "Waiting for clear forward path")
        return self._output("DRIVING", "Direct camera approach", self.cfg.max_forward_m_s)

    def step(self, cloud, odom, observation, now):
        self.now = now
        self.blocked = False
        if odom is None:
            if (self.frame.origin is None and not self.scan_time and
                    self.cfg.entry_debounce_frames == 1 and observation and observation.detected):
                return self._body_only(cloud, observation)
            return self._output("WAITING FOR SENSORS", "Waiting for odometry")
        local, pose = self.frame.update(odom, cloud, now)
        self.fp = Footprint(cloud, self.cfg, self.p, pose, now)
        self.routes.observe(self.fp)
        old = self.goal
        self.goal = self.marker.update(local, observation, now)
        if bool(self.goal) != bool(old):
            self.aim = self.routes.target = self.recovery_yaw = None
            self.progress = None
            self.pivot_side = self.side = self.next_route = self.avoid_until = 0
        self.mode = NavState.APPROACH if self.goal else NavState.SEARCH
        self.blocked = bool(self.goal and not self._direct())
        if self.scan_to is None:
            self.scan_to = now+self.scan_time
        if now < self.scan_to:
            return self._output("SCANNING", "Checking the initial Luna sweep and tape")
        if self.goal and self.camera_gap <= self.p.goal_radius_m+1.e-8:
            self.mode = NavState.GOAL_REACHED
            self.aim = None
            return self._output("ARRIVED", "Paper within camera radius")
        self._progress(local)
        if self.recovery_yaw is not None:
            if now < self.avoid_until and abs(wrap(self.recovery_yaw-local.yaw)) > .15:
                result = self._pivot(self.side, "Changing heading after little measured travel")
                if self.phase != "RECHECK":
                    self.phase = "RECOVERING"
                    self.reason = "Little measured travel. Trying a different heading"
                return result
            self.recovery_yaw = None
        error = self._target()
        if error is None:
            # Keep looking for an exit. Temporary map blockage is never arrival.
            return self._pivot(self.side or 1, "Looking for an open direction")
        return self._drive(error)
