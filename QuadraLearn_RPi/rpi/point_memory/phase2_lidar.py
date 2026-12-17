"""Streaming Phase 2 TF-Luna map. Coordinates are metres in the current body frame."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..navigation.phase2_settings import Phase2Settings

# Pan axis in the ESP32 ROBOT_LUNA_SETTINGS frame, not the robot centre.
_PAN_X, _PAN_Y = 0.2035, -0.0054
_REVERSAL = math.radians(5)  # Ignore small changes of direction at the servo stops.
_MAX_BATCH_GAP = 0.55        # ESP32 buffers up to 0.5 s of returns.


@dataclass(eq=False)
class _Hit:
    x: float
    y: float
    stamp: float
    seen: int                  # Last pass to vote for this location
    votes: int = 1
    missed: int = -1           # Last pass to charge a miss
    misses: int = 0
    face: int = 0
    slot: int = 0
    corner: tuple[int, int] | None = None  # End of one face and start of the next


def _fit(run, settings, *, check_span=True):
    """Orthogonal least squares, including vertical lines. Keep measured extents."""
    n = len(run)
    cx = sum(h.x for h in run) / n
    cy = sum(h.y for h in run) / n
    xx = xy = yy = 0.0
    for h in run:
        x, y = h.x - cx, h.y - cy
        xx += x*x
        xy += x*y
        yy += y*y
    angle = 0.5 * math.atan2(2*xy, xx-yy)
    u, v = math.cos(angle), math.sin(angle)
    projected = []
    lo, hi = math.inf, -math.inf
    for h in run:
        x, y = h.x-cx, h.y-cy
        if abs(x*v - y*u) > settings.lidar_line_error_m:
            return None
        t = x*u + y*v
        lo, hi = min(lo, t), max(hi, t)
        projected.append((cx + t*u, cy + t*v))
    if check_span and hi-lo < settings.lidar_line_span_m:
        return None
    return projected


class Phase2Lidar:
    """One bounded set of candidates and confirmed returns, never a second map."""

    def __init__(self, config, settings=None):
        self.cfg = config
        self.p = settings or Phase2Settings()
        self.hits: list[_Hit] = []
        self.run: list[_Hit] = []
        self._face = 0
        self._pass = 0
        self._pan = None
        self._extreme = 0.0
        self._direction = 0
        self._stamp = -math.inf

    def shift(self, dx, dy, yaw):
        """Apply the same inverse pose delta as the camera and goal memory."""
        c, s = math.cos(yaw), math.sin(yaw)
        for h in self.hits:
            x, y = h.x-dx, h.y-dy
            h.x, h.y = c*x+s*y, -s*x+c*y

    def _advance_pan(self, pan):
        """Return only the arc actually covered by consecutive live pan reports."""
        old = self._pan
        if pan is None or not pan[2] or not math.isfinite(pan[1]):
            self._pan = None
            self.run.clear()
            return None
        stamp, angle, _ = pan
        if old is not None and stamp <= old[0]:
            return None
        self._pan = pan
        if old is None:
            self._direction = 0
            self._extreme = angle
            return None
        if not self._direction:
            if abs(angle-self._extreme) >= _REVERSAL:
                self._direction = 1 if angle > self._extreme else -1
                self._extreme = angle
        elif (angle-self._extreme)*self._direction < -_REVERSAL:
            self._pass += 1
            self._direction *= -1
            self._extreme = angle
            self.run.clear()
        elif (angle-self._extreme)*self._direction > 0:
            self._extreme = angle
        if stamp-old[0] > _MAX_BATCH_GAP or angle == old[1]:
            return None
        return min(old[1], angle), max(old[1], angle)

    def _observe(self, x, y, stamp):
        """Associate at most one observation per track per pass."""
        p = self.p
        hit = None
        best = p.lidar_match_m**2
        for h in self.hits:
            d2 = (h.x-x)**2 + (h.y-y)**2
            if h.seen == self._pass:
                if d2 <= self.cfg.r_merge_m**2:
                    return  # Duplicate jitter cannot supply extra votes or line support.
            elif d2 <= best:
                hit, best = h, d2
        if hit is None:
            hit = _Hit(x, y, stamp, self._pass)
            self.hits.append(hit)
        else:
            hit.x, hit.y = x, y
            hit.corner = None
            hit.seen, hit.stamp, hit.misses = self._pass, stamp, 0
            hit.votes = min(p.lidar_edge_passes, hit.votes + 1)

        # Build contiguous runs in acquisition order across serial packets.
        # Grow a face as samples arrive, keeping a potential corner at a split.
        run = self.run
        if run:
            tail = run[-1]
            angle = math.atan2(y-_PAN_Y, x-_PAN_X)
            last_angle = math.atan2(tail.y-_PAN_Y, tail.x-_PAN_X)
            if (stamp-tail.stamp > _MAX_BATCH_GAP
                    or math.hypot(x-tail.x, y-tail.y) > p.lidar_line_gap_m
                    or abs(angle-last_angle) > math.radians(p.lidar_line_gap_deg)):
                run.clear()
        run.append(hit)
        if len(run) < p.lidar_line_points:
            return
        fit = _fit(run, p, check_span=False)
        if fit is None:
            del run[:-(p.lidar_line_points-1)]
            return
        # A slower sweep can put several samples inside the minimum span.
        # Keep collecting a straight run until it is long enough to confirm.
        if math.dist(fit[0], fit[-1]) < p.lidar_line_span_m:
            return
        self._face += 1
        if run[0].slot >= p.lidar_line_points-1 and run[0].face != run[1].face:
            run[0].corner = run[0].face, run[0].slot
        for slot, member in enumerate(run):
            member.votes = p.lidar_edge_passes
            member.face, member.slot = self._face, slot

    def _charge_misses(self, arc, returns):
        """Do not age by loop count, while facing away, or through a nearer object."""
        lo, hi = arc
        for h in self.hits:
            if h.seen == self._pass or h.missed == self._pass:
                continue
            x, y = h.x-_PAN_X, h.y-_PAN_Y
            bearing = math.atan2(y, x)
            if not lo <= bearing <= hi:
                continue
            distance = math.hypot(x, y)
            # Below minimum measurable range, no missing return is informative.
            if distance < 0.225 or any(abs(bearing-a) < math.radians(5)
                                       and r < distance-self.p.lidar_match_m
                                       for a, r in returns):
                continue
            h.misses += 1
            h.missed = self._pass

    def _retain(self, now):
        cfg, p = self.cfg, self.p
        ttl = p.obstacle_memory_s if cfg.odometry_shifting else cfg.lidar_sweep_s
        radius2 = cfg.memory_max_range_m**2
        self.hits = [h for h in self.hits
                     if h.misses < p.lidar_miss_passes and h.x*h.x+h.y*h.y <= radius2
                     and now-h.stamp <= ttl
                     and (h.votes >= p.lidar_edge_passes or now-h.stamp <= p.lidar_candidate_s)]
        if len(self.hits) > cfg.max_obstacle_points:
            self.hits.sort(key=lambda h: (h.votes >= p.lidar_edge_passes, h.stamp),
                           reverse=True)
            del self.hits[cfg.max_obstacle_points:]
        if self.run and not set(self.run).issubset(self.hits):
            self.run.clear()

    def update(self, now, cloud, pan):
        self._retain(now)
        if cloud is None:
            self._pan = None
            self.run.clear()
            return self._snapshot()
        if cloud.timestamp > self._stamp:
            arc = self._advance_pan(pan)
            # The board can report centred, parked returns while the start/stop
            # acknowledgement is in flight. They do not form a sweep.
            if pan is None or not pan[2] or not math.isfinite(pan[1]):
                self._stamp = cloud.timestamp
                return self._snapshot()
            returns = []
            for x, y, _, stamp in cloud.points:
                if stamp <= self._stamp or now-stamp > _MAX_BATCH_GAP:
                    continue
                x, y = float(x), float(y)
                if math.hypot(x, y) > self.cfg.memory_max_range_m:
                    self.run.clear()
                    continue
                self._observe(x, y, float(stamp))
                returns.append((math.atan2(y-_PAN_Y, x-_PAN_X), math.hypot(x-_PAN_X, y-_PAN_Y)))
            self._stamp = cloud.timestamp
            if arc is not None:
                self._charge_misses(arc, returns)
            self._retain(now)
        return self._snapshot()

    def _snapshot(self):
        """Project only supported points. Endpoint indices always refer to this snapshot."""
        visible = [h for h in self.hits if h.votes >= self.p.lidar_edge_passes]
        xy = np.empty((len(visible), 2))
        stamps = np.empty(len(visible))
        faces = {}
        for i, h in enumerate(visible):
            xy[i] = h.x, h.y
            stamps[i] = h.stamp
            if h.face:
                faces.setdefault(h.face, []).append((h.slot, i))
            if h.corner:
                face, slot = h.corner
                faces.setdefault(face, []).append((slot, i))
        lines = []
        for slots in faces.values():
            slots.sort()
            start = 0
            for end in range(1, len(slots)+1):
                if end < len(slots):
                    a, b = visible[slots[end-1][1]], visible[slots[end][1]]
                    if (slots[end][0] == slots[end-1][0]+1 and
                            math.hypot(a.x-b.x, a.y-b.y) <= self.p.lidar_line_gap_m):
                        continue
                # A dropped or reassigned point also splits its old line.
                part = [i for _, i in slots[start:end]]
                start = end
                if len(part) >= self.p.lidar_line_points:
                    fit = _fit([visible[i] for i in part], self.p)
                    if fit is not None:
                        xy[part] = fit
                        lines.append((part[0], part[-1]))
        return xy, stamps, tuple(lines)
