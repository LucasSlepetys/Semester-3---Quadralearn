"""Track the single paper goal in odometry coordinates through camera dropouts."""
from __future__ import annotations

import math
from collections import deque
from dataclasses import replace

from .phase2_map import body, world, wrap


class MarkerTrack:
    def __init__(self, p, frames):
        self.p = p
        self.required = max(1, frames or 1)
        self.count = 0
        self.point = self.marker_id = self.latest = None
        self.stamp = self.frame = -math.inf
        self.confirmed = self.live = False
        self.poses = deque(maxlen=24)
        self.anchored = False

    def _anchor(self, pose):
        # The ESP32 pose may arrive after the image. Never charge movement
        # from before that frame against the remaining distance.
        obs = self.latest
        capture = pose
        if pose.timestamp >= obs.timestamp:
            for a, b in zip(self.poses, list(self.poses)[1:]):
                if a.timestamp <= obs.timestamp <= b.timestamp:
                    u = (obs.timestamp-a.timestamp)/(b.timestamp-a.timestamp)
                    capture = replace(a, x=a.x+u*(b.x-a.x), y=a.y+u*(b.y-a.y),
                                      yaw=a.yaw+u*wrap(b.yaw-a.yaw))
                    break
            self.anchored = True
        self.point = world(capture, obs.x, obs.y)

    def update(self, pose, obs, now):
        if not self.poses or self.poses[-1].timestamp < pose.timestamp:
            self.poses.append(pose)
        if now-self.stamp > (self.p.goal_memory_s if self.confirmed else .85):
            self.count = 0
            self.confirmed = False
            self.latest = self.point = None
        if obs is not None and obs.timestamp > self.frame:
            self.frame = obs.timestamp
            if (obs.detected and -.05 <= now-self.frame <= .65
                    and (not self.confirmed or self.marker_id == obs.marker_id)):
                if not self.confirmed and (self.marker_id != obs.marker_id or self.point is None
                        or math.dist(world(pose, obs.x, obs.y), self.point) > .23):
                    self.count = 0
                self.count += 1
                self.confirmed = self.count >= self.required
                self.marker_id, self.latest, self.stamp = obs.marker_id, obs, self.frame
                self.anchored = False
        self.live = self.latest is not None and self.frame == self.stamp and now-self.stamp <= .65
        if self.latest is not None and not self.anchored:
            self._anchor(pose)
        if self.confirmed:
            return body(pose, self.point)
        return None
