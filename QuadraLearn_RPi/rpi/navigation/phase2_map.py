"""Arena coordinates are metres forward and left of the measured starting pose."""
from __future__ import annotations

import heapq
import math
from dataclasses import replace

import numpy as np

from ..config import CHASSIS_HALF_LENGTH_M
from ..contracts import PointTag
from ..point_memory.phase2_lidar import _PAN_X, _PAN_Y


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def world(pose, x, y):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x + c*x - s*y, pose.y + s*x + c*y


def body(pose, target):
    dx, dy = target[0]-pose.x, target[1]-pose.y
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return c*dx + s*dy, c*dy - s*dx


class ArenaFrame:
    """Relative odometry for local motion, plus a tape correction for the fixed grid."""

    def __init__(self, p):
        self.p = p
        self.bounds = np.array([p.arena_length_m, p.arena_width_m]) / 2
        self.origin = None
        self.offset = np.zeros(2)
        self.last_frame = -math.inf
        self.heading = None

    def update(self, raw, cloud, now):
        if self.origin is None:
            self.origin = raw
        x, y = body(self.origin, (raw.x, raw.y))
        local = replace(raw, x=x*self.p.odom_scale, y=y*self.p.odom_scale,
                        yaw=wrap(raw.yaw-self.origin.yaw))
        # Never pass a tape correction off as physical travel to a remembered goal.
        fresh = ((cloud.tags == PointTag.BOUNDARY) & (cloud.timestamps > self.last_frame)
                 & (cloud.timestamps >= now-.65))
        if fresh.any():
            self.last_frame = cloud.timestamps[fresh].max()
            frame = cloud.xy[fresh & (cloud.timestamps == self.last_frame)]
            # A rotating camera and a delayed odometry report can disagree
            # about heading. Use the straight sections for position fixes.
            stable = self.heading is None or abs(wrap(local.yaw-self.heading)) < .04
            self.heading = local.yaw
            if len(frame) >= 3 and stable:
                xy = np.column_stack(world(local, *frame.T)) + self.offset
                for axis, edge in enumerate(self.bounds):
                    # Fit only a supported strip parallel to a known side. A
                    # corner can supply one correction along each axis.
                    values = xy[:, axis]
                    patch = np.abs(np.abs(values)-edge) < min(.27, .45*edge)
                    if patch.sum() < 3:
                        continue
                    mid = np.median(values[patch])
                    strip = patch & (np.abs(values-mid) < .035)
                    if strip.sum() >= 3 and np.ptp(xy[strip, 1-axis]) >= .09:
                        across = xy[strip, 1-axis]
                        centred = across - across.mean()
                        slope = (centred @ (values[strip]-mid))/(centred @ centred)
                        if abs(slope) > .12:
                            continue
                        delta = math.copysign(edge, mid) - np.median(values[strip])
                        self.offset[axis] += np.clip(.35*delta, -.02, .02)
        fixed = replace(local, x=local.x+self.offset[0], y=local.y+self.offset[1])
        return local, fixed


class Footprint:
    """Check the rectangle along the proposed motion. Straight travel needs no pivot circle."""

    def __init__(self, cloud, cfg, p, pose, now):
        self.p, self.pose = p, pose
        self.bounds = np.array([p.arena_length_m, p.arena_width_m])/2
        self.nose, self.tail = cfg.front_edge_offset_m, CHASSIS_HALF_LENGTH_M
        self.width = cfg.robot_half_width_m
        self.half = self.width + p.padding_m
        self.hard = self.nose + p.front_clearance_m
        self.radius = math.hypot(max(self.nose, self.tail), self.half)
        # Obstacle returns are already projected to the ground. Subtract the
        # pan pivot and 45.5 mm optical axis offset, not the body origin.
        xy = cloud.xy[cloud.tags == PointTag.OBSTACLE]
        gx, gy = world(pose, *xy.T)
        inside = (np.abs(gx) <= self.bounds[0]) & (np.abs(gy) <= self.bounds[1])
        self.obs = xy[inside]
        self.mapped = np.column_stack((gx[inside], gy[inside]))
        self.near = np.hypot(self.obs[:, 0]-_PAN_X, self.obs[:, 1]-_PAN_Y) <= p.lidar_priority_m+.0455
        # The four sides are permanent. Raw tape dots are extra local evidence
        # only while fresh, so drift cannot turn an old side into a new wall.
        tape = cloud.xy[(cloud.tags == PointTag.BOUNDARY) & (cloud.timestamps >= now-1.0)]
        self.points = np.vstack((self.obs[self.near], tape))
        x, y = self.points.T
        self.front = float(x[(x > 0) & (abs(y) <= self.half)].min(initial=math.inf))

    def clear(self, speed, yaw, *, previous_speed=0.):
        """Check short arcs through the stopping horizon, including the back corners."""
        p, pose = self.p, self.pose
        walking = speed > 0
        # Allow a commanded pivot only after the forward stride has landed.
        span = max(.25, p.brake_s) if walking else .35 + abs(yaw)/(2*.55)
        t = np.linspace(0., span, 1+max(3, math.ceil(abs(yaw)*span/.07)))
        a = yaw*t
        c, s = np.cos(a), np.sin(a)
        v = max(speed, previous_speed) if walking else 0.
        dx, dy = (v*s/yaw, v*(1-c)/yaw) if yaw else (v*t, 0*t)
        x, y = world(pose, dx, dy)
        ax = pose.yaw+a
        ca, sa = np.cos(ax), np.sin(ax)
        # Check all four extrema against the taped rectangle, even when tape
        # is below the camera. Allow an already close corner to move away.
        h = (self.nose+self.tail)/2
        off = (self.nose-self.tail)/2
        outside = np.stack((np.abs(x+off*ca)+h*abs(ca)+self.width*abs(sa),
                            np.abs(y+off*sa)+h*abs(sa)+self.width*abs(ca)), axis=1)
        if np.any(outside[1:] > np.maximum(self.bounds-p.boundary_clearance_m, outside[0])+1.e-6):
            return False
        if not len(self.points):
            return True
        x = self.points[:, 0] - dx[:, None]
        y = self.points[:, 1] - dy[:, None]
        fore, side = x*c[:, None]+y*s[:, None], y*c[:, None]-x*s[:, None]
        # An obstacle in the extra margin can be escaped by moving away.
        ahead = self.hard if walking else self.nose
        half = self.half if walking else self.width + p.padding_m/2
        gap = np.maximum(np.maximum(fore-ahead, -fore-self.tail), np.abs(side)-half)
        if walking and np.any((fore[0] > 0) & (gap[0] <= 0)):
            return False
        return not np.any(gap[1:] < np.minimum(0., gap[0])-1.e-6)


class RouteMap:
    """Persistent floor coverage and a finer, disposable routing grid."""

    def __init__(self, p):
        self.p = p
        self.bounds = np.array([p.arena_length_m, p.arena_width_m])/2
        # Limit the size of the UDP overlay independently of routing resolution.
        self.shape = np.clip(np.ceil(2*self.bounds/p.cell_m-1.e-9), 1, 48).astype(int)
        self.cell = 2*self.bounds/self.shape
        self.cells = (np.indices(self.shape).reshape(2, -1).T+.5)*self.cell-self.bounds
        self.seen = np.zeros(len(self.cells), dtype=bool)
        self.occupied = self.seen.copy()
        self.visits = np.zeros(len(self.cells))
        self.target = None
        self.first_leg = True
        self.last_visit = None
        self.res = max(.05, float(max(self.bounds))/30.)
        self.grid = np.arange(-math.ceil(max(self.bounds)/self.res),
                              math.ceil(max(self.bounds)/self.res)+1)*self.res
        self.gx, self.gy = np.meshgrid(self.grid, self.grid, indexing="ij")

    def index(self, xy):
        ij = np.clip(((xy+self.bounds)/self.cell).astype(int), 0, self.shape-1)
        return ij[..., 0]*self.shape[1]+ij[..., 1]

    def observe(self, fp):
        pose = fp.pose
        here = np.array([pose.x, pose.y])
        k = self.index(here)
        if k != self.last_visit:
            self.visits[k] += 1
            self.last_visit = k
        self.occupied.fill(False)
        self.occupied[self.index(fp.mapped)] = True
        x, y = body(pose, self.cells.T)
        # Estimate visible floor, leaving areas hidden by plates unexplored.
        rows = np.flatnonzero((~self.seen) & (x >= .32) & (x <= .77)
                              & (abs(y) <= .40*(x-.17)))
        if len(rows) and len(fp.obs):
            ray_x = (x[rows]-.17)[:, None]
            ox, oy = fp.obs.T
            shadow = ((ox > .17) & (ox < x[rows, None])
                      & (np.abs(oy-y[rows, None]*(ox-.17)/ray_x) <= .042))
            rows = rows[~shadow.any(axis=1)]
        self.seen[rows] = True
        self.seen[x*x+y*y <= .14**2] = True

    def overlay(self, fp, aim):
        p = fp.pose
        cells = np.where(self.occupied, 2, self.seen.astype(np.uint8))
        return dict(size=(self.p.arena_length_m, self.p.arena_width_m),
                    pose=(round(p.x, 4), round(p.y, 4), round(p.yaw, 5)),
                    shape=self.shape.tolist(), cells="".join(map(str, cells.tolist())),
                    target=int(self.index(np.asarray(aim))) if aim is not None else None,
                    box=(fp.half, CHASSIS_HALF_LENGTH_M, fp.hard))

    def _paths(self, fp):
        # Distances in metres to each cell. Remove the width of the feet on
        # straight segments, leaving orientation checks to the local driver.
        wall = ((np.abs(self.gx) > self.bounds[0]-fp.nose-self.p.boundary_clearance_m)
                | (np.abs(self.gy) > self.bounds[1]-fp.nose-self.p.boundary_clearance_m))
        cost = np.ones_like(self.gx)
        d = self.res
        n = len(self.grid)
        # Stamp points just around their own grid location, not across the whole arena.
        radius = fp.half + .5*d
        extent = min(n, math.ceil((radius+.07)/d))
        di, dj = np.mgrid[-extent:extent+1, -extent:extent+1].reshape(2, -1)
        if len(fp.mapped):
            ix, iy = np.rint(fp.mapped.T/d).astype(int) + n//2
            i, j = ix[:, None]+di, iy[:, None]+dj
            keep = (i >= 0) & (i < n) & (j >= 0) & (j < n)
            i, j = i[keep], j[keep]
            k = np.nonzero(keep)[0]
            dist2 = (self.grid[i]-fp.mapped[k, 0])**2 + (self.grid[j]-fp.mapped[k, 1])**2
            hard = fp.near[k] & (dist2 < radius**2)
            wall[i[hard], j[hard]] = True
            soft = dist2 < (radius+.055)**2
            cost[i[soft], j[soft]] = 1.8
        root = tuple(np.clip(np.rint([fp.pose.x/d, fp.pose.y/d]).astype(int)+n//2, 0, n-1).tolist())
        # Start inside a clearance band only when necessary. The driver
        # independently checks every first step against the physical footprint.
        wall[root] = False
        queue = [(0., *root)]
        parent = {root: None}
        travel = {root: 0.}
        blocked = wall.tolist()
        weight = cost.tolist()
        while queue:
            total, i, j = heapq.heappop(queue)
            if total != travel[i, j]:
                continue
            for u, v in ((i-1,j), (i+1,j), (i,j-1), (i,j+1),
                         (i-1,j-1), (i-1,j+1), (i+1,j-1), (i+1,j+1)):
                if not (0 <= u < n and 0 <= v < n) or blocked[u][v]:
                    continue
                if blocked[i][v] or blocked[u][j]:
                    continue
                new = total + weight[u][v]*d*(1.414 if i != u and j != v else 1.)
                if new < travel.get((u,v), math.inf):
                    travel[u,v], parent[u,v] = new, (i,j)
                    heapq.heappush(queue, (new,u,v))
        return parent, travel

    def route(self, fp, goal=None):
        """Commit to a reachable patch. A temporarily cut-off goal leaves search active."""
        pose = fp.pose
        here = np.array([pose.x, pose.y])
        parent, travel = self._paths(fp)
        keys = list(travel)
        xy = self.grid[np.array(keys)]
        cost = np.array(list(travel.values()))
        step = xy-here
        length = np.hypot(*step.T)
        if goal is not None:
            # Look for a view on the near side of the paper. Do not send
            # the body centre onto the goal or discard real obstacles around it.
            gap = np.hypot(*(xy-goal).T)
            score = gap + .11*cost
            idx = int(score.argmin())
            if gap[idx] < .34 and length[idx] > .08:
                return self._waypoint(keys[idx], parent, here, fp), "DETOUR"
        if self.first_leg:
            self.first_leg = False
            # Start straight from the surveyed centre when the first lane is clear.
            ahead = np.where((np.abs(xy[:,1]) < .001) & (xy[:,0] < fp.front-fp.hard), xy[:,0], 0.)
            if ahead.max() >= .30:
                self.target = xy[ahead.argmax()]
        if self.target is not None:
            idx = int(np.argmin(np.sum((xy-self.target)**2, axis=1)))
            if np.linalg.norm(xy[idx]-self.target) > .09 or length[idx] < .18:
                self.target = None
        if self.target is None:
            # Long passes through less visited floor, with a bias for continuing
            # forward. Once everything has been seen the visits keep circulating.
            k = self.index(xy)
            gain = np.zeros(len(self.cells))
            unseen = self.cells[~(self.seen | self.occupied)]
            if len(unseen):
                for a in range(0, len(unseen), 64):
                    delta = self.cells[:, None, :] - unseen[None, a:a+64, :]
                    gain += np.sum(np.sum(delta*delta, axis=2) < .39**2, axis=1)
            forward = step @ np.array([math.cos(pose.yaw), math.sin(pose.yaw)])
            straight = forward / np.maximum(length, .01)
            score = (.80*straight + length - .8*(cost-length) + .11*gain[k]
                     - 1.1*self.visits[k] - .4*(np.abs(step[:, 0]*step[:, 1]) > .01))
            # Prefer turning in open space. This cost applies at the end of
            # a pass only. A 50 cm corridor remains usable in both directions.
            if fp.near.any():
                near = fp.mapped[fp.near]
                turn_at = xy - step*(.12/np.maximum(length, .12))[:, None]
                room = np.full(len(xy), np.inf)
                for a in range(0, len(near), 64):
                    diff = turn_at[:, None, :] - near[None, a:a+64, :]
                    room = np.minimum(room, np.sum(diff**2, axis=2).min(axis=1))
                score -= 2.*np.maximum(0., 1.-room/.30**2)
            score[length < min(.38, .85*length.max())] = -math.inf
            idx = int(score.argmax())
            if length[idx] < .08:
                return None, "RECHECK"
            self.target = xy[idx]
        return self._waypoint(keys[idx], parent, here, fp), "SEARCH"

    def _waypoint(self, end, parent, here, fp):
        # Skip intermediate grid steps only along a straight, clear corridor.
        obs = fp.mapped[fp.near]-here
        while parent[end] is not None:
            aim = self.grid[list(end)]
            x, y = aim-here
            length = math.hypot(x, y)
            if length > .01:
                u, v = x/length, y/length
                along = obs[:,0]*u + obs[:,1]*v
                side = abs(obs[:,1]*u - obs[:,0]*v)
                if not np.any((along > 0) & (along < length) & (side < fp.half+.5*self.res)):
                    return tuple(aim)
            end = parent[end]
        return None
