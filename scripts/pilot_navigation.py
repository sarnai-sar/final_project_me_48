"""Shared station and water-route geometry for the pilot boat nodes."""

from dataclasses import dataclass
import heapq
import math


@dataclass(frozen=True)
class Station:
    x: float
    y: float
    yaw: float
    outbound_direction: str
    water_side: int

    def offshore_point(self, shore_clearance_m):
        distance = self.water_side * (shore_clearance_m + 30.0)
        return (self.x - distance * math.sin(self.yaw),
                self.y + distance * math.cos(self.yaw))

    def entry_pose(self):
        # The last 40 m form a shallow approach from astern of the berth.
        fx, fy = math.cos(self.yaw), math.sin(self.yaw)
        length, offset = 40.0, 8.0
        position = (self.x - length * fx - self.water_side * offset * fy,
                    self.y - length * fy + self.water_side * offset * fx)
        return position, self.yaw - self.water_side * math.atan2(offset, length)


# Model origins 5 m seaward of fatih_shore_vis and harem_shore_vis.
STATIONS = {
    'pilot_boat_1': Station(-450.0, -1219.45, 0.06, 'northbound', -1),
    'pilot_boat_2': Station(1887.47, -200.0, 1.48, 'southbound', 1),
}

# The pilot boat's planar hull fits in a 10 m circle around its model origin.
HULL_CLEARANCE_M = 10.0
SHORE_CLEARANCE_M = 130.0
STATION_APPROACH_RADIUS_M = 250.0
STATION_STOP_RADIUS_M = 0.65
STATION_BOARD_RADIUS_M = 1.25


@dataclass(frozen=True)
class OrientedBox2D:
    cx: float
    cy: float
    hx: float
    hy: float
    yaw: float

    def __post_init__(self):
        object.__setattr__(self, '_cos', math.cos(self.yaw))
        object.__setattr__(self, '_sin', math.sin(self.yaw))

    def local(self, px, py):
        dx, dy = px - self.cx, py - self.cy
        return dx * self._cos + dy * self._sin, dy * self._cos - dx * self._sin

    def distance(self, x, y):
        lx, ly = self.local(x, y)
        dx, dy = abs(lx) - self.hx, abs(ly) - self.hy
        if dx <= 0 and dy <= 0:
            return max(dx, dy)
        return math.hypot(max(0.0, dx), max(0.0, dy))

    def intersects(self, start, end, margin=0.0):
        return self.entry_fraction(start, end, margin) is not None

    def entry_fraction(self, start, end, margin=0.0):
        """Return the first point of contact as a fraction of the segment."""
        sx, sy = self.local(*start)
        ex, ey = self.local(*end)
        enter, leave = 0.0, 1.0
        for origin, delta, half in ((sx, ex - sx, self.hx + margin),
                                    (sy, ey - sy, self.hy + margin)):
            if abs(delta) < 1e-9:
                if abs(origin) > half:
                    return None
                continue
            near = (-half - origin) / delta
            far = (half - origin) / delta
            enter = max(enter, min(near, far))
            leave = min(leave, max(near, far))
            if enter > leave:
                return None
        return enter

    def corners(self, margin):
        for x in (-(self.hx + margin), self.hx + margin):
            for y in (-(self.hy + margin), self.hy + margin):
                yield (self.cx + x * self._cos - y * self._sin,
                       self.cy + x * self._sin + y * self._cos)


@dataclass(frozen=True)
class CargoHull:
    ship_id: str
    box: OrientedBox2D
    vx: float
    vy: float

    @classmethod
    def at_sample_age(cls, ship, age):
        yaw = float(ship['yaw'])
        fx, fy = math.cos(yaw), math.sin(yaw)
        speed = float(ship['speed'])
        vx, vy = speed * fx, speed * fy
        # Enclose the main and angled bow collision boxes in cargo_ship/model.sdf.
        hull = OrientedBox2D(float(ship['x']) + vx * age - 4.5 * fx,
                             float(ship['y']) + vy * age - 4.5 * fy, 95.5, 16.0, yaw)
        return cls(ship['id'], hull, vx, vy)

    def pilot_exclusion(self, heading, margin):
        # Project the 18 m by 6 m pilot footprint onto the cargo hull's axes.
        angle = heading - self.box.yaw
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        return OrientedBox2D(self.box.cx, self.box.cy,
                             self.box.hx + 9.0 * c + 3.0 * s + margin,
                             self.box.hy + 9.0 * s + 3.0 * c + margin,
                             self.box.yaw)

    def relative(self, point, dt):
        return point[0] - self.vx * dt, point[1] - self.vy * dt


class WaterRoutes:
    def __init__(self, obstacles, shore_clearance_m=SHORE_CLEARANCE_M):
        self.shore_clearance_m = shore_clearance_m
        self.boxes = tuple(obstacles)
        self.points = [
            point for box in self.boxes
            for point in box.corners(self.shore_clearance_m + 35.0)
            if self.clear(point, point)
        ]
        self.links = [[] for _ in self.points]
        for i, start in enumerate(self.points):
            for j in range(i):
                end = self.points[j]
                if self.clear(start, end):
                    length = math.dist(start, end)
                    self.links[i].append((j, length))
                    self.links[j].append((i, length))

    def clear(self, start, end, margin=None):
        if margin is None:
            margin = self.shore_clearance_m
        return not any(box.intersects(start, end, margin) for box in self.boxes)

    def route(self, start, goal):
        if not self.boxes:
            return []
        if self.clear(start, goal):
            return [goal]
        if not self.clear(goal, goal):
            return []
        # A boat blown off its nominal route can leave the clearance band.
        # Keep the swept hull in water on its first segment back into the route.
        start_margin = (self.shore_clearance_m if self.clear(start, start)
                        else HULL_CLEARANCE_M)
        goal_index = len(self.points)
        goal_links = {i: math.dist(point, goal) for i, point in enumerate(self.points)
                      if self.clear(point, goal)}
        costs = {i: math.dist(start, point) for i, point in enumerate(self.points)
                 if self.clear(start, point, start_margin)}
        previous = {i: None for i in costs}
        queue = [(cost, i) for i, cost in costs.items()]
        heapq.heapify(queue)
        while queue:
            cost, i = heapq.heappop(queue)
            if cost != costs[i]:
                continue
            if i == goal_index:
                path = [goal]
                node = previous[i]
                while node is not None:
                    path.append(self.points[node])
                    node = previous[node]
                return path[::-1]
            links = self.links[i]
            if i in goal_links:
                links = [*links, (goal_index, goal_links[i])]
            for j, length in links:
                candidate = cost + length
                if candidate < costs.get(j, math.inf):
                    costs[j] = candidate
                    previous[j] = i
                    heapq.heappush(queue, (candidate, j))
        return []


def intercept_seconds(start, moving_point, vx, vy, boat_speed):
    """Earliest constant-speed intercept, in seconds on the simulation host."""
    dx, dy = moving_point[0] - start[0], moving_point[1] - start[1]
    speed_margin = boat_speed ** 2 - vx ** 2 - vy ** 2
    if speed_margin <= 0:
        return math.inf
    dot = dx * vx + dy * vy
    return (dot + math.sqrt(dot ** 2 + speed_margin * (dx ** 2 + dy ** 2))) / speed_margin
