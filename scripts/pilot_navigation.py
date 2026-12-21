"""Shared station and water-route geometry for the pilot boat nodes."""

from dataclasses import dataclass
import heapq
import math


@dataclass(frozen=True)
class Station:
    x: float
    y: float
    yaw: float
    outbound_direction: str = ''
    water_side: int = -1

    def _fallback_seaward(self) -> tuple[float, float]:
        return (-self.water_side * math.sin(self.yaw),
                self.water_side * math.cos(self.yaw))

    def seaward_direction(
        self,
        water_routes=None,
        shore_clearance_m: float = 130.0,
        hull_margin: float = 15.0,
    ) -> tuple[float, float]:
        """Automatically find the unobstructed unit vector deepest into open water."""
        if water_routes is None or not getattr(water_routes, 'boxes', None):
            return self._fallback_seaward()

        origin = (self.x, self.y)
        offshore_dist = shore_clearance_m + 30.0
        entry_dist = 40.0

        best_score = -math.inf
        best_vec = self._fallback_seaward()

        for deg in range(0, 360, 10):
            ang = math.radians(deg)
            ux, uy = math.cos(ang), math.sin(ang)
            entry_pt = (self.x + entry_dist * ux, self.y + entry_dist * uy)
            offshore_pt = (self.x + offshore_dist * ux, self.y + offshore_dist * uy)

            if not water_routes.clear(origin, entry_pt, hull_margin):
                continue
            if not water_routes.clear(origin, offshore_pt, hull_margin):
                continue
            if not water_routes.clear(offshore_pt, offshore_pt, shore_clearance_m + 30.0):
                continue

            far_pt = (self.x + (offshore_dist + 80.0) * ux,
                      self.y + (offshore_dist + 80.0) * uy)
            min_clearance = min(
                box.distance(*far_pt) for box in water_routes.boxes
            )
            if min_clearance > best_score:
                best_score = min_clearance
                best_vec = (ux, uy)

        return best_vec

    def offshore_point(self, shore_clearance_m, water_routes=None):
        ux, uy = self.seaward_direction(water_routes, shore_clearance_m=shore_clearance_m)
        distance = shore_clearance_m + 30.0
        return (self.x + distance * ux, self.y + distance * uy)

    def entry_pose(self, water_routes=None):
        # Place the 40 m final approach point on the unobstructed seaward side of the berth,
        # oriented directly toward the berth so it never lands behind a pier or wall.
        ux, uy = self.seaward_direction(water_routes)
        length = 40.0
        position = (self.x + length * ux, self.y + length * uy)
        approach_yaw = math.atan2(-uy, -ux)
        return position, approach_yaw


# Central Kiyi Emniyeti Pilot Station reference berth (Kadikoy harbor)
BASE_STATION_X = 3095.0
BASE_STATION_Y = -4242.0
BASE_STATION_YAW = math.pi
BERTH_SPACING_M = 26.0


def build_fleet_stations(
    fleet_ids: list[str] | tuple[str, ...],
    base_x: float = BASE_STATION_X,
    base_y: float = BASE_STATION_Y,
    base_yaw: float = BASE_STATION_YAW,
    spacing_m: float = BERTH_SPACING_M,
) -> dict[str, Station]:
    """Dynamically generate spaced berths along the station quay for any fleet size."""
    stations: dict[str, Station] = {}
    for idx, boat_id in enumerate(fleet_ids):
        stations[boat_id] = Station(
            x=base_x,
            y=base_y - idx * spacing_m,
            yaw=base_yaw,
            outbound_direction='',
            water_side=1,
        )
    return stations


STATIONS = build_fleet_stations(['pilot_boat_1', 'pilot_boat_2'])

# The pilot boat's planar hull fits in a 10 m circle around its model origin.
HULL_CLEARANCE_M = 10.0
SHORE_CLEARANCE_M = 130.0
STATION_APPROACH_RADIUS_M = 250.0
STATION_STOP_RADIUS_M = 0.65
# The model is 18 m long; a returning boat can be secured without forcing
# its center to reach a single point or aligning its heading in place.
# The lateral half-width is smaller than half the spare clearance between
# adjacent berths: 26 - 2*10 - 2*2.5 = 1 m. No snap or yaw change is needed.
STATION_CAPTURE_ALONG_M = 6.0
STATION_CAPTURE_ACROSS_M = 2.5


def station_capture_contains(x, y, station_x, station_y, station_yaw):
    """Check the shared mooring envelope in the fixed berth frame."""
    dx, dy = x - station_x, y - station_y
    forward_x, forward_y = math.cos(station_yaw), math.sin(station_yaw)
    along = dx * forward_x + dy * forward_y
    across = -dx * forward_y + dy * forward_x
    # Tolerance only for floating point roundoff at rectangle corners.
    return (abs(along) <= STATION_CAPTURE_ALONG_M + 1e-9
            and abs(across) <= STATION_CAPTURE_ACROSS_M + 1e-9)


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

    def inflation_clearance(self, x, y):
        """Largest symmetric box-axis inflation that leaves this point outside.

        This is the signed clearance used by entry_fraction, which inflates
        both half extents independently. Euclidean distance is larger at a
        corner and must not be used to choose that rectangular margin.
        """
        lx, ly = self.local(x, y)
        return max(abs(lx) - self.hx, abs(ly) - self.hy)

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

    def pilot_exclusion(self, heading, margin, bow_extension=0.0):
        # Project the 18 m by 6 m pilot footprint onto the cargo hull's axes,
        # and optionally extend the exclusion zone forward of the bow only.
        angle = heading - self.box.yaw
        c, s = abs(math.cos(angle)), abs(math.sin(angle))
        half_bow = 0.5 * max(0.0, bow_extension)
        fx, fy = math.cos(self.box.yaw), math.sin(self.box.yaw)
        return OrientedBox2D(self.box.cx + half_bow * fx,
                             self.box.cy + half_bow * fy,
                             self.box.hx + half_bow + 9.0 * c + 3.0 * s + margin,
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