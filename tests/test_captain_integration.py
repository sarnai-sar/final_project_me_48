"""Exercise real node methods with lightweight ROS message/transport substitutes."""
import importlib
import itertools
import json
import math
import random
import threading
from concurrent.futures import Future, ThreadPoolExecutor
from collections import Counter
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))


class Message:
    def __init__(self):
        self.data = ""


def module(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    return mod


stubs = {
    "rclpy": module("rclpy"),
    "rclpy.node": module("rclpy.node", Node=object),
    "ament_index_python": module("ament_index_python"),
    "ament_index_python.packages": module(
        "ament_index_python.packages", get_package_share_directory=lambda _: ""
    ),
    "std_msgs": module("std_msgs"),
    "std_msgs.msg": module("std_msgs.msg", String=Message),
    "geometry_msgs": module("geometry_msgs"),
    "geometry_msgs.msg": module("geometry_msgs.msg", Vector3=types.SimpleNamespace, Twist=types.SimpleNamespace),
    "nav_msgs": module("nav_msgs"),
    "nav_msgs.msg": module("nav_msgs.msg", Odometry=object),
}
with patch.dict(sys.modules, stubs):
    traffic = importlib.import_module("traffic_manager_node")
    planner = importlib.import_module("mission_planner_node")
    mapping = importlib.import_module("mapping_node")
    controller = importlib.import_module("boat_controller_node")
    physics = importlib.import_module("boat_physics_node")


class AsyncSpawnTests(unittest.TestCase):
    def make_node(self, worker):
        node = traffic.TrafficManagerNode.__new__(traffic.TrafficManagerNode)
        node.routes = {
            d: traffic.RouteConfig("test", d, 0, 0, 0, 0, 0, 1, 1, 0, 20285)
            for d in ("northbound", "southbound")
        }
        node.active_ships = {}
        node.pending_spawns = {}
        node.desired_speed_by_direction = {}
        node.speed_rng = {d: random.Random(192+i) for i, d in enumerate(node.routes)}
        node.interval_rng = {d: random.Random(194+i) for i, d in enumerate(node.routes)}
        node.spawn_workers = worker
        node.boarded_ship_ids = set()
        node.recovered_ship_ids = set()
        node.event_counts = Counter()
        node.ship_counter = 0
        node.time_scale = 10.0
        node.mean_interval, node.jitter = 60.0, 6.0
        node.min_speed, node.max_speed, node.min_maneuver_gap = 5.5, 7.5, 1100.0
        node.dt = 0.04
        node.tick_count = 0
        node.world_name, node.model_sdf_path = "world", "cargo.sdf"
        node.next_spawn_time = {"northbound": 100.0, "southbound": math.inf}
        node.last_telemetry_publish_time = None
        node.telemetry_count = 0
        node.max_telemetry_gap_s = node.max_telemetry_sample_age_s = 0.0
        node._set_pose = lambda _: None
        node._remove_ship = lambda _: None
        node.get_logger = lambda: types.SimpleNamespace(info=lambda _: None, warn=lambda _: None)
        node.records, node.messages = [], []
        node.events = types.SimpleNamespace(emit=lambda event, **kw: node.records.append((event, kw)))
        node.traffic_pub = types.SimpleNamespace(publish=lambda msg: node.messages.append(json.loads(msg.data)))
        return node

    def tick(self, node, now, count=1):
        for i in range(count):
            with patch.object(traffic.time, "monotonic", return_value=now+i*node.dt):
                node.update_loop()

    def test_background_spawn_does_not_block_traffic_or_duplicate_requests(self):
        # A real worker stays blocked until explicitly released. The ROS
        # callback must still advance the existing ship and publish telemetry.
        entered, release = threading.Event(), threading.Event()
        def delayed_create(*_args, **_kw):
            entered.set()
            if not release.wait(5):
                raise TimeoutError("test worker timed out")
            return types.SimpleNamespace(returncode=0, stdout="data: true", stderr="")
        with ThreadPoolExecutor(max_workers=2) as worker:
            node = self.make_node(worker)
            existing = traffic.CargoShip("existing", node.routes["northbound"],
                                         6, 60, 8000, 0, 8000, 0)
            node.active_ships[existing.ship_id] = existing
            with patch.object(traffic.subprocess, "run", side_effect=delayed_create) as run:
                try:
                    self.tick(node, 100)
                    self.assertTrue(entered.wait(1))
                    pending = node.pending_spawns["northbound"]
                    self.assertFalse(pending.future.done())
                    self.tick(node, 100.04, 24)
                    self.assertAlmostEqual(existing.progress_m, 8060.0)
                    self.assertEqual(node.telemetry_count, 5)
                    self.assertEqual(node.ship_counter, 1)
                    self.assertEqual(len(node.active_ships), 1)
                    self.assertTrue(all(m["active_count"] == 1 for m in node.messages))
                    self.assertAlmostEqual(node.max_telemetry_gap_s, 0.2)
                    self.assertEqual(run.call_count, 1)
                finally:
                    release.set()
                pending.future.result(timeout=1)
                self.tick(node, 101.0, 5)
                self.assertEqual(len(node.pending_spawns), 0)
                self.assertEqual(len(node.active_ships), 2)
                spawned = node.active_ships[pending.ship.ship_id]
                self.assertEqual((spawned.captains_needed, spawned.captains_onboard), (1, 0))
                self.assertEqual(node.event_counts["spawned"], 1)
                self.assertEqual(node.messages[-1]["active_count"], 2)
                self.assertTrue(154.0 <= node.next_spawn_time["northbound"] <= 166.0)

    def test_failure_and_retry_keep_demand_sample_and_do_not_publish_pending_ship(self):
        calls = []
        def submit(*_args, **_kw):
            f = Future()
            calls.append(f)
            return f
        node = self.make_node(types.SimpleNamespace(submit=submit))
        node.next_spawn_time["southbound"] = 100.0
        self.tick(node, 100)
        self.assertEqual(set(node.pending_spawns), {"northbound", "southbound"})
        speed = node.desired_speed_by_direction["northbound"]
        # The other lane succeeds while northbound fails.
        calls[0].set_result(types.SimpleNamespace(returncode=1, stdout="", stderr="create failed"))
        calls[1].set_result(types.SimpleNamespace(returncode=0, stdout="data: true", stderr=""))
        self.tick(node, 101)
        self.assertEqual(node.event_counts["spawn_failure"], 1)
        self.assertEqual(node.event_counts["spawned"], 1)
        self.assertEqual(node.next_spawn_time["northbound"], 106)
        self.assertEqual(node.desired_speed_by_direction["northbound"], speed)
        self.tick(node, 105)
        self.assertEqual(len(calls), 2)
        self.tick(node, 106)
        self.assertEqual(len(calls), 3)
        self.assertEqual(node.pending_spawns["northbound"].ship.base_speed, speed)
        self.assertEqual(len(node.active_ships), 1)
        calls[2].set_exception(traffic.subprocess.TimeoutExpired("gz", 3))
        self.tick(node, 109)
        self.assertEqual(node.event_counts["spawn_failure"], 2)
        self.assertEqual(node.next_spawn_time["northbound"], 114)
        self.assertEqual(len(node.active_ships), 1)
        self.assertEqual(len(node.pending_spawns), 0)

    def test_successful_request_completion_is_reconciled_only_once(self):
        f = Future()
        node = self.make_node(types.SimpleNamespace(submit=lambda *_a, **_kw: f))
        self.tick(node, 100)
        f.set_result(types.SimpleNamespace(returncode=0, stdout="data: true", stderr=""))
        self.tick(node, 101, 10)
        self.assertEqual(node.event_counts["spawn_requested"], 1)
        self.assertEqual(node.event_counts["spawned"], 1)
        self.assertEqual(len(node.active_ships), 1)
        self.assertEqual(len(node.pending_spawns), 0)

    def test_telemetry_gap_recorded_even_with_pending_spawn(self):
        f = Future()
        node = self.make_node(types.SimpleNamespace(submit=lambda *_a, **_kw: f))
        self.tick(node, 100, 5)
        self.tick(node, 101, 5)
        self.assertEqual(node.event_counts["telemetry_gap"], 1)
        self.assertAlmostEqual(node.max_telemetry_gap_s, 1.0)
        gap = next(kw for name, kw in node.records if name=="traffic_telemetry_gap")
        self.assertEqual(gap["pending_spawn_count"], 1)


def configure_controller_dynamics(node):
    node.nomoto_K, node.nomoto_T = 0.36, 1.35
    node.boat_length, node.min_steering_speed = 18.0, 3.0
    node.surge_tau, node.min_forward_speed = 1.5, 2.0


class SyncTests(unittest.TestCase):
    def test_actual_traffic_publication_and_mapping(self):
        node = traffic.TrafficManagerNode.__new__(traffic.TrafficManagerNode)
        route = traffic.RouteConfig("test", "northbound", 0, 0, 0, 0, 0, 1, 1, 0, 20285)
        ship = traffic.CargoShip("ship", route, 6, 60, 0, 0, 0, 0)
        node.active_ships = {"ship": ship}
        node.events = types.SimpleNamespace(emit=lambda *_args, **_kw: None)
        node.boarded_ship_ids = set()
        node.recovered_ship_ids = set()
        node.next_spawn_time = {"northbound": math.inf, "southbound": math.inf}
        node.pending_spawns = {}
        node.last_telemetry_publish_time = None
        node.telemetry_count = 0
        node.max_telemetry_gap_s = node.max_telemetry_sample_age_s = 0.0
        node.event_counts = Counter()
        node.dt = 0.04
        node.time_scale = 10
        node._set_pose = lambda _: None
        node.get_logger = lambda: types.SimpleNamespace(info=lambda _: None)
        payloads = []
        node.traffic_pub = types.SimpleNamespace(publish=lambda msg: payloads.append(msg))
        map_node = mapping.MappingNode.__new__(mapping.MappingNode)
        map_node.dock_dx, map_node.dock_dy = -15, 21.5

        def publish_state(expected):
            node.tick_count = 4  # This tick is a 5 Hz telemetry publication.
            node.update_loop()
            record = json.loads(payloads[-1].data)["ships"][0]
            self.assertEqual((record["captains_needed"], record["captains_onboard"]), expected)
            self.assertEqual(record["needs_pilot"], bool(expected[0]))
            map_node._traffic_cb(payloads[-1])
            mapped = map_node.cargo_ships[0]
            self.assertEqual((mapped["captains_needed"], mapped["captains_onboard"]), expected)

        def event(boarded, recovered):
            msg = Message()
            msg.data = json.dumps({"boarded_ships": boarded, "disembarked_ships": recovered})
            node._captain_events_cb(msg)

        publish_state((1, 0))
        event(["ship"], [])
        publish_state((1, 1))
        publish_state((0, 1))
        event(["ship"], ["ship"])
        publish_state((0, 0))
        event(["ship"], [])  # Old/out-of-order snapshot must not regress status.
        publish_state((0, 0))

    def test_controller_enforces_astern_before_docking_and_resets_new_attempt(self):
        node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
        node.stations = controller.build_fleet_stations(["pilot_boat_1"])
        node.station_geometry = {"pilot_boat_1": ((3015, -4381), ((3075, -4277), 1.05))}
        node.shore_final_approaches = set()
        node.approach_phases = {}
        node.shore_clearance_m = 130.0
        node.max_speed = 12.0
        node.max_rudder = 0.6109
        node.kp_yaw, node.kd_yaw = 2.8, 10.0
        node.water_routes = types.SimpleNamespace(
            boxes=[types.SimpleNamespace(distance=lambda *_: 10000.0, inflation_clearance=lambda *_: 10000.0)],
            clear=lambda *_: True, route=lambda _, goal: [goal],
        )
        configure_controller_dynamics(node)
        node._safe_heading = lambda start, nominal, *_args, **kw: (nominal, 1.0, True, kw["allow_minimum"])
        task = {"state": "APPROACHING", "mission_type": "BOARD_CAPTAIN", "attempt_id": 1,
                "target_ship_id": "ship", "dock_side": "starboard_dock",
                "station": {"x": 3095, "y": -4242, "yaw": -math.pi}}
        ship = {"id": "ship", "x": 0, "y": 0, "yaw": 0.0, "sample_time": 100,
                "speed": 60.0, "base_speed": 6.0, "remaining_m": 6000,
                "starboard_dock": {"x": -15, "y": -21.5}}
        def steer(x, y):
            boat = {"id": "pilot_boat_1", "x": x, "y": y, "yaw": 0.0,
                    "speed": 60.0, "yaw_rate": 0.0, "sample_time": 100.0}
            cmd = types.SimpleNamespace(x=0.0, y=0.0)
            report = {"reason": "TRACKING"}
            ready = node._steer(cmd, boat, task, ship, {"ship": ship}, 100.0, 10.0, report)
            return report["phase"], ready
        # Starting perfectly alongside is not enough; astern gate is mandatory.
        self.assertEqual(steer(-15, -21.5), ("INTERCEPT_ASTERN", False))
        self.assertEqual(steer(-150, -40), ("ALIGN", False))
        self.assertEqual(steer(-150, -40), ("DOCK", False))
        self.assertEqual(steer(-15, -21.5), ("DOCK", True))
        task["attempt_id"] = 2
        self.assertEqual(steer(-15, -21.5), ("INTERCEPT_ASTERN", False))

    def test_open_water_closed_loop_docking(self):
        # Actual controller collision predictor and Nomoto/surge update,
        # ideal fresh telemetry, one straight-moving ship, no shoreline.
        # This is a numerical smoke test, not Gazebo validation.
        starts = [(-450, -175, 0), (-150, -40, 0), (-15, -21.5, 0),
                  (100, -90, math.pi), (-350, -110, math.pi/2),
                  (200, -300, 0), (-500, -120, math.pi)]
        for initial, noise in itertools.product(starts, (False, True)):
            with self.subTest(initial=initial, noise=noise):
                node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
                node.stations = controller.build_fleet_stations(["pilot_boat_1"])
                node.station_geometry = {"pilot_boat_1": ((3015, -4381), ((3075, -4277), 1.05))}
                node.shore_final_approaches = set()
                node.approach_phases = {}
                node.shore_clearance_m = 130
                node.max_speed, node.max_rudder = 12.0, 0.6109
                node.kp_yaw, node.kd_yaw = 2.8, 10.0
                configure_controller_dynamics(node)
                node.water_routes = types.SimpleNamespace(
                    boxes=[types.SimpleNamespace(distance=lambda *_: 10000.0, inflation_clearance=lambda *_: 10000.0)],
                    clear=lambda *_: True, route=lambda _, goal: [goal])
                task = {"state": "APPROACHING", "mission_type": "BOARD_CAPTAIN", "attempt_id": 1,
                        "target_ship_id": "ship", "dock_side": "starboard_dock",
                        "station": {"x": 3095, "y": -4242, "yaw": -math.pi}}
                x, y, yaw = initial
                rng = random.Random("48:pilot_boat_1") if noise else None
                u, r, dwell = 6.0, 0.0, 0.0
                phases = set()
                for i in range(1500):
                    now, sx = 100.0+i*0.04, i*60.0*0.04
                    boat = {"id": "pilot_boat_1", "x": x, "y": y, "yaw": yaw,
                            "speed": u*10.0, "yaw_rate": r*10.0, "sample_time": now}
                    ship = {"id": "ship", "x": sx, "y": 0.0, "yaw": 0.0, "sample_time": now,
                            "speed": 60.0, "base_speed": 6.0, "remaining_m": 20285-sx,
                            "starboard_dock": {"x": sx-15.0, "y": -21.5}}
                    cmd = types.SimpleNamespace(x=0.0, y=0.0)
                    report = {"reason": "TRACKING"}
                    ready = node._steer(cmd, boat, task, ship, {"ship": ship}, now, 10.0, report)
                    phases.add(report["phase"])
                    dwell = dwell + 0.04 if ready else 0.0
                    if dwell >= 4.0:
                        break
                    for _ in range(2):
                        dt = 0.2
                        u, r = physics.velocity_step(u, r, cmd.x, cmd.y, dt, rng=rng)
                        yaw = controller.wrap_angle(yaw+r*dt)
                        x += u*math.cos(yaw)*dt
                        y += u*math.sin(yaw)*dt
                self.assertGreaterEqual(dwell, 4.0)
                self.assertIn("ALIGN", phases)
                self.assertIn("DOCK", phases)

    def test_physics_hard_station_hold_and_release(self):
        node = physics.BoatPhysicsNode.__new__(physics.BoatPhysicsNode)
        boat = physics.PilotBoatState("pilot_boat_1", 3090, -4240, 0, 2.9,
                                      u=0.2, r=0.05, u_cmd=5.0, delta_cmd=0.5,
                                      ready=True, station_hold=False, planner_state="RETURNING")
        node.boats = {boat.boat_id: boat}
        node.stations = physics.build_fleet_stations([boat.boat_id])
        node.events = types.SimpleNamespace(emit=lambda *_a, **_kw: None)
        node.get_logger = lambda: types.SimpleNamespace(info=lambda _: None)
        node.min_u, node.max_u, node.max_delta = -3, 12.5, 0.61
        node.time_scale, node.dt = 10.0, 0.02
        node.tau_u, node.T, node.K = 1.5, 1.35, 0.36
        node.boat_length, node.min_steering_speed = 18.0, 3.0
        node.noise_enabled = True
        node.surge_sigma, node.yaw_sigma = 0.05, math.radians(0.15)
        node.noise_rng = {boat.boat_id: random.Random(48)}
        held_rng_state = node.noise_rng[boat.boat_id].getstate()
        node.active_ships, node.traffic_sample_time = [], 0.0
        node._set_gz_pose = lambda _: None
        requests = []
        node.set_pose_service = "/world/test/set_pose"
        node.gz_node = types.SimpleNamespace(request=lambda *args: (
            requests.append(args[1]) or True, types.SimpleNamespace(data=True)))
        node._pose_message = lambda b: (b.x, b.y, b.z, b.yaw)
        odom = []
        node._publish_odom = lambda b: odom.append((b.u, b.r))
        def no_guard(*_):
            self.fail("Hard berth hold must bypass motion integration and displacement")
        node._enforce_hard_boundaries = no_guard

        def state(name):
            msg = Message()
            msg.data = json.dumps({"assignments": {boat.boat_id: {"state": name}}})
            node._planner_cb(msg)

        pose = (boat.x, boat.y, boat.z, boat.yaw)
        # Capture at the berth with non-zero velocity and arbitrary yaw.
        # No alignment manoeuvre is allowed, even before RELOADING.
        self.assertTrue(node._at_berth(boat))
        with patch.object(physics, "GzPose", object, create=True), patch.object(
                physics, "GzBoolean", object, create=True):
            node.step_physics()
        self.assertTrue(boat.station_hold)
        self.assertTrue(boat.hold_pose_confirmed)
        self.assertEqual(requests[-1], pose)
        state("STATION_LOCKING")
        state("RELOADING")
        self.assertTrue(boat.station_hold)
        for _ in range(100):
            node._actuator_cb(boat.boat_id, types.SimpleNamespace(x=12.0, y=0.6))
            node._twist_cb(boat.boat_id, types.SimpleNamespace(
                linear=types.SimpleNamespace(x=10.0), angular=types.SimpleNamespace(z=0.5)))
            with patch.object(physics, "GzPose", object, create=True), patch.object(
                    physics, "GzBoolean", object, create=True):
                node.step_physics()
        self.assertEqual((boat.x, boat.y, boat.z, boat.yaw), pose)
        self.assertEqual((boat.u, boat.r, boat.u_cmd, boat.delta_cmd), (0.0, 0.0, 0.0, 0.0))
        self.assertTrue(all(x == (0.0, 0.0) for x in odom))
        self.assertEqual(node.noise_rng[boat.boat_id].getstate(), held_rng_state)
        state("IDLE")
        node.step_physics()
        self.assertTrue(boat.station_hold)
        self.assertEqual((boat.x, boat.y, boat.z, boat.yaw), pose)
        state("APPROACHING")
        self.assertFalse(boat.station_hold)
        self.assertEqual((boat.u_cmd, boat.delta_cmd), (0.0, 0.0))
        node._enforce_hard_boundaries = lambda *_: None
        node._actuator_cb(boat.boat_id, types.SimpleNamespace(x=6.0, y=0.1))
        node.step_physics()
        self.assertGreater(boat.u, 0.0)

    def test_return_to_all_four_berths_with_new_dynamics(self):
        # Actual static shoreline geometry, ideal telemetry, no other ships.
        # Check capture before hitting the hard shoreline exclusion.
        phy = physics.BoatPhysicsNode.__new__(physics.BoatPhysicsNode)
        world = Path(__file__).resolve().parents[1] / "worlds" / "bosporus_world.sdf"
        boxes = phy._load_land_boxes(str(world))
        ids = [f"pilot_boat_{i}" for i in range(1, 5)]
        for bid, noise in itertools.product(ids, (False, True)):
            with self.subTest(boat=bid, noise=noise):
                node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
                configure_controller_dynamics(node)
                node.stations = controller.build_fleet_stations(ids)
                node.shore_final_approaches, node.approach_phases = set(), {}
                node.shore_clearance_m = 130.0
                node.max_speed, node.max_rudder = 12.0, 0.6109
                node.kp_yaw, node.kd_yaw = 2.8, 10.0
                node.water_routes = controller.WaterRoutes(boxes, 130.0)
                station = node.stations[bid]
                offshore = station.offshore_point(130.0, node.water_routes)
                entry, eyaw = station.entry_pose(node.water_routes)
                node.station_geometry = {bid: (offshore, (entry, eyaw))}
                x, y = offshore
                yaw = math.atan2(entry[1]-y, entry[0]-x)
                u, r = 4.0, 0.0
                rng = random.Random(f"48:{bid}") if noise else None
                task = {"state": "RETURNING", "mission_type": "SHORE_PICKUP",
                        "target_ship_id": None, "station": {"x": station.x, "y": station.y,
                                                            "yaw": station.yaw}}
                for i in range(3000):
                    now = 100.0 + i*0.04
                    boat = {"id": bid, "x": x, "y": y, "yaw": yaw,
                            "speed": u*10, "yaw_rate": r*10, "sample_time": now}
                    if physics.station_capture_contains(x, y, station.x, station.y, station.yaw):
                        break
                    cmd = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
                    node._steer(cmd, boat, task, None, {}, now, 10.0, {"reason": "TRACKING"})
                    for _ in range(2):
                        dt = 0.2
                        u, r = physics.velocity_step(u, r, cmd.x, cmd.y, dt, rng=rng)
                        yaw = controller.wrap_angle(yaw+r*dt)
                        end = (x+u*math.cos(yaw)*dt, y+u*math.sin(yaw)*dt)
                        self.assertFalse(any(b.intersects((x, y), end, physics.HULL_CLEARANCE_M)
                                             for b in boxes))
                        x, y = end
                else:
                    self.fail("Boat did not reach its berth within 120 seconds")

    def test_box_inflation_clearance_matches_actual_segment_check(self):
        box = controller.OrientedBox2D(-2400.0, -450.0, 2200.0, 850.0, 0.06)
        start = (-49.77, -1288.94)
        self.assertGreater(box.distance(*start), 160.0)
        clearance = box.inflation_clearance(*start)
        self.assertAlmostEqual(clearance, 128.3595679214)
        self.assertTrue(box.intersects(start, start, 130.0))
        self.assertFalse(box.intersects(start, start, clearance-15.0))
        self.assertTrue(box.intersects(start, start, clearance+0.001))

    def test_logged_navigation_corner_deadlock_escapes(self):
        # Positions from the 18:18:51 run, where the boat was stationary for
        # about five minutes even when there were no nearby cargo vessels.
        # Static actual world, ideal telemetry; no live ROS/Gazebo claim.
        phy = physics.BoatPhysicsNode.__new__(physics.BoatPhysicsNode)
        world = Path(__file__).resolve().parents[1] / "worlds" / "bosporus_world.sdf"
        boxes = phy._load_land_boxes(str(world))
        routes = controller.WaterRoutes(boxes, 130.0)
        starts = [(-53.19, -1287.8, -.81), (-49.77, -1288.94, -.8117)]
        for initial, noise in itertools.product(starts, (False, True)):
            with self.subTest(initial=initial, noise=noise):
                node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
                configure_controller_dynamics(node)
                node.stations = controller.build_fleet_stations(["pilot_boat_1","pilot_boat_2"])
                node.approach_phases, node.shore_final_approaches = {}, set()
                node.shore_clearance_m = 130.0
                node.max_speed, node.max_rudder = 12.0, .6109
                node.kp_yaw, node.kd_yaw = 2.8, 10.0
                node.water_routes = routes
                station = node.stations["pilot_boat_1"]
                node.station_geometry = {"pilot_boat_1": (station.offshore_point(130.0, routes),
                                                          station.entry_pose(routes))}
                x, y, yaw = initial
                u, r = 0.0, 0.0
                rng = random.Random("48:pilot_boat_1") if noise else None
                task = {"state": "RETURNING", "mission_type": "NONE", "target_ship_id": None,
                        "station": {"x": station.x, "y": station.y, "yaw": station.yaw}}
                # 30 seconds, same physics/controller update rates as the simulation.
                for i in range(750):
                    now = 100.0+i*.04
                    cmd = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
                    report = {"reason": "TRACKING"}
                    boat = {"id": "pilot_boat_1", "x": x, "y": y, "yaw": yaw,
                            "speed": u*10, "yaw_rate": r*10, "sample_time": now}
                    node._steer(cmd, boat, task, None, {}, now, 10.0, report)
                    if i == 0:
                        self.assertTrue(report["safe_heading"])
                        self.assertGreater(cmd.x, 11.0)
                        self.assertGreaterEqual(report["shore_check_margin_m"], physics.HULL_CLEARANCE_M)
                    for _ in range(2):
                        u,r = physics.velocity_step(u,r,cmd.x,cmd.y,.2,rng=rng)
                        yaw = controller.wrap_angle(yaw+r*.2)
                        end = (x+u*math.cos(yaw)*.2, y+u*math.sin(yaw)*.2)
                        self.assertFalse(any(b.intersects((x,y),end,physics.HULL_CLEARANCE_M)
                                             for b in boxes))
                        x,y = end
                self.assertGreater(math.hypot(x-initial[0], y-initial[1]), 3500.0)

    def test_returning_boat_inside_capture_envelope_does_not_spin(self):
        node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
        ids = [f"pilot_boat_{i}" for i in range(1, 5)]
        stations = controller.build_fleet_stations(ids)
        for bid, yaw in itertools.product(ids, (0.0, math.pi/2, math.pi, -math.pi/2)):
            station = stations[bid]
            task = {"state": "RETURNING", "station": {"x": station.x, "y": station.y,
                                                         "yaw": station.yaw}}
            boat = {"x": station.x-5.0, "y": station.y+2.0, "yaw": yaw,
                    "speed": 0.1, "yaw_rate": 0.1, "sample_time": 100.0}
            cmd = types.SimpleNamespace(x=12.0, y=0.61, z=1.0)
            report = {}
            self.assertFalse(node._steer(cmd, boat, task, None, {}, 100.0, 10.0, report))
            self.assertEqual((cmd.x, cmd.y, cmd.z), (0.0, 0.0, 0.0))
            self.assertEqual(report["phase"], "STATION_CAPTURE")
            self.assertTrue(report["station_capture_eligible"])

    def test_capture_envelope_fits_all_four_berths(self):
        node = physics.BoatPhysicsNode.__new__(physics.BoatPhysicsNode)
        world = Path(__file__).resolve().parents[1] / "worlds" / "bosporus_world.sdf"
        boxes = node._load_land_boxes(str(world))
        ids = [f"pilot_boat_{i}" for i in range(1, 5)]
        stations = physics.build_fleet_stations(ids)
        for bid, station in stations.items():
            # Distance to a fixed set is 1-Lipschitz: entire envelope including
            # its corners fits inside the safe water area.
            required = physics.HULL_CLEARANCE_M + math.hypot(6.0, 2.5)
            self.assertGreater(min(b.distance(station.x, station.y) for b in boxes), required)
            for dx, dy in [(6.0, 2.5), (-6.0, -2.5), (-5.0, 0.0)]:
                self.assertTrue(physics.station_capture_contains(station.x+dx, station.y+dy,
                                                                station.x, station.y, station.yaw))
            for dx, dy in [(6.01, 0.0), (0.0, 2.51), (0.0, -26.0)]:
                self.assertFalse(physics.station_capture_contains(station.x+dx, station.y+dy,
                                                                 station.x, station.y, station.yaw))
        self.assertGreater(26.0-2*2.5, 2*physics.HULL_CLEARANCE_M)

    def test_controller_station_hold_has_no_steering(self):
        node = controller.BoatControllerNode.__new__(controller.BoatControllerNode)
        for state in ("STATION_LOCKING", "RELOADING", "IDLE"):
            command = types.SimpleNamespace(x=12.0, y=0.61, z=1.0)
            report = {}
            self.assertFalse(node._steer(command, {}, {"state": state}, None, {}, 100, 10, report))
            self.assertEqual((command.x, command.y, command.z), (0.0, 0.0, 0.0))
            self.assertEqual(report["phase"], "STATION_HOLD")

    def test_planner_reload_waits_for_zero_motion_and_never_reapproaches_on_stale_odom(self):
        node = planner.MissionPlannerNode.__new__(planner.MissionPlannerNode)
        m = planner.BoatMission("boat", 3095.0, -4242.0, math.pi)
        m.state, m.mission_type, m.captains_onboard = "RETURNING", "SHORE_PICKUP", 0
        node.hold_status = {}
        node.missions = {"boat": m}
        boat = {"id": "boat", "x": 3090.0, "y": -4240.0, "yaw": 0.3,
                "speed": 0.4, "yaw_rate": 0.0, "sample_time": 100.0}
        node.world_state = {"time_scale": 10, "pilot_boats": [boat], "cargo_ships": []}
        node.boarded_ships, node.disembarked_ships, node.ships_with_captain = set(), set(), set()
        node.retry_history, node.counters = {}, Counter()
        node.completed_boardings = node.completed_disembarkations = 0
        node.shore_reload_sec = 3.5
        node.min_remaining_m = 1800.0
        node.events = types.SimpleNamespace(emit=lambda *_a, **_kw: None)
        node.get_logger = lambda: types.SimpleNamespace(info=lambda _: None)
        assignments = []
        node.assign_pub = types.SimpleNamespace(publish=lambda msg: assignments.append(json.loads(msg.data)))
        def tick(now, speed, fresh=True, ack=True, token=None, pose_confirmed=True):
            boat["speed"] = speed
            if fresh:
                boat["sample_time"] = now
            if ack:
                node.hold_status["boat"] = {
                    "held": True, "pose_confirmed": pose_confirmed,
                    "lock_id": m.station_lock_id if token is None else token,
                    "sample_time": now, "x": boat["x"], "y": boat["y"],
                    "speed_mps": 0.0, "yaw_rate_rad_s": 0.0,
                    "command_speed_mps": 0.0, "command_rudder_rad": 0.0,
                }
            with patch.object(planner.time, "monotonic", return_value=now):
                node._plan_step()
        tick(100, 0.4, ack=False)
        self.assertEqual(m.state, "RETURNING")
        tick(101, 0.0, ack=False)
        self.assertEqual(m.state, "STATION_LOCKING")
        self.assertEqual(m.reload_start_time, 0.0)
        tick(102, 0.0, token=0)
        self.assertEqual(m.state, "STATION_LOCKING")
        tick(103, 0.0, pose_confirmed=False)
        self.assertEqual(m.state, "STATION_LOCKING")
        tick(104, 0.0)
        self.assertEqual(m.state, "RELOADING")
        self.assertEqual(m.reload_start_time, 104.0)
        tick(105, 0.0, fresh=False)
        self.assertEqual(m.state, "RELOADING")
        self.assertEqual(m.reload_start_time, 0.0)
        tick(106, 0.0)
        tick(107, 0.0, ack=False)
        self.assertEqual(m.state, "RELOADING")
        self.assertEqual(m.reload_start_time, 0.0)
        tick(108, 0.0)
        tick(111.4, 0.0)
        self.assertEqual(m.state, "RELOADING")
        tick(111.6, 0.0)
        self.assertEqual(m.state, "IDLE")
        self.assertEqual(m.captains_onboard, 1)
        self.assertTrue(assignments[-1]["assignments"]["boat"]["station_hold"])

    def test_planner_assignability_for_each_state(self):
        node = planner.MissionPlannerNode.__new__(planner.MissionPlannerNode)
        node.world_state = {"time_scale": 10}
        node.min_remaining_m = 1800
        node.pickup_window_m = 6500
        node.recovery_lookahead_m = 2000
        node.transit_midpoint_m = 9500
        node.transfer_dwell_sec = 4.0
        node.retry_history = {}
        node.max_failed_attempts = 3
        node.boarded_ships = set()
        node.disembarked_ships = set()
        node.ships_with_captain = set()
        mission = planner.BoatMission("boat", 0, 0, 0)
        boat = {"x": 0, "y": 0}
        ship = {"id": "ship", "progress_m": 1000, "remaining_m": 6000,
                "starboard_dock": {"x": 0, "y": 20}, "yaw": 0, "speed": 60}

        def select(needed, onboard):
            ship["captains_needed"] = needed
            ship["captains_onboard"] = onboard
            return node._select_best_ship(mission, boat, [ship], set())[2]

        self.assertEqual(select(1, 0), "BOARD_CAPTAIN")
        self.assertEqual(select(1, 1), "NONE")
        node.boarded_ships.add("ship")
        node.ships_with_captain.add("ship")
        self.assertEqual(select(1, 0), "NONE")  # Stale telemetry after local delivery.
        self.assertEqual(select(0, 1), "DISEMBARK_CAPTAIN")
        node.disembarked_ships.add("ship")
        self.assertEqual(select(0, 1), "NONE")  # Stale telemetry after local pickup.
        self.assertEqual(select(0, 0), "NONE")
        node.boarded_ships.clear()
        node.disembarked_ships.clear()
        node.ships_with_captain.clear()
        import time
        key = ("boat", "ship", "BOARD_CAPTAIN")
        node.retry_history[key] = (1, time.monotonic()+20)
        self.assertEqual(select(1, 0), "NONE")
        node.retry_history[key] = (1, time.monotonic()-1)
        self.assertEqual(select(1, 0), "BOARD_CAPTAIN")
        node.retry_history[key] = (3, 0)
        self.assertEqual(select(1, 0), "NONE")
        mission.boat_id = "other_boat"
        self.assertEqual(select(1, 0), "BOARD_CAPTAIN")


class RecoveryPriorityTests(unittest.TestCase):
    def setUp(self):
        self.node = planner.MissionPlannerNode.__new__(planner.MissionPlannerNode)
        n = self.node
        n.world_state = {"time_scale": 10}
        n.min_remaining_m = 1800
        n.pickup_window_m = 6500
        n.recovery_lookahead_m = 2000
        n.transit_midpoint_m = 9500
        n.transfer_dwell_sec = 4.0
        n.max_failed_attempts = 3
        n.retry_history = {}
        n.boarded_ships = set()
        n.disembarked_ships = set()
        n.ships_with_captain = set()
        self.mission = planner.BoatMission("boat", 0, 0, 0)
        self.boat = {"id": "boat", "x": 0, "y": 0,
                     "speed": 6.0, "yaw_rate": 0.0, "sample_time": 100.0}

    def ship(self, sid, remaining, recovery=True, speed=60.0):
        if recovery:
            self.node.boarded_ships.add(sid)
            self.node.ships_with_captain.add(sid)
        return {"id": sid, "progress_m": 20285 - remaining,
                "remaining_m": remaining, "starboard_dock": {"x": 0, "y": 20},
                "yaw": 0.0, "speed": speed,
                "captains_needed": int(not recovery), "captains_onboard": int(recovery)}

    def select(self, ships, etas, reserved=None):
        with patch.object(planner, "intercept_seconds", side_effect=etas):
            return self.node._select_best_ship(
                self.mission, self.boat, ships, reserved or set())

    def test_recovery_first_and_smallest_positive_slack(self):
        near = self.ship("near", 6000)
        urgent = self.ship("urgent", 3600)
        boarding = self.ship("board", 18500, False)
        # near: 100-10-16=74 s slack; urgent:60-30-16=14 s slack.
        chosen, _, mission_type = self.select([near, urgent, boarding], [10, 30, 1])
        self.assertEqual(chosen["id"], "urgent")
        self.assertEqual(mission_type, "DISEMBARK_CAPTAIN")

    def test_unreachable_recovery_not_assigned(self):
        too_late = self.ship("too_late", 3600)
        feasible = self.ship("feasible", 6200)
        chosen, _, _ = self.select([too_late, feasible], [48, 10])
        self.assertEqual(chosen["id"], "feasible")

    def test_reservation_and_capacity_preserved(self):
        first = self.ship("first", 3600)
        second = self.ship("second", 6200)
        chosen, _, _ = self.select([first, second], [10], {"first"})
        self.assertEqual(chosen["id"], "second")
        self.mission.captains_onboard = self.mission.max_captains
        self.assertIsNone(self.select([first, second], [])[0])

    def test_lookahead_only_if_interception_inside_pickup_window(self):
        early = self.ship("early", 8000)
        # At 60 m/s, ETA 30 s brings the ship to 6200 m remaining.
        self.assertEqual(self.select([early], [30])[2], "DISEMBARK_CAPTAIN")
        self.assertEqual(self.select([early], [10])[2], "NONE")
        outside = self.ship("outside", 8600)
        self.assertEqual(self.select([outside], [])[2], "NONE")
        self.node.recovery_lookahead_m = 0
        self.assertEqual(self.select([early], [])[2], "NONE")

    def test_delivery_ranking_preserved(self):
        a = self.ship("a", 15000, False)
        b = self.ship("b", 18000, False)
        chosen, _, kind = self.select([a, b], [20, 10])
        self.assertEqual(chosen["id"], "b")
        self.assertEqual(kind, "BOARD_CAPTAIN")

    def test_early_alongside_waits_for_window_and_completes_normally(self):
        n, m = self.node, self.mission
        ship = self.ship("early", 7000)
        m.target_ship_id, m.mission_type, m.state = "early", "DISEMBARK_CAPTAIN", "APPROACHING"
        m.attempt_id = 1
        m.approach_start_time, m.last_report_time = 90.0, 90.0
        n.missions = {"boat": m}
        n.world_state.update(pilot_boats=[self.boat], cargo_ships=[ship])
        n.hold_status, n.docking_status = {}, {}
        n.counters = Counter()
        n.completed_boardings = n.completed_disembarkations = 0
        n.attempt_timeout_sec = 180
        n.approach_stall_timeout_sec = 20
        n.phase_timeouts = {"DOCK": 20}
        n.report_timeout_sec = 8
        emitted = []
        n.events = types.SimpleNamespace(emit=lambda name, **kw: emitted.append(name))
        n.get_logger = lambda: types.SimpleNamespace(info=lambda _: None, warn=lambda _: None)
        n.assign_pub = types.SimpleNamespace(publish=lambda msg: None)

        def tick(now, remaining):
            ship["remaining_m"] = remaining
            self.boat["sample_time"] = now
            n.docking_status["boat"] = {
                "target_ship_id": "early", "mission_type": "DISEMBARK_CAPTAIN",
                "attempt_id": 1, "sample_time": now, "phase": "DOCK",
                "ready": True, "progress_unit": "m", "progress_value": 0.0,
            }
            with patch.object(planner.time, "monotonic", return_value=now):
                n._plan_step()

        tick(100, 7000)
        self.assertEqual(m.state, "APPROACHING")
        self.assertNotIn("transfer_start", emitted)
        tick(109, 6500)
        self.assertEqual(m.state, "TRANSFERRING")
        tick(113.1, 6250)
        self.assertEqual(m.state, "DEPARTING")
        self.assertEqual(m.captains_onboard, 2)
        self.assertEqual(n.completed_disembarkations, 1)



class FleetConfigurationTests(unittest.TestCase):
    def test_four_berths_are_clear_and_preserve_first_two(self):
        ids = [f"pilot_boat_{i}" for i in range(1, 5)]
        stations = physics.build_fleet_stations(ids)
        base = physics.build_fleet_stations(ids[:2])
        self.assertEqual({i: stations[i] for i in ids[:2]}, base)
        node = physics.BoatPhysicsNode.__new__(physics.BoatPhysicsNode)
        node.stations = stations
        world = Path(__file__).resolve().parents[1] / "worlds" / "bosporus_world.sdf"
        boxes = node._load_land_boxes(str(world))
        self.assertTrue(boxes)
        for i, station in stations.items():
            point = (station.x, station.y)
            self.assertFalse(any(b.intersects(point, point, physics.HULL_CLEARANCE_M) for b in boxes))
            boat = physics.PilotBoatState(i, station.x, station.y, 0, station.yaw)
            self.assertTrue(node._at_berth(boat))
        for a, b in zip(ids, ids[1:]):
            self.assertGreaterEqual(math.hypot(stations[a].x-stations[b].x,
                                               stations[a].y-stations[b].y), 26.0)

    def test_launch_broadcasts_same_fleet_to_all_four_nodes(self):
        import importlib.util
        path = Path(__file__).resolve().parents[1] / "launch" / "pilot_system.launch.py"
        class LaunchConfig:
            def __init__(self, name):
                self.name = name
            def perform(self, context):
                return context[self.name]
        fake = {
            "launch": module("launch", LaunchDescription=lambda actions: actions),
            "launch.actions": module("launch.actions",
                                     DeclareLaunchArgument=lambda *a, **kw: kw,
                                     OpaqueFunction=lambda **kw: kw),
            "launch.substitutions": module("launch.substitutions",
                                           LaunchConfiguration=LaunchConfig),
            "launch_ros": module("launch_ros"),
            "launch_ros.actions": module("launch_ros.actions", Node=lambda **kw: kw),
        }
        spec = importlib.util.spec_from_file_location("test_fleet_launch", path)
        launch_mod = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, fake):
            spec.loader.exec_module(launch_mod)
        for count in (2, 3, 4):
            context = dict(boat_count=str(count), dynamics_noise='true', dynamics_seed='48',
                           nomoto_K='0.36', nomoto_T='1.35', boat_length_m='18.0',
                           min_steering_speed_mps='3.0', surge_tau='1.5', kd_yaw='10.0')
            nodes = launch_mod._launch_fleet(context)
            self.assertEqual(len(nodes), 4)
            self.assertEqual({n["name"] for n in nodes}, {
                "boat_physics_node", "mapping_node", "mission_planner_node", "boat_controller_node"})
            expected = [f"pilot_boat_{i}" for i in range(1, count + 1)]
            self.assertTrue(all(n["parameters"][0] == {"fleet_ids": expected} for n in nodes))
            params = {n['name']: n['parameters'] for n in nodes}
            self.assertEqual(params['boat_physics_node'][1], params['boat_controller_node'][1])
            self.assertEqual(params['boat_physics_node'][2], {'dynamics_noise': True, 'dynamics_seed': 48})
            self.assertEqual(params['boat_controller_node'][2], {'kd_yaw': 10.0})
            self.assertEqual(len(params['mission_planner_node']), 1)
            self.assertEqual(len(params['mapping_node']), 1)
        with self.assertRaises(ValueError):
            launch_mod._launch_fleet({"boat_count": "5"})


if __name__ == "__main__":
    unittest.main()
