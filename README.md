# ME48B | Autonomous pilot boats in the Bosphorus

Two to four autonomous pilot boats deliver pilots to cargo ships, pick them up near the end of a transit, and return to a shore station when they need a pilot. A boat can also take a pilot directly from one cargo ship to another.

## Navigation corner deadlock fix

In run run_20261220_181851_807864_27994.jsonl the first pilot boat stopped
near (-50, -1289) for about 303 s with NO_COLLISION_FREE_HEADING, even when
no cargo ship was nearby. The point's Euclidean distance to the shoreline
box was 160.1 m, but its permitted rectangular inflation was 128.4 m.
The safety-heading check inflated the box by 130 m, placing the starting
point inside the buffered box and rejecting every direction.

The adaptive soft margin now uses the exact box-axis clearance
max(abs(local_x)-hx, abs(local_y)-hy), consistent with entry_fraction.
The hard 10 m hull buffer is unchanged. If the vessel is already
inside the additional 5 m comfort buffer, it may use the hard margin to
exit, only when the start itself is clear at that margin. The dynamics,
noise parameters, traffic, mission assignment, cargo guard and station
hold logic are unchanged. Run diagnostics now include the actual
rectangular clearance and selected margin.

Validation: 40 automated tests pass, including four 30-second replays from
two recorded near-corner poses with noise on/off; each traveled >3500 m
with no hard shoreline intersection in ideal telemetry and no cargo
traffic. This verifies escape, not the entire live return/docking process.
One exploratory longer no-noise replay reached the station vicinity but
did not capture its berth within 150 s. Live Gazebo validation is required.

**Use the existing ~/me48b/ME48B_final workspace for all future updates.**
Stop the previous simulation, extract this source archive over that
workspace's src/ and rebuild. Leave run_logs/ and baseline archives intact.

## Shore waiting hotfix (after final dynamics integration)

A stationary-looking boat could still be in RETURNING, outside the old
1.25 m radius, and turn for many seconds under the slower Nomoto dynamics.
The controller, physics and mission planner now share a capture envelope
of ±6 m along the berth's nominal heading and ±2.5 m across it (12 x 5 m).
At the centralized station the 26 m berth spacing leaves at least 21 m
between parked boat centers; all four envelopes have shoreline clearance
greater than the 10 m hull radius. The physics node latches the existing
hard hold immediately on entry while RETURNING, preserving actual position
and yaw (no teleport), zeroing surge, yaw rate, and commands, and skipping
all integration and noise. The planner confirms the same envelope before
reloading; the controller does not steer inside it. Motion after a valid
new assignment is unchanged. Traffic, Nomoto coefficients, noise, controller
gains, and mission ranking are unchanged. Run logs add capture eligibility,
station distance and measured yaw rate to support diagnosis.

The original dynamics archive remains separately available. On a clean
shutdown of the pilot system, traffic and Gazebo, extract this complete
archive into the existing ~/me48b/ME48B_final workspace and build.
The 38 offline tests include all 16 near-berth orientation/boat cases,
offset-pose station locking, planner acknowledgement, and clearance tests.
Live Gazebo validation and the affected run log are still required to
confirm the observed behavior is from near-berth convergence rather than
another running node or a Gazebo pose synchronization problem.

## Final dynamics integration (F4 + Nomoto)

This source package merges the speed-dependent maneuvering model from the
team member's archive final_project_me_48-main_vin.zip (commit
a8f8e2a00429a0b64e2a242d3d19c919f5a69c03) into the existing F3/F4 code.
The mission planner, traffic manager, mapping node, routes, world, boat and
cargo models are byte-for-byte unchanged from F3/F4. The previous F4 live
performance remains a separate baseline; do not label it as a result of
this merged revision.

For the active workspace, extract this archive (which contains src/) into
~/me48b/ME48B_final. Use that directory instead of ME48B_friend in the
commands below. A clean build and three fresh terminals are recommended.

    ros2 launch final_project_me_48 pilot_system.launch.py boat_count:=4 dynamics_noise:=true dynamics_seed:=48

Use boat_count:=2 or 3 for the corresponding configuration. The old default
of two boats is retained. For a deterministic no-disturbance experiment,
use dynamics_noise:=false (the speed-dependent dynamics remain enabled).

* Speed-dependent yaw: effective steering speed v = max(abs(u), 3 m/s),
  K_eff = 0.36 * sign(u) * v / 18, T_eff = 1.35 * 18 / v; sign is negative
  for u < -0.05 m/s. The surge time constant remains 1.5 s.
* Physics integrates the friend's Euler updates at 50 Hz wall time;
  its simulation time step is 0.02 * time_scale. Physics-only disturbances
  use the friend's sqrt(dt) scaling, 0.05 surge sigma and 0.15 degree yaw-rate
  sigma (the yaw disturbance is speed-scaled at low speed). Noise is
  enabled by default, with separate seeded RNG streams by boat ID.
  These are synthetic disturbances, not calibrated wind, wave or current models.
* The collision predictor uses identical Nomoto and surge parameters and
  the friend's nominal exponential response approximation. It does not sample
  disturbances and is not a collision-free guarantee.
* A capped minimum desired forward speed of 2 m/s is used during ordinary
  transit where allowed; the minimum is disabled near the station, on
  departure/final berth approach, in the ALIGN phase and during docking.
  The hard berth hold bypasses integration, including disturbances.
* Heading yaw-rate damping was retuned from 0.70 to 10.0 (kp remains 2.8).
  The original damping failed 3 of 4 existing numerical docking scenarios
  with the new dynamics. Docking gates/tolerances and mission deadlines are
  unchanged. Both prediction and control use the same gain.
* The launch file shares nominal model parameters between physics and
  controller. Available parameters: nomoto_K, nomoto_T, boat_length_m,
  min_steering_speed_mps, surge_tau and kd_yaw. Defaults above are recommended
  until live tuning. The two dynamics configuration events record these
  parameters and noise settings in the existing run JSONL.

Validation: 36 automated tests, including 14 ideal open-water docking scenarios
(7 starts with noise on/off) and 8 returns to the actual four berth positions
(with noise on/off), pass without live ROS 2 or Gazebo. The return tests use
static shoreline collision geometry and ideal telemetry; they do not model
other vessels. The full system requires a live run to verify timings, traffic
interaction and safety guards. Use the same traffic seed 48, interval 600,
jitter 60, time scale 10, and comparable duration when evaluating against F4.

## Requirements

Use Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), and `colcon`. The boat physics node imports the Python modules `gz.transport13` and `gz.msgs10`. Use the system Python for the ROS and Gazebo bindings. Setup references are the [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and the [Gazebo Harmonic installation guide](https://gazebosim.org/docs/harmonic/install_ubuntu/).

## Extract and build

Extract the ZIP contents into the existing `~/me48b/ME48B_friend` workspace (overwrite the previous source files); the package must be at `~/me48b/ME48B_friend/src/final_project_me_48`. The package directory contains `CMakeLists.txt`, `package.xml`, `scripts/`, `models/`, `worlds/`, and `launch/`.

Run the following in a fresh Bash terminal. The build selects the existing source package and creates a local `install/` directory.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42

cd ~/me48b/ME48B_friend
/usr/bin/python3 -c 'import rclpy, gz.transport13; from gz.msgs10 import entity_factory_pb2'
gz sim --versions
colcon build --packages-select final_project_me_48
```

The import should exit silently, the Gazebo version list should include 8.x, and the build should report one finished package. If the import fails on `gz` and the OSRF Gazebo APT repository is configured, install `python3-gz-transport13` and `python3-gz-msgs10`. The ROS commands below all use domain 42 so the nodes can discover one another.

## Run the simulation

Keep all three terminals open. For a clean run, stop any previous instances of the world, traffic manager, and pilot launch before starting.

### Terminal 1 · Gazebo world

Use the build terminal or open a new one.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
cd ~/me48b/ME48B_friend
source install/local_setup.bash

gz sim --force-version 8 -r src/final_project_me_48/worlds/bosporus_world.sdf
```

### Terminal 2 · Cargo traffic

Start this once the Bosphorus world is open.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
cd ~/me48b/ME48B_friend
source install/local_setup.bash

ros2 run final_project_me_48 traffic_manager_node.py --ros-args -p traffic_seed:=48 -p base_spawn_interval_sec:=600.0 -p base_spawn_jitter_sec:=60.0
```

### Terminal 3 · Pilot boats

Start this when Terminal 2 shows the first `Spawned: cargo_...` message.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
cd ~/me48b/ME48B_friend
source install/local_setup.bash

ros2 launch final_project_me_48 pilot_system.launch.py
```

Look for `pilot_boat_1` and `pilot_boat_2` in the Gazebo Entity Tree. The launch starts boat physics, mapping, the mission planner, and the boat controller. `Assigned BOARD_CAPTAIN` confirms a delivery assignment and `BOARD_CAPTAIN complete` confirms the delivery.

To inspect the traffic and planner data, open a fourth terminal, source ROS, and set the same domain.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42
ros2 topic echo /traffic/ships --once
ros2 topic echo /planner/assignments --once
```

## How the system works

| Component | Role |
|---|---|
| Traffic manager | Spawns and moves northbound and southbound cargo ships and publishes their poses, speeds, and remaining route distance on `/traffic/ships`. |
| Mapping | Combines ship telemetry, pilot-boat odometry, and shoreline geometry into `/mapping/world_state`. |
| Mission planner | Assigns deliveries and pickups, tracks pilot counts, and reserves one bot per target ship. |
| Boat controller | Plans routes around land, approaches a moving ship from astern, matches its heading and speed, and checks the next 0.8 seconds in terminal approaches or 2.6 seconds in normal navigation for conflicts with moving hulls. |
| Boat physics | Integrates each bot's motion, publishes its odometry, updates its Gazebo pose, and logs `Cargo hull guard` when the hull protection intervenes. |

Each bot starts with one pilot and can carry up to two. Both boats operate from adjacent berths at the centralized Kadikoy station. Both can serve either traffic direction and recover pilots from eligible ships. An empty boat can reload at its shore station.

`DISEMBARK_CAPTAIN complete` records a pickup from a cargo ship. A following `BOARD_CAPTAIN complete` on the same boat can show a direct ship-to-ship handoff if there is no intervening shore pickup. The planner tracks which ships have already received a pilot and which currently have one onboard. Use `ships_with_captain` in `/planner/assignments` to check current occupancy. The traffic manager publishes two integer fields in every cargo ship entry: `captains_needed` and `captains_onboard`. Each ship starts at (1, 0). After a confirmed delivery (the existing docking dwell completes), it publishes (1, 1) for one telemetry sample, then (0, 1). After a confirmed recovery the state becomes (0, 0) and remains there for the rest of that transit. During (1, 1), neither delivery nor pickup is eligible. The old `needs_pilot` field is a derived boolean alias for `captains_needed`. The planner repeatedly publishes completed delivery and recovery histories in `/planner/assignments`; the traffic manager merges these idempotently and mapping forwards the status fields unchanged. Start a clean run with all nodes from this version together.

To test the state transition logic without ROS or Gazebo, run `python3 -m unittest discover -s tests -v` from the package directory.

## Historical live-test status (before the dynamics integration)

An earlier recorded live run completed **17 deliveries, 7 pickups from cargo ships, and 8 shore pickups** across the two boats. It demonstrated ship-to-ship transfer in both directions.
Rarely some crashes occur and the crashed pilot boat becomes unusable.

## Phase-aware navigation, retries, and permanent run events

This revision keeps the two boats and the centralized Kadikoy berths. It retains the
synchronized cargo captain fields and adds mandatory navigation gates per assignment:

- STATION_EXIT when the berth needs clearing;
- INTERCEPT_ASTERN: intercept the moving point 150 m astern of the model origin and
  40 m outboard; the boat must enter the stern gate before moving on;
- ALIGN: match heading and speed outside the stern;
- DOCK: follow the existing side docking controller and transfer tolerances, with finer heading candidates (2-degree increments near the nominal heading).

The planner monitors the controller's reported intercept ETA, phase-specific
alignment/docking error, or berth-exit distance instead of distance to the cargo
center. Default no-progress deadlines are 30 s for intercept/station exit, 25 s
for alignment, and 20 s for docking (elapsed wall-clock/host seconds).
A 180 s overall attempt deadline remains. An assignment uses a unique attempt ID
so late docking reports cannot confirm a new mission. A failed boat/ship/mission
pair is put on a 20 s cooldown; after three failures that pair is not assigned
again while the ship is active. Another boat remains eligible. These parameters
are declared in the mission planner and can be set at startup.

### Persistent run log

Start Gazebo first, then the traffic manager, then the pilot launch as above.
Run all of them from the same workspace directory. The traffic manager creates a
new unique JSONL file under `run_logs/`; the pilot nodes automatically append to
that same file via the hidden active-run marker. Alternatively, set
`ME48B_EVENT_DIR` to the same absolute directory in every terminal before
starting, and optionally set an identical `ME48B_RUN_ID` to coordinate processes.
Use a fresh run ID, or leave it unset to create a new timestamped file each run.
Stop all old nodes before starting a new run.

The file contains one JSON object per event, including timestamps and node name:

- cargo spawn, despawn, spawn failure, and captain-state transitions;
- mission assignment, attempt ID, failure reason, cooldown and transfer events;
- controller navigation phase changes and diagnostics (once per second per
  active boat plus phase changes), including moving-target coordinates, waypoint,
  ETA/phase error, heading/speed errors, clearance, command and blocking reason;
- cargo hull and land guard interventions (log records rate-limited to 1 Hz per
  boat/obstacle; the physics summary counts all guard intervention ticks);
- final planner, traffic and physics summaries, plus node-stop events.

Events are appended during execution and synchronized on normal shutdown, rather
than held in RAM until the end. On an abrupt kill, already-written records can
survive but final summary records cannot be guaranteed. Run logs survive colcon
builds and are not placed in the build or install folders.

Find the most recent run after stopping the nodes:

```bash
ls -t run_logs/*.jsonl | head -1
```

The automated tests exercise the actual planner selector, controller phase gates
with transport substitutes, simplified closed-loop open-water docking with a single cargo ship, captain lifecycle, phase-progress watch, and shared
event file. They do not replace a live ROS 2/Gazebo run.

```bash
cd src/final_project_me_48
python3 -m unittest discover -s tests -v
```

### Confirmed station lock while reloading and idle

State sequence for shore pickup:
`RETURNING -> STATION_LOCKING -> RELOADING -> IDLE`.

A returning boat is captured within 1.25 m of its berth. No final yaw alignment
is required. It retains its position and current yaw exactly; surge velocity,
yaw rate, commanded speed, and commanded rudder are all zero. Both actuator
and Twist commands are ignored, and the physics integrator and displacement
guards are bypassed while held. The controller independently commands zero.
This is a kinematic hold of the static Gazebo model, not a mooring-force model.

The entry waypoint is acquired within 5 m without a mandatory stop or yaw
alignment. The planner enters STATION_LOCKING before attempting the transfer.
A fresh report from /physics/station_hold must match the current lock ID,
confirm a successful Gazebo set_pose service response, and contain zero
motion and commands. Fresh stationary odometry within the berth is also
required. The 3.5-second loading dwell starts only after these checks.
If data or confirmation becomes stale during loading, the timer resets
while the boat remains held. The hold continues in IDLE, and releases
when a new navigation mission is assigned.

Use `ros2 topic echo /physics/station_hold` to inspect held, pose_confirmed,
lock_id, x, y, yaw, speed_mps, yaw_rate_rad_s, command_speed_mps, and
command_rudder_rad for both boats. The pose confirmation reports service
acceptance rather than independent Gazebo ground-truth measurement.
Events include station_hold_enter, station_pose_confirmed,
shore_lock_requested, shore_hold_confirmed, shore_reload_start,
shore_reload_paused, shore_pickup and station_hold_exit.
The automated tests use ROS/Gazebo transport substitutes; this revision
has not yet been tested in the live simulator.

## Baseline B0 — reduced demand, non-blocking spawning and improved recovery priority

The revised B0 includes deadline-aware recovery prioritization. The original
B0 archive and its measured run are retained as **B0-legacy**, not as results
for this revised code. Traffic, the two-boat fleet, shore lock, docking,
navigation and boat physics are unchanged from B0-legacy.

| Parameter | Prior reference | B0 |
|---|---:|---:|
| Number of boats | 2 | 2 |
| Time scale | 10x | 10x |
| Per-direction nominal wall-time interval | 36 s | 60 s |
| Per-direction wall-time jitter | +/-6 s | +/-6 s |
| Nominal total spawn demand | 3.33/min | 2/min |
| Spawn handling | Blocking CLI | Background CLI worker |
| Traffic seed | Unseeded | 48 |

At 10x, ROS parameters base_spawn_interval_sec=600.0 and
base_spawn_jitter_sec=60.0 produce 60 +/- 6 wall seconds per direction.
Changing time_scale changes those derived wall-time intervals. Existing
spacing and constant-speed selection rules are preserved; actual arrivals
can differ from nominal due to spacing, failed requests and simulation timing.

The ROS timer submits Gazebo create commands to a two-thread executor. Each
direction may have only one pending request. Until the command completes,
existing ships keep moving and publishing telemetry. The main ROS thread
polls completed futures, adds positively acknowledged models to active_ships,
and schedules the next arrival. Failed requests retry after five seconds
without changing the desired random speed. Only shutdown waits for outstanding
workers (CLI timeout three seconds). This changes cargo creation only;
per-ship Gazebo set_pose service requests remain synchronous.

Per-direction, seeded random generators make the requested speed and
interval sequences reproducible. They are separated by lane and by sampling
purpose. Equal seeds do not guarantee identical actual Gazebo arrival times
or speed caps under different runtime load. Compare actual logged arrivals
and speeds, and repeat each case if needed.

New event records: traffic_config, cargo_spawn_request, cargo_spawn success/failure
latency_s, and traffic_telemetry_gap (gap or sample age over 0.45 s).
The final traffic_summary includes telemetry_count, max_telemetry_gap_s,
and max_telemetry_sample_age_s.

### Improved recovery prioritization (revised B0)

* Recovery remains strictly ahead of boarding among feasible, unreserved
  missions. Available captain capacity, status consistency, retry cooldown,
  the 1800 m minimum route distance and the existing delivery ranking remain.
* For recovery, use positive deadline slack in host seconds:
  `slack = remaining_m / ship_speed - (intercept_eta + transfer_dwell + 12 s)`.
  Select the smallest positive slack; ETA plus retry penalty breaks ties.
  This prefers an urgent feasible recovery over an easy but less urgent one.
* The new `recovery_lookahead_m` parameter defaults to 2000 m. A recovery
  may be assigned at up to 8500 m remaining (6500 + 2000), but only when the
  estimated stern interception occurs within the original 6500 m window.
  Transfer cannot start before the original 6500 m window even if the boat
  arrives early; a confirmed early docking follows alongside and waits.
* Active missions are not preempted. No fleet size change or docking-gate
  relaxation is introduced. The improvement is a hypothesis until a live
  comparative test verifies it; some recoveries may still be missed.
* The planner emits `mission_policy_config` and adds lookahead assignment
  and time-to-exit fields to `mission_assigned` events.

### Experiment matrix

| Case | Boats | Mission policy | Traffic | Status |
|---|---:|---|---|---|
| B0-legacy | 2 | Original recovery-first, ETA-ranked | B0 | Measured (old run) |
| B0 | 2 | Improved deadline slack + lookahead | B0 | Live run pending |
| F3 | 3 | Same as revised B0 | B0 | Planned |
| F4 | 4 | Same as revised B0 | B0 | Planned |

Treat revised B0 as the reference for subsequent fleet experiments after
collecting a new performance log. Do not reuse B0-legacy metrics for revised
B0. The old run `run_20261220_141115_179849_16761.jsonl` lasted about 14 min
47 s and had 12/21 boarded completed routes, 8/21 fully serviced routes, and
4 ships that exited with a captain. For a direct comparison, use the same
run duration and parameters; alternatively repeat both cases using a longer
fixed interval and report the active ships separately.

Use the same seed (48), time scale, 60 +/- 6 second nominal traffic interval,
initial captain inventory per boat and world. Keep the pilot launch delay
relative to traffic startup consistent. Record each run for the same elapsed
duration (e.g. 20 wall minutes from traffic startup). Use completed routes
as the denominator for coverage, and report the unfinished active traffic
separately. Collect deliveries, captain recoveries, shore pickups, captains
lost on despawn, mission failures, transfer interruptions, station lock
success, guard intervention ticks and telemetry gap statistics. The older
run with 36-second arrivals and blocking spawning is a historical reference,
not a controlled comparison isolating either modification.

### Validation

All 29 automated tests passed using lightweight ROS/Gazebo substitutes
(`python3 -m unittest discover -s tests -v` from the package directory).
The new tests cover deadline ordering, unreachable recovery rejection,
reservation/capacity, lookahead eligibility, the unchanged delivery ranking,
and waiting for the original window before transfer. No live ROS 2/Gazebo
execution is available in the development environment; verify revised B0 with
the same world before collecting fleet-comparison results.

## Configurable fleet experiment (F3/F4)

The only runtime code changes relative to revised B0 are fleet configuration
in boat_physics_node.py and pilot_system.launch.py. All four pilot-system
nodes receive the identical list of fleet IDs. The original two berths stay
unchanged; a third is generated at (3095, -4294), and a fourth at
(3095, -4320), spacing 26 m. Each boat starts with one captain as before.
The launch default remains two boats.

    ros2 launch final_project_me_48 pilot_system.launch.py boat_count:=3

For four boats use boat_count:=4; for B0 use boat_count:=2. Keep traffic
parameters 600.0, 60.0 and seed 48, effective 60 ± 6 wall seconds per lane,
and time scale 10. Compare the F3 run with measured revised B0's 638.387 s
wall duration from traffic startup, and approximate 8-second pilot launch
delay. The third boat necessarily adds an initial captain and its own berth.
This is the fleet-size experiment, not a new assignment or navigation policy.

31 automated tests pass, including shared launch parameters and four berth
clearance checks with the existing SDF. Live ROS/Gazebo fleet behavior still
requires testing.
