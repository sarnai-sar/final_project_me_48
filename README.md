# ME48B | Autonomous pilot boats in the Bosphorus

Two autonomous pilot boats deliver pilots to cargo ships, pick them up near the end of a transit, and return to a shore station when they need a pilot. A boat can also take a pilot directly from one cargo ship to another.

## Requirements

Use Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8), and `colcon`. The boat physics node imports the Python modules `gz.transport13` and `gz.msgs10`. Use the system Python for the ROS and Gazebo bindings. Setup references are the [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and the [Gazebo Harmonic installation guide](https://gazebosim.org/docs/harmonic/install_ubuntu/).

## Extract and build

Extract the ZIP under `~/me48b` so that the package is at `~/me48b/final_project_me_48`. Adjust the `cd` commands if you use another location. The project directory contains `CMakeLists.txt`, `package.xml`, `scripts/`, `models/`, `worlds/`, and `launch/`.

Run the following in a fresh Bash terminal. `--paths .` selects the package at this directory. The build creates a local `install/` directory.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42

cd ~/me48b/final_project_me_48
/usr/bin/python3 -c 'import rclpy, gz.transport13; from gz.msgs10 import entity_factory_pb2'
gz sim --versions
colcon build --paths . --packages-select final_project_me_48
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
cd ~/me48b/final_project_me_48
source install/local_setup.bash

gz sim --force-version 8 -r worlds/bosporus_world.sdf
```

### Terminal 2 · Cargo traffic

Start this once the Bosphorus world is open.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
cd ~/me48b/final_project_me_48
source install/local_setup.bash

ros2 run final_project_me_48 traffic_manager_node.py
```

### Terminal 3 · Pilot boats

Start this when Terminal 2 shows the first `Spawned: cargo_...` message.

```bash
source /opt/ros/jazzy/setup.bash
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
cd ~/me48b/final_project_me_48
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
| Boat controller | Plans routes around land, approaches a moving ship from astern, matches its heading and speed, and checks the next 1.5 seconds for conflicts with moving hulls. |
| Boat physics | Integrates each bot's motion, publishes its odometry, updates its Gazebo pose, and logs `Cargo hull guard` when the hull protection intervenes. |

Each bot starts with one pilot and can carry up to two. Boat 1 operates from Sarayburnu and delivers pilots to northbound ships. Boat 2 operates from Harem and delivers pilots to southbound ships. Each can recover a pilot from a ship traveling in the other direction when the ship is within the pickup window and the bot can reach it in time. An empty boat can reload at its shore station.

`DISEMBARK_CAPTAIN complete` records a pickup from a cargo ship. A following `BOARD_CAPTAIN complete` on the same boat can show a direct ship-to-ship handoff if there is no intervening shore pickup. The planner tracks which ships have already received a pilot and which currently have one onboard. Use `ships_with_captain` in `/planner/assignments` to check current occupancy. The traffic manager's `needs_pilot` flag does not update after delivery in this snapshot.

## Live-test status

The latest recorded live run completed **17 deliveries, 7 pickups from cargo ships, and 8 shore pickups** across the two boats. It demonstrated ship-to-ship transfer in both directions.
Rarely some crashes occur and the crashed pilot boat becomes unusable.
