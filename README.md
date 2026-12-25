# DOZorin

[![tests](https://github.com/Porkchop911/DOZorin/actions/workflows/tests.yml/badge.svg)](https://github.com/Porkchop911/DOZorin/actions/workflows/tests.yml)

A control and autonomy stack for the **Hiwonder ROSOrin**, a mobile robot with mecanum wheels, a 5-axis arm, a lidar and a depth camera. Written from scratch in Python on ROS 2 Humble, it replaces the vendor software from the serial protocol up to mapping, navigation and arm control. A language model drives the robot through about 40 tools whose limits are enforced on the robot, not in the prompt.

![The robot explores a simulated lab, finds itself again after being moved, and drives to a goal](docs/img/sim_demo.gif)

*The mapping, localization and navigation code in the included 2D simulator, with wheel slip and lidar noise. Left: the simulated lab. Right: only what the robot knows.*

## Try it without a robot

```bash
git clone https://github.com/Porkchop911/DOZorin.git && cd DOZorin
python -m pip install -e "hwr_core[dev]"
python tools/sim_demo.py --gif run.gif      # the run above, in under a minute
python -m pytest -q hwr_core                # the test suite
```

The demo explores an unknown room, gets moved without being told, finds itself on its own map and drives to a goal. In ten runs with different random noise it always mapped at least 98% of the floor, found itself to within about 10 cm and stopped within 13 cm of the goal.

## What's inside

| Layer | What it does |
|---|---|
| Serial protocol | Clean-room driver for the robot's STM32 controller board. Its frames match 12 recorded vendor frames byte for byte, with 2 checksum errors in 8,623 frames on the robot |
| Base | Mecanum kinematics, command priorities, speed limits, watchdog and emergency stop |
| Odometry | Laser scan matching fused with commanded speed and the IMU, because the board reports no wheel encoders |
| Mapping | Occupancy grid with scan-to-map correction |
| Localization | Particle filter with global relocalization |
| Navigation | Costmap, A* planner, holonomic controller, bounded replanning |
| Exploration | Ranks map frontiers by new information, clearance and travel cost |
| Arm | Forward and inverse kinematics, cube detection from the camera on the arm, pick, place and stack |
| Agent | Authenticated HTTP gateway, command line and MCP tools, so a model can call `turn`, `goto_place` or `pick` |

```mermaid
flowchart LR
  A["LLM agent or CLI (PC)"] -->|HTTP, token| G[hwr_gateway]
  subgraph Robot["Robot: Jetson Orin Nano, ROS 2"]
    G --> N["navigation, exploration, arm"]
    S["lidar, depth camera, IMU"] --> O["odometry, mapping, localization"] --> N
    N --> B["base: priorities, limits, watchdog, stop"] --> D["driver: serial protocol"]
  end
  D --> M["STM32 board: wheels, servos, IMU"]
```

`hwr_core` holds the algorithms and has no ROS imports, so they run and are tested on any PC; that is what the test suite and the simulator above cover. The ROS packages in `ros2_ws` wrap it for the robot and are built and run there, not in the automatic checks.

**The model decides what to do, code decides how.** Loops that need a check at every step run on the robot, and the model makes one call. "Turn around" went from 15 model calls and 73 s to 3 calls and 19 s that way.

## Results on the robot

| Task | Result |
|---|---|
| Turns of 90, 180 and 360 degrees | Within 4 degrees by odometry |
| Relocalization on a saved map | Recovered its pose from a standing start; the trials that carry the robot across the room are still open |
| Navigation | Goals up to 1 m across a furnished room. After one contact with a chair, the robot refuses to move on stale or unclear sensor data |
| Picking cubes off the floor | 12 of 14 near-vertical picks held; 8 of 8 in the last session |
| Stacking three cubes from one command | 3 of 25 attempts, so not reliable yet. The best took 41 s |
| Collecting socks into a basket | The loop runs end to end: find, grip, carry, drop over the rim, go back. 15 of 17 grips held in the last session; deliveries were confirmed one at a time by the person watching, never a whole room in one run. Distant socks are often missed, and a sweatshirt can read as a sock |

![Three cubes on the floor before the run, and the finished tower seen from above](docs/img/cube_stack.jpg)

*A successful stack, seen from the camera on the arm: before and after one command.*

This is a research prototype for one robot, run with a person beside it. Each phase in [`plan/`](plan/00-masterplan.md) has an acceptance test, and a box is only ticked once its evidence exists.

## Run it on the robot

The factory software stays installed. `deploy/takeover.sh` stops it and frees the hardware, `deploy/handback.sh` restores it.

```bash
export ROBOT_IP=<your robot>
deploy/sync.sh                                         # copy the repository to ~/hwr on the robot
deploy/remote.sh "cd ~/hwr && ./deploy/build.sh"       # build the ROS packages
```

On Windows, use `sync.ps1` and `remote.ps1`. Then copy `config/hwr.env.example` to `config/hwr.env`, set your own gateway token, and follow the [runbook](docs/RUNBOOK.md).

## Repository

| Path | Content |
|---|---|
| `hwr_core/` | Protocol, kinematics, safety, odometry, mapping, localization, navigation and arm control, with the tests |
| `ros2_ws/src/` | 14 ROS 2 packages: driver, base, sensors, mapping, navigation, arm, gateway, agent tools and more |
| `tools/` | Simulator, simulated demo, live test scripts and diagnostics |
| `cli/`, `deploy/` | Command line, sync, build, takeover and handback |
| `docs/` | [Runbook](docs/RUNBOOK.md) and [protocol notes](docs/PROTOCOL.md) |
| `plan/` | Phase plans with acceptance tests, [design decisions](plan/92-decisions.md) and [working rules](plan/91-conventions.md) |
| `evidence/` | Photos, logs and measurements behind the ticked boxes. This robot drove around a private home, so everything that shows rooms, people or floor plans is left out, including whole folders such as the navigation phase. Links in `plan/` that point into them have no target here |

The camera driver and the lidar driver are the vendor's. Everything above them is this project's own code: the vendor software was only read as a specification ([reference sheet](plan/90-clean-room-reference.md)), never copied.

This stack also runs the robot in [ColonyPicker](https://github.com/Porkchop911/ColonyPicker_Metahackathon), where the arm picks microbial colonies off agar plates.
