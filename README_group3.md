# README group3

---

## Task 1: Inverse Kinematics

This task implements inverse kinematics (IK) for the EduBot arm. It is split across three files, each building on the previous:

1. `inverse_kinematics.py` — the core IK solver (pure library, no ROS)
2. `IK_poses.py` — ROS node that drives the robot through four feasible poses using the IK solver
3. `elbow_configs.py` — ROS node that demonstrates multiple arm configurations (elbow-up / elbow-down) for each of the same four poses

---

### Part 1: `inverse_kinematics.py` — The IK Solver

#### What it does

This file implements the full kinematic model of the EduBot arm and exposes a single callable function, `inverse_kinematics(...)`, that computes the five joint angles needed to place the gripper at a desired position and orientation in the world frame.

#### How it works

**Forward kinematics** is built from scratch using 4×4 homogeneous transformation matrices. Each link is described by a fixed rigid-body transform (translation + rotation encoding the physical geometry of the arm), followed by a revolute joint that rotates about the local Z-axis. The full chain is:

```
world → base → shoulder_rotation → shoulder_pitch → elbow → wrist_pitch → wrist_roll → gripper_center
```

**Inverse kinematics** is solved numerically using `scipy.optimize.minimize` with the `L-BFGS-B` method and joint-limit bounds. The cost function minimised is:

```
cost = w_pos · ‖p_current − p_target‖² + w_rot · ‖rotvec(R_target · R_current^T)‖²
```

where the orientation error is computed as a geodesic rotation vector (via `scipy.spatial.transform.Rotation`), which gives a smooth, singularity-free measure of angular distance.

To avoid local minima, the solver runs with multiple random restarts (default: 8). The seeds tried are, in order: the user-supplied initial guess (if any), the mid-range of all joint limits and then random samples within the joint limits. The solution with the lowest cost across all restarts is returned.

A solution is declared successful if the final position error is below 10 mm and the orientation error is below 0.1 rad.

#### Node architecture

`inverse_kinematics.py` is a **pure Python library** — it has no ROS node, no publishers and no subscribers. It is imported by the other two files.

It can also be run standalone from the terminal to test a single target pose:

```bash
python3 inverse_kinematics.py
```

This runs the solver on a hardcoded target pose, prints the result and verifies it by feeding the solution back through the forward kinematics.

---

### Part 2: `IK_poses.py` — Showcasing Feasible Poses

#### What it does

This file defines a ROS 2 node (`four_poses`) that moves the robot through four hand-picked, kinematically feasible poses in sequence to demonstrate that the IK solver works across a variety of arm configurations.

#### How it works

At startup, the node calls `inverse_kinematics(...)` for all four poses up-front, using the previous pose's solution as the warm-start seed for the next (`q0=last_q`). This chain-seeding strategy helps the solver find smooth, neighbouring solutions rather than jumping to distant configurations.

Once all IK solutions are ready, a ROS timer fires every `DWELL_TIME` seconds (10 s). On each tick it:
1. Packs the joint angles into a `JointTrajectory` message with a single `JointTrajectoryPoint`
2. Publishes it to the `joint_cmds` topic
3. Schedules the next tick

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `four_poses` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Joints commanded | `shoulder_rotation`, `shoulder_pitch`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper` |
| Timer period | 0.5 s (first tick, then `DWELL_TIME` = 10 s between poses) |

The node has no subscribers. The trajectory controller (started by the launch file) listens on `/joint_cmds` and drives the hardware or simulation.

#### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the IK poses node
source install/setup.bash
ros2 run python_controllers IK_poses
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the IK poses node
source install/setup.bash
ros2 run python_controllers IK_poses
```

The robot will visit each of the four poses in sequence, holding each for 10 seconds before moving to the next. IK convergence status and errors are logged to the terminal.

---

### Part 3: `elbow_configs.py` — Exploring Multiple Arm Configurations

#### What it does

This file defines a ROS 2 node (`elbow_configs`) that demonstrates that IK problems generally have multiple solutions. For each of the same four poses, the node tries to find and visit two distinct arm configurations, elbow-up and elbow-down, producing the same end-effector pose with a different arm shape.

#### How it works

Instead of using random restarts, this node drives the IK solver from hand-tuned seeds (`POSE_SEEDS`), where each pose has two seeds intentionally chosen to land in different basins of attraction. Each seed is solved independently with no random restarts, so the result is fully deterministic.

After solving, two results are compared using `_is_distinct(...)`: if the maximum joint-angle difference across the three main arm joints (shoulder rotation, shoulder pitch, elbow) exceeds a threshold of 0.3 rad, they are treated as genuinely different configurations and both are kept. If a seed fails to converge and its shoulder rotation is non-zero, the node also tries flipping the sign of that joint as a fallback.

Configurations are labelled `elbow_positive` or `elbow_negative` based on the sign of the solved elbow angle and are visited in order with an 8-second dwell at each.

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `elbow_configs` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Joints commanded | `shoulder_rotation`, `shoulder_pitch`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper` |
| Timer period | 0.5 s (first tick), then `DWELL_TIME` = 8 s between configurations |

The node has no subscribers. Communication is identical to `IK_poses` — a single `JointTrajectory` message is published per configuration and the trajectory controller handles execution.

#### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the elbow configurations node
source install/setup.bash
ros2 run python_controllers elbow_configs
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the elbow configurations node
source install/setup.bash
ros2 run python_controllers elbow_configs
```

The robot will cycle through all distinct configurations across all four poses (up to 8 total: 2 per pose), holding each for 8 seconds. The node logs which elbow configuration is being visited and its elbow angle value at each step.

---

## Task 2: Pick and Place

This task implements a full pick-and-place cycle using the `pick_and_place.py` script. The goal is to pick a fragile object from one platform, place it onto a second platform and then return it to the original location, all using IK-computed trajectories with gripper control.

---

### `pick_and_place.py`

#### What it does

The node executes a 15-step waypoint sequence that performs two complete pick-and-place transfers: first moving the object from the pick platform to the place platform, then returning it. The gripper is controlled throughout to grasp and release the object at the appropriate moments.

#### How it works

**Waypoint design**

The motion is broken into a sequence of Cartesian waypoints, each specifying a target position `(x, y, z)`, a fixed downward-pointing gripper orientation (`pitch = π`, `roll = 0`, `yaw = 0`), a gripper state (open or closed) and a dwell time. Two timing constants are used:

- `MOVE_INTERVAL = 1.0 s` — time allocated to transit moves
- `DWELL_INTERVAL = 3.0 s` — time held still at grasp/release waypoints, giving the gripper time to actuate

A safe transit height (`APPROACH_Z = 0.10 m`) is used to raise the arm before any lateral movement, preventing the object or gripper from colliding with the platforms during transit.

The full waypoint sequence is:

| Step | Action | Gripper |
|------|--------|---------|
| 1 | Move above pick location | Open |
| 2 | Lower to pick height | Open |
| 3 | Grasp object | Close |
| 4 | Lift to transit height (dwell) | Closed |
| 5 | Move laterally to above place location | Closed |
| 6 | Lower to place height | Closed |
| 7 | Release object | Open |
| 8 | Lift away (dwell) | Open |
| 9 | Lower back to place height | Open |
| 10 | Re-grasp object | Close |
| 11 | Lift to transit height (dwell) | Closed |
| 12 | Move laterally back to above pick location | Closed |
| 13 | Lower to pick height | Closed |
| 14 | Release object | Open |
| 15 | Lift away (dwell) | Open |

The key positions are defined as constants at the top of the file:

| Location | x (m) | y (m) | z (m) |
|----------|--------|--------|--------|
| Pick platform | 0.05 | 0.15 | 0.055 |
| Place platform | −0.05 | 0.15 | 0.055 |
| Transit height | — | — | 0.10 |

**IK and execution**

At startup, all 15 waypoints are solved up-front using `inverse_kinematics(...)` with 12 random restarts and chain-seeding (each waypoint's solution seeds the next). If a waypoint fails to converge, the best-effort result is still used so the sequence does not abort.

A ROS timer then steps through the pre-computed joint configurations one at a time. Each step publishes a `JointTrajectory` message and schedules the next step after the interval associated with that waypoint, so dwell steps (grasp/release) automatically hold longer than transit steps.

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `pick_and_place` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Joints commanded | `shoulder_rotation`, `shoulder_pitch`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper` |
| Timer period | Per-waypoint: 1.0 s (transit) or 3.0 s (grasp/release dwell) |

The node has no subscribers. The gripper is treated as a sixth joint: `GRIPPER_OPEN = π/8` rad and `GRIPPER_CLOSED = π/50` rad.

#### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the pick and place node
source install/setup.bash
ros2 run python_controllers pick_and_place
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the pick and place node
source install/setup.bash
ros2 run python_controllers pick_and_place
```

Before running on hardware, place the object on the pick platform at approximately `(0.05, 0.15)` m from the robot base. The node will log each step number and the gripper state (`OPEN`/`CLOSED`) as it executes. The full cycle completes in approximately 30 seconds.

---

## Task 3: Dynamic Cube Stacking

This task implements dynamic stacking of cubes into a tower on a designated area. The goal was to stack at least three cubes stably. Two approaches were developed and tested:

- **`tall_tower.py`** — the final selected strategy: a fully programmatic loop that stacks up to 7 cubes using a compact, repeating waypoint pattern
- **`small_tower.py`** — an alternative approach tested during development: a manually sequenced script that stacks 4 cubes with per-cube fine-tuned waypoints and a wrist-fixed IK variant

---

### `tall_tower.py` — Final Strategy

#### What it does

The node programmatically generates and executes a pick-and-place sequence that stacks up to `NUM_CUBES = 7` cubes into a tower. Each cube is picked from the same fixed location and placed onto the growing stack, with the placement height automatically incremented by `VER_STEP = 0.021 m` per cube.

#### How it works

**Waypoint generation**

Rather than hand-writing waypoints for each cube, the full waypoint list is generated by a loop at module load time. For each cube `n` (0-indexed), 8 waypoints are appended:

| Step | Action | Gripper |
|------|--------|---------|
| 1 | Move above pick location | Open |
| 2 | Lower to pick height | Open |
| 3 | Grasp (dwell) | Close |
| 4 | Lift to transit height | Closed |
| 5 | Transit above stack (dwell) | Closed |
| 6 | Lower to `PLACE_Z + n × VER_STEP` | Closed |
| 7 | Release (dwell) | Open |
| 8 | Lift away | Open |

The placement Z is the only thing that changes between cubes, everything else is identical, making the pattern easy to tune and extend.

**IK**

`tall_tower.py` calls the standard `inverse_kinematics(...)` function with orientation weight `w_rot=0.0`, meaning only position is optimised and the gripper orientation is left free. This is a deliberate choice: for stacking cubes from a fixed pick pile, the gripper orientation matters much less than precise positional accuracy, and dropping the orientation term makes the solver faster and more reliable at the low heights involved.

Timing uses `MOVE_INTERVAL = 1.3 s` for transit moves and `DWELL_INTERVAL = 1.8 s` for grasp/release holds.

Key positions:

| Location | x (m) | y (m) | z (m) |
|----------|--------|--------|--------|
| Pick | 0.00 | 0.19 | 0.038 |
| Place (base) | 0.09 | 0.15 | 0.0403 |
| Transit height | — | — | 0.20 |
| Stack increment | — | — | +0.021 per cube |

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `pick_and_place` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Joints commanded | `shoulder_rotation`, `shoulder_pitch`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper` |
| Timer period | Per-waypoint: 1.3 s (transit) or 1.8 s (grasp/release dwell) |
| Total steps | 56 (8 waypoints × 7 cubes) |

#### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the tower node
source install/setup.bash
ros2 run python_controllers tall_tower
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the tower node
source install/setup.bash
ros2 run python_controllers tall_tower
```
To run on the hardware, the cubes must be manually placed one at the time at the pick location `(0.00, 0.19)` m from the robot base, with the designated stacking platform at `(0.09, 0.15)` m. The node logs each step number and gripper state as it runs.

---

### `small_tower.py` — Alternative Approach (Not Selected)

#### What it does

`small_tower.py` was an earlier approach that stacks 4 cubes using a fully hand-written, per-cube waypoint sequence. Unlike `tall_tower.py`, each cube's pick height is individually specified rather than computed from a formula, allowing fine-grained control at the cost of a rigid, non-generalising script.

#### How it differs from `tall_tower.py`

| Aspect | `tall_tower.py` | `small_tower.py` |
|--------|-----------------|------------------|
| Waypoint generation | Programmatic loop | Manually written per cube |
| Number of cubes | 7 (configurable) | 4 (hardcoded) |
| IK orientation weight | `w_rot=0.0` (position only) | Full orientation (`w_rot=1.0`) |
| Wrist-fixed IK | No | Defines `_ik_wrist_fixed()` but uses standard IK in final version |
| Pick heights | Single fixed Z | Per-cube Z (`PICK_Z`, `PICK_Z + VER_STEP`, `PICK_Z + VER_STEP*2`, `PICK_Z + VER_STEP*3`) |
| Transit timing | 1.3 s / 1.8 s | 1.8 s / 2.0 s |
| Generalisation | Easy to extend | Requires manual edits per cube |

`small_tower.py` also defines a `_ik_wrist_fixed()` helper that pins `wrist_pitch` to a constant angle and solves the remaining 4 DOF. This was explored to enforce a consistent top-down grasp orientation but was ultimately not used in the final waypoint execution, which falls back to the standard `inverse_kinematics(...)` call.


