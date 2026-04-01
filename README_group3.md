# README group3

---

## Task 1: Forward Kinematics

Forward kinematics computes the gripper position and orientation given the five joint angles. This task includes two related tools: a symbolic derivation and a workspace visualization node.

### `fwd_complete.py` — Symbolic Forward Kinematics

This script derives the complete forward kinematics symbolically using SymPy. It builds the kinematic chain as a product of 4×4 homogeneous transformation matrices—one for each fixed link geometry and one for each revolute joint—then simplifies the result using trigonometric identities.

**The kinematic chain:**

```
T_gripper = T_world_base · T_base_shoulder · R(θ₁)
          · T_shoulder_upper_arm · R(θ₂)
          · T_upper_arm_lower_arm · R(θ₃)
          · T_lower_arm_wrist · R(θ₄)
          · T_wrist_gripper · R(θ₅)
          · T_gripper_center
```

where each `T_*` is a fixed transform encoding the link geometry, and `R(θᵢ)` is a rotation about the local Z-axis by joint angle `θᵢ`.

**Output:** A simplified symbolic expression for `[x, y, z, roll, pitch, yaw]` of the gripper in the world frame, plus a numerical verification at a reference configuration.

**Run:**

```bash
python3 fwd_complete.py
```

### `workspace_cloud.py` — Workspace Visualization

This ROS 2 node samples the reachable workspace by randomly evaluating the forward kinematics at 40,000 joint configurations within the joint limits. The resulting 3D point cloud is published for visualization in RViz, giving a clear picture of where the gripper can reach.

**How it works:**

1. Samples 40,000 random joint angle vectors, each element uniformly drawn from its joint limits
2. Evaluates forward kinematics at each sample to get a gripper tip position `(x, y, z)`
3. Packs all points into a `PointCloud2` message with semi-transparent blue color
4. Publishes once every 2 seconds on `/workspace_cloud`

**Why it's useful:** The resulting point cloud approximates the reachable workspace boundary and reveals singularities or unreachable regions as gaps in the cloud.

**Run:**

```bash
# Terminal 1 — start simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the workspace publisher
source install/setup.bash
ros2 run python_controllers workspace_cloud

# In RViz: Add a PointCloud2 display and set topic to /workspace_cloud
```

---

## Task 2: Inverse Kinematics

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

### Part 4: `draw_traj.py` — Draw Trajectory

This part uses inverse kinematics to draw letters on a surface. The `draw_traj.py` node generates and executes a sequence of waypoints that spell out "DAB" when traced on a horizontal drawing surface.

#### What it does

The node programmatically defines letter shapes (D, A, B) composed of line segments, converts each waypoint to Cartesian coordinates, solves the IK for all waypoints up-front, then executes them sequentially to draw the letters on a surface using the robot's end-effector.

#### How it works

**Letter generation**

Three letter templates are defined geometrically as collections of line segments and arcs. The letters are positioned side-by-side in a coordinate system centered at `(CENTRE_X, CENTRE_Y)` and scaled by `SCALE`. Each stroke is either a straight line segment or a circular arc sampled at multiple points.

**Waypoint construction**

Each letter's strokes are unpacked into waypoints with:
- Position: `(x, y, DRAW_Z)` — a fixed drawing height on the surface
- Orientation: `(roll=π, pitch=0, yaw=0)` — downward-pointing pen
- Interval: `MOVE_INTERVAL` for transit, `DWELL_INTERVAL` at the start of each letter

Waypoints between letters include a `TRANSIT_Z` height to safely lift the end-effector and avoid dragging across the paper.

**IK caching**

All waypoints are solved up-front using `inverse_kinematics(...)` with 20 restarts and chain-seeding. Results are cached to `ik_cache_square.json` to avoid re-solving on subsequent runs.

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `draw_square` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Joints commanded | `shoulder_rotation`, `shoulder_pitch`, `elbow`, `wrist_pitch`, `wrist_roll`, `gripper` |
| Timer period | Per-waypoint: 2.0 s (transit) or 0.5 s (dwell start) |
| Drawing height | `DRAW_Z = 0.08 m` |
| Transit height | `TRANSIT_Z = 0.10 m` |

#### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the draw trajectory node
source install/setup.bash
ros2 run python_controllers draw_traj
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the draw trajectory node
source install/setup.bash
ros2 run python_controllers draw_traj
```

Place a blank sheet of paper on the drawing surface before execution. The robot will draw the letters "DAB" starting from the top-left. The node logs each waypoint as it is executed and caches IK solutions for faster re-runs.

---

#### `path_laser.py` — Path Laser Visualization

This node visualizes the trajectory of the end-effector in RViz as a series of colored line segments (the "path laser"). It subscribes to joint states and computes the forward kinematics in real-time to trace the gripper's motion.

##### What it does

The node subscribes to `/joint_states`, evaluates the forward kinematics continually, and publishes line-strip markers to `/ee_path_marker6` in RViz. The path is drawn as a continuous line in the 3D workspace, giving visual feedback of where the end-effector has moved during task execution.

##### How it works

**Streaming computation**

The node maintains a list of strokes, where each stroke is a sequence of 3D points. On each joint state message:
1. Evaluates forward kinematics to get the current end-effector position `(x, y, z)`
2. If the position is within the drawing zone (z between `z_min` and `z_max`), adds the point to the current stroke
3. When the end-effector leaves the drawing zone, the current stroke ends and a new one begins


##### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `path_laser` |
| Subscriber | `/joint_states` — `sensor_msgs/JointState` |
| Publisher | `/ee_path_marker6` — `visualization_msgs/Marker` (line-strip) |
| Marker type | `LINE_STRIP` (red, semi-transparent) |
| Update rate | On each joint state message (variable) |
| Drawing zone | `z_min = 0.0 m` to `z_max = 40.0 m` (configurable) |

##### How to run

**Simulation:**

```bash
# Terminal 1 — start the simulation
source install/setup.bash
ros2 launch lerobot sim_position.launch.py

# Terminal 2 — run the path laser node
source install/setup.bash
ros2 run python_controllers path_laser

# Terminal 3 — run the draw trajectory node
source install/setup.bash
ros2 run python_controllers draw_traj

# In RViz: Add a Marker display and set topic to /ee_path_marker6
```

**Real hardware:**

```bash
# Terminal 1 — start the hardware driver and joint state publisher
source install/setup.bash
ros2 launch lerobot hw_position.launch.py

# Terminal 2 — run the path laser node
source install/setup.bash
ros2 run python_controllers path_laser

# Terminal 3 — run the draw trajectory node
source install/setup.bash
ros2 run python_controllers draw_traj

# In RViz: Add a Marker display and set topic to /ee_path_marker6
```


## Task 3: Jacobian Analysis & Velocity Control

This task derives and analyzes the Jacobian matrix of the robot arm, and implements velocity-based control. It is split across three files: symbolic derivation, pose analysis, and real-time velocity control.

---

### Part 1: `jacobian.py` — Jacobian Derivation & Numeric Functions

#### What it does

This file derives the Jacobian matrix symbolically using SymPy, simplifies it using trigonometric identities, and generates fast numerical functions for forward kinematics and both linear and rotational Jacobians. The Jacobian maps joint velocities to end-effector Cartesian velocities.

#### How it works

**Symbolic derivation**

Starting from the symbolic forward kinematics (imported from `fwd_complete.py`), the pose vector `[x, y, z, roll, pitch, yaw]` is differentiated with respect to each of the five joint angles. This produces the full 6×5 Jacobian matrix:

```
J = [∂x/∂θ₁  ∂x/∂θ₂  ∂x/∂θ₃  ∂x/∂θ₄  ∂x/∂θ₅]
    [  ...                                    ]
    [∂yaw/∂θ₁  ∂yaw/∂θ₂  ∂yaw/∂θ₃  ∂yaw/∂θ₄  ∂yaw/∂θ₅]
```

The matrix is split into two 3×5 sub-matrices:
- **Linear Jacobian** `J_lin`: maps joint velocities to end-effector linear velocity
- **Rotational Jacobian** `J_rot`: maps joint velocities to end-effector rotational velocity (RPY rates)

**Numeric compilation**

SymPy expressions are compiled into fast numpy-based functions using `lambdify()`. This allows real-time evaluation without the overhead of symbolic computation.

**Output:**

Running `python3 jacobian.py` prints the simplified symbolic Jacobians in both human-readable and LaTeX formats, plus a numerical verification at a reference configuration.

#### How to run

```bash
python3 jacobian.py
```

This generates and displays the symbolic Jacobians. First run takes ~30 seconds due to simplification cost.

---

### Part 2: `teste_configurations_jacobian.py` — Pose Analysis

#### What it does

This utility tests and analyzes the Jacobian at specific arm configurations defined in the assignment. It evaluates both linear and rotational Jacobians for each pose and reports their singular values and conditioning.

#### How it works

Predefined configurations are stored in a dictionary with their joint angles

For each pose, the script evaluates `J_lin` and `J_rot` and prints them for analysis. This allows checking rank, manipulation margins, and whether a configuration is at a singularity.

#### How to run

```bash
python3 teste_configurations_jacobian.py
```

Outputs the Jacobians for all test poses so you can analyze their properties

---

### Part 3: `jacobian_velocity_control.py` — Real-Time Velocity Control

#### What it does

This ROS 2 node implements **resolved-rate control**: it subscribes to current joint angles from `/joint_states`, computes the Jacobian pseudoinverse, and publishes joint velocity commands that track a desired end-effector Cartesian velocity in the world frame.

#### How it works

**Control loop** (runs at 25 Hz via `TIMER_PERIOD = 0.04 s`):

1. Read current joint angles from `/joint_states`
2. Evaluate `J_lin` (linear Jacobian) at current configuration
3. Compute pseudoinverse: `J_lin^+ = (J_lin^T J_lin)^{-1} J_lin^T`
4. Map desired velocity to joint velocities: `θ̇ = J_lin^+ v_desired`
5. Publish `θ̇` as `JointTrajectory` velocity commands to `/joint_cmds`

**Configuration:**

| Parameter | Default |
|-----------|---------|
| `V_DESIRED` | `[0.1, 0.0, 0.0]` m/s (X-axis) |
| `DURATION` | `2` seconds |
| `TIMER_PERIOD` | `0.04` s (25 Hz) |

During testing was found that increasing the velocity and reducing the duration produced better results.

#### Node architecture

| Element | Detail |
|---------|--------|
| Node name | `jacobian_velocity_control` |
| Subscriber | `/joint_states` — `sensor_msgs/JointState` |
| Publisher | `/joint_cmds` — `trajectory_msgs/JointTrajectory` |
| Update rate | 25 Hz |
| Control law | Resolved-rate: `θ̇ = J^+ v_desired` |

#### How to run

**Simulation (velocity control ):**

```bash
# Terminal 1 — start the simulation with velocity controller
source install/setup.bash
ros2 launch lerobot sim_velocity.launch.py

# Terminal 2 — run the velocity control node
source install/setup.bash
ros2 run python_controllers jacobian_velocity_control
```

**Real hardware (velocity control):**

```bash
# Terminal 1 — start the hardware driver with velocity controller
source install/setup.bash
ros2 launch lerobot hw_velocity.launch.py

# Terminal 2 — run the velocity control node
source install/setup.bash
ros2 run python_controllers jacobian_velocity_control
```

The node logs its progress every 0.5 seconds, showing the current end-effector position and joint velocity commands. At the end of the duration, it compares the actual displacement to the ideal straight-line trajectory and reports the error. 

---

## Task 4: Pick and Place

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

## Task 5: Dynamic Cube Stacking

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


