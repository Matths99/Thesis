# coverage_path_controller

Path-following controller for mobile robots, designed to follow a precomputed path
(`nav_msgs/Path`) while also tracking the path heading. The main goal is to keep
the robot's Field of View (FOV) aligned with the tangent of the path, which is
particularly useful in coverage and visual servoing scenarios.

The package is implemented in Python (`rclpy`) and is intended to be lightweight,
modular, and easy to integrate with custom planning pipelines.

---

## 1. Overview

This package exposes a single ROS2 node:

- `path_follower` (executable: `path_follower`)

The node:

1. Subscribes to a path (`nav_msgs/Path`), typically published by a custom planner.
2. Subscribes to the robot pose (via `nav_msgs/Odometry`).
3. Periodically computes a control command to drive the robot along the path.
4. Publishes velocity commands (`geometry_msgs/Twist`) to a command topic, to be
   consumed by a lower-level bridge or motor controller.

The controller supports:

- Holonomic bases (vx, vy, ω) — e.g., omnidirectional platforms.
- Unicycle / differential-drive bases (v, ω) — vy forced to zero.

The algorithm is geometric and inspired by Pure Pursuit-type controllers, but with
explicit heading tracking based on the orientation stored in the path.

---

## 2. Expected inputs and outputs

### 2.1 Path (input)

- Topic: configurable (default `/mission_path`)
- Type: `nav_msgs/Path`

Each `PoseStamped` in the path is expected to contain:

- `pose.position.x`, `pose.position.y`: waypoint position in the global frame
  (e.g. "map").
- `pose.orientation`: quaternion encoding the *desired* yaw at that waypoint,
  usually chosen as the tangent direction of the path at that point.

This allows the controller to:

- Follow the *geometry* of the path (positions).
- Align the robot heading with the *path direction* (FOV aligned with path).

The path can be published once (for a single mission) or updated when needed.
When a new `Path` is received, the controller resets its internal path state and
starts tracking the new one.

### 2.2 Robot pose (input)

- Topic: configurable (default `/odom`)
- Type: `nav_msgs/Odometry`

The node uses:

- `pose.pose.position` → `(x, y)` in the global frame.
- `pose.pose.orientation` → yaw of the robot, extracted from the quaternion.

No assumption is made about how this pose is generated: it can come from odometry,
AMCL, SLAM, or any fusion system, as long as the frame is consistent with the path
frame (e.g. `map`).

### 2.3 Velocity commands (output)

- Topic: configurable (default `/cmd_vel`)
- Type: `geometry_msgs/Twist`

In **holonomic mode** (`holonomic=true`):

- `linear.x` → forward velocity in robot frame.
- `linear.y` → lateral velocity in robot frame.
- `angular.z` → yaw rate.

In **unicycle mode** (`holonomic=false`):

- `linear.x` → longitudinal velocity.
- `linear.y` → always zero.
- `angular.z` → yaw rate.

The underlying motor controller (or bridge node) is responsible for mapping these
Twist commands to wheel/motor commands.

---

## 3. Control algorithm (high-level)

At each control step:

1. **Closest point on path**  
   The controller maintains an index of the path waypoint that is closest to the
   current robot position. It updates this index incrementally, scanning forward
   along the path until the distance stops decreasing.

2. **Lookahead point**  
   Starting from the closest waypoint, the controller walks along the path until
   the accumulated distance along the polyline reaches the configured lookahead
   distance `lookahead_distance`. The corresponding waypoint index is the
   "lookahead index".

3. **Target position and heading**  
   The controller extracts:
   - `p_target = (x_target, y_target)` from the lookahead waypoint.
   - `theta_target` from the orientation of that waypoint.

   The desired heading is thus explicitly encoded along the path and can be used
   to align the robot's FOV with the tangent direction.

4. **Error in robot frame**  
   The position error is computed in the robot frame:

   - `dx = x_target - x_robot`
   - `dy = y_target - y_robot`
   - `(dx_r, dy_r)` = rotation of `(dx, dy)` into the robot frame using the
     current robot yaw.

5. **Heading error**  
   The yaw error is:

   - `e_yaw = wrap_to_pi(theta_target - theta_robot)`

6. **Control law**  

   In holonomic mode:
   - `vx = kp_position * dx_r`
   - `vy = kp_position * dy_r`
   - `omega = kp_orientation * e_yaw`

   All components are then saturated by `max_linear_speed`, `max_strafe_speed`,
   and `max_angular_speed`.

   In unicycle mode:
   - `v = kp_position * dx_r`
   - `omega = kp_orientation * e_yaw`
   - `vy = 0`

   Again, `v` and `omega` are saturated.

7. **Goal detection**  
   The controller monitors the distance to the last waypoint and the yaw error
   w.r.t. the last waypoint orientation. If both position and yaw are within
   configured tolerances (`goal_tolerance_xy`, `goal_tolerance_yaw`), the
   controller:

   - sets an internal `goal_reached` flag,
   - publishes zero velocity,
   - keeps the robot stopped until a new Path is received.

---

## 4. Parameters

All parameters are ROS2 parameters of the `path_follower` node.

- `path_topic` (string, default: `/mission_path`)  
  Topic from which the controller receives the path.

- `odom_topic` (string, default: `/odom`)  
  Topic providing `nav_msgs/Odometry`.

- `cmd_vel_topic` (string, default: `/cmd_vel`)  
  Topic on which Twist commands are published.

- `control_rate_hz` (double, default: `20.0`)  
  Control loop frequency (Hz).

- `lookahead_distance` (double, m, default: `0.5`)  
  Distance along the path used to select the lookahead point.

- `goal_tolerance_xy` (double, m, default: `0.10`)  
  Position tolerance to consider the goal reached.

- `goal_tolerance_yaw` (double, rad, default: `0.15`)  
  Yaw tolerance to consider the goal reached.

- `kp_position` (double, default: `1.0`)  
  Proportional gain for position error.

- `kp_orientation` (double, default: `1.5`)  
  Proportional gain for yaw error.

- `max_linear_speed` (double, m/s, default: `0.5`)  
  Saturation for `linear.x`.

- `max_strafe_speed` (double, m/s, default: `0.5`)  
  Saturation for `linear.y` (holonomic mode only).

- `max_angular_speed` (double, rad/s, default: `1.0`)  
  Saturation for `angular.z`.

- `holonomic` (bool, default: `true`)  
  If `true`, the controller outputs `(vx, vy, ω)`.  
  If `false`, it outputs `(v, 0, ω)`.

---

## 5. Launch

A simple launch file is provided:

```bash
ros2 launch coverage_path_controller path_follower.launch.py
