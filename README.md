# ROS 2 Route Server workspace

This repository includes a VS Code Dev Container for the assignment's target stack:
Ubuntu 22.04, ROS 2 Humble, TurtleBot3 Burger, Nav2, Gazebo Classic, and RViz.

## Prerequisites

- Docker Engine
- VS Code with the **Dev Containers** extension
- A Linux host (recommended for Gazebo/RViz GUI forwarding)

Allow containers to connect to the host X server before opening the workspace:

```bash
xhost +local:docker
```

Open this directory in VS Code and run **Dev Containers: Reopen in Container**.
The first build downloads the ROS image and simulation dependencies. The
post-create hook initializes `rosdep` and installs dependencies declared by
packages under `src/`.

## Build and test

Run these commands in a terminal inside the container:

```bash
cd /workspaces/route-server
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

## Verify the simulator

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

In another container terminal, verify RViz:

```bash
rviz2
```

Revoke the temporary X-server permission after the container session if desired:

```bash
xhost -local:docker
```

The container uses host networking so ROS 2 discovery works across its processes
and uses the host X11 socket for Gazebo/RViz. On Wayland-only hosts, enable
XWayland or adapt the display mounts to the host compositor.

## Section 1: route graph and route server

The `route_server` Python package loads a weighted graph, validates its nodes and
edges, snaps arbitrary input poses to the closest mutually reachable node pair,
and runs Dijkstra's algorithm. It exposes `/compute_route` using the standard
`nav_msgs/srv/GetPlan` service. The result is returned and also published as a
transient-local `nav_msgs/Path` on `/route`. The full graph is published as a
transient-local `visualization_msgs/MarkerArray` on `/route_graph`, so RViz can
start before or after the server.

### Graph schema

The default graph is `src/route_server/config/route_graph.yaml`:

```yaml
frame_id: map                    # frame used by graph, requests, path, and markers
nodes:
  A: {x: 0.0, y: 0.0, yaw: 0.0} # metres and radians
  B: {x: 2.0, y: 0.0}           # yaw defaults to zero
edges:
  - from: A
    to: B
    cost: 2.5                    # optional; defaults to Euclidean edge length
    bidirectional: true          # optional; defaults to true
```

Node names must be unique. Every edge endpoint must exist, and an edge cost must
be finite and at least its Euclidean length. Set `bidirectional: false` for a
one-way edge. Coordinates are expressed directly in `frame_id`; an occupancy-grid
map's image origin and resolution are not applied again because graph coordinates
are already metric map coordinates.

### Build and test inside the dev container

In VS Code, run **Dev Containers: Rebuild and Reopen in Container** after cloning
or after changing the Dockerfile. Then open a container terminal:

```bash
cd /workspaces/route-server
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select route_server
colcon test-result --verbose
```

Start the server and RViz (the host must permit X11 access as described above):

```bash
ros2 launch route_server demo.launch.py
```

In a second terminal, source the workspace and request a route. These poses are
deliberately offset from graph nodes to demonstrate snapping:

```bash
cd /workspaces/route-server
source install/setup.bash
ros2 service call /compute_route nav_msgs/srv/GetPlan "{start: {header: {frame_id: map}, pose: {position: {x: -1.8, y: -0.7}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 1.8, y: 1.7}, orientation: {w: 1.0}}}, tolerance: 0.0}"
```

Useful inspection commands:

```bash
ros2 service type /compute_route
ros2 topic echo /route --once
ros2 topic echo /route_graph --once
```

Run without RViz or use another graph file as follows:

```bash
ros2 launch route_server route_server.launch.py
ros2 launch route_server route_server.launch.py graph_file:=/absolute/path/to/graph.yaml
```

### Design notes and limitations

- Connectivity-aware snapping prevents a disconnected nearest node from making a
  valid request fail. It minimizes total start/goal snap distance; Dijkstra then
  minimizes graph edge cost between that pair.
- A request frame must be empty or equal to the graph frame. TF transformation is
  intentionally not implicit, so frame mistakes fail clearly rather than silently
  producing the wrong route.
- The returned path contains snapped graph waypoints, not the arbitrary request
  poses. Section 1 computes and visualizes routes only; Nav2 execution belongs to
  Section 2.
- The sample graph demonstrates the interface but must be adjusted to lanes that
  are collision-free in the selected Gazebo map before route execution.

## Section 2: route execution through Nav2

`route_executor` subscribes to the latest `/route` path and sends its remaining
waypoints to Nav2's `/navigate_through_poses` action. Runtime control uses ROS
services, while feedback is a JSON object on `/route_execution/feedback`.

The state machine is:

```text
IDLE --start--> NAVIGATING --success--> COMPLETED
                      |  \
                    pause  failure after retry
                      |       \
                    PAUSED    FAILED
                      |
                    resume
                      |
                  NAVIGATING

NAVIGATING or PAUSED --cancel--> IDLE
```

Pause cancels the active Nav2 goal but retains the current waypoint. Resume sends
the current and remaining waypoints as a new Nav2 goal. On an abort, rejection, or
transport failure, the executor retries the remaining route once by default; a
second failure changes the state to `FAILED`. Configure this with the
`max_retries` parameter.

Feedback has this shape:

```json
{
  "state": "NAVIGATING",
  "waypoint_index": 2,
  "waypoint_count": 4,
  "current_node": "E",
  "current_edge": "B->E",
  "retry_count": 0,
  "distance_remaining": 2.4,
  "nav2_recoveries": 0,
  "message": "Navigating"
}
```

### Complete Gazebo demonstration

Rebuild, then start Gazebo, Nav2, AMCL, the route nodes, and RViz together:

```bash
cd /workspaces/route-server
colcon build --symlink-install --packages-select route_server
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch route_server section2_demo.launch.py
```

In RViz, use **2D Pose Estimate** to place the robot at approximately
`x=-2.0, y=-0.5, yaw=0`. Wait until Nav2 is active. In a second sourced terminal,
compute a route and start it:

```bash
cd /workspaces/route-server
source install/setup.bash

ros2 service call /compute_route nav_msgs/srv/GetPlan \
"{start: {header: {frame_id: map}, pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}, goal: {header: {frame_id: map}, pose: {position: {x: 1.9, y: 1.4}, orientation: {w: 1.0}}}, tolerance: 0.0}"

ros2 service call /route_execution/start std_srvs/srv/Trigger "{}"
```

Observe execution feedback:

```bash
ros2 topic echo /route_execution/feedback
```

Pause, resume, or cancel from any sourced container terminal:

```bash
# Pause
ros2 service call /route_execution/set_paused std_srvs/srv/SetBool "{data: true}"

# Resume
ros2 service call /route_execution/set_paused std_srvs/srv/SetBool "{data: false}"

# Cancel
ros2 service call /route_execution/cancel std_srvs/srv/Trigger "{}"
```

For an already-running Nav2 stack, launch only the Section 1 server and executor:

```bash
ros2 launch route_server route_server.launch.py use_sim_time:=true
ros2 launch route_server route_executor.launch.py use_sim_time:=true max_retries:=1
```

Known limitations: pausing is implemented as cancel-and-resume because Humble's
Nav2 action has no native pause operation. The waypoint index is derived from
Nav2's `number_of_poses_remaining`; after a failure the current target waypoint is
resent. The sample lanes should be checked against the local costmap and adjusted
for the selected map before recording the final demonstration.
