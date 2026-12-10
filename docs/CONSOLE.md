# Operator's Console

`star_nav_console` is a small control station for a running navigation: a
web page, and the same calls as a gRPC service for programs. It works with
every robot (the quadrotor, the Lite3, the T1), in simulation, through the
planner's interface ([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)) only.

With it an operator can:

- **start the mission** the navigation was launched with (its waypoints, or
  frontier exploration), and stop it;
- **send waypoints**: click them on the map, send them as a route;
- **watch the robot**: position, heading, speed, the mission's state, the
  route's progress, contacts (MuJoCo), on a map of what the lidar has seen,
  and **the image of its camera**;
- **drive the robot by hand** with the keyboard or the page's buttons.

## Start

Once, gRPC for Python (Ubuntu 20.04 packages; `rosdep install` installs
them too):

```bash
sudo apt install python3-grpcio python3-grpc-tools
```

Then, next to a running simulation:

```bash
# one terminal: any robot's navigation (camera_rate: see below)
roslaunch star_nav_bringup exploration_lite3.launch camera_rate:=10
# another terminal
roslaunch star_nav_console console.launch
```

and open http://localhost:8090. The gRPC service is on port 50051.

Under ROS 2 the same gateway runs from the same launch file
([ROS2.md](ROS2.md)); in the container the ROS 2 steps use,

```bash
./scripts/ros2/run.sh ros2 launch star_nav_console console.launch.py
```

and the page is at the same address. gRPC is in the container's image, from
pip (`grpcio`, `grpcio-tools`): with Ubuntu 22.04's own package
(`python3-grpcio` 1.30.2) the gateway did not get past making its server.

**The camera.** The MuJoCo simulations (`exploration_lite3.launch`,
`exploration_t1.launch`, `exploration_mujoco.launch`) render the robot's
front camera in colour when launched with `camera_rate:=10` (images a
second; 0, the default, renders none). The console streams them to the page
as JPEG, about 5 kB an image at 320×240. The lightweight simulator
(`exploration_sim.launch`) has no colour camera. On a robot, give the
console the camera's `sensor_msgs/Image` topic (`image_topic`).

| Argument of `console.launch` | Default | Meaning |
|---|---|---|
| `host` | `127.0.0.1` | Where both ports listen. `0.0.0.0` opens them to the network. |
| `grpc_port` | `50051` | gRPC. |
| `web_port` | `8090` | The page and gRPC-Web; `0`: no page. |
| `waypoint_timeout` | `120.0` | A route's waypoint not reached in this many seconds ends the route as `FAILED`. |
| `drone_id`, `odom_topic`, `scan_topic` | `0`, `visual_slam/odom`, `lidar/cloud` | The robot's topics, as in the navigation's launch file. |
| `image_topic` | `camera/image` | The camera (`/drone_<id>_camera/image`): `sensor_msgs/Image`, `rgb8`, `bgr8`, `rgba8`, `bgra8` or `mono8`. |

**There is no login.** Whoever reaches the ports can drive the robot. Keep
the default `host` on a shared network, or reach the console through an SSH
tunnel (`ssh -L 8090:localhost:8090 <robot>`).

## The page

- **Camera**: the robot's camera, while images come.
- **Map**: click to add a waypoint (for the quadrotor at the height in the
  height field), then **Send**. Zoom with the buttons or the wheel; **Follow**
  keeps the robot in the middle.
- **Mission**: **Start**, **Stop** (also the Space key).
- **Manual control**: hold a key or a button. `W`/`S` and `A`/`D` (or the
  arrow keys), `Q`/`E` for the walking robots' sideways steps; the slider sets
  the fraction of the robot's top speed. Releasing the key ends manual
  control and the robot stays where it is.
- English and Chinese (the button at the top right).

The page has no build step and loads no library: `web/` is served as it is.

## One source of commands at a time

The mission, a route and manual control each send the robot somewhere; the
last one asked wins. Starting the mission ends a route and manual control,
sending waypoints ends the mission, a manual command ends both. **Stop** ends
all three and the robot stays where it is.

## The calls

`star_nav_console/proto/console.proto` is the interface; each call and field
is described there.

| Call | What it does |
|---|---|
| `GetInfo` | The robot: type (`aerial`, `legged`), planner, top speed and turn rate, travel height, size, the mission's waypoints. |
| `StreamState` | The robot's state, `rate` times a second (10 by default). |
| `StartMission` | Starts the mission (`/exploration/trigger`). |
| `SendWaypoints` | A route: the robot goes to the points one after the other. |
| `Stop` | Ends the mission, the route and manual control; the robot stays. |
| `Teleop` | One velocity command. Send it at 5 Hz or more; the robot stops 0.4 s after the last one. |
| `GetMap` | The world from above: what the lidar has seen, and the simulator's world when it publishes one. |
| `StreamImage` | The camera's images as JPEG, each new one, at most `rate` a second (10 by default). `State.camera` says whether images come. |

From Python (on the same machine, `star_nav_console/scripts` on the path):

```python
import console_rpc

pb = console_rpc.load_proto("star_nav_console/proto/console.proto")
client = console_rpc.Client(pb, "127.0.0.1:50051")
print(client.GetInfo(pb.Empty()))
client.SendWaypoints(pb.Waypoints(points=[pb.Point(x=0.0, y=1.8), pb.Point(x=0.0, y=2.6)]))
for state in client.StreamState(pb.StateRequest(rate=2.0)):
    print(state.position, pb.Route.Status.Name(state.route.status))
    break
for image in client.StreamImage(pb.ImageRequest(rate=1.0)):
    open("camera.jpg", "wb").write(image.data)  # the latest, once a second
```

Other languages generate their client from `console.proto` with `protoc`.

## How it moves each type of robot

**`legged` (Lite3, T1).** A manual command is a velocity in the robot's
frame: forward, sideways, turn. It goes on `/cmd_vel_manual` to
`cmu_turn_guard.py`, the last node before the robot, which passes it on in
place of the planner's command while the commands keep coming. It checks the
command against the terrain map: when the robot's box would come within 0.1 m
of an obstacle it turns but does not walk, and the page shows *blocked*
(`/cmd_vel_manual/blocked`). At the end of manual control, and at Stop, the
robot is given no velocity for 1 s, then a goal where it stands.

**`aerial` (the quadrotor).** A manual command is a direction on the map
(north, south, east, west); the quadrotor keeps the height it had when manual
control began and does not turn on command. The console gives EGO-Planner a
goal 1.5 s ahead in that direction twice a second, so the quadrotor flies
round obstacles, at the planner's speed whatever the slider says. At the end of manual control the planner gets a goal as far ahead as
the quadrotor needs to stop.

When the quadrotor has not left its place after a goal, the console sends it
again a little further: after 0.25 s in manual control, after 2 s on a route.
(EGO dropped goals at certain round distances from a hovering quadrotor,
which the console's own goals often were, until it was fixed:
[QUADROTOR.md](QUADROTOR.md#planner-faults).)

## Tests

| Step of `./scripts/run_local_tests.sh` | Group | What runs |
|---|---|---|
| `console-unit` | `common` | `star_nav_console/test/test_console.py`: the console's rules without ROS, the camera's images, the gRPC service, and the page's protobuf codec against Python's (that part needs Node.js; the gRPC parts are skipped without gRPC) |
| `console-sim` | `aerial` | `console_sim_smoke.test`: the quadrotor in the lightweight simulator |
| `console-lite3` | `legged` | `console_lite3_smoke.test`: the Lite3 in MuJoCo, in the house, with the camera |
| `console-sim-ros2` | `aerial` | `console_sim_smoke.test` under ROS 2, in the container |
| `console-lite3-ros2` | `legged` | `console_lite3_smoke.test` under ROS 2: the simulator on this computer, the nodes in the container |

The two missions run `console_smoke_test.py`, which asks through gRPC what an
operator asks; what they must show is in [TESTING.md](TESTING.md). Without
gRPC for Python the two under ROS 1 say `SKIP`; the ROS 2 image has it.

## Limits

- No login and no encryption: for a trusted network or a tunnel.
- One console per robot; several pages may be open, and the last command wins.
- Quadrotor: no climbing, descending or turning by hand; a route's waypoint
  sets the height. Short vertical moves are not reliable (the planner's).
- The camera's image is the simulator's rendering of the scene: no lens
  distortion, noise or exposure. It is not used by the planner.
- Tested in simulation only, under ROS 1 and ROS 2 (there in a container):
  the quadrotor in the lightweight simulator, the Lite3 in MuJoCo with the
  camera; the quadrotor's camera in MuJoCo was
  checked by hand (10 images a second next to the depth camera). Not yet
  tested: the T1, the quadrotor's mission in MuJoCo through the console, a
  whole mission to its end.
