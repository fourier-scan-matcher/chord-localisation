# CHORD: Coarse-to-fine Harmonic Optimisation of Range Data

<h3 align="center">
    <a href="#the-two-modes">I/O</a>
    <span> | </span>
    <a href="#installation">install</a>
    <span> | </span>
    <a href="#run">run</a>
</h3>

`chord_localisation` is a ROS 2 package written in C++ that matches 2D lidar scans. It has one node with two modes, and both modes use the same matcher. Odometry mode expects a sensor whose field of view is 360 degrees. Amelioration mode also reads a sensor that covers less.

**Odometry mode** matches each scan against an earlier scan that it keeps, and reports how far the sensor moved. No map and no pose estimate are needed.

**Amelioration mode** matches a scan against an occupancy grid and reports where the robot was. This corrects a pose estimate that another node produced.

The matcher is also a C++ library that you can use without the node. It takes one scan, a reference to match the scan against, and an initial estimate of the pose. The reference is a map made of polygons, an occupancy grid, or an earlier scan. The result is a corrected position in x and y and a corrected heading. When the rays allow it, the result also has a covariance.

CHORD does not pair points of the scan with points of the reference. It casts a virtual scan, which is the scan that the lidar would have taken in the reference from the pose estimate, and casts it again whenever the estimate moves. It compares the harmonics of the two scans. A harmonic is the part of a scan that repeats a given number of times over a whole turn, so the low harmonics hold the coarse shape of the surroundings and the high ones hold the detail. CHORD matches harmonics 0 to K together and solves for x, y and heading at the same time. K grows in stages, so the coarse shape is matched before the detail. A last stage then matches the ranges themselves. No stage needs a figure for the noise of the lidar.

The page [How CHORD works](chord_localisation/doc/chord.md) explains the method with one example. The page [Maintaining CHORD](chord_localisation/doc/chord_maintenance.md) gives the reasons and the numbers behind the code, for people who change it.

The topics, the services, the frames and most of the settings have the names that they have in [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation). The section [Coming from fsm_localisation](#coming-from-fsm_localisation) lists what differs. Read the section [Limits](#limits) before you run the node on a robot.

Table of contents
=================

* [Requirements](#requirements)
* [Installation](#installation)
  * [With Docker](#with-docker)
  * [From source](#from-source)
  * [As a dependency of your own package](#as-a-dependency-of-your-own-package)
* [Run](#run)
  * [Launch](#launch)
  * [Both modes at once](#both-modes-at-once)
  * [Call](#call)
* [The two modes](#the-two-modes)
  * [Odometry mode](#odometry-mode)
  * [Amelioration mode](#amelioration-mode)
* [Parameters](#parameters)
  * [Shared by both modes](#shared-by-both-modes)
  * [Odometry mode only](#odometry-mode-only)
  * [Amelioration mode only](#amelioration-mode-only)
  * [Settings of the CHORD estimate](#settings-of-the-chord-estimate)
* [Results in simulation](#results-in-simulation)
* [Limits](#limits)
  * [The bounds of the estimate](#the-bounds-of-the-estimate)
  * [Drives that get lost](#drives-that-get-lost)
  * [The start from the previous motion](#the-start-from-the-previous-motion)
  * [The start from the wheel odometry](#the-start-from-the-wheel-odometry)
  * [Stamps that jump back](#stamps-that-jump-back)
  * [A sensor that does not see a whole turn](#a-sensor-that-does-not-see-a-whole-turn)
  * [A scan with half a turn missing](#a-scan-with-half-a-turn-missing)
  * [Noise-free scans](#noise-free-scans)
  * [FFTW and threads](#fftw-and-threads)
* [Coming from fsm_localisation](#coming-from-fsm_localisation)
* [Use the library](#use-the-library)

## Requirements

ROS 2 Lyrical and a compiler with C++20 support are required. Beyond ROS the package needs FFTW3 and Eigen3. Both are declared in the package manifest, so `rosdep` installs them. Unlike `fsm_localisation`, the package does not use CGAL.

Two faults of ROS libraries, not of this package, can keep a node from ending as it should. With Fast DDS 3.6.2, a node can crash while its process exits. With `tf2_ros` 0.45.10, a node that ends right after it made its transform listener can stay alive and silent. Both were measured on `fsm_localisation`. There the second one came up in 34 of 320 refused starts. In a stress test of that package with these versions, 7 of 240 runs hung. With `ros-lyrical-tf2-ros` 0.45.12 and `ros-lyrical-fastdds` 3.6.3, all 240 runs passed. The node of this package makes its transform listener as the last step of its start, so a refused start does not meet the second fault (read from the code). If your versions are older, upgrade the ROS packages:

```bash
sudo apt update && sudo apt upgrade
```

This package is MIT, but FFTW is GPL v2 or later. The library of this package links FFTW, so a binary built from these sources carries GPL terms if you redistribute it. The same holds for a program that links this library, for the released ROS package and for the Docker image. The sources of this package stay MIT.

The files in `chord_localisation/test/data` are derived from public datasets under the Creative Commons Attribution 1.0 licence. [Their note](chord_localisation/test/data/README.md) gives the credit. Only the tests use them, and they are not installed.

## Installation

### With Docker

The image holds ROS 2 Lyrical, every dependency of this package and a built workspace, so the host needs only git and Docker with its Compose plugin. It holds no visualisation or simulation tools. These commands build it from a clone of this repository:

```bash
git clone https://github.com/fourier-scan-matcher/chord-localisation.git
cd chord-localisation
docker compose -f docker/docker-compose.yml build
```

The folders `docker/shared-input` and `docker/shared-output` on the host are mounted into the container, as `/home/chord_localisation/shared-input` and `/home/chord_localisation/shared-output`. Use them to give the container a recording and to take one back. At every start, the container makes everything in these two folders readable and writable for every user of the host.

The main process of the container is a shell and not the node. Start the container, and then open a shell in it:

```bash
docker compose -f docker/docker-compose.yml up -d
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  chord_localisation bash
```

`--user chord_localisation` is needed because `exec` opens a shell as root without it, and only the shell of that user has the workspace on its path. The commands of the section [Run](#run) work in that shell.

To launch the node without opening a shell first, use `bash -lc`. The ROS environment comes from the profile of the user, and `-l` makes bash read that profile:

```bash
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  chord_localisation bash -lc \
  'ros2 launch chord_localisation chord_localisation.launch.xml'
```

The container uses the network of the host, but it does not take over the `ROS_DOMAIN_ID` of the host. Without that variable, ROS 2 uses domain 0. If your robot uses another domain, for example 10, give it to `exec` each time that you open a shell or launch the node:

```bash
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  -e ROS_DOMAIN_ID=10 chord_localisation bash
```

### From source

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/fourier-scan-matcher/chord-localisation.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select chord_localisation
```

### As a dependency of your own package

The matcher is usable without the node. Name this package in the manifest of your own package:

```xml
<depend>chord_localisation</depend>
```

Then link the target that you want. `chord_localisation::chord_localisation_core` is the matcher on its own and links no ROS library. `chord_localisation::chord_localisation_interface` is the class of the node, `chord_localisation::Interface`, and links the core and the ROS libraries that the class uses.

```cmake
find_package(chord_localisation REQUIRED)

target_link_libraries(your_target chord_localisation::chord_localisation_core)
```

Each target carries the headers of this package, the C++20 requirement and Eigen, so you do not have to find Eigen on your side. FFTW stays inside the library. Your package builds without its headers and without looking for it. Only the FFTW runtime library has to be installed, both to link your program and to run it, and `rosdep` installs it with this package.

## Run

### Launch

Two settings have to fit your sensor driver before the node receives a scan. `scan_topic` is the topic of the scans, and the shipped files read `/base_scan`. `scan_qos_reliability` is `reliable` in the shipped files. A driver that publishes `best_effort` then gives the node nothing. While your driver runs, this command prints the reliability of a topic, here `/scan`:

```bash
ros2 topic info --verbose /scan
```

These commands make a copy of the odometry file for a driver that publishes `best_effort` on `/scan`, and start odometry mode with it. Leave out the second `-e` line if your driver publishes `reliable`:

```bash
source ~/ros2_ws/install/setup.bash
share=$(ros2 pkg prefix --share chord_localisation)
sed -e 's#scan_topic: "/base_scan"#scan_topic: "/scan"#' \
  -e 's/reliability: "reliable"/reliability: "best_effort"/' \
  $share/config/params_odometry.yaml > ~/params_odometry.yaml
ros2 launch chord_localisation chord_localisation.launch.xml \
  params:=$HOME/params_odometry.yaml
```

Without arguments, the launch file starts odometry mode with the shipped file:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch chord_localisation chord_localisation.launch.xml
```

Amelioration mode needs its own parameter file and a name of its own:

```bash
ros2 launch chord_localisation chord_localisation.launch.xml \
  node_name:=chord_localisation_amelioration \
  params:=$(ros2 pkg prefix --share chord_localisation)/config/params_amelioration.yaml
```

**`mode` has no default.** A node without a mode refuses to start and exits with code 1. In practice you set the mode by passing one of the two parameter files.

The launch file takes three arguments. `namespace` defaults to `/`, `node_name` defaults to `chord_localisation`, and `params` defaults to `config/params_odometry.yaml` of this package.

### Both modes at once

Two nodes can run side by side, one in each mode. Start the same launch file twice, in two terminals.

Both nodes can run with the shipped files. The odometry node publishes its transform for a frame of its own, `chord_localisation/sensor`, so the sensor keeps its place on the robot in your transform tree. In a simulated room with the two shipped files, every correction was made while the odometry ran (measured).

This command starts the odometry node. If you made a copy of its file for your sensor driver, add `params:=$HOME/params_odometry.yaml`:

```bash
ros2 launch chord_localisation chord_localisation.launch.xml
```

This command starts the amelioration node in the second terminal:

```bash
ros2 launch chord_localisation chord_localisation.launch.xml \
  node_name:=chord_localisation_amelioration \
  params:=$(ros2 pkg prefix --share chord_localisation)/config/params_amelioration.yaml
```

Two nodes may not share a name, so the second one needs its `node_name`. The two parameter files also carry different names for `pose_estimate_topic`. Both modes publish a pose there, but the two message types differ, so the two nodes may not share that topic. The topics and the frame of the odometry node are written out in the files, so they do not change when you change `node_name`.

Both parameter files are keyed by the wildcard `/**:` and not by a node name, so a file applies whatever the node is called. A node reads only the settings of its own mode. A value that the other mode would refuse does not stop it.

### Call

After the launch the node is in stand-by and matches nothing until it is told to. In odometry mode it logs `Will not process this scan` for every scan that arrives meanwhile. To start it:

```bash
ros2 service call /chord_localisation/start std_srvs/srv/Trigger
```

The amelioration node of the commands above has another name, so its service has another name too:

```bash
ros2 service call /chord_localisation_amelioration/start std_srvs/srv/Trigger
```

## The two modes

The executable is `chord_localisation_interface_node` in both modes. It runs on a multi-threaded executor, so a service call is taken up while a scan is being matched. `start` answers at once. The other services wait for the match that is running before they do their work.

Every service is node relative, so it follows the node's name. The names below assume the default name `chord_localisation`.

In both modes, each ray of a scan is laid out over a whole turn by its own angle, which is `angle_min` plus the number of the ray times `angle_increment`. A direction that the sensor does not cover counts as missing. So does a range that is not finite, or that lies outside `range_min` to `range_max`. A missing ray takes no part in a match. Only in the early stages of a match are short runs of missing rays bridged by a straight wall, as `widest_bridge` says.

### Odometry mode

The node matches each scan against the keyframe, which is a scan that it keeps together with the pose the scan was taken at. Each match gives the motion since the scan before, and the node adds these motions up to a pose. When a match lies far enough from the keyframe, its scan becomes the new keyframe. The first scan becomes the first keyframe and gets no pose. A scan whose end-points do not go around the sensor never becomes a keyframe, see [A scan with half a turn missing](#a-scan-with-half-a-turn-missing).

This mode gives the motion of the sensor and not that of the robot. It does not read how the sensor is mounted. For a sensor mounted upside down, y and the heading therefore have the opposite sign.

#### Subscribed topics

| Topic | Type | Utility |
| --- | --- | --- |
| `scan_topic` | `sensor_msgs/msg/LaserScan` | The scans are read here. The mode expects a sensor that sees a whole turn. It does not refuse a narrower one, see [Limits](#a-sensor-that-does-not-see-a-whole-turn). |
| `initial_pose_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | This topic is optional. It sets the accumulated pose to something other than the origin. |

`initial_pose_topic` is not a standing subscription. The node reads one message from it when `set_initial_pose` is called, and listens to nothing there otherwise. With `start_from_wheel_odometry` on, the node also listens to the transform tree.

#### Published topics

| Topic | Type | Utility |
| --- | --- | --- |
| `pose_estimate_topic` | `geometry_msgs/msg/PoseStamped` | The pose accumulated from every match so far, relative to `global_frame_id`. |
| `path_estimate_topic` | `nav_msgs/msg/Path` | The whole estimated trajectory, relative to `global_frame_id`. |
| `lo_topic` | `nav_msgs/msg/Odometry` | The displacement since the last scan that got a pose, with a covariance, and the velocity. |

Every message carries the timestamp of the scan that produced it. A replay of a recording therefore gives the same stamps every time.

The pose of the message on `lo_topic` is the displacement in metres and radians, in the frame of the sensor at the last scan that got a pose. Its covariance holds x, y and yaw, in rows and columns 0, 1 and 5 of the 6 by 6 matrix. The other entries are 0. The covariance is that of the latest match against the keyframe, turned to the axes of the displacement. It is not the covariance of the difference between two matches, although the displacement usually is such a difference. When a match has no covariance, the squares of the bounds stand on the diagonal, which are `xy_bound` squared for x and for y and `t_bound` squared for yaw. Zeros would read as certainty.

The velocity on `lo_topic` is the displacement divided by the time since the last scan that got a pose. It is given along the same axes of the sensor as the displacement. When that time is zero or negative, the velocity is 0 and the node warns. The covariance of the velocity is always 0, which means that the node does not give one.

The `child_frame_id` of the message is the frame that the scan names, which is the frame of the sensor. A reader of the message can therefore carry the velocity to the robot through the transform tree of the robot. The `frame_id` of the message is `lo_frame_id`.

A scan gets no pose, and nothing is published for it, in these cases:

- The scan is the first one and becomes the first keyframe.
- There is no keyframe yet, and the end-points of the scan do not go around the sensor.
- The scan is stamped before zero.
- Its `angle_min` is not a number, or lies more than two whole turns from zero.
- Its `angle_increment` gives fewer rays to a whole turn than the schedule needs, which is 130 with the default settings, or more than 300000.
- It has no usable range.
- The match started outside the keyframe, or no ray had both a range and a wall to be compared with.
- The match moved or turned the sensor faster than `max_speed` or `max_turn_rate`.

In every case but the first, the node logs a warning. The next scan is matched as if the refused scan had not come. After a match that had no result, the node also forgets the previous motion. With the shipped file, the next match then starts at the last pose.

#### Services offered

All services take `std_srvs/srv/Trigger` and return a success flag and a message.

| Service | Utility |
| --- | --- |
| `chord_localisation/start` | The node starts to match. After a `stop`, it also forgets the previous motion. |
| `chord_localisation/stop` | The node stops matching and stays alive. The call waits for the match that is running, and nothing is published after it has answered. |
| `chord_localisation/clear_estimated_trajectory` | The node empties the path and returns the accumulated pose to the origin. |
| `chord_localisation/set_initial_pose` | The node waits for one message on `initial_pose_topic`, takes the accumulated pose from it, and returns. It waits for as long as it takes. Only one call waits at a time. A second call fails at once and says that a call is already waiting. |

None of these services changes the keyframe. With the shipped file, the first match after `stop` and `start` starts at the last pose, so the sensor may not move further than the bounds in between, see [The start from the previous motion](#the-start-from-the-previous-motion).

#### Transforms published

```
lo_frame_id <- base_frame_id
```

This transform holds the displacement since the last scan that got a pose, as `lo_topic` does. It does not hold the accumulated pose, which is on `pose_estimate_topic`.

`base_frame_id` names only the child of this transform. The messages on `lo_topic` name the frame of the scan instead. By default `base_frame_id` is a frame of the node's own, so this transform takes no frame of your tree away. A frame has one parent only. If you set `base_frame_id` to a frame that your tree already has, this transform cuts it off from its old parent. With the frame of the sensor on the robot, an amelioration node beside this one can then make no correction. A start from the wheel odometry then loses the sensor in `odom_frame_id` (both measured).

### Amelioration mode

An estimate arrives, and the node reports where the robot was. The matcher casts a virtual scan into the map at every pose that it tries, so the map is the reference throughout the match.

An estimate triggers a correction. A scan on its own triggers nothing. The node holds the newest scan until an estimate asks for it.

**A transform is required.** The estimate places the robot, and the matcher needs to know where the sensor sits on it. The node therefore looks up `robot_frame_id`, which is `base_footprint` by default, against the frame that the scan names. It reads the whole rotation, so a sensor mounted upside down needs nothing set. Without that transform in the tree, every correction is refused.

**The sensor may see less than a whole turn.** The scan has to be centred on the heading of the sensor, to within one ray. It may not span more than a whole turn, except that the first ray may be repeated at the end.

#### Subscribed topics

| Topic | Type | Utility |
| --- | --- | --- |
| `scan_topic` | `sensor_msgs/msg/LaserScan` | The scans are read here, of a whole turn or less and centred on the heading of the sensor. |
| `map_topic` | `nav_msgs/msg/OccupancyGrid` | The map to match against. |
| `pose_estimate_input_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | The estimates to correct. Each one that arrives triggers a correction. |

The node also listens to the transform tree.

The map subscription uses transient local durability at a depth of one, so a map that was latched before this node started still arrives. A second map replaces the first, and a correction that is already running finishes against the map it started with. A map that the node cannot use gives an error in the log, and the node keeps the map it had.

#### Published topics

| Topic | Type | Utility |
| --- | --- | --- |
| `pose_estimate_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | The corrected pose of the robot in `global_frame_id`. `covariance_source` says which covariance it carries. |
| `map_scan_topic` | `sensor_msgs/msg/LaserScan` | This topic is optional. It carries the scan that the sensor would see from the corrected pose, cast from the map along the rays of the scan. Leave the setting empty to publish nothing. |

Both messages carry the timestamp of the estimate. In the scan on `map_scan_topic`, a cell of which nothing is known stops a ray as a wall does, and a ray that meets nothing within `range_max` gets that range. This scan lies over the scan of the sensor ray for ray when a whole turn is a whole number of the angles between two rays. Otherwise a ray of it points up to half such an angle beside the ray of the sensor.

#### Services offered

| Service | Utility |
| --- | --- |
| `chord_localisation/start` | The node starts to correct. |
| `chord_localisation/stop` | The node stops correcting and stays alive. The call waits for the correction that is running, and nothing is published after it has answered. |
| `chord_localisation/correct_once` | The node corrects the estimate that it already holds, once, and returns the outcome in its message. |

`correct_once` does not wait for a new estimate. When none has arrived yet, it says so and fails. It also fails while the node is stopped.

#### Transforms published

```
global_frame_id <- estimate_frame_id <- correction_frame_id
```

These two frames exist only to carry the answer of this node, so no frame of your tree gains a second parent. The first one holds the estimate as it arrived. The second one holds the correction alone. The two together give the corrected pose of the robot.

#### Why a correction is refused

Every refusal is a sentence. `correct_once` returns it as its message. For an estimate that arrived on the topic, the node logs it as a warning, at most every ten seconds. The node refuses a correction for these reasons:

- The node holds no map yet, or no scan.
- The `angle_min` of the scan is not a number, or lies more than two whole turns from zero.
- The `angle_increment` of the scan gives fewer rays to a whole turn than the schedule needs, which is 130 with the default settings, or more than 300000.
- The scan spans more than a whole turn, or is not centred on the heading of the sensor.
- The estimate names a frame other than `global_frame_id`.
- The position of the estimate is not finite, or its orientation carries no heading.
- The estimate is stamped before zero.
- The place of the sensor on the robot cannot be read from the transform tree within `tf_lookup_timeout`, or carries no heading.
- The node was stopped before the match began.
- The estimate places the sensor outside the free space of the map. That is a position outside the map, on a cell of which nothing is known, or beyond a wall.
- No ray has both a range in the scan and a known wall in the map.

The node does not refuse a correction because the match is poor. Two kinds of doubtful result are published with a warning. One is a result that lies on the bounds around the estimate. This warning comes at most every ten seconds. The other is a result that fails the acceptance test of `range_noise` after all restarts. This warning comes for every such result. The message of `correct_once` names both too, for example `corrected, but the published pose lies on the bound around the start of its match (xy_bound), so the match was cut there and the pose may be wrong`. The section [The bounds of the estimate](#the-bounds-of-the-estimate) says how far you can rely on the warning about the bounds.

## Parameters

There are two files under `config/`, one for each mode. They are `params_odometry.yaml` and `params_amelioration.yaml`, and both explain every setting that they hold. This section is the summary.

The defaults in the tables are those of the code, which hold when no file sets the parameter. `params_amelioration.yaml` sets `mode` and otherwise holds these defaults. Its topics and frames are those that the node name `chord_localisation_amelioration` gives. `params_odometry.yaml` sets `mode`, and it differs from the defaults in four other settings:

| Parameter | Default in the code | In `params_odometry.yaml` |
| --- | --- | --- |
| `initial_pose_topic` | `<node name>/initial_pose` | `/amcl_pose` |
| `keyframe_distance` | 0.0 | 0.50 |
| `keyframe_angle` | 0.0 | 0.0873, which is 5 degrees |
| `start_from_previous_motion` | `false` | `true` |

The node reads its settings once, at its start, and they are read-only after that. A later `ros2 param set` is refused. When a setting has a value that the node cannot use, the node names the setting and the value in the log and exits with code 1. `ros2 param describe` prints a short description of every parameter.

### Shared by both modes

| Parameter | Description | Default |
| --- | --- | --- |
| `mode` | `odometry` or `amelioration`. The node refuses to start without it. | none |
| `scan_topic` | Where the scans are read. | `/base_scan` |
| `pose_estimate_topic` | Where the answer of the node is published. The message type differs by mode. | `<node name>/pose_estimate` |
| `global_frame_id` | The frame of the published poses. In amelioration mode it is also the frame of the map. | `map` |
| `base_frame_id` | The child of the transform that odometry mode publishes in `lo_frame_id`, see [Transforms published](#transforms-published). It names nothing else. By default it is a frame of the node's own and not that of the sensor. Both modes read the frame of the sensor from the scan. Amelioration mode does not use this setting. | `<node name>/sensor` |
| `size_scan` | The number of rays that a scan is matched at. With 0 it is the number that a whole turn has at the scan's own angle between two rays. | 0 |
| `xy_bound` | The bound of the estimate around its start, along x and along y, in metres. | 0.2 |
| `t_bound` | The bound of the estimate around its start in heading, in radians. | 0.786 |
| `range_noise` | The standard deviation of the noise of a range, in metres. It is optional, and 0 means that it is not given. A value above 0 switches on the acceptance test, see below. | 0.0 |
| `max_recoveries` | The most times that a match starts again after a failed acceptance test. Without `range_noise` it has no effect. | 10 |
| `rng_seed` | The seed of the poses from which a match starts again. 0 draws the seed from hardware entropy. | 0 |
| `scan_qos_reliability` | `reliable` or `best_effort`. Any other value is refused at start. Sensor drivers commonly publish `best_effort`, and a `reliable` subscription receives nothing from them. | `reliable` |
| `scan_qos_depth` | The depth of the queue of the subscription to the scans. A negative value is refused at start. | 1 |
| `tf_lookup_timeout` | The longest wait for a transform, in seconds. In amelioration mode it is the wait for the place of the sensor on the robot. In odometry mode it is read only with `start_from_wheel_odometry`. | 0.1 |

Write frame ids without a leading slash, because tf2 rejects one. The node checks this for `odom_frame_id` and for the four frames of amelioration mode. In odometry mode it does not check `global_frame_id`, `base_frame_id` and `lo_frame_id`. It also checks every topic name of its mode, and refuses to start on one that no topic can have.

`size_scan` is the setting to lower when a match takes too long. Any value but 0 lays every scan out at that many rays. Each ray of the scan goes to the nearest ray of the layout, and when several rays go to one, the nearest one counts. A ray of the layout to which none goes is missing, so a value above the scan's own number of rays leaves rays missing. The least value is twice the highest harmonic of `schedule` plus two, which is 130 with the default schedule, and the greatest value is 300000. The node refuses to start on a value outside of that. The same two numbers bound the rays to a whole turn that the scan itself has, whatever `size_scan` is, and a scan outside of them is refused. With 0, the first keyframe settles the number in odometry mode, and later scans are laid out at it. In amelioration mode every correction settles its own number. When a match takes longer than the time between its inputs, the node says so, at most every ten seconds, and names this setting.

`range_noise` is not needed. Without it the node takes the result of every match as it is, and a match draws nothing at random. With it, the node tests how well each result fits the scan. A result that fails the test makes the match start again from a random pose within the bounds, at most `max_recoveries` times. When every start fails, the result that fits best is published all the same, and the node warns that it fails the test. When a restart passes the test, the node warns with the number of restarts.

### Odometry mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `initial_pose_topic` | Where an initial pose may be given, for the service `set_initial_pose`. | `<node name>/initial_pose` |
| `path_estimate_topic` | Where the whole trajectory is published. | `<node name>/path_estimate` |
| `lo_topic` | Where the displacement since the last scan that got a pose is published. | `<node name>/lo` |
| `lo_frame_id` | The odometry frame. | `lo` |
| `jump_edges` | `unseen` or `walls`. What a match makes of the edges at which the keyframe jumps from a near wall to a far one. `unseen` takes them for places that the keyframe did not see, and `walls` takes them for walls. | `unseen` |
| `keyframe_distance` | How far from the keyframe a match has to lie, in metres, for its scan to become the new keyframe. With 0 every scan becomes the keyframe, whatever `keyframe_angle` is. | 0.0 |
| `keyframe_angle` | How far a match has to be turned from the keyframe, in radians, for its scan to become the new keyframe. With 0 every scan becomes the keyframe, whatever `keyframe_distance` is. | 0.0 |
| `start_from_previous_motion` | Starts each match where the sensor would be if it had kept its last speed and turning rate since the last scan that got a pose. While no previous motion is known, a match starts at the last pose. When it is off, each match starts at the pose of the keyframe, unless `start_from_wheel_odometry` is on. | `false` |
| `start_from_wheel_odometry` | Starts each match from the motion of the wheel odometry since the last scan that got a pose. The node reads it from the transform tree, as the place of the scan's frame in `odom_frame_id` at the stamp of each scan. A scan that the tree cannot place starts as `start_from_previous_motion` says, and so does the scan after it. While the tree holds no route between the two frames, a scan does not wait. | `false` |
| `odom_frame_id` | The frame of the wheel odometry. It is read only with `start_from_wheel_odometry`. | `odom` |
| `max_speed` | The fastest that the sensor can move, in metres per second. A match that moves it faster since the last scan that got a pose is refused. A scan whose stamp is not later than that of the last one is not checked. 0 sets no limit. | 0.0 |
| `max_turn_rate` | The fastest that the sensor can turn, in radians per second. A faster match is refused as with `max_speed`. 0 sets no limit. | 0.0 |

The start of a match decides whether the match can succeed, because the result never leaves `xy_bound` and `t_bound` around it. The shipped file takes a new keyframe every 0.50 m or 5 degrees, so the sensor can be further from the keyframe than the `xy_bound` of 0.2 m. The shipped file therefore needs a start from the previous motion or from the wheel odometry. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. Every match then starts at the keyframe. It can follow a step between two scans only up to `xy_bound` less the distance that the sensor has already gone from the keyframe. In the worst case that is `xy_bound` less `keyframe_distance`. With a keyframe every 0.10 m and the shipped bound, that is a step of 0.10 m. It stands for 1 m/s at 10 scans per second, and for 0.5 m/s at 5 (all derived). At 5 scans per second, 11 of 72 simulated drives with that setting ended more than 1 m off. All 11 had a top speed above 1 m/s (measured). At 10 scans per second a keyframe every 0.15 m, with the bound at 0.2 m, lost 36 to 42 of 216 drives by more than 1 m, and a keyframe every 0.10 m lost 1 to 17 (measured). The section [Drives that get lost](#drives-that-get-lost) gives the table.

### Amelioration mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `map_topic` | The map to match against. | `/map` |
| `pose_estimate_input_topic` | The estimates to correct. | `/amcl_pose` |
| `map_scan_topic` | Where the scan cast from the map is published. An empty name publishes nothing. | `<node name>/map_scan` |
| `occupancy_threshold` | A cell at or above this value is blocked, on the scale of 0 to 100 of an occupancy grid. | 65 |
| `map_noise` | The standard deviation of the error of the map, in metres. Only the acceptance test that `range_noise` switches on uses it. | 0.0 |
| `covariance_source` | `estimate` copies the covariance of the incoming estimate. `match` publishes the covariance of the match. | `estimate` |
| `robot_frame_id` | The frame of the robot, which is what an incoming estimate places. | `base_footprint` |
| `estimate_frame_id` | The frame that receives the estimate as it arrived. | `<node name>/estimate` |
| `correction_frame_id` | The frame that receives the correction alone. | `<node name>/corrected` |

With `covariance_source: match`, the covariance is that of the pose of the robot in x, y and yaw. It says how far the noise of the ranges moves the pose. It takes the map as right, so it does not cover the errors of the map. When a match has no covariance, the squares of `xy_bound` and `t_bound` stand on the diagonal, as in odometry mode.

A wall runs through the middle of the blocked cells, because a grid does not say where in a cell the surface lies. No wall is known at a cell of which nothing is known, whatever `occupancy_threshold` is. A ray that meets such a cell takes no part in the match.

### Settings of the CHORD estimate

These settings belong to the matching method, and both modes read them. The defaults are those of the library, and both shipped files hold the same values. The node works without a change to any of them.

| Parameter | Description | Default |
| --- | --- | --- |
| `schedule` | The highest harmonic that each stage of a match compares, in order. The highest one of all sets the least number of rays. | [8, 12, 16, 24, 32, 48, 64] |
| `steps_per_stage` | The most steps that one stage takes. | 6 |
| `damping_start` | The damping of the steps at the start of a stage. | 0.001 |
| `damping_up` | The factor on the damping after a rejected step. | 100.0 |
| `damping_down` | The divisor of the damping after a kept step. | 5.0 |
| `damping_tries` | How often one step is solved before the stage ends. | 2 |
| `ridge` | What is added to the diagonal of the linear system of a step. | 1e-12 |
| `step_epsilon_xy` | A stage ends at a step that is shorter than this, in metres, and also turns by less than `step_epsilon_heading`. | 0.001 |
| `step_epsilon_heading` | The turn of such a step, in radians. | 0.0001 |
| `limit_deviations` | The limit on the difference between a measured range and the range cast from the reference, in robust deviations of these differences. A larger difference is cut to the limit. | 4.0 |
| `far_rays_below_harmonic` | A ray beyond the limit still steers the steps in the stages whose highest harmonic is below this one. | 16 |
| `widest_bridge` | The widest angle between two measured rays, in radians, across which the missing rays count as rays to a straight wall. | 0.09 |
| `bridges_below_harmonic` | The bridges hold in the stages whose highest harmonic is below this one. | 32 |
| `last_stage_steps` | The most steps of the last stage, which compares the ranges themselves. | 10 |
| `last_stage_tries` | How often one step of the last stage is solved before that stage ends. | 4 |
| `last_stage_tolerance` | The last stage ends at a step shorter than this share of one deviation of the estimate. | 0.1 |
| `acceptance_deviations` | The limit of the acceptance test, in deviations of the noise. | 4.0 |
| `acceptance_offset` | What is added to the limit of the acceptance test, in metres. | 0.001 |

## Results in simulation

The table compares CHORD with two earlier methods, [FSM](https://doi.org/10.1109/IROS47612.2022.9981228) and [X1SMSM](https://doi.org/10.1016/j.array.2023.100288), on the same simulated scans. Each cell gives the median position error, and the share of the matches that end more than 0.1 m or 0.1 rad from the true pose. Each row holds about 10000 matches in the rooms of five public datasets, with 360 rays and a range noise of 0.03 m. The initial estimate is up to 0.2 m off along x and along y and up to 0.786 rad off in heading (all measured).

| Matched against | CHORD | FSM | X1SMSM |
| --- | --- | --- | --- |
| a right map | 2.4 mm, 0.00 % | 5.2 mm, 1.42 % | 6.0 mm, 2.26 % |
| a map whose corners are off by a noise of 0.05 m | 24.8 mm, 6.04 % | 32.3 mm, 9.97 % | 42.5 mm, 17.96 % |
| an earlier scan | 4.4 mm, 0.14 % | 7.9 mm, 2.32 % | 11.6 mm, 6.70 % |

Against the wrong map, the largest errors of CHORD are above those of FSM. The 99th percentile of the position error is 289 mm there, and that of FSM is 205 mm. One match of CHORD takes about 0.3 ms on one core of an i7-13700H (measured). [How CHORD works](chord_localisation/doc/chord.md#how-accurate-it-is) gives the other noise levels, and [Maintaining CHORD](chord_localisation/doc/chord_maintenance.md#how-the-figures-were-made) says how the figures were made. No figure in this repository comes from a real robot.

## Limits

Each statement in this section says where it comes from. "Measured" means that it was measured in simulation. "Read from the code" means that nobody has measured it. "Derived" means that it follows by arithmetic from other statements.

### The bounds of the estimate

The estimate stays within `xy_bound` and `t_bound` of its start. It does not search the map, so amelioration mode does not find a robot that is lost (read from the code).

When the true pose lies beyond the bounds, the node publishes a wrong pose. With the defaults of the code, where each match starts at the last scan, a sensor that moved 0.30 m from scan to scan gave steps of 0.20 m (measured). With the shipped odometry file the same holds for the first match, because there is no previous motion yet. A first step of 0.30 m came out as 0.20 m (measured). The sensor may therefore not move further than the bounds between the first two scans after `start`.

The node warns when a published pose lies on `xy_bound` or `t_bound` around the start of its match. It does so in both modes, at most every ten seconds. A bound of 0 holds the result at its start and gives no warning. In all of the cases above it gave this warning (measured). The warning helps, but it proves little:

- No warning does not mean that the pose is right. The library was run on 80000 matches in four simulated rooms, with the start off along one axis. With the start 0.25 m off, all results lay on the bound. With 0.35 m and 0.50 m, 75 to 100 % did, and the fewest in a hall of 30 by 4 m. The others ended at a wrong pose within the bounds, where nothing tells them from a good one (measured, only for `xy_bound`).
- A warning does not always mean that the true pose lies beyond the bound. With the start 0.10 m and 0.18 m off, none of 32000 results lay on the bound. These matches had a right reference and a range noise of 1 cm. With a map whose corners are off by a noise of 5 cm it is different. The true pose was always within reach there, and 12.6 % of the results still lay on a bound. These were 3.7 cm off in the median. With a right map and a range noise of 3 cm it was 0.9 %, and these were 3 mm off (all measured on the library).

So check a pose that comes with this warning, and do not take its absence for a proof. [Maintaining CHORD](chord_localisation/doc/chord_maintenance.md#results-on-the-bounds) has the figures.

### Drives that get lost

Odometry mode adds up the results of its matches, and it can lose its way without a warning. The odometry class of the library was run on 216 simulated drives, without speed limits and at 10 scans per second. The top speed of a drive was 0.2 to 1.5 m/s, and the sensor turned on the spot and in arcs. The table gives the number of drives whose last pose lay more than 1 m from the truth (measured). In the last two rows both starts from a motion were off.

| Setting | Range noise 0.01 m | 0.03 m | 0.10 m |
| --- | --- | --- | --- |
| The shipped file, with a keyframe every 0.50 m and the start from the previous motion | 1 | 9 | 16 |
| A keyframe every 0.10 m and the start at the keyframe | 8 | 1 | 17 |
| A keyframe every 0.15 m and the start at the keyframe | 42 | 36 | 40 |

Every scan after the first one got a pose in all of these drives. The warning about the bounds does not find most of the lost drives either. With the shipped file, 5 of the 26 lost drives had a result on a bound, and so had 27 of the 622 other drives (measured).

With the shipped file, a wrong step came three times in a row or more on 0, 2 and 14 of the 216 drives (measured). A step counts as wrong when it is longer than twice the true step plus 5 cm, or turns more than twice the true turn plus 2 degrees. No such run went on to the end of a drive.

Turning on the spot in small rooms is a weak point of the shipped file. Each match turns a little too far there, and the errors add up. This was measured on 24 further drives through small rooms, with the direction of each about-turn drawn at random and a range noise of 0.03 m. The shipped file lost 4 of them. A keyframe every 0.10 m with the start at the keyframe lost none. [Maintaining CHORD](chord_localisation/doc/chord_maintenance.md#why-the-shipped-file-starts-from-the-previous-motion) has the full comparison.

### The start from the previous motion

The shipped odometry file switches `start_from_previous_motion` on. The node scales the previous motion by the time since the last scan that got a pose. When scans go missing and the sensor slows down meanwhile, the start of the next match lies too far on, by the distance that the sensor did not go. When that is more than `xy_bound`, the match cannot reach the right pose. The error stays in the accumulated pose. The table gives four drives with the shipped odometry file, 10 scans per second and a range noise of 1 cm. In each of them the result ended on the bound, and the node warned (measured):

| Before the gap | Gap | During the gap the sensor moved | Accumulated distance | Right distance |
| --- | --- | --- | --- | --- |
| 1 m/s | 1 s | 0.10 m | 1.91 m | 1.20 m |
| 0.5 m/s | 2 s | 0 m | 1.82 m | 1.00 m |
| 0.5 m/s | 5 s | 0 m | 3.36 m | 1.00 m |
| at rest | 60 s | 0 m | 0.95 m | 0 m |

In the last drive, the small false motion between the last two scans before the gap was scaled up by 600.

When the start lies so far on that it is outside the keyframe, the scan gets no pose. The node then forgets the previous motion, and the next match starts at the last pose. After gaps of 10 s and of 20 s in which the sensor moved 0.10 m, only the first scan got no pose, and the poses after it were right (measured). `stop` and `start` also make the node forget the previous motion. With them around the gap of 1 s in the first row, the accumulated distance was right (measured).

A match from the last pose can only reach a sensor that is still within the bounds. After a gap of 10 s in which the sensor moved 1.50 m, the accumulated distance was 1.90 m where 2.60 m was right. With `stop` and `start` around that gap it was 1.85 m. The node warned in both cases (all measured).

If your robot has wheel odometry in its transform tree, set `start_from_wheel_odometry`, because the wheels know what happened in the gap. With it, the gap of 1 s in the first row and the gap of 10 s with 1.50 m gave the right distance (measured). Read the next section first.

`max_speed` and `max_turn_rate` refuse a match that is faster than your robot can be. They stop a wrong motion of that size from being passed on to the next match. They do not catch a start that lies too far on after a gap, because the wrong step is no faster than the drive before the gap. In the first row of the table the step was 0.81 m in 1 s, and a `max_speed` of 1.5 let it through (measured). Set each limit clearly above the fastest motion of your robot, because the noise of the estimate counts too. A `max_speed` of 1.0 refused most scans of a drive at 1 m/s (measured).

You can also set `start_from_previous_motion: false`. That trades one fault for another. A match then starts at the keyframe, so it cannot reach a sensor that kept its speed through a gap. The table compares the two on simulated drives with one gap, at a range noise of 0.03 m. It gives the median error of 60 drives, 5 s after the gap (measured):

| In the gap the sensor | Gap | The shipped file | `start_from_previous_motion: false`, a keyframe every 0.10 m |
| --- | --- | --- | --- |
| keeps its speed | 2 s | 1.3 cm | 179 cm |
| brakes to a stop | 2 s | 120 cm | 17 cm |
| stands still, as before and after the gap | 60 s | 105 cm | 0.3 cm |

With `start_from_previous_motion: false`, `keyframe_distance` has to be half of `xy_bound` at most, as the section [Odometry mode only](#odometry-mode-only) says. With the shipped 0.50 m and no start from a motion, the reported pose stayed at 0.20 m while the sensor drove on. The node warned that the pose lay on the bound (measured).

### The start from the wheel odometry

With `start_from_wheel_odometry`, the wheels can put the start of a match outside the area that the keyframe saw, for example after a gap that ends in the next room, or when the wheel odometry restarts at zero. A match from that start has no result. The node then matches the same scan once more from the last pose, and warns at most every 10 s that it left the wheels out for that scan. The scans after it use the wheels again.

The motion that the sensor made in the gap is lost when it is more than the bounds allow. This was measured on the odometry class of the library, without the node. The sensor went 11 m into the next room without a scan. The class was then told to forget the previous motion, which is what the `start` service of the node does after a `stop`. Every one of the 300 scans after that got a pose, but the pose did not hold the 11 m (measured).

A smaller jump of the wheel odometry leaves the start inside the area that the keyframe saw. The match then begins at a wrong start. In simulated drives, jumps of 0.10 m and 0.18 m did no harm. Jumps of 0.25, 0.35 and 0.50 m gave one or two wrong poses, and the poses after them were right again. A jump of 1.00 m left an error of 0.80 m. The node warned at each jump of 0.25 m or more, because the result lay on the bound (all measured). `max_speed` and `max_turn_rate` do not prevent this. They refuse the wrong match only while it is faster than the limits, counted from the last scan that got a pose. That time grows with each refused scan, so the limits delay the wrong pose (read from the code; measured on `fsm_localisation`, which has the same rule: with limits of 2 m/s and 2 rad/s and a scan every 0.1 s, 15 scans got no pose after a jump of 1 m, and then the wrong pose was accepted).

### Stamps that jump back

When a scan has a stamp that is not later than that of the last scan with a pose, the node does not know the time between the two. The match of that scan uses no previous motion, no wheel odometry and no speed limit. With either of the two starts from a motion switched on, it starts at the last pose. The velocity on `lo_topic` is 0. The scans after it are timed from it. After a jump of 100 s, every scan got a pose with the shipped odometry file, also with a `max_speed` of 2 (measured).

A recording that is played in a loop also puts the sensor back to where the recording began. The first match after the jump cannot reach that place when it lies beyond the bounds. In a loop whose beginning lay 1.1 m from its end, the node warned that the pose lay on the bound. The accumulated pose was still 0.20 m off after twelve more scans (measured). Launch the node again for each round of a recording.

### A sensor that does not see a whole turn

Amelioration mode reads such a sensor. Odometry mode expects a whole turn. It lays a narrower scan out over a whole turn, with the rest missing, and does not refuse it for being narrow (read from the code).

The tests of this package cover missing rays in simulation. The estimate found the true pose with a quarter of the rays missing in one block, in the scan or in the earlier scan that it was matched against. Against a map it also did so with 220 of 360 rays missing in one block. These scans had no noise. With noise a wide gap costs accuracy. At a range noise of 0.03 m, 25 % of the rays were missing in one block, in both scans. Of the matches against an earlier scan, 2.29 % then ended more than 0.1 m or 0.1 rad off, against 0.14 % with no ray missing (measured). [Maintaining CHORD](chord_localisation/doc/chord_maintenance.md#missing-rays-and-bridges) gives the other cases. One test runs the node in odometry mode with a sensor of 270 degrees and a range noise of 1 cm. Odometry with a sensor between 270 and 180 degrees has not been tested. With one that sees no more than about half a turn there is no odometry, as the next section says.

### A scan with half a turn missing

When about half a turn or more is missing from a scan in one block, the ring that its end-points make does not go around the sensor. No later scan can be matched against such a scan, so it never becomes a keyframe. When it comes first, it gets no pose, the node warns, and the next scan is taken as the first one. When it comes later, it is matched and gets its pose, and the old keyframe stays (read from the code).

With 200 degrees missing from the very first scan, every scan after the new first one got a pose. With 200 degrees missing from one scan in the middle of a drive, that scan and all scans after it got a pose. With 200 degrees missing from every scan, none got a pose (all measured).

### Noise-free scans

A simulator with a perfect lidar can stop the odometry. In 400 matches against an earlier scan, a sensor moved along the long walls of a room, and the ranges had no noise. All 400 matches gave no motion. With a range noise of 1 mm it was 122 of 400, with 2 mm 6 of 400, and from 3 mm on none (measured on the library).

How much noise is enough depends on the room and on the step. A second run had 4000 matches for each noise, in random rectangular rooms. There, 6 matches still gave no motion at 5 mm, and none did at 10 mm (measured on the library). Add a noise of about 10 mm to the ranges of such a simulator.

The cause is that more than half of the ranges do not change at all when the sensor moves along two parallel walls. The matcher takes its limit on a range difference from the median of the differences. In a run of 400 noise-free matches, that median was zero to within rounding every time (measured on the library). Every range that did change then counts as an outlier.

### FFTW and threads

A `JointEstimator` belongs to one thread, so two threads need two of them. Threads may make and destroy their estimators at the same time. FFTW itself does not allow this, so the library holds a lock of its own while it makes or destroys one. The node keeps one estimator and matches one scan at a time.

The lock is inside the library and covers only the calls that the library makes. A program that also makes or destroys FFTW plans itself has to keep those calls apart from the making and the destroying of estimators. The same holds for a program that runs the node of this package in its own process (all read from the code).

## Coming from fsm_localisation

This section compares the package with version 1.1.0 of `fsm_localisation`. Version 1.0.0 lacks the keyframes, both starts from a motion, `odom_frame_id` and the speed limits, and always matches a scan against the one before it. Its odometry mode also publishes its transform for `base_laser_link` by default, and names that frame in the messages on `lo_topic`. Here the transform is for a frame of the node's own, and the messages name the frame of the scan. What the section says about these settings holds for 1.1.0 only.

The node of this package takes the place of the node of [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation). The topics, the message types, the services, the transforms and the launch arguments are the same, with `chord_localisation` in every name where the other package has `fsm_localisation`. To swap one node for the other, use the parameter files of this package and carry your own topics and frames over.

Do not pass a parameter file of `fsm_localisation` to this node. The node starts with it and ignores the settings that it does not know, without a message (measured). The shipped odometry file of `fsm_localisation` leaves the keyframes and both starts from a motion off. A sensor that moves more than `xy_bound` from scan to scan then gets wrong steps, see [The bounds of the estimate](#the-bounds-of-the-estimate).

These parameters belong to the matcher of `fsm_localisation` and do not exist here: `min_magnification_size`, `max_magnification_size`, `num_iterations`, `max_counter`, `ray_search`, `enforce_early_gearup`, `enforce_translation_bound`, `recover_on_failed_sift` and `map_scan_method`.

These parameters exist only here: `range_noise`, `map_noise`, `covariance_source`, `jump_edges`, and those of the section [Settings of the CHORD estimate](#settings-of-the-chord-estimate).

The parameters, the inputs and the outputs of the table have the same name in both packages, but they do not behave the same:

| What | In `fsm_localisation` | Here |
| --- | --- | --- |
| Covariance on `lo_topic` | It is all zeros. | It is the covariance of the match, or the squares of the bounds when the match has none. |
| Covariance of a corrected pose | It is always that of the incoming estimate. | `covariance_source` chooses. The default is that of the incoming estimate. |
| `xy_bound` and `t_bound` | They bound the random poses from which a match recovers. | They bound every result around the start of its match, and the node warns of a result on a bound. The default of `t_bound` is 0.786 and not pi/4. |
| `max_recoveries` | A correction that uses up its recoveries is refused. | Restarts happen only with `range_noise`. The best result is published when all of them fail, with a warning. |
| `rng_seed` | It seeds one generator for each thread. | It seeds one generator for the node, which is used only with `range_noise`. |
| `size_scan` above 0 | A scan with fewer rays is refused. | A scan with fewer rays is laid out at that number, with the rest missing. A value below 130 or above 300000 is refused at start. |
| Missing ranges | They are filled in from the ranges beside them. | They take no part in the match, apart from the bridges of the early stages. |
| Ranges outside `range_min` to `range_max` | They are not checked against these two limits. | They count as missing. |
| A narrower scan in odometry mode | Its rays are spread over a whole turn. | Each ray keeps its own angle, and the rest is missing. |
| Unknown cells of the map | They stop a ray as a wall does. | A ray that meets one takes no part in the match. |
| `stop` | It answers at once, and the result of a running match can still follow. | It waits for the running match, and nothing follows. |
| Shipped odometry file | Every scan is a keyframe, and a match starts at the keyframe. | A keyframe comes every 0.50 m or 5 degrees, and a match starts from the previous motion. |

## Use the library

The program below matches one scan twice, first against a map and then against an earlier scan. The function `takeScan` stands in for a lidar and adds noise to the ranges it casts. To build the program, make it a target of your own package, as the section [As a dependency of your own package](#as-a-dependency-of-your-own-package) describes.

```cpp
#include <cstddef>
#include <cstdio>
#include <optional>
#include <random>
#include <vector>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"

using namespace chord_localisation;

std::vector<double> takeScan(const Pose& pose, const Reference& map,
  std::mt19937_64& engine)
{
  const std::size_t ray_count = 360;
  const double range_noise_m = 0.03;
  std::normal_distribution<double> noise(0.0, range_noise_m);
  std::vector<double> scan(ray_count);
  std::vector<double> known(ray_count);
  castScan(pose, map, scan, known);
  for (double& range : scan)
  {
    range += noise(engine);
  }
  return scan;
}

void print(const char* name, const std::optional<Estimate>& estimate)
{
  if (!estimate)
  {
    std::printf("%s: no result\n", name);
    return;
  }
  std::printf("%s: x %.3f m, y %.3f m, heading %.3f rad\n", name,
    estimate->pose.x, estimate->pose.y, estimate->pose.heading);
}

int main()
{
  const Reference map{
    {{0.0, 0.0}, {5.0, 0.0}, {6.0, 2.5}, {3.5, 4.5}, {0.5, 3.5}}};
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.75, 1.75, 0.1};

  std::mt19937_64 engine(1);
  const std::vector<double> scan = takeScan(truth, map, engine);

  const Parameters parameters;
  JointEstimator estimator(parameters, scan.size());
  print("map", estimator.match(scan, map, initial, std::nullopt, {}));

  const Pose earlier = initial;
  const Reference ring = scanToReference(
    takeScan(earlier, map, engine), earlier, parameters);
  print("scan", estimator.match(scan, ring, earlier, std::nullopt, {}));
}
```

The program prints one line for each match, and both poses lie close to `truth`. The second match uses the end-points of the earlier scan as its reference and the pose of that scan as its initial estimate.

### What goes in

A scan covers a whole turn and holds one range per ray, in metres. Ray 0 points straight behind the lidar and the other rays follow counter-clockwise at equal angles. A missing ray keeps its place in the scan. A range that is zero, negative, infinite or not a number marks it as missing.

An estimator is made for one number of rays, which has to be at least 130 with the default settings. The constructor throws `std::invalid_argument` for a lower number, and `match` throws it for a scan with another number of rays than the estimator was made for.

Every pose is in the frame of the reference, in metres and radians. A map is one closed polygon or several, and a polygon inside another one is a hole. An occupancy grid, laid out as in the ROS message of that name, becomes a reference through `gridToReference` in `chord_localisation/occupancy_grid.hpp`.

The initial estimate has to be near the true pose, because the result never leaves the bounds around it. By default the bounds are 0.2 m along x, 0.2 m along y and 0.786 rad in heading. The settings `bound_xy_m` and `bound_heading_rad` change them.

The fourth argument of `match` is the standard deviation of the noise on the difference between a measured range and the range cast from the reference, in metres. It is optional, and the example leaves it out. Without it, `match` returns the pose it ends at and does not test it. With it, `match` tests its result and starts again from another pose when the test fails. The fifth argument then has to supply those poses, and `uniformRestarts` makes a source of them. When every start fails the test, `match` still returns the one that fits best.

### What comes out

`match` returns an empty `std::optional` when the initial estimate lies outside the reference, or when no ray has both a range and a known wall to compare it with.

The covariance is a 3 by 3 matrix in x, y and heading, in square metres, metres times radians and square radians. It says how far the noise of the ranges moves the pose. It takes the reference as right, so it does not include the errors of a map. The covariance is an `std::optional` too, and it is empty when the rays do not fix the pose, for example when three rays or fewer agree with the reference.

### Threads

Each thread needs a `JointEstimator` of its own. Threads may make and destroy their estimators at the same time. A program that also calls FFTW itself has to keep its own calls apart from that, as the section [FFTW and threads](#fftw-and-threads) says.
