# Troubleshooting

This page lists why a scan of odometry mode gets no pose and why a correction of amelioration mode is refused. It shows how to check the times in the scans of your driver. It also says what the warning about the bounds is worth, and what to do about a node that does not end. [Troubleshooting](../README.md#troubleshooting) in the README covers the most common cases. [Limits of odometry mode](odometry-limits.md) says when the odometry loses its way.

"Measured" means that it was measured in simulation. "Read from the code" means that nobody has measured it.

## Why a scan gets no pose

A scan gets no pose, and nothing is published for it, in these cases:

- The scan is the first one and becomes the first keyframe.
- There is no keyframe yet, and the end-points of the scan do not go around the sensor.
- The scan is stamped before zero.
- Its `angle_min` is not a number, or lies more than two whole turns from zero.
- Its `angle_increment` gives fewer rays to a whole turn than the schedule needs, which is 130 with the default settings, or more than 300000.
- Its `time_increment` is not a finite number, while `corrects_sweep` is on.
- It has no usable range.
- The match started outside the keyframe, or no ray had both a range and a wall to be compared with.
- The match moved or turned the sensor faster than `max_speed` or `max_turn_rate`.

In every case but the first, the node logs a warning. The next scan is matched as if the refused scan had not come. After a match that had no result, the node also forgets the previous motion. With the shipped file, the next match then starts at the last pose.

## Why a correction is refused

Every refusal is a sentence. `correct_once` returns it as its message. For an estimate that arrived on the topic, the node logs it as a warning, at most every ten seconds. The node refuses a correction for these reasons:

- The node holds no map yet, or no scan.
- The `angle_min` of the scan is not a number, or lies more than two whole turns from zero.
- The `angle_increment` of the scan gives fewer rays to a whole turn than the schedule needs, which is 130 with the default settings, or more than 300000.
- The `time_increment` of the scan is not a finite number, while `corrects_sweep` is on.
- The scan spans more than a whole turn, or is not centred on the heading of the sensor.
- The estimate names a frame other than `global_frame_id`.
- The position of the estimate is not finite, or its orientation carries no heading.
- The estimate is stamped before zero.
- The place of the sensor on the robot cannot be read from the transform tree within `tf_lookup_timeout`, or carries no heading.
- The node was stopped before the match began.
- The estimate places the sensor outside the free space of the map. That is a position outside the map, on a cell of which nothing is known, or beyond a wall.
- No ray has both a range in the scan and a known wall in the map.

The node does not refuse a correction because the match is poor. Two kinds of doubtful result are published with a warning. One is a result that lies on the bounds around the estimate. This warning comes at most every ten seconds. The other is a result that fails the acceptance test of `range_noise` after all restarts. This warning comes for every such result. The message of `correct_once` names both too, for example `corrected, but the published pose lies on the bound around the start of its match (xy_bound), so the match was cut there and the pose may be wrong`. The section [The bounds of the estimate](#the-bounds-of-the-estimate) says how far you can rely on the warning about the bounds.

## The times in the scans of a driver

The node corrects each scan for the motion of the sensor, and uses the times that the driver writes into the scan. The stamp has to be the time of the first ray, and `time_increment` the time from one ray to the next, in seconds. Wrong times give wrong poses, although the ranges are right. A sensor that stands still does not show the fault.

| What you see | What the driver does |
| --- | --- |
| The pose lies behind the sensor while it drives, by the way that the sensor goes in one turn of the scanner. | It stamps the last ray. |
| The same, by the way that the sensor goes in half a turn of the scanner. | It stamps the middle of the turn. |
| In amelioration mode the corrected pose lies behind the robot while it drives, by the way that the robot goes between the stamp of the scan and the stamp of the estimate. | It can be right. The estimates come later than the scans, and [`corrects_sweep`](parameters.md#corrects_sweep) says when to switch the correction off. |
| In odometry mode the node warns that the rays of a scan take too long, for example `This scan takes 99.722 s by its time_increment, but it came 0.100 s after the scan before it, so it is matched as it came`. The pose of each such scan is the one without the correction. | It writes `time_increment` in milliseconds or microseconds, or its stamps are uneven. When the first time of the warning is the one that your scanner needs for a scan, `time_increment` is right and the stamps are uneven. |
| In amelioration mode the node warns that the sensor could not be placed in `odom_frame_id`, although the wheel odometry runs. Each correction takes longer by up to `tf_lookup_timeout`. | It writes `time_increment` in milliseconds or microseconds. |

### How to check a scan

While your driver runs, this command prints one scan without its ranges, here from `/scan`:

```bash
ros2 topic echo --once --no-arr /scan
```

For a scanner with 3600 rays and 50 turns per second, these two lines of the answer are right:

```
time_increment: 5.555555617320351e-06
ranges: '<sequence type: float, length: 3600>'
```

Multiply `time_increment` by the number of rays. The result has to be the time in seconds that the scanner needs for these rays, here 0.02 s (derived). A result that is a thousand or a million times too large means that the driver writes milliseconds or microseconds. With a `time_increment` of 0 the driver gives no times, and the node matches its scans as they came.

The next command shows how long after its stamp a scan arrives:

```bash
ros2 topic delay /scan
```

A driver can send a scan only after its last ray. When it stamps the first ray, the delay is therefore about one turn of the scanner, or longer. A delay near 0 means that it stamps the last ray, and a delay of about half a turn points to the middle. For example, the scans of a scanner with 50 turns per second arrived at least 19.3 ms after their stamps. Its driver stamps the first ray. With another scanner, which takes 80 ms for a turn, the delay was 0.4 to 0.6 ms in the median. Its driver stamps the last ray (both measured on recordings).

The command compares the stamp with the clock of your computer. It therefore needs a driver that runs, and a scanner whose clock agrees with that of your computer.

### What to do

Correct the stamp or the `time_increment` in the driver. If you cannot change the driver, use the setting [`corrects_sweep`](parameters.md#corrects_sweep), whose section gives the measured errors:

- For a wrong `time_increment`, set it to `false` in both modes.
- For a stamp at the last ray or in the middle, set it to `false` in amelioration mode. Leave it on in odometry mode, where the errors were larger without it.
- For uneven stamps, leave it on in odometry mode. The mean error was smaller with the setting on in all eight simulated drives whose stamps were late by a random time. With 25 scans per second and stamps late by up to 25 ms it was 2.5 mm, against 7.0 mm with the setting off. The largest error can be larger with the setting on. On that drive it was 12.7 mm, against 11.3 mm. With every 20th stamp late by 55 ms it was 50 mm, against 32 mm (all measured).
- For a driver that already takes the motion out of its scans and still writes a `time_increment`, set it to `false` in both modes. The node takes the motion out a second time otherwise (read from the code).

### A correction without the wheel odometry

In amelioration mode, the node reads the motion of the sensor from the wheel odometry in the transform tree. When it cannot, it warns at most every ten seconds:

```
The sensor could not be placed in odom within 0.100 s, so this scan is matched as it came
```

The correction is still published. The motion during the scan then stays in the scan. At 1 m/s, 0.5 rad/s and 10 scans per second the pose was then 0.042 m off in the mean. With the wheel odometry it was 0.001 m (measured). The end of the warning gives the reason in the words of `tf2`. The time in the warning tells two cases apart:

- With 0.000 s, the tree holds no route between `odom_frame_id` and the frame of the scan. Check the name in `odom_frame_id`, and check that the wheel odometry publishes its transform. If your robot has no wheel odometry, set `corrects_sweep` to `false`. The poses stay the same, and the warning stops.
- With the value of `tf_lookup_timeout`, the tree has a route, but not for the time of the scan. The wheel odometry has stopped or arrives late, or `time_increment` is too large. Each correction then takes longer by up to that time.

## The bounds of the estimate

Each statement in this section says where it comes from.

The estimate stays within `xy_bound` and `t_bound` of its start. It does not search the map, so amelioration mode does not find a robot that is lost (read from the code).

When the true pose lies beyond the bounds, the node publishes a wrong pose. With the defaults of the code, where each match starts at the last scan, a sensor that moved 0.30 m from scan to scan gave steps of 0.20 m (measured). With the shipped odometry file the same holds for the first match, because there is no previous motion yet. A first step of 0.30 m came out as 0.20 m (measured). The sensor may therefore not move further than the bounds between the first two scans after `start`.

The node warns when a published pose lies on `xy_bound` or `t_bound` around the start of its match. It does so in both modes, at most every ten seconds. A bound of 0 holds the result at its start and gives no warning. In all of the cases above it gave this warning (measured). The warning helps, but it proves little:

- No warning does not mean that the pose is right. The library was run on 80000 matches in four simulated rooms, with the start off along one axis. With the start 0.25 m off, all results lay on the bound. With 0.35 m and 0.50 m, 75 to 100 % did, and the fewest in a hall of 30 by 4 m. The others ended at a wrong pose within the bounds, where nothing tells them from a good one (measured, only for `xy_bound`).
- A warning does not always mean that the true pose lies beyond the bound. With the start 0.10 m and 0.18 m off, none of 32000 results lay on the bound. These matches had a right reference and a range noise of 1 cm. With a map whose corners are off by a noise of 5 cm it is different. The true pose was always within reach there, and 12.6 % of the results still lay on a bound. These were 3.7 cm off in the median. With a right map and a range noise of 3 cm it was 0.9 %, and these were 3 mm off (all measured on the library).

So check a pose that comes with this warning, and do not take its absence for a proof. [Maintaining CHORD](chord_maintenance.md#results-on-the-bounds) has the figures.

## A node that does not end

Two faults of ROS libraries, not of this package, can keep a node from ending as it should. With Fast DDS 3.6.2, a node can crash while its process exits. With `tf2_ros` 0.45.10, a node that ends right after it made its transform listener can stay alive and silent. Both were measured on `fsm_localisation`. There the second one came up in 34 of 320 refused starts. In a stress test of that package with these versions, 7 of 240 runs hung. With `ros-lyrical-tf2-ros` 0.45.12 and `ros-lyrical-fastdds` 3.6.3, all 240 runs passed. The node of this package makes its transform listener as the last step of its start, so a refused start does not meet the second fault (read from the code). If your versions are older, upgrade the ROS packages:

```bash
sudo apt update && sudo apt upgrade
```
