# Parameters in detail

This page gives the reasons behind several settings and the measurements that support them. The tables of the settings of the node, each with its meaning and its default, are in [Parameters](../README.md#parameters) in the README. The table of the settings of the CHORD estimate is [at the end of this page](#settings-of-the-chord-estimate), and [The settings](chord_maintenance.md#the-settings) on the maintenance page gives the reason for each of their defaults.

"Measured" means that it was measured in simulation. "Derived" means that it follows by arithmetic from other statements.

## The two parameter files

Both parameter files are keyed by the wildcard `/**:` and not by a node name, so a file applies whatever the node is called. A node reads only the settings of its own mode. A value that the other mode would refuse does not stop it.

Two nodes may not share a name, so the second one needs its `node_name`. The two parameter files also carry different names for `pose_estimate_topic`. Both modes publish a pose there, but the two message types differ, so the two nodes may not share that topic. The topics and the frame of the odometry node are written out in the files, so they do not change when you change `node_name`.

Both nodes can run with the shipped files. The odometry node publishes its transform for a frame of its own, `chord_localisation/sensor`, so the sensor keeps its place on the robot in your transform tree. In a simulated room with the two shipped files, every correction was made while the odometry ran (measured).

## The settings that have to fit your sensor driver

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

If you run both modes at once, give the odometry node this copy too, with `params:=$HOME/params_odometry.yaml`.

## Frame ids and topic names

Write frame ids without a leading slash, because tf2 rejects one. The node checks this for `odom_frame_id` and for the four frames of amelioration mode. In odometry mode it does not check `global_frame_id`, `base_frame_id` and `lo_frame_id`. It also checks every topic name of its mode, and refuses to start on one that no topic can have.

## How the rays of a scan are laid out

In both modes, each ray of a scan is laid out over a whole turn by its own angle, which is `angle_min` plus the number of the ray times `angle_increment`. A direction that the sensor does not cover counts as missing. So does a range that is not finite, or that lies outside `range_min` to `range_max`. A missing ray takes no part in a match. [Sensors that do not see a whole turn](non-panoramic.md) says what a sensor loses that does not cover all directions. Only in the early stages of a match are short runs of missing rays bridged by a straight wall, as `widest_bridge` says.

## `size_scan`

`size_scan` is the number of rays that the matcher works with, counted around a full circle. It is the setting to lower when a match takes too long.

The matcher does not use a scan as the sensor sends it. It first copies the scan onto a full circle of evenly spaced directions, and `size_scan` is the number of those directions. The part of the circle that the sensor does not see stays empty.

With 0 the node keeps the sensor's own spacing. For example, a sensor that sends a ray every 0.25 degrees is matched at 1440 rays, because 360 / 0.25 = 1440 (derived). In odometry mode the first keyframe settles the number, and later scans are laid out at it. In amelioration mode every correction settles its own number.

Any other value lays every scan out at that many rays. A lower value makes a match faster and coarser. With 720 in the example, two rays of the sensor fall on each direction, and only the ray that points closest to that direction is kept. A value above the one that 0 gives gains nothing, because some directions then get no ray and stay empty.

The least value is twice the highest harmonic of `schedule` plus two, which is 130 with the default schedule, and the greatest value is 300000. The node refuses to start on a value outside of that. The same two numbers bound the rays to a whole turn that the scan itself has, whatever `size_scan` is, and a scan outside of them is refused.

When a match takes longer than the time between its inputs, the node says so, at most every ten seconds, and names this setting.

## `range_noise`

`range_noise` is the noise of one range of the sensor, in metres, as a standard deviation. The node does not need it. Without it the node takes the result of every match as it is, and a match draws nothing at random.

With it, the node checks whether each result explains the scan as well as that noise allows. This check is the acceptance test. In odometry mode, a `range_noise` of 0.03 lets a result pass when the scan and the keyframe differ by 0.171 m or less on the median ray. In amelioration mode, a `range_noise` of 0.03 and a `map_noise` of 0.05 let a result pass when the scan and the map differ by 0.234 m or less on the mean over the rays (both derived). [The acceptance test](chord.md#the-acceptance-test) gives the formula.

A result that fails the test makes the match start again from a random pose within the bounds, at most `max_recoveries` times. When every start fails, the result that fits best is published all the same, and the node warns that it fails the test. When a restart passes the test, the node warns with the number of restarts.

## The start of a match and the keyframes

The start of a match decides whether the match can succeed, because the result never leaves `xy_bound` and `t_bound` around it. The shipped file takes a new keyframe every 0.50 m or 5 degrees, so the sensor can be further from the keyframe than the `xy_bound` of 0.2 m. The shipped file therefore needs a start from the previous motion or from the wheel odometry. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. Every match then starts at the keyframe. It can follow a step between two scans only up to `xy_bound` less the distance that the sensor has already gone from the keyframe. In the worst case that is `xy_bound` less `keyframe_distance`. With a keyframe every 0.10 m and the shipped bound, that is a step of 0.10 m. It stands for 1 m/s at 10 scans per second, and for 0.5 m/s at 5 (all derived). At 5 scans per second, 11 of 72 simulated drives with that setting ended more than 1 m off. All 11 had a top speed above 1 m/s (measured). At 10 scans per second a keyframe every 0.15 m, with the bound at 0.2 m, lost 36 to 42 of 216 drives by more than 1 m, and a keyframe every 0.10 m lost 1 to 17 (measured). The section [Drives that get lost](odometry-limits.md#drives-that-get-lost) gives the table.

`keyframe_overlap` can add a rule for a sensor that turns away from what the keyframe saw. It is off in the shipped file. [Settings that matter](non-panoramic.md#settings-that-matter) gives what was measured with it.

`keyframe_replacement_share` keeps the scan of a covered sensor from replacing the keyframe. [A scan that cannot become the keyframe](odometry-limits.md#a-scan-that-cannot-become-the-keyframe) says what the rule does and what was measured with it.

## `covariance_source`

With `covariance_source: match`, the covariance is that of the pose of the robot in x, y and yaw. It says how far the noise of the ranges moves the pose. It takes the map as right, so it does not cover the errors of the map. When a match has no covariance, the squares of `xy_bound` and `t_bound` stand on the diagonal, as in odometry mode.

## Walls and unknown cells of the map

A wall runs through the middle of the blocked cells, because a grid does not say where in a cell the surface lies. No wall is known at a cell of which nothing is known, whatever `occupancy_threshold` is. A ray that meets such a cell takes no part in the match.

## Settings of the CHORD estimate

These settings belong to the matching method, and both modes read them. You should not need to change them, which is why they stand last on this page and in both shipped files. The defaults are those of the library, both shipped files hold the same values, and the node works without a change to any of them. They were chosen in trials on simulated matches. In one trial, 15 of 18 changes to them moved the mean position error by less than 4 %, and the other three made it worse. [The settings](chord_maintenance.md#the-settings) gives the trial and the reason for each default.

| Parameter | Description | Default |
| --- | --- | --- |
| `schedule` | A match works in stages, from the coarse shape of the surroundings to the detail. Each number is one stage, and it is the highest harmonic that the stage uses. The highest one of all sets the least number of rays. | [8, 12, 16, 24, 32, 48, 64] |
| `steps_per_stage` | The most steps that one stage takes. | 6 |
| `damping_start` | The damping at the start of a stage. The damping is a number that shortens a step, and a higher damping gives a shorter step. | 0.001 |
| `damping_up` | The damping is multiplied by this number after a step that made the fit worse. That step is thrown away and solved again. | 100.0 |
| `damping_down` | The damping is divided by this number after a step that made the fit better. | 5.0 |
| `damping_tries` | How often one step is solved before the stage ends. | 2 |
| `ridge` | A very small number that is added to the diagonal of the linear equations of a step. It keeps the equations solvable when the rays do not fix the pose. | 1e-12 |
| `step_epsilon_xy` | A stage ends at a step that is shorter than this, in metres, and also turns by less than `step_epsilon_heading`. | 0.001 |
| `step_epsilon_heading` | The turn of such a step, in radians. | 0.0001 |
| `limit_deviations` | What a match does with a ray that disagrees far more than the others. The difference between a measured range and the expected one is cut down to this many times the typical size of these differences. When the typical difference is 0.03 m, a ray that is 5 m off counts as 0.12 m off. The same number says when two headings fit equally well, when an edge of the keyframe is a jump from a near wall to a far one, and which of two matches of a scan the odometry keeps. | 4.0 |
| `far_rays_below_harmonic` | A ray beyond that limit still helps to choose the direction of a step in the stages whose highest harmonic is below this one. With 16 those are the stages 8 and 12. | 16 |
| `widest_bridge` | A short run of rays without a range is filled with a straight wall between the two measured rays beside it. This is the widest angle between those two rays, in radians. 0.09 is about 5 degrees. A longer run is a [wide run of missing rays](non-panoramic.md#the-words-of-this-page) and stays open. A sensor that leaves out more of the turn than this angle counts as one that does not see the whole turn. | 0.09 |
| `bridges_below_harmonic` | The filled runs hold in the stages whose highest harmonic is below this one. With 32 those are the stages 8 to 24. | 32 |
| `last_stage_steps` | The most steps of the last stage, which comes after the schedule and compares the ranges themselves. | 10 |
| `last_stage_tries` | How often one step of the last stage is solved before that stage ends. | 4 |
| `last_stage_tolerance` | The last stage ends at a step shorter than this share of the standard deviation of the result. With 0.1 and a result that is certain to 2 mm, that is a step of less than 0.2 mm. | 0.1 |
| `acceptance_deviations` | The pass mark of the acceptance test is this number times the noise of a range difference, plus `acceptance_offset`. | 4.0 |
| `acceptance_offset` | What is added to the pass mark of the acceptance test, in metres. | 0.001 |
