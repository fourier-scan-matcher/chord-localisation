^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package chord_localisation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Corrects each scan for the motion of the sensor while the scanner took it, in
  both modes. In odometry mode the published pose is now the one at the stamp
  of the scan. Before, it was about the one in the middle of the scan. In
  amelioration mode the corrected pose is the one at the stamp of the estimate,
  which its message carries. The node takes the motion between the two stamps
  from the wheel odometry, which may not jump there. The new parameter
  ``corrects_sweep`` switches the correction off, and it is on by default.
* Reads the ``time_increment`` of a scan, and takes its stamp for the time of
  the first ray. A driver that writes other values gives wrong poses. The page
  ``doc/troubleshooting.md`` shows how to check a driver and what to set. With
  ``corrects_sweep`` on, a scan whose ``time_increment`` is not finite is
  refused. In odometry mode, a scan whose rays take more than twice the time
  since the scan before it is matched as it came, with a warning.
* Reads ``odom_frame_id`` in amelioration mode too. The motion of the sensor
  during a scan comes from the wheel odometry there. Without the wheel odometry
  the node warns and matches the scan as it came.
* Adds ``scanFromOnePose`` and ``RayTimes`` to the library, and the fields
  ``corrects_sweep`` and ``ray_times`` to its odometry. The library corrects no
  scan by default.
* Casts virtual scans with inverse ranges, which needs no division for a ray.
  A cast against a map takes 12 to 25 % less time at 3600 and 9000 rays. A cast
  against an earlier scan takes about as long as before. The ranges stay the
  same to rounding. In rare cases rounding decides whether a ray counts, and a
  match then ends at another pose.
* Draws the walls of an occupancy grid as straight lines at any angle, in place
  of edges along the rows and the columns. Each line is fitted to the middles
  of the cells that one wall marks. A free area that no occupied cell borders is
  left out, and an estimate that lies in one is refused as outside the free
  space of the map. The conversion of a map takes longer, for example up to 4 s
  for 4000 by 4000 cells. Pillars of two to four cells look narrower than
  before.
* Solves the depth of the walls of an occupancy grid in the last stage of a
  match, as one number for all walls and by at most half a cell. A grid does not
  say where in a cell the surface of a wall lies. The new field ``depth_m`` of
  the result holds the depth, and the new field ``depth_bound_m`` of a reference
  holds its bound. In front of one wall or one corner with a thin thing before
  it, the depth can come out wrong and make the position slightly worse.
* Adds the parameter ``least_depth_share``, which amelioration mode reads. It
  says how clearly a scan has to fix the depth of the walls before the match
  uses it. The default is 0.05, and with 1.0 the walls stay where the map draws
  them.
* Takes the limit of the last stage again from the rays within it, until it
  falls no further. Fewer matches end at a wrong place when 35 % of the rays or
  more meet things that the map lacks. In a long corridor with 15 to 30 % of
  such rays, more matches do, by up to 1 in 100.
* Moves the end-points of a scan that becomes a keyframe onto straight walls
  that fit their neighbours, before they become the ring that later scans are
  matched against. This lowers the noise of the ring for scanners with many
  rays. It makes odometry mode much worse among many thin things, such as the
  trunks of a forest, at 720 rays to a turn or fewer. In a simulated forest with
  720 rays, 91 % of the matches ended 50 mm or more off, against 31 % with
  release 1.0.0. The rule for the limit of the last stage has a part in this.
  The page ``doc/troubleshooting.md`` says what helps.
* Rewrites the comments of ``params_odometry.yaml`` and
  ``params_amelioration.yaml`` in plain words. Each comment says what the
  setting does and gives an example with numbers. No value changes.
* Moves the settings of the CHORD estimate to the end of the two files, with a
  note that a user does not have to change them. In ``params_odometry.yaml``,
  ``jump_edges`` moves there too. In ``params_amelioration.yaml``,
  ``tf_lookup_timeout`` moves below the frames.
* Adds the page ``doc/experiments.md`` with the paths of both modes on
  simulated drives of up to 1 km and on recordings of two trucks. The README
  shows one drive of a truck in both modes. No code changes.
* Shortens the README. The table of the settings of the CHORD estimate and the
  commands that fit the node to a sensor driver move to ``doc/parameters.md``.
  No code changes.

1.0.0 (2026-12-28)
------------------
* First release of the CHORD matcher as a C++ library. It matches a scan
  against a map or against an earlier scan. The library uses no ROS package.
* First release of the node, which uses this matcher in one of two modes.
  Odometry mode matches each scan against an earlier scan and publishes the
  motion of the sensor. Amelioration mode matches a scan against an occupancy
  grid and publishes the corrected pose of the robot.
