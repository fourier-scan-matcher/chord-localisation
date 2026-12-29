^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package chord_localisation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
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
