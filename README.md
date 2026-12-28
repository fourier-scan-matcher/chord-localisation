# CHORD: Coarse-to-fine Harmonic Optimisation of Range Data

`chord_localisation` is a ROS 2 package written in C++ that corrects the pose of a 2D lidar that sees all the way round. It takes one scan, a reference to match the scan against, and an initial estimate of the pose. The reference is a map made of polygons, an occupancy grid, or an earlier scan. The result is a corrected position in x and y and a corrected heading. When the rays allow it, the result also has a covariance.

CHORD does not pair points of the scan with points of the reference. It casts a virtual scan, which is the scan that the lidar would have taken in the reference from the pose estimate, and casts it again whenever the estimate moves. It compares the harmonics of the two scans. A harmonic is the part of a scan that repeats a given number of times over a whole turn, so the low harmonics hold the coarse shape of the surroundings and the high ones hold the detail. CHORD matches harmonics 0 to K together and solves for x, y and heading at the same time. K grows in stages, so the coarse shape is matched before the detail. A last stage then matches the ranges themselves. No stage needs a figure for the noise of the lidar.

For now the package is a C++ library. It has no ROS node yet.

## Requirements

ROS 2 Lyrical and a compiler with C++20 support are required. Beyond ROS the package needs FFTW3 and Eigen3. Both are declared in the package manifest, so `rosdep` installs them. Unlike [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation), the package does not use CGAL.

This package is MIT, but FFTW is GPL v2 or later. The library of this package links FFTW, so a binary built from these sources carries GPL terms if you redistribute it.

## Installation

### From source

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/fourier-scan-matcher/chord-localisation.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select chord_localisation
```

### As a dependency of your own package

Name this package in the manifest of your own package:

```xml
<depend>chord_localisation</depend>
```

Then link the target `chord_localisation::chord_localisation_core`, which pulls in no ROS package:

```cmake
find_package(chord_localisation REQUIRED)

target_link_libraries(your_target chord_localisation::chord_localisation_core)
```

The target carries the headers of this package, the C++20 requirement and Eigen, so you do not have to find Eigen on your side. FFTW stays inside the library. Your package builds without its headers and without looking for it. Only the FFTW runtime library has to be installed, both to link your program and to run it, and `rosdep` installs it with this package.

## Use the library

The program below matches one scan twice, first against a map and then against an earlier scan. The function `takeScan` stands in for a lidar and adds noise to the ranges it casts. To build the program, make it a target of your own package, as [As a dependency of your own package](#as-a-dependency-of-your-own-package) describes.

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

Each thread needs a `JointEstimator` of its own. No two of them may be made or destroyed at the same moment, because FFTW does not allow it.
