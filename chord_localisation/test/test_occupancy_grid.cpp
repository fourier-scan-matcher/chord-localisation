// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "rooms.hpp"
#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"
#include "chord_localisation/occupancy_grid.hpp"

namespace chord_localisation::test
{
namespace
{

constexpr double infinity = std::numeric_limits<double>::infinity();

constexpr std::int8_t free_cell = 0;
constexpr std::int8_t occupied_cell = 100;
constexpr std::int8_t unknown_cell = -1;
constexpr std::int8_t occupied_from = 65;

/** @brief What rounding may add to a length of a few metres. */
constexpr double rounding_m = 1e-9;

/** @brief A position in cells along the rows and along the columns, with a
 * heading from the direction of a row. */
struct CellPose
{
  double column;
  double row;
  double heading;
};

/** @brief Returns the world pose of a pose in cells. */
Pose worldPose(const OccupancyGrid& grid, const CellPose& pose)
{
  const double cosine = std::cos(grid.origin.heading);
  const double sine = std::sin(grid.origin.heading);
  const double along = grid.resolution_m * pose.column;
  const double across = grid.resolution_m * pose.row;
  return {grid.origin.x + cosine * along - sine * across,
    grid.origin.y + sine * along + cosine * across,
    grid.origin.heading + pose.heading};
}

/** @brief Returns a cell of a grid, and an unknown one beyond its end. */
std::int8_t cellAt(const OccupancyGrid& grid, double column, double row)
{
  const bool is_in_grid = column >= 0.0 && row >= 0.0 &&
    column < static_cast<double>(grid.width) &&
    row < static_cast<double>(grid.height);
  return is_in_grid ? grid.cells[static_cast<std::size_t>(row) * grid.width +
    static_cast<std::size_t>(column)] : unknown_cell;
}

/** @brief Returns a random pose in cells, on the grid or up to one cell beside
 * it. */
CellPose randomPose(const OccupancyGrid& grid, std::mt19937_64& engine)
{
  std::uniform_real_distribution<double> column(-1.0,
    static_cast<double>(grid.width) + 1.0);
  std::uniform_real_distribution<double> row(-1.0,
    static_cast<double>(grid.height) + 1.0);
  std::uniform_real_distribution<double> heading(-std::numbers::pi,
    std::numbers::pi);
  return {column(engine), row(engine), heading(engine)};
}

/** @brief A block of cells with one occupancy, from one column and row up to
 * another column and row that it leaves out. */
struct Block
{
  std::size_t first_column;
  std::size_t first_row;
  std::size_t end_column;
  std::size_t end_row;
  std::int8_t occupancy;
};

/** @brief Returns a turned grid of 40 by 30 cells that are free apart from some
 * blocks. */
OccupancyGrid gridWithBlocks(const std::vector<Block>& blocks)
{
  const std::size_t width = 40;
  const std::size_t height = 30;
  OccupancyGrid grid{width, height, 0.05, {-3.0, 2.0, 0.7},
    std::vector<std::int8_t>(width * height, free_cell)};
  for (const Block& block : blocks)
  {
    for (std::size_t row = block.first_row; row < block.end_row; ++row)
    {
      std::fill_n(grid.cells.begin() +
          static_cast<std::ptrdiff_t>(row * width + block.first_column),
        block.end_column - block.first_column, block.occupancy);
    }
  }
  return grid;
}

/** @brief Returns the world corners of a rectangle given in cells. */
Polygon rectangleInCells(const OccupancyGrid& grid, double first_column,
  double first_row, double end_column, double end_row)
{
  Polygon corners;
  for (const CellPose& corner : {CellPose{first_column, first_row, 0.0},
      CellPose{end_column, first_row, 0.0}, CellPose{end_column, end_row, 0.0},
      CellPose{first_column, end_row, 0.0}})
  {
    const Pose pose = worldPose(grid, corner);
    corners.push_back({pose.x, pose.y});
  }
  return corners;
}

/** @brief Occupied frames and pillars, an unknown block, and a single cell. */
const std::vector<Block> furnished_room{
  {0, 0, 38, 2, occupied_cell}, {0, 28, 38, 30, occupied_cell},
  {0, 0, 1, 30, occupied_cell}, {8, 8, 12, 11, occupied_cell},
  {20, 15, 26, 16, occupied_cell}, {15, 22, 18, 25, unknown_cell},
  {30, 6, 31, 7, occupied_cell}};

/**
 * @brief A ray stops at the middle of the outer occupied cells, at the sides of
 * a single cell and at the middle of the outer cells of an unknown block. It is
 * known where it meets an occupied cell. The expected ranges are those of
 * rectangles that are drawn at these places. The right side of the room is
 * open.
 */
TEST(GridToReference, StopsRaysInMiddleOfOccupiedCells)
{
  const std::size_t pose_count = 200;
  const std::size_t ray_count = 90;
  const OccupancyGrid grid = gridWithBlocks(furnished_room);
  const Polygon room = rectangleInCells(grid, 0.5, 1.5, 37.5, 28.5);
  const std::vector<Polygon> walls{
    {room[0], room[1]}, {room[2], room[3]}, {room[3], room[0]},
    rectangleInCells(grid, 8.5, 8.5, 11.5, 10.5),
    rectangleInCells(grid, 20.5, 15.5, 25.5, 15.5),
    rectangleInCells(grid, 30.0, 6.0, 31.0, 7.0)};
  const Polygon unknown = rectangleInCells(grid, 15.5, 22.5, 17.5, 24.5);
  const Reference reference = gridToReference(grid, occupied_from);
  std::mt19937_64 engine(1);
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);
  std::size_t cast_count = 0;
  for (std::size_t i = 0; i < pose_count; ++i)
  {
    const CellPose pose_in_cells = randomPose(grid, engine);
    if (cellAt(grid, std::floor(pose_in_cells.column),
      std::floor(pose_in_cells.row)) != free_cell ||
      pose_in_cells.column > 37.5)
    {
      continue;
    }
    ++cast_count;
    const Pose pose = worldPose(grid, pose_in_cells);
    std::vector<double> wall_ranges(ray_count, infinity);
    for (const Polygon& wall : walls)
    {
      std::ranges::transform(wall_ranges, scanAt(pose, wall, ray_count),
        wall_ranges.begin(), [](double a, double b) { return std::min(a, b); });
    }
    const std::vector<double> unknown_ranges =
      scanAt(pose, unknown, ray_count);

    castScan(pose, reference, ranges, known);

    for (std::size_t ray = 0; ray < ray_count; ++ray)
    {
      const double nearest = std::min(wall_ranges[ray], unknown_ranges[ray]);
      const bool is_known = wall_ranges[ray] < unknown_ranges[ray];
      EXPECT_EQ(known[ray], is_known ? 1.0 : 0.0) << "ray " << ray;
      if (nearest < infinity)
      {
        EXPECT_NEAR(ranges[ray], nearest, rounding_m) << "ray " << ray;
      }
    }
  }
  EXPECT_GT(cast_count, pose_count / 2);
}

/** @brief No ray passes between two occupied cells that touch at a corner. */
TEST(GridToReference, ClosesWallOfCellsThatTouchAtCorners)
{
  const std::size_t ray_count = 360;
  std::vector<Block> diagonal;
  for (std::size_t i = 0; i < 30; ++i)
  {
    diagonal.push_back({i + 5, i, i + 6, i + 1, occupied_cell});
  }
  const OccupancyGrid grid = gridWithBlocks(diagonal);
  const Pose left_of_wall = worldPose(grid, {5.5, 14.5, 0.0});
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(left_of_wall, gridToReference(grid, occupied_from), ranges, known);

  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const double bearing = rayBearing(ray, ray_count, 0.0);
    const double column =
      5.5 + ranges[ray] / grid.resolution_m * std::cos(bearing);
    const double row =
      14.5 + ranges[ray] / grid.resolution_m * std::sin(bearing);
    EXPECT_LE(column - row, 6.0) << "ray " << ray;
  }
}

/** @brief Positions in free cells lie inside the reference. Those in an unknown
 * cell, beyond the grid or behind the middle of an occupied cell do not. */
TEST(GridToReference, HasFreeCellsInside)
{
  const OccupancyGrid grid = gridWithBlocks(furnished_room);
  const Reference reference = gridToReference(grid, occupied_from);
  const auto isInsideAt = [&](double column, double row)
  {
    return isInside(worldPose(grid, {column, row, 0.0}), reference);
  };

  EXPECT_TRUE(isInsideAt(5.5, 5.5));
  EXPECT_TRUE(isInsideAt(19.5, 23.5));
  EXPECT_TRUE(isInsideAt(39.5, 0.5));
  EXPECT_FALSE(isInsideAt(10.0, 9.5));
  EXPECT_FALSE(isInsideAt(16.5, 23.5));
  EXPECT_FALSE(isInsideAt(30.5, 6.5));
  EXPECT_FALSE(isInsideAt(20.0, 0.5));
  EXPECT_FALSE(isInsideAt(41.0, 15.0));
}

/** @brief A free cell that only unknown cells surround does not lie inside the
 * reference, because no ray from it meets a wall. */
TEST(GridToReference, LeavesOutFreeAreaWithoutWall)
{
  std::vector<Block> blocks = furnished_room;
  blocks.push_back({16, 23, 17, 24, free_cell});
  const OccupancyGrid grid = gridWithBlocks(blocks);
  const Reference reference = gridToReference(grid, occupied_from);

  EXPECT_FALSE(isInside(worldPose(grid, {16.5, 23.5, 0.0}), reference));
  EXPECT_EQ(reference.outline.size(),
    gridToReference(gridWithBlocks(furnished_room), occupied_from)
      .outline.size());
}

/** @brief How a straight wall lies in a square grid. */
struct SlantedWall
{
  /** @brief The angle from a row of the grid to the wall, in degrees. */
  double tilt_deg;
  /** @brief How far from the middle of the grid the wall lies, in cells. */
  double offset_cells;
};

/** @brief The slanted walls that the tests draw. */
const std::vector<SlantedWall> slanted_walls{
  {3.0, 0.2}, {10.0, 0.0}, {20.0, 0.3}, {30.0, -0.4}, {40.0, 0.1}};

/** @brief Returns the distance of a position from the middle of a slanted wall,
 * in cells. It is positive on the free side. */
double distanceToWall(const SlantedWall& wall, const OccupancyGrid& grid,
  double column, double row)
{
  const double tilt_rad = wall.tilt_deg * std::numbers::pi / 180.0;
  return std::cos(tilt_rad) * (row - 0.5 * static_cast<double>(grid.height)) -
    std::sin(tilt_rad) * (column - 0.5 * static_cast<double>(grid.width)) -
    wall.offset_cells;
}

/** @brief Returns a grid on which the cells that a slanted wall crosses are
 * occupied, those on one side of it free and the others unknown. */
OccupancyGrid gridOfSlantedWall(const SlantedWall& wall)
{
  const std::size_t side = 60;
  const double tilt_rad = wall.tilt_deg * std::numbers::pi / 180.0;
  const double crossed_cells =
    0.5 * (std::abs(std::sin(tilt_rad)) + std::abs(std::cos(tilt_rad)));
  OccupancyGrid grid{side, side, 0.05, {0.0, 0.0, 0.0}, {}};
  for (std::size_t i = 0; i < side * side; ++i)
  {
    const double distance_cells = distanceToWall(wall, grid,
      static_cast<double>(i % side) + 0.5, static_cast<double>(i / side) + 0.5);
    const std::int8_t beside = distance_cells > 0.0 ? free_cell : unknown_cell;
    grid.cells.push_back(
      std::abs(distance_cells) < crossed_cells ? occupied_cell : beside);
  }
  return grid;
}

class GridOfSlantedWall : public ::testing::TestWithParam<SlantedWall>
{
};

/**
 * @brief The outline of a wall that is drawn at a slant stays within half a
 * cell of the wall, and is as long as the wall to within one cell at each end.
 * The line that marks the cells gives both. The cells that it crosses are
 * occupied, those on one side of it are free and the others unknown.
 */
TEST_P(GridOfSlantedWall, HasOutlineWithinHalfCellOfWall)
{
  const OccupancyGrid grid = gridOfSlantedWall(GetParam());
  const auto distanceOf = [&](const Point& point)
  {
    return std::abs(distanceToWall(GetParam(), grid,
      point.x / grid.resolution_m, point.y / grid.resolution_m));
  };

  const Reference reference = gridToReference(grid, occupied_from);

  double length_m = 0.0;
  for (std::size_t head = 0; head < reference.outline.size(); ++head)
  {
    if (std::ranges::binary_search(reference.gaps, head))
    {
      continue;
    }
    const Point& from =
      reference.outline[head > 0 ? head - 1 : reference.outline.size() - 1];
    const Point& to = reference.outline[head];
    EXPECT_LE(distanceOf(from), 0.5);
    EXPECT_LE(distanceOf(to), 0.5);
    length_m += std::hypot(to.x - from.x, to.y - from.y);
  }
  const double wall_m = static_cast<double>(grid.width) * grid.resolution_m /
    std::cos(GetParam().tilt_deg * std::numbers::pi / 180.0);
  EXPECT_NEAR(length_m, wall_m, 2.0 * grid.resolution_m);
}

INSTANTIATE_TEST_SUITE_P(Walls, GridOfSlantedWall,
  ::testing::ValuesIn(slanted_walls));

/** @brief Returns a grid from its rows, the first row first. A `#` stands for
 * an occupied cell, a `?` for an unknown one and any other sign for a free
 * one. */
OccupancyGrid gridOfRows(const std::vector<std::string>& rows)
{
  OccupancyGrid grid{rows.front().size(), rows.size(), 1.0, {0.0, 0.0, 0.0},
    {}};
  for (const std::string& row : rows)
  {
    std::ranges::transform(row, std::back_inserter(grid.cells), [](char sign)
      {
        const std::int8_t known = sign == '#' ? occupied_cell : free_cell;
        return sign == '?' ? unknown_cell : known;
      });
  }
  return grid;
}

/** @brief The line through a point with a slope against the rows of a grid. */
struct SlopedLine
{
  Point through;
  double slope;

  double rowAt(double column) const
  {
    return through.y + slope * (column - through.x);
  }

  /** @brief Returns the point of the line that is nearest to another point. */
  Point nearestTo(const Point& point) const
  {
    const double column = through.x + (point.x - through.x +
      slope * (point.y - through.y)) / (1.0 + slope * slope);
    return {column, rowAt(column)};
  }
};

/** @brief Returns the line with the least squares of the distances to some
 * points. */
SlopedLine fittedLine(const std::vector<Point>& points)
{
  Point mean{0.0, 0.0};
  for (const Point& point : points)
  {
    mean.x += point.x;
    mean.y += point.y;
  }
  mean.x /= static_cast<double>(points.size());
  mean.y /= static_cast<double>(points.size());
  double across = 0.0;
  double along = 0.0;
  for (const Point& point : points)
  {
    const double x = point.x - mean.x;
    const double y = point.y - mean.y;
    across += 2.0 * x * y;
    along += x * x - y * y;
  }
  return {mean, std::tan(0.5 * std::atan2(across, along))};
}

/**
 * @brief A long wall whose last cell lies one row aside is drawn along the line
 * with the least squares of the distances to the middles of its cells. The test
 * computes that line from the occupied cells.
 */
TEST(GridToReference, KeepsDirectionOfWallThatEndsAfterStep)
{
  const OccupancyGrid grid = gridOfRows({
    "####################",
    "...................#",
    "...................."});
  const double free_row = 1.5;
  const std::size_t ray_minus_y = 1;
  std::vector<Point> cells;
  for (std::size_t i = 0; i < grid.cells.size(); ++i)
  {
    if (grid.cells[i] == occupied_cell)
    {
      cells.push_back({static_cast<double>(i % grid.width) + 0.5,
        static_cast<double>(i / grid.width) + 0.5});
    }
  }
  const SlopedLine line = fittedLine(cells);
  const Reference reference = gridToReference(grid, occupied_from);
  std::vector<double> ranges(4);
  std::vector<double> known(4);

  for (std::size_t i = 0; i + 1 < grid.width; ++i)
  {
    const double column = static_cast<double>(i) + 0.5;
    castScan({column, free_row, 0.0}, reference, ranges, known);
    EXPECT_NEAR(free_row - ranges[ray_minus_y], line.rowAt(column), rounding_m)
      << "column " << i;
  }
}

/**
 * @brief A wall whose line misses its last cell ends in the cell before it, and
 * the outline goes on through the middle of the missed cell. The test computes
 * the lines of both walls from the middles of their cells.
 */
TEST(GridToReference, PassesThroughMiddleOfLastCellThatWallMisses)
{
  const OccupancyGrid grid = gridOfRows({
    "########",
    "....##..",
    "........"});
  const Point missed{4.5, 1.5};
  const SlopedLine wall = fittedLine({{0.5, 0.5}, {1.5, 0.5}, {2.5, 0.5},
    {3.5, 0.5}, {4.5, 0.5}, missed});
  const SlopedLine next_wall =
    fittedLine({{5.5, 1.5}, {5.5, 0.5}, {6.5, 0.5}, {7.5, 0.5}});
  const Polygon expected{missed, {5.0, next_wall.rowAt(5.0)},
    next_wall.nearestTo({8.0, 1.0}), {8.5, 1.0}, {8.5, 3.5}, {-0.5, 3.5},
    {-0.5, 1.0}, wall.nearestTo({0.0, 1.0}), {4.0, wall.rowAt(4.0)}};

  const Reference reference = gridToReference(grid, occupied_from);

  ASSERT_EQ(reference.outline.size(), expected.size());
  const auto start = std::ranges::find_if(reference.outline,
    [&](const Point& vertex)
    {
      return std::hypot(vertex.x - missed.x, vertex.y - missed.y) < rounding_m;
    });
  ASSERT_NE(start, reference.outline.end());
  for (std::size_t i = 0; i < expected.size(); ++i)
  {
    const Point& vertex = reference.outline[(i + static_cast<std::size_t>(
      start - reference.outline.begin())) % expected.size()];
    EXPECT_NEAR(vertex.x, expected[i].x, rounding_m) << "vertex " << i;
    EXPECT_NEAR(vertex.y, expected[i].y, rounding_m) << "vertex " << i;
  }
}

/** @brief The faces of a block run straight through the middles of its cells,
 * also where a slanted wall beside it leaves their ends room to move. The
 * middles of the free cells beside a face lie one cell from it. */
TEST(GridToReference, KeepsFacesOfBlockBesideSlantedWall)
{
  struct Face
  {
    std::string name;
    std::size_t ray;
    std::vector<Point> middles_beside;
  };
  const OccupancyGrid grid = gridOfRows({
    "############",
    "#####.###...",
    "###...###...",
    "###........."});
  const std::vector<Face> faces{{"right", 0, {{9.5, 1.5}, {9.5, 2.5}}},
    {"top", 1, {{6.5, 3.5}, {7.5, 3.5}, {8.5, 3.5}}},
    {"left", 2, {{5.5, 1.5}, {5.5, 2.5}}}};
  const Reference reference = gridToReference(grid, occupied_from);
  std::vector<double> ranges(4);
  std::vector<double> known(4);

  for (const Face& face : faces)
  {
    for (const Point& middle : face.middles_beside)
    {
      castScan({middle.x, middle.y, 0.0}, reference, ranges, known);
      EXPECT_NEAR(ranges[face.ray], 1.0, rounding_m) << face.name <<
        " face, column " << middle.x << " row " << middle.y;
    }
  }
}

/** @brief A slanted wall is drawn as one wall, also when the first cell beside
 * the lowest free row lies in the middle of the wall. */
TEST(GridToReference, DrawsOneWallWhereFirstCellIsInItsMiddle)
{
  const Reference reference = gridToReference(gridOfRows({
    "############",
    "########....",
    "####........",
    "............"}), occupied_from);

  EXPECT_EQ(reference.outline.size() - reference.gaps.size(), std::size_t{1});
}

/** @brief The number of a ray of a cast of four, which run along the rows and
 * the columns. */
class GridOfWallOfOneCell : public ::testing::TestWithParam<std::size_t>
{
};

/**
 * @brief A wall of one cell runs along the side that it shows, on each side of
 * a free block of 3 by 3 cells. A ray from the middle of the block is known
 * where it meets the line through the middle of that cell within the cell, and
 * unknown elsewhere.
 */
TEST_P(GridOfWallOfOneCell, RunsAlongSideOfCell)
{
  const std::size_t side = 5;
  const std::size_t ray_count = 360;
  const double wall_cells = 2.0;
  const double wall_bearing = rayBearing(GetParam(), 4, 0.0);
  OccupancyGrid grid{side, side, 0.05, {-3.0, 2.0, 0.7},
    std::vector<std::int8_t>(side * side, unknown_cell)};
  for (std::size_t i = 0; i < 9; ++i)
  {
    grid.cells[(i / 3 + 1) * side + i % 3 + 1] = free_cell;
  }
  const double middle = 0.5 * static_cast<double>(side);
  const double column = middle + wall_cells * std::cos(wall_bearing);
  const double row = middle + wall_cells * std::sin(wall_bearing);
  grid.cells[static_cast<std::size_t>(row) * side +
    static_cast<std::size_t>(column)] = occupied_cell;
  std::vector<double> ranges(ray_count);
  std::vector<double> known(ray_count);

  castScan(worldPose(grid, {middle, middle, 0.0}),
    gridToReference(grid, occupied_from), ranges, known);

  for (std::size_t ray = 0; ray < ray_count; ++ray)
  {
    const double angle =
      wrapAngle(rayBearing(ray, ray_count, 0.0) - wall_bearing);
    const bool meets_wall = std::cos(angle) > 0.0 &&
      wall_cells * std::abs(std::tan(angle)) < 0.5;
    EXPECT_EQ(known[ray], meets_wall ? 1.0 : 0.0) << "ray " << ray;
    if (meets_wall)
    {
      EXPECT_NEAR(ranges[ray],
        wall_cells * grid.resolution_m / std::cos(angle), rounding_m)
        << "ray " << ray;
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Sides, GridOfWallOfOneCell,
  ::testing::Range(std::size_t{0}, std::size_t{4}));

/** @brief The walls of a grid may lie up to half a cell from their drawn place,
 * and those of a polygon or of a scan lie where they are drawn. */
TEST(GridToReference, BoundsDepthByHalfCell)
{
  const OccupancyGrid grid = gridWithBlocks(furnished_room);
  const Reference ring = scanToReference(
    scanAt({2.6, 1.9, 0.4}, irregularRoom(), 360), {2.6, 1.9, 0.4}, {});

  EXPECT_DOUBLE_EQ(gridToReference(grid, occupied_from).depth_bound_m,
    0.5 * grid.resolution_m);
  EXPECT_EQ(Reference{irregularRoom()}.depth_bound_m, 0.0);
  EXPECT_EQ(ring.depth_bound_m, 0.0);
}

/** @brief A cell counts as occupied from the given occupancy on. */
TEST(GridToReference, TakesCellsFromThresholdOnAsOccupied)
{
  const Pose first_cell{0.5, 0.5, 0.0};
  const std::size_t ray_plus_x = 2;
  std::vector<double> ranges(4);
  std::vector<double> known(4);
  const auto rangeAlongRow = [&](std::int8_t second_cell)
  {
    const OccupancyGrid grid{5, 1, 1.0, {0.0, 0.0, 0.0},
      {free_cell, second_cell, second_cell, occupied_cell, occupied_cell}};
    castScan(first_cell, gridToReference(grid, occupied_from), ranges, known);
    return ranges[ray_plus_x];
  };

  EXPECT_DOUBLE_EQ(rangeAlongRow(occupied_from), 1.0);
  EXPECT_DOUBLE_EQ(rangeAlongRow(occupied_from - 1), 3.0);
}

/** @brief Returns a grid on which the cells with their middle in the irregular
 * room are free and the others are occupied. */
OccupancyGrid gridOfRoom(double resolution_m)
{
  const Reference room{irregularRoom()};
  const double margin_m = 0.5;
  const double side_m = 7.0;
  const std::size_t side = static_cast<std::size_t>(side_m / resolution_m);
  OccupancyGrid grid{side, side, resolution_m, {-margin_m, -margin_m, 0.0},
    {}};
  for (std::size_t i = 0; i < side * side; ++i)
  {
    const Pose middle = worldPose(grid, {static_cast<double>(i % side) + 0.5,
      static_cast<double>(i / side) + 0.5, 0.0});
    grid.cells.push_back(
      isInside(middle, room) ? free_cell : occupied_cell);
  }
  return grid;
}

/** @brief Returns small random grids of free, occupied and unknown cells. The
 * seed is one whose grids hold a wall that the fit to its cells would lead
 * past its first cell, and one that would end beside its last cell. */
std::vector<OccupancyGrid> randomGrids(std::size_t count)
{
  const std::size_t side = 9;
  std::mt19937_64 engine(557);
  std::discrete_distribution<std::size_t> kind{6.0, 2.0, 2.0};
  const std::vector<std::int8_t> occupancies{
    free_cell, occupied_cell, unknown_cell};
  std::vector<OccupancyGrid> grids(count,
    {side, side, 1.0, {0.0, 0.0, 0.0}, std::vector<std::int8_t>(side * side)});
  for (OccupancyGrid& grid : grids)
  {
    std::ranges::generate(grid.cells,
      [&] { return occupancies[kind(engine)]; });
  }
  return grids;
}

/** @brief Grids in which the fit to the cells of a part leads past an end cell
 * so far that an edge from there would run over the middle of a free cell. */
const std::vector<std::vector<std::string>> rows_with_missed_end_cells{
  {"?.?....",
    "##..???",
    "#..????",
    "#.?????"},
  {"??###########",
    ".#...........",
    "?..??????????",
    "..???????????"}};

/** @brief The column and the row of a cell. */
struct CellIndex
{
  double column;
  double row;
};

/** @brief The steps to the four cells beside a cell, in the order of the rays
 * of a cast of four. */
const std::vector<CellIndex> steps_beside{
  {-1.0, 0.0}, {0.0, -1.0}, {1.0, 0.0}, {0.0, 1.0}};

/** @brief Returns the free cells of the areas that border an occupied cell. */
std::vector<CellIndex> freeCellsOfAreasWithWall(const OccupancyGrid& grid)
{
  std::vector<bool> is_seen(grid.cells.size());
  std::vector<CellIndex> kept;
  for (std::size_t i = 0; i < grid.cells.size(); ++i)
  {
    bool has_wall = false;
    std::vector<CellIndex> area;
    const auto visit = [&](const CellIndex& cell)
    {
      const std::int8_t occupancy = cellAt(grid, cell.column, cell.row);
      has_wall |= occupancy == occupied_cell;
      if (occupancy != free_cell)
      {
        return;
      }
      const std::size_t index = static_cast<std::size_t>(cell.row) *
        grid.width + static_cast<std::size_t>(cell.column);
      if (!is_seen[index])
      {
        is_seen[index] = true;
        area.push_back(cell);
      }
    };
    if (grid.cells[i] == free_cell)
    {
      visit({static_cast<double>(i % grid.width),
        static_cast<double>(i / grid.width)});
    }
    for (std::size_t j = 0; j < area.size(); ++j)
    {
      const CellIndex cell = area[j];
      for (const CellIndex& step : steps_beside)
      {
        visit({cell.column + step.column, cell.row + step.row});
      }
    }
    if (has_wall)
    {
      kept.insert(kept.end(), area.begin(), area.end());
    }
  }
  return kept;
}

/**
 * @brief The middle of every free cell of an area with a wall lies inside the
 * reference, and no edge runs between the middles of two free cells that share
 * a side. The cells of the grid say which these are.
 */
TEST(GridToReference, KeepsMiddlesOfFreeCellsInsideAndJoined)
{
  std::vector<OccupancyGrid> grids = randomGrids(300);
  grids.push_back(gridWithBlocks(furnished_room));
  grids.push_back(gridOfRoom(0.05));
  std::ranges::transform(slanted_walls, std::back_inserter(grids),
    gridOfSlantedWall);
  std::ranges::transform(rows_with_missed_end_cells, std::back_inserter(grids),
    gridOfRows);
  std::vector<double> ranges(steps_beside.size());
  std::vector<double> known(steps_beside.size());
  for (std::size_t i = 0; i < grids.size(); ++i)
  {
    const OccupancyGrid& grid = grids[i];
    const Reference reference = gridToReference(grid, occupied_from);
    for (const CellIndex& cell : freeCellsOfAreasWithWall(grid))
    {
      SCOPED_TRACE(::testing::Message() << "grid " << i << " column " <<
        cell.column << " row " << cell.row);
      const auto isFree = [&](double column, double row)
      {
        return cellAt(grid, cell.column + column, cell.row + row) == free_cell;
      };
      const Pose middle =
        worldPose(grid, {cell.column + 0.5, cell.row + 0.5, 0.0});

      castScan(middle, reference, ranges, known);

      EXPECT_TRUE(isInside(middle, reference));
      for (std::size_t ray = 0; ray < steps_beside.size(); ++ray)
      {
        const CellIndex& step = steps_beside[ray];
        EXPECT_TRUE(!isFree(step.column, step.row) ||
          ranges[ray] > grid.resolution_m);
      }
    }
  }
}

/** @brief A scan of a room matches the grid of that room at the true pose, to
 * within the side of a cell. */
TEST(GridToReference, LetsScanOfRoomMatchItsGrid)
{
  const std::size_t ray_count = 360;
  const double resolution_m = 0.05;
  const double room_size_m = 5.0;
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.75, 1.75, 0.1};

  const Estimate estimate = JointEstimator({}, ray_count).match(
    scanAt(truth, irregularRoom(), ray_count),
    gridToReference(gridOfRoom(resolution_m), occupied_from), initial,
    std::nullopt, {}).value();

  EXPECT_LE(positionDifference(estimate.pose, truth), resolution_m);
  EXPECT_LE(headingDifference(estimate.pose, truth),
    resolution_m / room_size_m);
}

}  // namespace
}  // namespace chord_localisation::test
