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

#include "chord_localisation/occupancy_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace chord_localisation
{

namespace
{

/** @brief What a cell is to a ray. */
enum class Cell
{
  free,
  occupied,
  unknown
};

/** @brief A corner of a cell, counted in cells from the origin of the grid. */
struct Corner
{
  std::size_t column;
  std::size_t row;
};

/** @brief The directions along the sides of the cells, counter-clockwise. */
constexpr std::size_t direction_count = 4;
/** @brief The step along each direction, in cells. */
constexpr std::array<int, direction_count> column_steps{1, 0, -1, 0};
constexpr std::array<int, direction_count> row_steps{0, 1, 0, -1};

/** @brief A turn to the right, as steps through the directions. */
constexpr std::size_t right_turn = direction_count - 1;
/** @brief The turns that a boundary may take at a corner, as steps through the
 * directions, the one to the left first. */
constexpr std::array<std::size_t, 3> turns{1, 0, right_turn};

/** @brief Half the side of a cell, in cells. */
constexpr double half_cell = 0.5;
/** @brief What rounding may add to an offset, in cells. A line that only
 * touches a cell does not count as crossing it. */
constexpr double rounding_cells = 1e-9;

/** @brief How much rounding may change the sum of the squared distances of
 * points to a line, as a share of that of their distances to the origin. */
constexpr double rounding_share = 1e-14;

/** @brief One side of a cell on a boundary, with a free cell to its left and
 * the cell that blocks a ray to its right. Points are in cells. */
struct Side
{
  Corner start;
  std::size_t direction;
  /** @brief What the cell to the right is. */
  Cell kind;
  Point free_middle;
  Point blocked_middle;
  /** @brief The middle of the cell that touches the free cells at the start of
   * the side only, where the boundary turns left around a cell of the same
   * kind. */
  std::optional<Point> corner_middle{};
};

/** @brief The points whose product with the normal is the offset. The normal
 * has the length 1. */
struct Line
{
  Point normal;
  double offset;
};

/**
 * @brief The lines that cross every blocked cell and no free cell of a part of
 * a boundary, and that run with the free cells to their left.
 *
 * @details A line is a normal `n` with `|n.x| + |n.y| = 1` and an offset `c`.
 * It crosses the cell with the middle `m` when `|n * m - c| < 1 / 2`. Within
 * one quadrant of the normal, both are linear in the share of y in the normal
 * and in `c`. So the lines of a quadrant are a convex polygon in these two, and
 * each cell cuts it.
 */
class CrossingLines
{
  public:

  /** @brief Starts with every line that crosses a cell. */
  explicit CrossingLines(const Point& middle);

  /** @brief Keeps the lines that cross a cell. */
  void cross(const Point& middle);

  /** @brief Keeps the lines with a whole cell to their left. */
  void leaveOut(const Point& middle);

  /** @brief Returns whether no line is left. */
  bool isEmpty() const;

  /** @brief Returns the line in the middle of those that are left. At least one
   * is left. */
  Line middle() const;

  private:

  /** @brief Keeps the lines for which `sign * (n * p - c)` is at most a
   * limit. */
  void cut(const Point& p, double sign, double limit);

  Point origin_;
  /** @brief For each quadrant of the normal the corners of its polygon, with
   * the share of y as x and the offset from the origin as y. */
  std::array<Polygon, direction_count> quadrants_;
  Polygon cut_;
};

/** @brief The sums that give the line with the least squares of the distances
 * to a set of points. */
class LineFit
{
  public:

  explicit LineFit(const Point& origin)
  : origin_(origin)
  {
  }

  void add(const Point& point);

  /** @brief Returns the fit to the points that this one has and an earlier
   * state of it had not, with another origin. */
  LineFit since(const LineFit& earlier, const Point& origin) const;

  /** @brief Returns the line, with its normal to the left of a direction. The
   * line runs along that direction when all points fall together. */
  Line line(const Point& travel) const;

  /** @brief Returns the sum of the squared distances to the line. */
  double squares() const;

  /** @brief Returns by how much rounding may change that sum, or the one of
   * fewer of these points. */
  double rounding() const;

  private:

  Point origin_;
  double count_{0.0};
  Point sum_{0.0, 0.0};
  double xx_{0.0};
  double xy_{0.0};
  double yy_{0.0};
};

/** @brief The fits to the cells of all runs of a boundary, from sums over the
 * boundary that are taken once. */
class RunFits
{
  public:

  explicit RunFits(std::span<const Side> sides);

  /** @brief Returns the fit to the cells of the run from one side up to
   * another. */
  LineFit of(std::size_t first, std::size_t end) const;

  private:

  std::span<const Side> sides_;
  /** @brief For each side the fit to all cells before its own. */
  std::vector<LineFit> before_;
  /** @brief For each side the fit to all cells of the sides before it and to
   * the one at its corner. */
  std::vector<LineFit> up_to_;
};

/** @brief A straight part of a boundary. */
struct Run
{
  /** @brief The first side after the run. */
  std::size_t end;
  Line line;
  /** @brief The middles of its blocked cells from the first one up to the first
   * that the line crosses, in which the line starts. */
  std::vector<Point> head;
  /** @brief Those from the last one that the line crosses, in which the line
   * ends, up to the last one. */
  std::vector<Point> tail;
};

/** @brief Follows the boundaries of the free cells of a grid. */
class BoundaryTracer
{
  public:

  BoundaryTracer(const OccupancyGrid& grid, std::int8_t occupied_from);

  /** @brief Returns every boundary as one ring. */
  Reference trace();

  private:

  /** @brief Makes the free areas that no occupied cell borders unknown. No ray
   * from such an area meets a wall. The middle of such a cell can still lie
   * inside the ring of another area, because that ring runs through the middles
   * of the unknown cells. */
  void leaveOutAreasWithoutWall();

  /** @brief Returns what the cell to the right of a corner and a direction is,
   * and with a turn of 1 what the cell to the left is. */
  Cell cellBeside(const Corner& corner, std::size_t direction,
    std::size_t turn) const;

  /** @brief Returns whether a boundary runs from a corner in a direction. */
  bool isBoundary(const Corner& corner, std::size_t direction) const;

  /** @brief Follows one boundary round and returns its sides. */
  std::vector<Side> traceSides(const Corner& first,
    std::size_t first_direction);

  /** @brief Adds the ring of a boundary with a vertex at each of its corners,
   * on the sides of the cells. */
  void addSides(std::span<const Side> sides);

  /** @brief Adds the ring of a boundary with as few straight walls as fit its
   * cells. */
  void addWalls(std::vector<Side> sides);

  /** @brief Starts another ring at the next vertex. */
  void startRing();

  /** @brief Adds a vertex, given in cells, at the end of an edge beside cells
   * of a kind. */
  void addVertex(const Point& vertex, Cell kind);

  std::size_t indexOf(const Corner& corner, std::size_t direction) const
  {
    return (corner.row * (grid_.width + 1) + corner.column) *
      direction_count + direction;
  }

  const OccupancyGrid& grid_;
  std::vector<Cell> cells_;
  std::vector<bool> is_traced_;
  Reference reference_;
};

CrossingLines::CrossingLines(const Point& middle)
: origin_(middle)
{
  const double most = half_cell - rounding_cells;
  quadrants_.fill({{0.0, -most}, {1.0, -most}, {1.0, most}, {0.0, most}});
}

void CrossingLines::cross(const Point& middle)
{
  cut(middle, 1.0, half_cell);
  cut(middle, -1.0, half_cell);
}

void CrossingLines::leaveOut(const Point& middle)
{
  cut(middle, -1.0, -half_cell);
}

bool CrossingLines::isEmpty() const
{
  return std::ranges::all_of(quadrants_, &Polygon::empty);
}

/** @details The mean of the corners of a convex polygon lies in it. The
 * quadrants follow one another counter-clockwise. */
Line CrossingLines::middle() const
{
  const std::size_t i = static_cast<std::size_t>(
    std::ranges::find_if_not(quadrants_, &Polygon::empty) -
    quadrants_.begin());
  const Polygon& lines = quadrants_[i];
  Point sum{0.0, 0.0};
  for (const Point& corner : lines)
  {
    sum.x += corner.x;
    sum.y += corner.y;
  }
  const double count = static_cast<double>(lines.size());
  const double x = (i == 0 || i == 3 ? 1.0 : -1.0) * (1.0 - sum.x / count);
  const double y = (i < 2 ? 1.0 : -1.0) * sum.x / count;
  const double length = std::hypot(x, y);
  return {{x / length, y / length},
    (sum.y / count + x * origin_.x + y * origin_.y) / length};
}

/** @brief Returns whether two corners of a polygon of lines are the same, apart
 * from what rounding may add. */
bool fallTogether(const Point& a, const Point& b)
{
  return std::abs(a.x - b.x) <= rounding_cells &&
    std::abs(a.y - b.y) <= rounding_cells;
}

/** @details This is the clipping of a convex polygon by a half-plane. The
 * quadrants follow one another counter-clockwise. The cells of a straight wall
 * all cut off a corner at nearly the same point. Only one corner stays there,
 * so a long wall does not collect one for each of its cells. */
void CrossingLines::cut(const Point& p, double sign, double limit)
{
  for (std::size_t i = 0; i < quadrants_.size(); ++i)
  {
    Polygon& lines = quadrants_[i];
    if (lines.empty())
    {
      continue;
    }
    const double x = (i == 0 || i == 3 ? sign : -sign) * (p.x - origin_.x);
    const double y = (i < 2 ? sign : -sign) * (p.y - origin_.y);
    const auto excess = [&](const Point& line)
    {
      return (1.0 - line.x) * x + line.x * y - sign * line.y - limit +
        rounding_cells;
    };
    cut_.clear();
    const auto addCorner = [&](const Point& corner)
    {
      if (cut_.empty() || !fallTogether(cut_.back(), corner))
      {
        cut_.push_back(corner);
      }
    };
    for (std::size_t head = 0; head < lines.size(); ++head)
    {
      const Point& a = lines[head > 0 ? head - 1 : lines.size() - 1];
      const Point& b = lines[head];
      const double at_a = excess(a);
      const double at_b = excess(b);
      if ((at_a < 0.0) != (at_b < 0.0))
      {
        const double share = at_a / (at_a - at_b);
        addCorner({a.x + share * (b.x - a.x), a.y + share * (b.y - a.y)});
      }
      if (at_b < 0.0)
      {
        addCorner(b);
      }
    }
    while (cut_.size() > 1 && fallTogether(cut_.back(), cut_.front()))
    {
      cut_.pop_back();
    }
    lines.swap(cut_);
  }
}

void LineFit::add(const Point& point)
{
  const double x = point.x - origin_.x;
  const double y = point.y - origin_.y;
  count_ += 1.0;
  sum_.x += x;
  sum_.y += y;
  xx_ += x * x;
  xy_ += x * y;
  yy_ += y * y;
}

/** @details The points are middles of cells, which lie whole cells apart. So
 * all sums are whole numbers, and the result is the same to the last bit as
 * that of adding these points alone. */
LineFit LineFit::since(const LineFit& earlier, const Point& origin) const
{
  const double x = origin.x - origin_.x;
  const double y = origin.y - origin_.y;
  const Point sum{sum_.x - earlier.sum_.x, sum_.y - earlier.sum_.y};
  LineFit fit(origin);
  fit.count_ = count_ - earlier.count_;
  fit.sum_ = {sum.x - fit.count_ * x, sum.y - fit.count_ * y};
  fit.xx_ = xx_ - earlier.xx_ - x * (sum.x + fit.sum_.x);
  fit.xy_ = xy_ - earlier.xy_ - x * sum.y - y * fit.sum_.x;
  fit.yy_ = yy_ - earlier.yy_ - y * (sum.y + fit.sum_.y);
  return fit;
}

Line LineFit::line(const Point& travel) const
{
  const Point mean{sum_.x / count_, sum_.y / count_};
  const double across = 2.0 * (xy_ - mean.x * sum_.y);
  const double along = xx_ - mean.x * sum_.x - yy_ + mean.y * sum_.y;
  const bool has_direction = across != 0.0 || along != 0.0;
  const double angle = has_direction ? 0.5 * std::atan2(across, along) :
    std::atan2(travel.y, travel.x);
  const double x = -std::sin(angle);
  const double y = std::cos(angle);
  const double side = y * travel.x < x * travel.y ? -1.0 : 1.0;
  const Point normal{side * x, side * y};
  return {normal, normal.x * (origin_.x + mean.x) +
    normal.y * (origin_.y + mean.y)};
}

/** @details It is the smaller eigenvalue of the scatter of the points. */
double LineFit::squares() const
{
  const double xx = xx_ - sum_.x * sum_.x / count_;
  const double xy = xy_ - sum_.x * sum_.y / count_;
  const double yy = yy_ - sum_.y * sum_.y / count_;
  return 0.5 * (xx + yy) - std::hypot(0.5 * (xx - yy), xy);
}

double LineFit::rounding() const
{
  return rounding_share * (xx_ + yy_);
}

/** @details A cell with several sides counts once. The cell at the corner at
 * either end belongs to the run too, because both walls that meet there cross
 * it. */
RunFits::RunFits(std::span<const Side> sides)
: sides_(sides)
{
  LineFit fit(sides.front().blocked_middle);
  LineFit before_cell = fit;
  for (std::size_t i = 0; i <= sides.size(); ++i)
  {
    const Side& side = sides[i % sides.size()];
    const bool is_same_cell = i > 0 && side.direction ==
      (sides[i - 1].direction + right_turn) % direction_count;
    before_.push_back(is_same_cell ? before_cell : fit);
    if (side.corner_middle)
    {
      fit.add(*side.corner_middle);
    }
    up_to_.push_back(fit);
    if (!is_same_cell)
    {
      before_cell = fit;
      fit.add(side.blocked_middle);
    }
  }
}

LineFit RunFits::of(std::size_t first, std::size_t end) const
{
  return up_to_[end].since(before_[first], sides_[first].blocked_middle);
}

/**
 * @brief Goes along a boundary from a side as far as one line crosses all its
 * cells, and calls a function after every side with the number of the next
 * side and the lines that cross the cells so far.
 *
 * @details The cell at the corner at either end belongs to the run too, because
 * both walls that meet there cross it.
 */
template <typename Visit>
void followRun(std::span<const Side> sides, std::size_t first, Visit visit)
{
  const Side& start = sides[first];
  CrossingLines lines(start.blocked_middle);
  if (start.corner_middle)
  {
    lines.cross(*start.corner_middle);
  }
  for (std::size_t next = first + 1; next <= sides.size(); ++next)
  {
    const Side& side = sides[next - 1];
    const Side& after = sides[next % sides.size()];
    lines.leaveOut(side.free_middle);
    if (after.corner_middle)
    {
      lines.cross(*after.corner_middle);
    }
    if (lines.isEmpty())
    {
      return;
    }
    visit(next, lines);
    if (after.kind != start.kind)
    {
      return;
    }
    lines.cross(after.blocked_middle);
  }
}

/** @brief Returns the farthest end of a run from a side. */
std::size_t reachOf(std::span<const Side> sides, std::size_t first)
{
  std::size_t reach = first;
  followRun(sides, first, [&](std::size_t next, const CrossingLines&)
    { reach = next; });
  return reach;
}

/** @brief Returns the first side, from a given one on, from which a run can go
 * as far as an end. It goes back along the boundary from that end. */
std::size_t firstStartOf(std::span<const Side> sides, std::size_t first,
  std::size_t end)
{
  const Side& last = sides[end - 1];
  CrossingLines lines(last.blocked_middle);
  if (sides[end % sides.size()].corner_middle)
  {
    lines.cross(*sides[end % sides.size()].corner_middle);
  }
  std::size_t start = end;
  while (start > first && sides[start - 1].kind == last.kind)
  {
    const Side& side = sides[start - 1];
    lines.cross(side.blocked_middle);
    lines.leaveOut(side.free_middle);
    if (side.corner_middle)
    {
      lines.cross(*side.corner_middle);
    }
    if (lines.isEmpty())
    {
      break;
    }
    --start;
  }
  return start;
}

/** @brief Returns whether two cells with these middles are the same. */
bool isSameCell(const Point& a, const Point& b)
{
  return a.x == b.x && a.y == b.y;
}

/** @brief Keeps one of each group of cells that are the same and follow one
 * another. */
void dropRepeated(std::vector<Point>& cells)
{
  const auto repeated = std::ranges::unique(cells, isSameCell);
  cells.erase(repeated.begin(), repeated.end());
}

/** @brief Returns the run from one side up to another along a line that crosses
 * at least one of its cells. */
Run runAlong(const Line& line, std::span<const Side> sides, std::size_t first,
  std::size_t end)
{
  std::vector<Point> cells{
    sides[first].corner_middle.value_or(sides[first].blocked_middle)};
  for (const Side& side : sides.subspan(first, end - first))
  {
    cells.push_back(side.blocked_middle);
  }
  cells.push_back(
    sides[end % sides.size()].corner_middle.value_or(cells.back()));
  dropRepeated(cells);

  const auto isCrossed = [&](const Point& middle)
  {
    return std::abs(line.normal.x * middle.x + line.normal.y * middle.y -
      line.offset) < half_cell * (std::abs(line.normal.x) +
      std::abs(line.normal.y));
  };
  const auto start = std::ranges::find_if(cells, isCrossed);
  const auto stop = std::find_if(cells.rbegin(), cells.rend(), isCrossed);
  return {end, line, {cells.begin(), start + 1},
    {stop.base() - 1, cells.end()}};
}

/** @brief Returns whether the line of the run from a side keeps to its cells
 * between the two in which it starts and ends. It passes each of these with the
 * middle of the free cell to its left, and the middle of the cell behind to its
 * right. */
bool keepsToCells(const Run& run, std::span<const Side> sides,
  std::size_t first)
{
  const Point& normal = run.line.normal;
  const auto offsetOf = [&](const Point& middle)
  {
    return normal.x * middle.x + normal.y * middle.y - run.line.offset;
  };
  return std::ranges::all_of(sides.subspan(first, run.end - first),
    [&](const Side& side)
    {
      const auto isCellOfSide = [&](const Point& middle)
      {
        return isSameCell(middle, side.blocked_middle);
      };
      return std::ranges::any_of(run.head, isCellOfSide) ||
        std::ranges::any_of(run.tail, isCellOfSide) ||
        (offsetOf(side.free_middle) > 0.0 && offsetOf(side.blocked_middle) <
          std::max(std::abs(normal.x), std::abs(normal.y)));
    });
}

/** @brief Returns the run from one side up to another. Its line is the one with
 * the least squares when that keeps to the cells, and otherwise the middle one
 * of those that cross all its cells. */
Run fitRun(std::span<const Side> sides, const RunFits& fits, std::size_t first,
  std::size_t end)
{
  const Corner& from = sides[first].start;
  const Corner& to = sides[end % sides.size()].start;
  const Point travel{
    static_cast<double>(to.column) - static_cast<double>(from.column),
    static_cast<double>(to.row) - static_cast<double>(from.row)};
  Run run = runAlong(fits.of(first, end).line(travel), sides, first, end);
  if (!keepsToCells(run, sides, first))
  {
    followRun(sides, first, [&](std::size_t next, const CrossingLines& lines)
      {
        if (next == end)
        {
          run = runAlong(lines.middle(), sides, first, end);
        }
      });
  }
  return run;
}

/**
 * @brief Splits the sides of a boundary into as few straight runs as possible,
 * and returns the run that starts at each side where one does.
 *
 * @details Going as far as possible each time gives the least number of runs
 * and the last side at which each may start. Of all such splits it returns the
 * one whose lines lie closest to the cells, by the sum of the squares. It finds
 * that from the last run back to the first.
 *
 * Two facts keep the time in line with the length of the boundary. A run that
 * starts earlier reaches no farther. So one search back from an end finds all
 * sides from which a run reaches it. And a run that ends later has no smaller
 * sum of squares. So an end is passed over when the sum of the runs after it
 * and of a run to an end before it is already more than the least one found.
 */
std::vector<Run> splitIntoRuns(std::span<const Side> sides)
{
  struct Start
  {
    std::size_t side;
    double squares;
    std::size_t end;
  };
  std::vector<std::size_t> last_starts{0};
  while (last_starts.back() < sides.size())
  {
    last_starts.push_back(reachOf(sides, last_starts.back()));
  }

  const RunFits fits(sides);
  const std::size_t run_count = last_starts.size() - 1;
  std::vector<std::vector<Start>> starts(run_count + 1);
  starts.back().push_back({sides.size(), 0.0, sides.size()});
  for (std::size_t i = run_count; i-- > 0;)
  {
    const std::vector<Start>& ends = starts[i + 1];
    const std::size_t first = i > 0 ? last_starts[i - 1] + 1 : 0;
    std::size_t reach = last_starts[i + 1];
    std::size_t first_start = firstStartOf(sides, first, reach);
    std::size_t likely_end = reach;
    for (std::size_t side = last_starts[i] + 1; side-- > first;)
    {
      if (side < first_start)
      {
        reach = reachOf(sides, side);
        if (reach < ends.back().side)
        {
          break;
        }
        first_start = firstStartOf(sides, first, reach);
      }
      const auto squaresOfRest = [&](std::size_t end)
      {
        return ends[ends.front().side - end].squares;
      };
      likely_end = std::min(likely_end, reach);
      Start start{side, squaresOfRest(likely_end) +
        fits.of(side, likely_end).squares(), likely_end};
      const double rounding = fits.of(side, reach).rounding();
      double least_own = -rounding;
      for (std::size_t end = ends.back().side; end <= reach; ++end)
      {
        if (squaresOfRest(end) + least_own > start.squares)
        {
          continue;
        }
        const double own = fits.of(side, end).squares();
        const double squares = squaresOfRest(end) + own;
        if (std::pair(squares, end) < std::pair(start.squares, start.end))
        {
          start.squares = squares;
          start.end = end;
        }
        least_own = own - rounding;
      }
      likely_end = start.end;
      starts[i].push_back(start);
    }
  }

  std::vector<Run> runs;
  std::size_t side = 0;
  for (std::size_t i = 0; i < run_count; ++i)
  {
    const std::size_t end = starts[i][starts[i].front().side - side].end;
    runs.push_back(fitRun(sides, fits, side, end));
    side = end;
  }
  return runs;
}

/** @brief Returns whether a point lies in the cell with a middle. */
bool isInCell(const Point& point, const Point& middle)
{
  return std::abs(point.x - middle.x) <= half_cell + rounding_cells &&
    std::abs(point.y - middle.y) <= half_cell + rounding_cells;
}

/** @brief Returns the point of a line within a cell that is nearest to a point.
 * The line crosses the cell and has a normal of length 1. */
Point nearestInCell(const Line& line, const Point& middle, const Point& point)
{
  const double distance =
    line.normal.x * point.x + line.normal.y * point.y - line.offset;
  const Point foot{point.x - distance * line.normal.x,
    point.y - distance * line.normal.y};
  const Point along{line.normal.y, -line.normal.x};
  double first = -std::numeric_limits<double>::infinity();
  double last = std::numeric_limits<double>::infinity();
  const auto clip = [&](double to_middle, double step)
  {
    if (step != 0.0)
    {
      const double reach = half_cell / std::abs(step);
      first = std::max(first, to_middle / step - reach);
      last = std::min(last, to_middle / step + reach);
    }
  };
  clip(middle.x - foot.x, along.x);
  clip(middle.y - foot.y, along.y);
  const double shift = std::max(first, std::min(last, 0.0));
  return {foot.x + shift * along.x, foot.y + shift * along.y};
}

/** @brief Returns the point where two lines cross. That of parallel lines is
 * infinite or not a number. */
Point crossingOf(const Line& a, const Line& b)
{
  const double determinant =
    a.normal.x * b.normal.y - a.normal.y * b.normal.x;
  return {(a.offset * b.normal.y - b.offset * a.normal.y) / determinant,
    (b.offset * a.normal.x - a.offset * b.normal.x) / determinant};
}

BoundaryTracer::BoundaryTracer(const OccupancyGrid& grid,
  std::int8_t occupied_from)
: grid_(grid),
  cells_(grid.cells.size()),
  is_traced_((grid.width + 1) * (grid.height + 1) * direction_count)
{
  std::ranges::transform(grid.cells, cells_.begin(),
    [occupied_from](std::int8_t occupancy)
    {
      const Cell known =
        occupancy < occupied_from ? Cell::free : Cell::occupied;
      return occupancy < 0 ? Cell::unknown : known;
    });
  leaveOutAreasWithoutWall();
}

void BoundaryTracer::leaveOutAreasWithoutWall()
{
  std::vector<bool> is_seen(cells_.size());
  std::vector<std::size_t> area;
  for (std::size_t first = 0; first < cells_.size(); ++first)
  {
    if (is_seen[first] || cells_[first] != Cell::free)
    {
      continue;
    }
    bool has_wall = false;
    const auto visit = [&](std::size_t cell)
    {
      has_wall |= cells_[cell] == Cell::occupied;
      if (!is_seen[cell] && cells_[cell] == Cell::free)
      {
        is_seen[cell] = true;
        area.push_back(cell);
      }
    };
    area.clear();
    visit(first);
    for (std::size_t i = 0; i < area.size(); ++i)
    {
      const std::size_t cell = area[i];
      const std::size_t column = cell % grid_.width;
      if (column > 0)
      {
        visit(cell - 1);
      }
      if (column + 1 < grid_.width)
      {
        visit(cell + 1);
      }
      if (cell >= grid_.width)
      {
        visit(cell - grid_.width);
      }
      if (cell + grid_.width < cells_.size())
      {
        visit(cell + grid_.width);
      }
    }
    if (!has_wall)
    {
      std::ranges::for_each(area,
        [this](std::size_t cell) { cells_[cell] = Cell::unknown; });
    }
  }
}

/** @details A boundary of four sides that turns right goes around a single
 * cell, which would shrink to a point. */
Reference BoundaryTracer::trace()
{
  for (Corner corner{0, 0}; corner.row <= grid_.height; ++corner.row)
  {
    for (corner.column = 0; corner.column <= grid_.width; ++corner.column)
    {
      for (std::size_t i = 0; i < direction_count; ++i)
      {
        if (!isBoundary(corner, i) || is_traced_[indexOf(corner, i)])
        {
          continue;
        }
        std::vector<Side> sides = traceSides(corner, i);
        const bool is_single_cell = sides.size() == direction_count &&
          sides[1].direction == (i + right_turn) % direction_count;
        startRing();
        if (is_single_cell)
        {
          addSides(sides);
        }
        else
        {
          addWalls(std::move(sides));
        }
      }
    }
  }
  reference_.depth_bound_m = half_cell * grid_.resolution_m;
  return std::move(reference_);
}

/** @details The four cells around a corner follow one another
 * counter-clockwise. The one between directions d - 1 and d lies to the right
 * of direction d. A cell beyond the end of the grid is unknown. */
Cell BoundaryTracer::cellBeside(const Corner& corner, std::size_t direction,
  std::size_t turn) const
{
  const std::size_t quarter = (direction + turn) % direction_count;
  const bool is_left = quarter == 2 || quarter == 3;
  const bool is_below = quarter == 0 || quarter == 3;
  if ((is_left && corner.column == 0) || (is_below && corner.row == 0))
  {
    return Cell::unknown;
  }
  const std::size_t column = corner.column - (is_left ? 1 : 0);
  const std::size_t row = corner.row - (is_below ? 1 : 0);
  if (column == grid_.width || row == grid_.height)
  {
    return Cell::unknown;
  }
  return cells_[row * grid_.width + column];
}

bool BoundaryTracer::isBoundary(const Corner& corner,
  std::size_t direction) const
{
  return cellBeside(corner, direction, 1) == Cell::free &&
    cellBeside(corner, direction, 0) != Cell::free;
}

/**
 * @details Where two boundaries touch at a corner, it turns left and so stays
 * beside the same free cell. The two occupied cells that touch there then
 * belong to one wall.
 */
std::vector<Side> BoundaryTracer::traceSides(const Corner& first,
  std::size_t first_direction)
{
  std::vector<Side> sides;
  Corner corner = first;
  std::size_t direction = first_direction;
  while (!is_traced_[indexOf(corner, direction)])
  {
    is_traced_[indexOf(corner, direction)] = true;
    const Point along{half_cell * column_steps[direction],
      half_cell * row_steps[direction]};
    const Point middle{static_cast<double>(corner.column) + along.x,
      static_cast<double>(corner.row) + along.y};
    sides.push_back({corner, direction, cellBeside(corner, direction, 0),
      {middle.x - along.y, middle.y + along.x},
      {middle.x + along.y, middle.y - along.x}});

    corner.column += column_steps[direction];
    corner.row += row_steps[direction];
    direction = (direction + *std::ranges::find_if(turns,
      [&](std::size_t turn)
      {
        return isBoundary(corner, (direction + turn) % direction_count);
      })) % direction_count;
  }

  for (std::size_t i = 0; i < sides.size(); ++i)
  {
    const Side& before = sides[i > 0 ? i - 1 : sides.size() - 1];
    Side& side = sides[i];
    if (side.direction == (before.direction + 1) % direction_count &&
      side.kind == before.kind &&
      side.kind == cellBeside(side.start, before.direction, 0))
    {
      side.corner_middle = {
        before.blocked_middle.x + column_steps[before.direction],
        before.blocked_middle.y + row_steps[before.direction]};
    }
  }
  return sides;
}

void BoundaryTracer::startRing()
{
  if (!reference_.outline.empty())
  {
    reference_.ring_starts.push_back(reference_.outline.size());
  }
}

void BoundaryTracer::addVertex(const Point& vertex, Cell kind)
{
  if (kind == Cell::unknown)
  {
    reference_.gaps.push_back(reference_.outline.size());
  }
  const Pose& origin = grid_.origin;
  const double along = grid_.resolution_m * vertex.x;
  const double across = grid_.resolution_m * vertex.y;
  const double cosine = std::cos(origin.heading);
  const double sine = std::sin(origin.heading);
  reference_.outline.push_back({origin.x + cosine * along - sine * across,
    origin.y + sine * along + cosine * across});
}

void BoundaryTracer::addSides(std::span<const Side> sides)
{
  Cell before = sides.back().kind;
  for (const Side& side : sides)
  {
    addVertex({static_cast<double>(side.start.column),
      static_cast<double>(side.start.row)}, before);
    before = side.kind;
  }
}

/**
 * @details The first side of a boundary may lie in the middle of a wall. So the
 * boundary is split once from there, and then again from the end of the first
 * run, which lies at a corner. That end depends on the first side. So the
 * outline of a map can change slightly when the map is turned or mirrored.
 *
 * The outline keeps one rule. The middle of every free cell lies inside, and no
 * edge passes between the middles of two free cells that share a side.
 *
 * So every vertex lies in a blocked cell. Two parts of one kind meet where
 * their lines cross when both lines cross their end cell there and the point is
 * in one of the two. Otherwise each part ends in the last cell that its line
 * crosses, at the point nearest to the corner of the cells, and each cell
 * between these two gets a vertex at its middle. A straight edge between two
 * cells that follow one another at a turn to the left can at most touch the
 * middle of the free cell inside the turn.
 */
void BoundaryTracer::addWalls(std::vector<Side> sides)
{
  const std::size_t first_end = splitIntoRuns(sides).front().end;
  std::ranges::rotate(sides,
    sides.begin() + static_cast<std::ptrdiff_t>(first_end % sides.size()));
  const std::vector<Run> runs = splitIntoRuns(sides);

  for (std::size_t i = 0; i < runs.size(); ++i)
  {
    const Run& before = runs[i > 0 ? i - 1 : runs.size() - 1];
    const Run& run = runs[i];
    const Cell last_kind = sides[before.end - 1].kind;
    const Side& side = sides[before.end % sides.size()];
    const Point corner{static_cast<double>(side.start.column),
      static_cast<double>(side.start.row)};
    const bool is_same_kind = last_kind == side.kind;
    const Point& last_middle = before.tail.back();
    const Point& next_middle = run.head.front();
    const Point crossing = crossingOf(before.line, run.line);
    if (is_same_kind && before.tail.size() == 1 && run.head.size() == 1 &&
      (isInCell(crossing, last_middle) || isInCell(crossing, next_middle)))
    {
      addVertex(crossing, last_kind);
      continue;
    }

    const Point target = is_same_kind ?
      Point{0.5 * (last_middle.x + next_middle.x),
        0.5 * (last_middle.y + next_middle.y)} : corner;
    std::vector<Point> cells = before.tail;
    cells.insert(cells.end(), run.head.begin(), run.head.end());
    dropRepeated(cells);
    const auto kindBefore = [&](std::size_t cell)
    {
      const Cell own = cell < before.tail.size() ? last_kind : side.kind;
      return is_same_kind || cell != before.tail.size() ? own : Cell::unknown;
    };
    addVertex(nearestInCell(before.line, cells.front(), target), last_kind);
    for (std::size_t cell = 1; cell + 1 < cells.size(); ++cell)
    {
      addVertex(cells[cell], kindBefore(cell));
    }
    addVertex(nearestInCell(run.line, cells.back(), target),
      kindBefore(cells.size() - 1));
  }
}

}  // namespace

Reference gridToReference(const OccupancyGrid& grid,
  std::int8_t occupied_from)
{
  return BoundaryTracer(grid, occupied_from).trace();
}

}  // namespace chord_localisation
