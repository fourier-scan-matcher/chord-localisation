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

#ifndef CHORD_LOCALISATION_OCCUPANCY_GRID_HPP
#define CHORD_LOCALISATION_OCCUPANCY_GRID_HPP

#include <cstddef>
#include <cstdint>
#include <vector>

#include "chord_localisation/geometry.hpp"

namespace chord_localisation
{

/** @brief A map of square cells, laid out as ROS lays out its occupancy
 * grids. */
struct OccupancyGrid
{
  std::size_t width;
  std::size_t height;
  /** @brief The side of a cell, in metres. */
  double resolution_m;
  /** @brief The outer corner of the first cell, with the heading of a row. */
  Pose origin;
  /** @brief The occupancy of each cell in percent, row by row. A negative
   * value stands for a cell of which nothing is known. */
  std::vector<std::int8_t> cells;
};

/**
 * @brief Returns the boundary of the free cells of a grid as the reference of
 * a scan.
 *
 * The boundary is drawn with as few straight parts as fit its cells, at any
 * angle to the rows. Each part runs along the line that lies closest to the
 * middles of the cells that block a ray there. When that line passes the middle
 * of a free cell or of a cell behind the wall, the part runs along the middle
 * one of the lines that cross all its cells. A part beside occupied cells is a
 * wall. A part beside unknown cells or beside the end of the grid is a gap. A
 * single cell with free cells all around it, also at its corners, keeps its
 * four sides.
 *
 * A free area that no occupied cell borders is left out, because no ray from
 * there meets a wall. The middle of every other free cell lies inside, and no
 * edge passes between the middles of two such cells that share a side.
 *
 * The grid does not say where in a cell the surface of a wall lies. So the
 * reference allows a depth of up to half a cell.
 *
 * @param[in] grid The grid.
 * @param[in] occupied_from The least occupancy of an occupied cell, in percent.
 */
Reference gridToReference(const OccupancyGrid& grid,
  std::int8_t occupied_from);

}  // namespace chord_localisation

#endif  // CHORD_LOCALISATION_OCCUPANCY_GRID_HPP
