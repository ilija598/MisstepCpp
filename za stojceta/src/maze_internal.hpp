#pragma once

#include "maze.hpp"

#include <array>
#include <cstddef>
#include <vector>

// Shared graph helpers used by the production generator and validation.
// Direction order is part of seeded generation behavior.
namespace maze_internal {
struct Direction { int x; int y; };
inline constexpr std::array<Direction, 4> kDirections{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

std::size_t GridSize(int width, int height);
std::size_t Index(int width, int x, int y);
int NeighborCount(const std::vector<int>& grid, int width, int height,
                  int x, int y);
std::size_t DeadEndCount(const std::vector<int>& grid, int width, int height);
std::vector<int> Distances(const std::vector<int>& grid, int width, int height,
                           MazePosition start);
std::size_t LongestCorridor(const std::vector<int>& grid, int width,
                            int height);
} // namespace maze_internal
