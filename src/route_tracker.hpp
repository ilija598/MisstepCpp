#pragma once

#include "maze.hpp"

#include <cstddef>
#include <vector>

// Converts centered world coordinates to the same logical cell grid used by
// collision and rendering. nearbyint matches Python round-to-even at ties.
MazePosition WorldToMazeCell(const Maze& maze, float worldX, float worldZ,
                             float cellSize);

std::vector<MazePosition> FindShortestPath(const Maze& maze,
                                           MazePosition start,
                                           MazePosition destination);

bool IsWithinExitDistance(float playerX, float playerZ,
                          float exitX, float exitZ, float reachDistance);

class RouteTracker {
public:
    // Returns true only when the logical cell changes and the route is rebuilt.
    bool update(const Maze& maze, MazePosition currentCell);
    void reset();

    bool initialized() const { return initialized_; }
    MazePosition currentCell() const { return currentCell_; }
    const std::vector<MazePosition>& path() const { return path_; }
    std::size_t recalculationCount() const { return recalculationCount_; }

private:
    bool initialized_ = false;
    MazePosition currentCell_{};
    std::vector<MazePosition> path_;
    std::size_t recalculationCount_ = 0;
};
