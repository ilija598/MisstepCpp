#pragma once

#include "maze.hpp"

#include <algorithm>
#include <cstdlib>

inline int ExitManhattanDistance(MazePosition start, MazePosition candidate) {
    return std::abs(candidate.x - start.x) + std::abs(candidate.y - start.y);
}

// The right half excludes the center column when the interior width is odd.
inline int PreferredExitMinX(int width) {
    return 1 + (width - 1) / 2;
}

// The bottom quarter includes ceil(interior rows / 4) rows.
inline int PreferredExitMinY(int height) {
    return height - 1 - (height - 2 + 3) / 4;
}

inline bool IsPreferredExitRegion(int width, int height,
                                  MazePosition candidate) {
    return candidate.x >= PreferredExitMinX(width) &&
           candidate.x < width - 1 &&
           candidate.y >= PreferredExitMinY(height) &&
           candidate.y < height - 1;
}

inline const char* ExitPlacementLabel(int width, int height,
                                      MazePosition exit, int bfsDistance,
                                      int minimumBfsDistance) {
    const bool preferred = IsPreferredExitRegion(width, height, exit);
    if (preferred && bfsDistance >= minimumBfsDistance) return "preferred";
    if (bfsDistance >= minimumBfsDistance)
        return "fallback:outside-region";
    if (preferred) return "fallback:below-minimum-bfs-in-region";
    return "fallback:below-minimum-bfs-outside-region";
}
