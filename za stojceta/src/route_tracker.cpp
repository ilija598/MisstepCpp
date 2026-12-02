#include "route_tracker.hpp"

#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <algorithm>

namespace {

constexpr std::array<MazePosition, 4> kNeighborOffsets{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) *
               static_cast<std::size_t>(maze.width()) +
           static_cast<std::size_t>(cell.x);
}

} // namespace

MazePosition WorldToMazeCell(const Maze& maze, float worldX, float worldZ,
                             float cellSize) {
    if (!(cellSize > 0.0f) || !std::isfinite(cellSize)) return {-1, -1};
    const float gridX = worldX / cellSize + (maze.width() - 1) * 0.5f;
    const float gridY = worldZ / cellSize + (maze.height() - 1) * 0.5f;
    if (!std::isfinite(gridX) || !std::isfinite(gridY)) return {-1, -1};
    return {static_cast<int>(std::nearbyint(gridX)),
            static_cast<int>(std::nearbyint(gridY))};
}

std::vector<MazePosition> FindShortestPath(const Maze& maze,
                                           MazePosition start,
                                           MazePosition destination) {
    if (!maze.inBounds(start.x, start.y) ||
        !maze.inBounds(destination.x, destination.y) ||
        !maze.isWalkable(start.x, start.y) ||
        !maze.isWalkable(destination.x, destination.y)) {
        return {};
    }

    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              static_cast<std::size_t>(maze.height());
    std::vector<int> parent(count, -1);
    std::deque<MazePosition> queue;
    parent[Index(maze, start)] = static_cast<int>(Index(maze, start));
    queue.push_back(start);

    while (!queue.empty()) {
        const MazePosition current = queue.front();
        queue.pop_front();
        if (current == destination) break;
        for (const MazePosition offset : kNeighborOffsets) {
            const MazePosition next{current.x + offset.x,
                                    current.y + offset.y};
            if (!maze.inBounds(next.x, next.y) ||
                !maze.isWalkable(next.x, next.y)) continue;
            const std::size_t nextIndex = Index(maze, next);
            if (parent[nextIndex] != -1) continue;
            parent[nextIndex] = static_cast<int>(Index(maze, current));
            queue.push_back(next);
        }
    }

    const std::size_t destinationIndex = Index(maze, destination);
    if (parent[destinationIndex] == -1) return {};

    std::vector<MazePosition> path;
    std::size_t currentIndex = destinationIndex;
    const std::size_t startIndex = Index(maze, start);
    for (;;) {
        const int y = static_cast<int>(currentIndex /
                                       static_cast<std::size_t>(maze.width()));
        const int x = static_cast<int>(currentIndex %
                                       static_cast<std::size_t>(maze.width()));
        path.push_back({x, y});
        if (currentIndex == startIndex) break;
        const int previous = parent[currentIndex];
        if (previous < 0) return {};
        currentIndex = static_cast<std::size_t>(previous);
    }
    std::reverse(path.begin(), path.end());
    return path;
}

bool IsWithinExitDistance(float playerX, float playerZ,
                          float exitX, float exitZ, float reachDistance) {
    const float dx = playerX - exitX;
    const float dz = playerZ - exitZ;
    return dx * dx + dz * dz < reachDistance * reachDistance;
}

bool RouteTracker::update(const Maze& maze, MazePosition currentCell) {
    if (initialized_ && currentCell_ == currentCell) return false;
    initialized_ = true;
    currentCell_ = currentCell;
    path_ = FindShortestPath(maze, currentCell, maze.exit());
    ++recalculationCount_;
    return true;
}

void RouteTracker::reset() {
    initialized_ = false;
    currentCell_ = {};
    path_.clear();
    recalculationCount_ = 0;
}
