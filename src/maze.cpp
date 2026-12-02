#include "maze.hpp"
#include "maze_internal.hpp"
#include "exit_placement.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace maze_internal {
std::size_t GridSize(int width, int height) {
    if (width < 3 || height < 3) {
        throw std::invalid_argument("Maze dimensions must both be at least 3");
    }
    return static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
}

// Stable rejection sampler: the same seed has the same bounded selections
// across supported standard-library implementations.
std::size_t Index(int width, int x, int y) {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(x);
}

int NeighborCount(const std::vector<int>& grid, int width, int height,
                  int x, int y) {
    int count = 0;
    for (const Direction d : kDirections) {
        const int nx = x + d.x, ny = y + d.y;
        if (nx >= 0 && ny >= 0 && nx < width && ny < height &&
            grid[Index(width, nx, ny)] == 1) ++count;
    }
    return count;
}

std::size_t DeadEndCount(const std::vector<int>& grid, int width, int height) {
    std::size_t count = 0;
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (grid[Index(width, x, y)] == 1 &&
                NeighborCount(grid, width, height, x, y) == 1) ++count;
    return count;
}

std::vector<int> Distances(const std::vector<int>& grid, int width, int height,
                           MazePosition start) {
    std::vector<int> distance(grid.size(), -1);
    std::deque<MazePosition> queue;
    distance[Index(width, start.x, start.y)] = 0;
    queue.push_back(start);
    while (!queue.empty()) {
        const MazePosition cell = queue.front();
        queue.pop_front();
        for (const Direction d : kDirections) {
            const int nx = cell.x + d.x, ny = cell.y + d.y;
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
            const std::size_t i = Index(width, nx, ny);
            if (grid[i] != 1 || distance[i] >= 0) continue;
            distance[i] = distance[Index(width, cell.x, cell.y)] + 1;
            queue.push_back({nx, ny});
        }
    }
    return distance;
}

std::size_t LongestCorridor(const std::vector<int>& grid, int width, int height) {
    const std::size_t size = grid.size();
    std::vector<int> degree(size, 0);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (grid[Index(width, x, y)] == 1)
                degree[Index(width, x, y)] = NeighborCount(grid, width, height, x, y);

    std::set<std::pair<std::size_t, std::size_t>> visited;
    auto edge = [width](int ax, int ay, int bx, int by) {
        auto a = Index(width, ax, ay), b = Index(width, bx, by);
        if (a > b) std::swap(a, b);
        return std::pair<std::size_t, std::size_t>{a, b};
    };
    auto follow = [&](int ax, int ay, int bx, int by) {
        std::size_t steps = 1;
        int px = ax, py = ay, cx = bx, cy = by;
        visited.insert(edge(px, py, cx, cy));
        while (degree[Index(width, cx, cy)] == 2) {
            bool advanced = false;
            for (const Direction d : kDirections) {
                const int nx = cx + d.x, ny = cy + d.y;
                if (nx < 0 || ny < 0 || nx >= width || ny >= height ||
                    grid[Index(width, nx, ny)] != 1 || (nx == px && ny == py))
                    continue;
                const auto e = edge(cx, cy, nx, ny);
                if (visited.contains(e)) return steps;
                visited.insert(e);
                px = cx; py = cy; cx = nx; cy = ny;
                ++steps;
                advanced = true;
                break;
            }
            if (!advanced) break;
        }
        return steps;
    };

    std::size_t longest = 0;
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (grid[Index(width, x, y)] != 1 ||
                degree[Index(width, x, y)] == 2) continue;
            for (const Direction d : kDirections) {
                const int nx = x + d.x, ny = y + d.y;
                if (nx < 0 || ny < 0 || nx >= width || ny >= height ||
                    grid[Index(width, nx, ny)] != 1 ||
                    visited.contains(edge(x, y, nx, ny))) continue;
                longest = std::max(longest, follow(x, y, nx, ny));
            }
        }
    }
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (grid[Index(width, x, y)] == 1)
                for (const Direction d : kDirections) {
                    const int nx = x + d.x, ny = y + d.y;
                    if (nx >= 0 && ny >= 0 && nx < width && ny < height &&
                        grid[Index(width, nx, ny)] == 1 &&
                        !visited.contains(edge(x, y, nx, ny)))
                        longest = std::max(longest, follow(x, y, nx, ny));
                }
    return longest;
}

} // namespace maze_internal
using namespace maze_internal;

bool MazeValidation::ok() const {
    return boundariesClosed && startReachesExit && allWalkableConnected &&
           noOpenTwoByTwo && cycleCountCorrect;
}

std::vector<std::string> MazeValidation::failures() const {
    std::vector<std::string> result;
    if (!boundariesClosed) result.emplace_back("outer boundary is open");
    if (!startReachesExit) result.emplace_back("exit is unreachable from start");
    if (!allWalkableConnected) result.emplace_back("walkable region is disconnected");
    if (!noOpenTwoByTwo) result.emplace_back("fully open 2x2 area found");
    if (!cycleCountCorrect) result.emplace_back("independent cycle count is inconsistent");
    return result;
}

Maze::Maze(int width, int height, MazeGenerationConfig config)
    : width_(width), height_(height), config_(config),
      grid_(GridSize(width, height), 0) {
    if (!std::isfinite(config_.deadEndRemovalRatio) ||
        !std::isfinite(config_.growingTreeNewestBias) ||
        config_.deadEndRemovalRatio < 0.0 || config_.deadEndRemovalRatio > 1.0 ||
        config_.growingTreeNewestBias < 0.0 ||
        config_.growingTreeNewestBias > 1.0 ||
        config_.maxGenerationAttempts < 1 ||
        config_.maxCorridorSegmentSmall < 0 ||
        config_.maxCorridorSegmentLarge < 0 ||
        config_.minimumExitPathLength < 0) {
        throw std::invalid_argument("Invalid maze generation configuration");
    }
    config_.maxGenerationAttempts = std::min(config_.maxGenerationAttempts, 20);
}

bool Maze::inBounds(int x, int y) const {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
}

bool Maze::isWalkable(int x, int y) const {
    return inBounds(x, y) && cell(x, y) == 1;
}

int Maze::cell(int x, int y) const {
    if (!inBounds(x, y)) throw std::out_of_range("Maze cell query is outside the grid");
    return grid_[indexOf(x, y)];
}

std::size_t Maze::indexOf(int x, int y) const {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(x);
}

void Maze::setWalkable(int x, int y) {
    grid_[indexOf(x, y)] = 1;
}

std::optional<Maze> Maze::shiftedCopy(MazePosition closed,
                                      MazePosition opened,
                                      MazePosition player,
                                      std::string* rejection) const {
    const auto interior = [this](MazePosition cell) {
        return cell.x > 0 && cell.y > 0 &&
               cell.x < width_ - 1 && cell.y < height_ - 1;
    };
    if (closed == opened || !interior(closed) || !interior(opened) ||
        closed == start_ || closed == exit_ || closed == player ||
        opened == start_ || opened == exit_ ||
        !isWalkable(player.x, player.y) ||
        !isWalkable(closed.x, closed.y) ||
        isWalkable(opened.x, opened.y)) {
        if (rejection) *rejection = "invalid cell, border, protected position, or before value";
        return std::nullopt;
    }

    Maze candidate = *this;
    candidate.grid_[candidate.indexOf(closed.x, closed.y)] = 0;
    candidate.grid_[candidate.indexOf(opened.x, opened.y)] = 1;
    const auto validation = candidate.validate();
    if (!validation.ok() || !candidate.isWalkable(player.x, player.y)) {
        if (rejection) {
            *rejection = "topology validation";
            for (const auto& failure : validation.failures()) *rejection += ": " + failure;
            if (!candidate.isWalkable(player.x, player.y)) *rejection += ": player cell closed";
        }
        return std::nullopt;
    }
    return candidate;
}

MazeValidation Maze::validate() const {
    MazeValidation result;
    result.boundariesClosed = true;
    for (int x = 0; x < width_; ++x)
        result.boundariesClosed &= !isWalkable(x, 0) &&
                                   !isWalkable(x, height_ - 1);
    for (int y = 0; y < height_; ++y)
        result.boundariesClosed &= !isWalkable(0, y) &&
                                   !isWalkable(width_ - 1, y);

    MazeMetrics& m = result.metrics;
    m.loopsAdded = loopsAdded_;
    m.loopTarget = loopTarget_;
    m.deadEndsBeforeLoops = deadEndsBeforeLoops_;
    m.deadEndsRemoved = deadEndsRemoved_;
    m.generationAttempts = generationAttempts_;
    m.longestCorridorSegment = longestCorridorSegment_;
    m.qualityFallback = qualityFallback_;
    m.minimumExitPathMet = shortestPathLength() >= static_cast<std::size_t>(config_.minimumExitPathLength);
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            if (!isWalkable(x, y)) continue;
            ++m.walkableCells;
            const int degree = NeighborCount(grid_, width_, height_, x, y);
            if (degree == 1) ++m.deadEnds;
            if (degree >= 3) ++m.junctions;
            if (isWalkable(x + 1, y)) ++m.edges;
            if (isWalkable(x, y + 1)) ++m.edges;
        }
    }
    m.wallCells = grid_.size() - m.walkableCells;
    if (m.walkableCells > 0) {
        m.walkablePercentage = 100.0 * m.walkableCells / grid_.size();
        m.deadEndRatio = static_cast<double>(m.deadEnds) / m.walkableCells;
        m.averageDegree = 2.0 * m.edges / m.walkableCells;
    }
    m.longestCorridorSegment = LongestCorridor(grid_, width_, height_);
    for (int y = 0; y + 1 < height_; ++y)
        for (int x = 0; x + 1 < width_; ++x)
            if (isWalkable(x, y) && isWalkable(x + 1, y) &&
                isWalkable(x, y + 1) && isWalkable(x + 1, y + 1))
                ++m.openTwoByTwoBlocks;
    result.noOpenTwoByTwo = m.openTwoByTwoBlocks == 0;

    const bool endpointsWalkable = isWalkable(start_.x, start_.y) &&
                                   isWalkable(exit_.x, exit_.y);
    const std::vector<int> distance = Distances(grid_, width_, height_, start_);
    std::size_t reached = 0;
    for (int d : distance) if (d >= 0) ++reached;
    result.startReachesExit = endpointsWalkable &&
        distance[Index(width_, exit_.x, exit_.y)] >= 0;
    result.allWalkableConnected = reached == m.walkableCells && m.walkableCells > 0;
    if (result.startReachesExit)
        m.shortestPathLength = static_cast<std::size_t>(
            distance[Index(width_, exit_.x, exit_.y)]);

    const long long cycleRank = static_cast<long long>(m.edges) -
                                static_cast<long long>(m.walkableCells) + 1;
    m.independentCycles = cycleRank >= 0
        ? static_cast<std::size_t>(cycleRank) : 0;
    result.cycleCountCorrect = cycleRank >= 0;
    return result;
}

std::size_t Maze::shortestPathLength() const {
    const auto distances = Distances(grid_, width_, height_, start_);
    const int length = distances[Index(width_, exit_.x, exit_.y)];
    return length < 0 ? 0 : static_cast<std::size_t>(length);
}

std::string Maze::toBinaryMatrix() const {
    std::string output;
    output.reserve(static_cast<std::size_t>(height_) *
                   static_cast<std::size_t>(width_ + 1));
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x)
            output.push_back(grid_[indexOf(x, y)] == 1 ? '1' : '0');
        output.push_back('\n');
    }
    return output;
}
