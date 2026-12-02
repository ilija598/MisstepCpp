#include "maze_generator.hpp"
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
using namespace maze_internal;
namespace {
std::uint64_t SampleBelow(std::mt19937_64& engine, std::uint64_t bound) {
    const std::uint64_t threshold = (std::uint64_t{0} - bound) % bound;
    for (;;) {
        const std::uint64_t value = engine();
        if (value >= threshold) return value % bound;
    }
}

double UnitRandom(std::mt19937_64& engine) {
    return static_cast<double>(engine() >> 11) *
           (1.0 / 9007199254740992.0);
}

// Python round() uses ties-to-even. The target is nonnegative.
std::size_t PythonRound(double value) {
    const double lower = std::floor(value);
    const double fraction = value - lower;
    double rounded = lower;
    if (fraction > 0.5 || (fraction == 0.5 &&
                           std::fmod(lower, 2.0) != 0.0)) {
        rounded += 1.0;
    }
    return static_cast<std::size_t>(rounded);
}

bool CreatesOpenTwoByTwo(const std::vector<int>& grid, int width, int height,
                         int x, int y) {
    for (int top = std::max(0, y - 1); top <= y && top + 1 < height; ++top) {
        for (int left = std::max(0, x - 1); left <= x && left + 1 < width; ++left) {
            bool open = true;
            for (int dy = 0; dy < 2; ++dy)
                for (int dx = 0; dx < 2; ++dx) {
                    const int cx = left + dx, cy = top + dy;
                    const int value = cx == x && cy == y
                        ? 1 : grid[Index(width, cx, cy)];
                    open = open && value == 1;
                }
            if (open) return true;
        }
    }
    return false;
}

struct Attempt {
    std::vector<int> grid;
    MazePosition exit;
    std::size_t loopsAdded = 0;
    std::size_t loopTarget = 0;
    std::size_t deadEndsBefore = 0;
    std::size_t deadEndsRemoved = 0;
    std::size_t junctions = 0;
    std::size_t longest = 0;
    int farthestDistance = 0;
    int attempts = 0;
    bool pathOk = false;
};
} // namespace
void Maze::generate(std::uint64_t seed) {
    seed_ = seed;
    std::mt19937_64 engine(seed_);
    const MazePosition start{1, 1};
    Attempt best;
    bool haveBest = false;
    bool accepted = false;

    for (int attemptNo = 1; attemptNo <= config_.maxGenerationAttempts; ++attemptNo) {
        std::vector<int> work(grid_.size(), 0);
        work[Index(width_, start.x, start.y)] = 1;
        std::vector<MazePosition> active{start};

        // Growing Tree: newest cell with configured probability; otherwise a
        // uniformly sampled active cell. This mirrors the Python decision rule.
        while (!active.empty()) {
            const bool newest = UnitRandom(engine) < config_.growingTreeNewestBias;
            const std::size_t activeIndex = newest ? active.size() - 1 :
                static_cast<std::size_t>(SampleBelow(engine, active.size()));
            const MazePosition current = active[activeIndex];
            std::array<MazePosition, 4> candidates{};
            std::size_t candidateCount = 0;
            for (const Direction d : kDirections) {
                const int nx = current.x + 2 * d.x, ny = current.y + 2 * d.y;
                if (nx > 0 && ny > 0 && nx < width_ - 1 && ny < height_ - 1 &&
                    work[Index(width_, nx, ny)] == 0)
                    candidates[candidateCount++] = {nx, ny};
            }
            if (candidateCount == 0) {
                active.erase(active.begin() + static_cast<std::ptrdiff_t>(activeIndex));
                continue;
            }
            const MazePosition next = candidates[static_cast<std::size_t>(
                SampleBelow(engine, candidateCount))];
            work[Index(width_, (current.x + next.x) / 2,
                       (current.y + next.y) / 2)] = 1;
            work[Index(width_, next.x, next.y)] = 1;
            active.push_back(next);
        }

        const std::size_t initialDeadEnds = DeadEndCount(work, width_, height_);
        const std::size_t targetRemoved =
            PythonRound(initialDeadEnds * config_.deadEndRemovalRatio);
        std::size_t loopsAdded = 0;
        std::vector<MazePosition> opened;
        while (initialDeadEnds - DeadEndCount(work, width_, height_) < targetRemoved) {
            const std::size_t beforeCount = DeadEndCount(work, width_, height_);
            const std::size_t alreadyRemoved = initialDeadEnds - beforeCount;
            const std::size_t remainingReduction = targetRemoved - alreadyRemoved;
            struct Candidate { MazePosition cell; std::size_t reduction; };
            std::vector<Candidate> candidates;

            // Match Python's row-major wall scan and opposite-neighbor rule.
            for (int y = 1; y < height_ - 1; ++y) {
                for (int x = 1; x < width_ - 1; ++x) {
                    if (work[Index(width_, x, y)] == 1 ||
                        CreatesOpenTwoByTwo(work, width_, height_, x, y)) continue;
                    const bool north = work[Index(width_, x, y - 1)] == 1;
                    const bool south = work[Index(width_, x, y + 1)] == 1;
                    const bool west = work[Index(width_, x - 1, y)] == 1;
                    const bool east = work[Index(width_, x + 1, y)] == 1;
                    if (!((north && south && !west && !east) ||
                          (west && east && !north && !south))) continue;
                    const std::size_t reduction =
                        static_cast<std::size_t>(north &&
                            NeighborCount(work, width_, height_, x, y - 1) == 1) +
                        static_cast<std::size_t>(south &&
                            NeighborCount(work, width_, height_, x, y + 1) == 1) +
                        static_cast<std::size_t>(west &&
                            NeighborCount(work, width_, height_, x - 1, y) == 1) +
                        static_cast<std::size_t>(east &&
                            NeighborCount(work, width_, height_, x + 1, y) == 1);
                    // Candidate must touch a current dead end, remove at least
                    // one, and not exceed the remaining Python loop target.
                    if (reduction > 0 && reduction <= remainingReduction)
                        candidates.push_back({{x, y}, reduction});
                }
            }
            if (candidates.empty()) break;
            for (std::size_t i = candidates.size(); i > 1; --i) {
                const auto j = static_cast<std::size_t>(SampleBelow(engine, i));
                std::swap(candidates[i - 1], candidates[j]);
            }
            auto selected = candidates.begin();
            for (auto it = candidates.begin(); it != candidates.end(); ++it) {
                const bool separated = std::all_of(opened.begin(), opened.end(),
                    [&](MazePosition prior) {
                        return std::abs(it->cell.x - prior.x) +
                               std::abs(it->cell.y - prior.y) > 2;
                    });
                if (separated) { selected = it; break; }
            }
            work[Index(width_, selected->cell.x, selected->cell.y)] = 1;
            opened.push_back(selected->cell);
            ++loopsAdded;
        }

        const std::vector<int> distance = Distances(work, width_, height_, start);
        int farthestDistance = -1;
        for (int d : distance) farthestDistance = std::max(farthestDistance, d);
        std::vector<MazePosition> preferredWithMinimumPath;
        std::vector<MazePosition> anyWithMinimumPath;
        std::vector<MazePosition> preferredReachable;
        std::vector<MazePosition> reachableInterior;
        for (int y = 1; y < height_ - 1; ++y) {
            for (int x = 1; x < width_ - 1; ++x) {
                const MazePosition candidate{x, y};
                const int bfsDistance = distance[Index(width_, x, y)];
                if (work[Index(width_, x, y)] != 1 || bfsDistance < 0) continue;
                reachableInterior.push_back(candidate);
                const bool preferred = IsPreferredExitRegion(
                    width_, height_, candidate);
                if (preferred) preferredReachable.push_back(candidate);
                if (bfsDistance >= config_.minimumExitPathLength) {
                    anyWithMinimumPath.push_back(candidate);
                    if (preferred) preferredWithMinimumPath.push_back(candidate);
                }
            }
        }

        // First seek an interior cell in the bottom-right region with a path
        // of at least the Python minimum. If none exists, preserve that path
        // minimum anywhere. Only when no cell can meet it do we accept a
        // shorter path, preferring the region before any other interior cell.
        // Every group is reachable; ties use stable spatial ordering.
        const std::vector<MazePosition>* candidates = nullptr;
        if (!preferredWithMinimumPath.empty())
            candidates = &preferredWithMinimumPath;
        else if (!anyWithMinimumPath.empty())
            candidates = &anyWithMinimumPath;
        else if (!preferredReachable.empty())
            candidates = &preferredReachable;
        else candidates = &reachableInterior;

        MazePosition exit = start;
        auto betterExit = [&](MazePosition candidate, MazePosition current) {
            const int candidateBfs = distance[Index(width_, candidate.x, candidate.y)];
            const int currentBfs = distance[Index(width_, current.x, current.y)];
            if (candidateBfs != currentBfs) return candidateBfs > currentBfs;
            const int candidateManhattan = ExitManhattanDistance(start, candidate);
            const int currentManhattan = ExitManhattanDistance(start, current);
            if (candidateManhattan != currentManhattan)
                return candidateManhattan > currentManhattan;
            const long long candidateDx = candidate.x - start.x;
            const long long candidateDy = candidate.y - start.y;
            const long long currentDx = current.x - start.x;
            const long long currentDy = current.y - start.y;
            const long long candidateSquared = candidateDx * candidateDx +
                                               candidateDy * candidateDy;
            const long long currentSquared = currentDx * currentDx +
                                             currentDy * currentDy;
            if (candidateSquared != currentSquared)
                return candidateSquared > currentSquared;
            return std::tie(candidate.y, candidate.x) >
                   std::tie(current.y, current.x);
        };
        if (!candidates->empty()) {
            exit = candidates->front();
            for (MazePosition candidate : *candidates) {
                if (betterExit(candidate, exit)) exit = candidate;
            }
        }

        std::size_t junctions = 0;
        for (int y = 0; y < height_; ++y)
            for (int x = 0; x < width_; ++x)
                if (work[Index(width_, x, y)] == 1 &&
                    NeighborCount(work, width_, height_, x, y) >= 3) ++junctions;
        const std::size_t logicalCells =
            static_cast<std::size_t>((width_ - 1) / 2) *
            static_cast<std::size_t>((height_ - 1) / 2);
        const std::size_t minJunctions =
            width_ < 19 || height_ < 19 ? 0 :
            std::max<std::size_t>(8, logicalCells / 8);
        const int maxCorridor =
            width_ >= 19 && height_ >= 19
                ? config_.maxCorridorSegmentLarge
                : config_.maxCorridorSegmentSmall;
        const std::size_t longest = LongestCorridor(work, width_, height_);
        const bool pathOk = farthestDistance >= config_.minimumExitPathLength;
        const bool qualityOk = junctions >= minJunctions &&
                               longest <= static_cast<std::size_t>(maxCorridor);
        Attempt current;
        current.grid = std::move(work);
        current.exit = exit;
        current.loopsAdded = loopsAdded;
        current.loopTarget = targetRemoved;
        current.deadEndsBefore = initialDeadEnds;
        current.deadEndsRemoved = initialDeadEnds -
            DeadEndCount(current.grid, width_, height_);
        current.junctions = junctions;
        current.longest = longest;
        current.farthestDistance = farthestDistance;
        current.attempts = attemptNo;
        current.pathOk = pathOk;
        const auto score = std::tuple<int, long long, int>(
            pathOk ? 1 : 0,
            static_cast<long long>(junctions) * 10 -
                static_cast<long long>(longest),
            farthestDistance);
        const auto bestScore = haveBest
            ? std::tuple<int, long long, int>(
                best.pathOk ? 1 : 0,
                static_cast<long long>(best.junctions) * 10 -
                    static_cast<long long>(best.longest),
                best.farthestDistance)
            : std::tuple<int, long long, int>(-1, -1, -1);
        if (!haveBest || score > bestScore) {
            best = current;
            haveBest = true;
        }
        if (pathOk && qualityOk) {
            best = std::move(current);
            accepted = true;
            break;
        }
    }

    grid_ = std::move(best.grid);
    start_ = start;
    exit_ = best.exit;
    loopsAdded_ = best.loopsAdded;
    loopTarget_ = best.loopTarget;
    deadEndsBeforeLoops_ = best.deadEndsBefore;
    deadEndsRemoved_ = best.deadEndsRemoved;
    generationAttempts_ = accepted ? best.attempts :
        static_cast<std::size_t>(config_.maxGenerationAttempts);
    longestCorridorSegment_ = best.longest;
    qualityFallback_ = !accepted;
}
