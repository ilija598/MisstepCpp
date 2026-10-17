#include "misstep_detector.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) * maze.width() + cell.x;
}

MazePosition CellAt(const Maze& maze, std::size_t index) {
    return {static_cast<int>(index % maze.width()),
            static_cast<int>(index / maze.width())};
}

struct Scenario {
    std::vector<MazePosition> routePrefix;
    std::vector<MazePosition> wrongPath;
};

std::optional<Scenario> FindScenario(const Maze& maze,
                                    const MisstepDetector& detector,
                                    bool deadEnd,
                                    std::size_t firstRouteIndex = 2) {
    const auto& route = detector.validRoute();
    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              maze.height();
    for (std::size_t i = std::max<std::size_t>(2, firstRouteIndex);
         i + 1 < route.size(); ++i) {
        const MazePosition junction = route[i];
        const MazePosition arrival = route[i - 1];
        const auto exitPath = FindShortestPath(maze, junction, maze.exit());
        if (exitPath.size() < 2) continue;
        int degree = 0;
        for (MazePosition offset : kNeighbors)
            degree += maze.isWalkable(junction.x + offset.x,
                                      junction.y + offset.y) ? 1 : 0;
        if (degree < 3 || exitPath[1] == arrival) continue;

        for (MazePosition offset : kNeighbors) {
            const MazePosition branch{junction.x + offset.x,
                                      junction.y + offset.y};
            if (!maze.isWalkable(branch.x, branch.y) ||
                branch == arrival || branch == exitPath[1] ||
                detector.distanceFromValidRoute(branch) <= 0) continue;

            std::vector<int> parent(count, -1);
            std::deque<MazePosition> queue{branch};
            parent[Index(maze, branch)] = static_cast<int>(Index(maze, branch));
            while (!queue.empty()) {
                const MazePosition cell = queue.front();
                queue.pop_front();
                const int depth = detector.distanceFromValidRoute(cell);
                if (deadEnd ? (detector.isDeadEnd(cell) && depth < 4) :
                    (depth >= 4 && !detector.isDeadEnd(cell))) {
                    std::vector<MazePosition> wrongPath;
                    std::size_t cursor = Index(maze, cell);
                    const std::size_t root = Index(maze, branch);
                    for (;;) {
                        wrongPath.push_back(CellAt(maze, cursor));
                        if (cursor == root) break;
                        cursor = static_cast<std::size_t>(parent[cursor]);
                    }
                    std::reverse(wrongPath.begin(), wrongPath.end());
                    return Scenario{{route.begin(), route.begin() + i + 1},
                                    std::move(wrongPath)};
                }
                for (MazePosition nextOffset : kNeighbors) {
                    const MazePosition next{cell.x + nextOffset.x,
                                            cell.y + nextOffset.y};
                    if (!maze.isWalkable(next.x, next.y) ||
                        detector.distanceFromValidRoute(next) <= 0) continue;
                    const std::size_t nextIndex = Index(maze, next);
                    if (parent[nextIndex] >= 0) continue;
                    parent[nextIndex] = static_cast<int>(Index(maze, cell));
                    queue.push_back(next);
                }
            }
        }
    }
    return std::nullopt;
}

bool WalkScenario(MisstepDetector& detector, const Scenario& scenario) {
    for (std::size_t i = 1; i < scenario.routePrefix.size(); ++i) {
        if (detector.update(scenario.routePrefix[i], 0.0) ||
            !detector.isOnValidRoute() || detector.hasPending()) return false;
    }
    for (MazePosition cell : scenario.wrongPath) {
        if (detector.update(cell, 0.0)) return false;
        if (detector.distanceFromValidRoute(cell) < 4 &&
            !detector.isDeadEnd(cell) && detector.confirmationActive())
            return false;
    }
    return true;
}

bool TestNormal(const Maze& maze, MisstepDetector& detector,
                const Scenario& scenario) {
    detector.reset(maze, maze.start());
    if (!WalkScenario(detector, scenario) ||
        detector.wrongRouteDepth() < 4 || !detector.confirmationActive() ||
        std::string(detector.pendingReason()) != "normal" ||
        std::abs(detector.confirmationTime() - 5.0) > 1e-9) return false;
    const MazePosition target = scenario.wrongPath.back();
    if (detector.update(target, 4.99) || detector.confirmationCount() != 0)
        return false;
    const auto event = detector.update(target, 0.02);
    if (!event || event->reason != MisstepReason::Normal ||
        event->playerCell != target || event->wrongRouteDepth < 4 ||
        event->elapsed < 5.0 || detector.confirmationCount() != 1)
        return false;
    for (int i = 0; i < 30; ++i) {
        if (detector.update(target, 1.0) || detector.confirmationCount() != 1)
            return false;
    }
    for (std::size_t i = scenario.wrongPath.size(); i > 1; --i)
        detector.update(scenario.wrongPath[i - 2], 0.0);
    detector.update(scenario.routePrefix.back(), 0.0);
    const std::size_t routeCount = scenario.routePrefix.size();
    detector.update(scenario.routePrefix[routeCount - 2], 0.0);
    detector.update(scenario.routePrefix[routeCount - 3], 0.0);
    detector.update(scenario.routePrefix[routeCount - 2], 0.0);
    detector.update(scenario.routePrefix.back(), 0.0);
    detector.update(scenario.wrongPath.front(), 0.0);
    if (detector.hasPending() || detector.confirmationCount() != 1)
        return false; // The same junction/branch is consumed for this run.

    detector.reset(maze, maze.start());
    if (!WalkScenario(detector, scenario) ||
        detector.update(target, 2.0)) return false;
    for (std::size_t i = scenario.wrongPath.size(); i > 1; --i)
        detector.update(scenario.wrongPath[i - 2], 0.0);
    detector.update(scenario.routePrefix.back(), 0.0);
    if (detector.hasPending() || detector.wrongRouteDepth() != 0 ||
        detector.confirmationCount() != 0) return false;
    detector.update(scenario.wrongPath.front(), 0.0);
    if (detector.hasPending()) return false; // Junction must be re-entered.
    return true;
}

bool TestDeadEnd(const Maze& maze, MisstepDetector& detector,
                 const Scenario& scenario) {
    detector.reset(maze, maze.start());
    if (!WalkScenario(detector, scenario) ||
        !detector.isDeadEnd(scenario.wrongPath.back()) ||
        detector.wrongRouteDepth() >= 4 ||
        !detector.confirmationActive() ||
        std::string(detector.pendingReason()) != "dead end" ||
        std::abs(detector.confirmationTime() - 5.0) > 1e-9) return false;
    const MazePosition target = scenario.wrongPath.back();
    if (detector.update(target, 4.99)) return false;
    const auto event = detector.update(target, 0.02);
    if (!event || event->reason != MisstepReason::DeadEnd ||
        event->playerCell != target || event->elapsed < 5.0 ||
        detector.confirmationCount() != 1) return false;

    detector.reset(maze, maze.start());
    if (!WalkScenario(detector, scenario) || detector.update(target, 2.0))
        return false;
    for (std::size_t i = scenario.wrongPath.size(); i > 1; --i) {
        detector.update(scenario.wrongPath[i - 2], 0.0);
        if (!detector.confirmationActive() ||
            detector.confirmationElapsed() < 2.0) return false;
    }
    detector.update(scenario.routePrefix.back(), 0.0);
    return !detector.hasPending() && detector.confirmationCount() == 0;
}

bool TestCooldown(const Maze& maze, MisstepDetector& detector,
                  const Scenario& first, const Scenario& second) {
    detector.reset(maze, maze.start());
    const auto originalRoute = detector.validRoute();
    if (!WalkScenario(detector, first)) return false;
    const MazePosition target = first.wrongPath.back();
    if (!detector.update(target, 5.0) || !detector.cooldownActive() ||
        detector.cooldownRemaining() != 15.0 ||
        detector.cooldownDuration() != 15.0 ||
        detector.confirmationActive() || detector.confirmationCount() != 1)
        return false;

    if (detector.update(target, 7.5) ||
        std::abs(detector.cooldownRemaining() - 7.5) > 1e-9)
        return false;
    for (std::size_t i = first.wrongPath.size(); i > 1; --i)
        if (detector.update(first.wrongPath[i - 2], 0.0)) return false;
    if (detector.update(first.routePrefix.back(), 0.0)) return false;
    for (std::size_t i = first.routePrefix.size();
         i < second.routePrefix.size(); ++i) {
        if (detector.update(second.routePrefix[i], 0.0)) return false;
    }
    for (MazePosition cell : second.wrongPath)
        if (detector.update(cell, 0.0)) return false;
    const MazePosition secondTarget = second.wrongPath.back();
    if (detector.hasPending() || detector.confirmationActive() ||
        detector.wrongRouteDepth() <= 0 ||
        detector.currentCell() != secondTarget ||
        detector.validRoute() != originalRoute) return false;
    if (detector.update(secondTarget, 7.499) ||
        !detector.cooldownActive() ||
        std::abs(detector.cooldownRemaining() - 0.001) > 1e-8)
        return false;
    if (detector.update(secondTarget, 0.001) ||
        detector.cooldownActive() || detector.cooldownRemaining() != 0.0 ||
        detector.update(secondTarget, 5.1) ||
        detector.hasPending() || detector.confirmationCount() != 1)
        return false;

    // Leave the suppressed branch and approach its junction anew. Merely
    // waiting in that branch after cooldown must never confirm a MISSTEP.
    for (std::size_t i = second.wrongPath.size(); i > 1; --i)
        if (detector.update(second.wrongPath[i - 2], 0.0)) return false;
    if (detector.update(second.routePrefix.back(), 0.0)) return false;
    const std::size_t last = second.routePrefix.size() - 1;
    if (detector.update(second.routePrefix[last - 1], 0.0) ||
        detector.update(second.routePrefix[last - 2], 0.0) ||
        detector.update(second.routePrefix[last - 1], 0.0) ||
        detector.update(second.routePrefix[last], 0.0)) return false;
    for (MazePosition cell : second.wrongPath)
        if (detector.update(cell, 0.0)) return false;
    if (!detector.confirmationActive() ||
        detector.validRoute() != originalRoute) return false;
    const auto secondEvent = detector.update(secondTarget, 5.0);
    if (!secondEvent || detector.confirmationCount() != 2 ||
        !detector.cooldownActive() || detector.cooldownRemaining() != 15.0)
        return false;
    detector.reset(maze, maze.start()); // Restart while cooldown is active.
    return !detector.cooldownActive() && detector.cooldownRemaining() == 0.0 &&
        detector.confirmationCount() == 0 &&
        detector.validRoute() == originalRoute;
}

bool TestCooldownFrameRates(const Maze& maze, MisstepDetector& detector,
                            const Scenario& scenario) {
    for (int fps : {30, 60, 144}) {
        detector.reset(maze, maze.start());
        if (!WalkScenario(detector, scenario)) return false;
        const MazePosition target = scenario.wrongPath.back();
        if (!detector.update(target, 5.0)) return false;
        for (int frame = 0; frame < 15 * fps; ++frame) {
            if (detector.update(target, 1.0 / fps) ||
                detector.confirmationCount() != 1) return false;
        }
        if (detector.cooldownActive() ||
            detector.cooldownRemaining() != 0.0 ||
            detector.update(target, 5.0)) return false;
    }
    return true;
}
} // namespace

bool RunMisstepTests() {
    int normalCases = 0;
    int deadEndCases = 0;
    int cooldownCases = 0;
    for (std::uint64_t seed = 40; seed < 60; ++seed) {
        Maze maze(31, 25);
        maze.generate(seed);
        const auto originalGrid = maze.grid();
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        if (detector.validRoute() !=
            FindShortestPath(maze, maze.start(), maze.exit())) return false;
        const auto normal = FindScenario(maze, detector, false);
        if (normal) {
            if (!TestNormal(maze, detector, *normal)) {
                std::cerr << "Normal MISSTEP test failed, seed " << seed << '\n';
                return false;
            }
            ++normalCases;
        }
        const auto deadEnd = FindScenario(maze, detector, true);
        if (deadEnd) {
            if (!TestDeadEnd(maze, detector, *deadEnd)) {
                std::cerr << "Dead-end MISSTEP test failed, seed " << seed << '\n';
                return false;
            }
            ++deadEndCases;
        }
        const auto later = normal ? FindScenario(
            maze, detector, false, normal->routePrefix.size() + 1) :
            std::nullopt;
        if (normal && later) {
            if (!TestCooldown(maze, detector, *normal, *later) ||
                !TestCooldownFrameRates(maze, detector, *normal)) {
                std::cerr << "MISSTEP cooldown test failed, seed " << seed << '\n';
                return false;
            }
            ++cooldownCases;
        }
        detector.reset(maze, maze.start());
        if (detector.confirmationCount() != 0 || detector.hasPending() ||
            detector.wrongRouteDepth() != 0 || detector.cooldownActive() ||
            maze.grid() != originalGrid)
            return false;
        if (normal) {
            if (!WalkScenario(detector, *normal) ||
                !detector.update(normal->wrongPath.back(), 5.0) ||
                !detector.cooldownActive()) return false;
        }
        maze.generate(seed + 1000);
        detector.reset(maze, maze.start());
        if (detector.validRoute() !=
            FindShortestPath(maze, maze.start(), maze.exit()) ||
            detector.confirmationCount() != 0 || detector.hasPending() ||
            detector.cooldownActive())
            return false;
    }
    if (normalCases < 3 || deadEndCases < 3 || cooldownCases < 3) {
        std::cerr << "Insufficient generated-maze scenarios: normal="
                  << normalCases << " dead-end=" << deadEndCases
                  << " cooldown=" << cooldownCases << '\n';
        return false;
    }
    std::cout << "PASS: MISSTEP route commitment, depth, 5s grace, "
                 "cancellation, dead ends, 15s cooldown at 30/60/144 FPS, "
                 "second incidents, one-shot events, and reset on "
                 "multiple generated mazes (normal=" << normalCases
              << ", dead-end=" << deadEndCases << ", cooldown="
              << cooldownCases << ").\n";
    return true;
}
