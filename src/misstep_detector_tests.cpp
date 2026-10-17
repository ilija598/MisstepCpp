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
                                    std::size_t firstRouteIndex = 2,
                                    int minDepth = 4,
                                    std::optional<MazePosition> requiredJunction = std::nullopt,
                                    std::optional<MazePosition> excludedBranch = std::nullopt) {
    const auto& route = detector.validRoute();
    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              maze.height();
    for (std::size_t i = std::max<std::size_t>(2, firstRouteIndex);
         i + 1 < route.size(); ++i) {
        const MazePosition junction = route[i];
        if (requiredJunction && junction != *requiredJunction) continue;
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
                (excludedBranch && branch == *excludedBranch) ||
                detector.distanceFromValidRoute(branch) <= 0) continue;

            std::vector<int> parent(count, -1);
            std::deque<MazePosition> queue{branch};
            parent[Index(maze, branch)] = static_cast<int>(Index(maze, branch));
            while (!queue.empty()) {
                const MazePosition cell = queue.front();
                queue.pop_front();
                const int depth = detector.distanceFromValidRoute(cell);
                if (deadEnd ? (detector.isDeadEnd(cell) && depth < 4) :
                    (depth >= minDepth && !detector.isDeadEnd(cell))) {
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
        if (detector.wrongRouteDepth() !=
            detector.distanceFromValidRoute(cell)) return false;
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
    if (detector.hasPending() || detector.confirmationCount() != 1 ||
        detector.wrongRouteDepth() !=
            detector.distanceFromValidRoute(scenario.wrongPath.front()) ||
        std::string(detector.stateName()) != "CONSUMED" ||
        std::string(detector.suppressionReason()) != "consumed branch")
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
    if (!detector.hasPending() || detector.confirmationCount() != 0)
        return false; // Retreating re-arms the unconfirmed junction.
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
    if (!detector.cooldownIncidentTracked() || detector.confirmationActive() ||
        detector.wrongRouteDepth() <= 0 ||
        detector.currentCell() != secondTarget ||
        detector.validRoute() != originalRoute) return false;
    if (detector.update(secondTarget, 7.499) ||
        !detector.cooldownActive() ||
        std::abs(detector.cooldownRemaining() - 0.001) > 1e-8)
        return false;
    if (detector.update(secondTarget, 0.001) ||
        detector.cooldownActive() || detector.cooldownRemaining() != 0.0 ||
        !detector.confirmationActive() ||
        detector.confirmationElapsed() != 0.0 ||
        detector.confirmationCount() != 1)
        return false;

    if (detector.update(secondTarget, 4.999) ||
        detector.confirmationCount() != 1) return false;
    const auto secondEvent = detector.update(secondTarget, 0.001);
    if (!secondEvent || detector.confirmationCount() != 2 ||
        secondEvent->junction != second.routePrefix.back() ||
        secondEvent->wrongBranch != second.wrongPath.front() ||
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

bool TestCooldownExpiryAndCancellation(const Maze& maze,
                                       MisstepDetector& detector,
                                       const Scenario& first,
                                       const Scenario& second) {
    for (bool leaveBeforeGrace : {false, true}) {
        detector.reset(maze, maze.start());
        if (!WalkScenario(detector, first) ||
            !detector.update(first.wrongPath.back(), 5.0)) return false;
        for (std::size_t i = first.wrongPath.size(); i > 1; --i)
            if (detector.update(first.wrongPath[i - 2], 0.0)) return false;
        if (detector.update(first.routePrefix.back(), 0.0)) return false;
        for (std::size_t i = first.routePrefix.size();
             i < second.routePrefix.size(); ++i)
            if (detector.update(second.routePrefix[i], 0.0)) return false;
        for (MazePosition cell : second.wrongPath)
            if (detector.update(cell, 0.0)) return false;
        const MazePosition target = second.wrongPath.back();
        if (!detector.cooldownIncidentTracked() ||
            detector.confirmationActive() ||
            detector.update(target, 14.9) ||
            detector.confirmationCount() != 1) return false;
        if (detector.update(target, 0.2) || detector.cooldownActive() ||
            !detector.confirmationActive() ||
            std::abs(detector.confirmationElapsed() - 0.1) > 1e-8)
            return false;
        if (leaveBeforeGrace) {
            for (std::size_t i = second.wrongPath.size(); i > 1; --i)
                if (detector.update(second.wrongPath[i - 2], 0.0)) return false;
            if (detector.update(second.routePrefix.back(), 0.0) ||
                detector.hasPending() ||
                detector.update(second.routePrefix.back(), 6.0) ||
                detector.confirmationCount() != 1) return false;
        } else {
            if (detector.update(target, 4.899) ||
                detector.confirmationCount() != 1) return false;
            if (!detector.update(target, 0.001) ||
                detector.confirmationCount() != 2 ||
                detector.cooldownRemaining() != 15.0) return false;
        }
    }
    return true;
}

bool TestIndependentDepthHistory() {
    for (std::uint64_t seed = 1; seed <= 300; ++seed) {
        Maze maze(31, 25);
        maze.generate(seed);
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        const auto deep = FindScenario(maze, detector, false, 2, 20);
        if (!deep) continue;
        const auto later = FindScenario(
            maze, detector, false, deep->routePrefix.size() + 1);
        if (!later || detector.distanceFromValidRoute(
                later->wrongPath.back()) >= 20) continue;
        if (!WalkScenario(detector, *deep) ||
            detector.wrongRouteDepth() < 20 ||
            !detector.update(deep->wrongPath.back(), 5.0)) return false;
        for (std::size_t i = deep->wrongPath.size(); i > 1; --i)
            if (detector.update(deep->wrongPath[i - 2], 0.0)) return false;
        if (detector.update(deep->routePrefix.back(), 0.0)) return false;
        for (std::size_t i = deep->routePrefix.size();
             i < later->routePrefix.size(); ++i)
            if (detector.update(later->routePrefix[i], 0.0)) return false;
        for (MazePosition cell : later->wrongPath)
            if (detector.update(cell, 0.0)) return false;
        const MazePosition target = later->wrongPath.back();
        if (detector.wrongRouteDepth() < 4 ||
            detector.wrongRouteDepth() >= 20 ||
            detector.update(target, 15.0) ||
            !detector.confirmationActive() ||
            !detector.update(target, 5.0) ||
            detector.confirmationCount() != 2) return false;
        std::cout << "Depth-history regression seed: " << seed << '\n';
        return true;
    }
    std::cerr << "No deep-then-shallow generated scenario found\n";
    return false;
}

bool TestRetreatAndOtherBranch() {
    for (std::uint64_t seed = 1; seed <= 600; ++seed) {
        Maze maze(31, 25);
        maze.generate(seed);
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        const auto route = detector.validRoute();
        for (std::size_t i = 2; i + 1 < route.size(); ++i) {
            const auto first = FindScenario(
                maze, detector, false, i, 4, route[i]);
            if (!first) continue;
            const auto second = FindScenario(
                maze, detector, false, i, 4, route[i],
                first->wrongPath.front());
            if (!second) continue;
            if (!WalkScenario(detector, *first) ||
                !detector.confirmationActive()) return false;
            int previousDepth = detector.wrongRouteDepth();
            bool decreased = false;
            for (std::size_t n = first->wrongPath.size(); n > 1; --n) {
                if (detector.update(first->wrongPath[n - 2], 0.0)) return false;
                const int depth = detector.wrongRouteDepth();
                if (depth != detector.distanceFromValidRoute(
                        first->wrongPath[n - 2])) return false;
                decreased |= depth < previousDepth;
                previousDepth = depth;
            }
            if (detector.update(route[i], 0.0) || !decreased ||
                detector.wrongRouteDepth() != 0 || detector.hasPending() ||
                detector.activeJunction() != route[i] ||
                detector.confirmationCount() != 0) return false;
            for (MazePosition cell : second->wrongPath) {
                if (detector.update(cell, 0.0) ||
                    detector.wrongRouteDepth() !=
                        detector.distanceFromValidRoute(cell)) return false;
            }
            if (!detector.hasPending() || !detector.confirmationActive() ||
                detector.activeJunction() != route[i] ||
                detector.activeBranch() != second->wrongPath.front())
                return false;
            const auto event = detector.update(second->wrongPath.back(), 5.0);
            if (!event || event->junction != route[i] ||
                event->wrongBranch != second->wrongPath.front() ||
                detector.confirmationCount() != 1) return false;
            std::cout << "Retreat/other-branch trace: seed=" << seed
                      << " junction=(" << route[i].x << ',' << route[i].y
                      << ") first=" << first->wrongPath.front().x << ','
                      << first->wrongPath.front().y << " second="
                      << second->wrongPath.front().x << ','
                      << second->wrongPath.front().y << '\n';
            return true;
        }
    }
    std::cerr << "No two-wrong-branch junction found in 600 seeds\n";
    return false;
}

std::vector<MazePosition> AlternateReturn(const Maze& maze,
                                          const MisstepDetector& detector,
                                          MazePosition from,
                                          MazePosition blockedJunction) {
    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              maze.height();
    std::vector<int> parent(count, -1);
    std::deque<MazePosition> queue{from};
    parent[Index(maze, from)] = static_cast<int>(Index(maze, from));
    while (!queue.empty()) {
        const MazePosition cell = queue.front();
        queue.pop_front();
        if (cell != from && detector.distanceFromValidRoute(cell) == 0) {
            std::vector<MazePosition> path;
            std::size_t cursor = Index(maze, cell);
            for (;;) {
                path.push_back(CellAt(maze, cursor));
                if (cursor == Index(maze, from)) break;
                cursor = static_cast<std::size_t>(parent[cursor]);
            }
            std::reverse(path.begin(), path.end());
            return path;
        }
        for (MazePosition offset : kNeighbors) {
            const MazePosition next{cell.x + offset.x, cell.y + offset.y};
            if (next == blockedJunction ||
                !maze.isWalkable(next.x, next.y) ||
                parent[Index(maze, next)] >= 0) continue;
            parent[Index(maze, next)] = static_cast<int>(Index(maze, cell));
            queue.push_back(next);
        }
    }
    return {};
}

bool TestAlternateLoopReturn() {
    for (std::uint64_t seed = 1; seed <= 600; ++seed) {
        Maze maze(31, 25);
        maze.generate(seed);
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        const auto scenario = FindScenario(maze, detector, false);
        if (!scenario) continue;
        const auto path = AlternateReturn(
            maze, detector, scenario->wrongPath.back(),
            scenario->routePrefix.back());
        if (path.empty()) continue;
        int offRouteJunctions = 0;
        for (MazePosition cell : path) {
            if (detector.distanceFromValidRoute(cell) == 0) continue;
            int degree = 0;
            for (MazePosition offset : kNeighbors)
                degree += maze.isWalkable(cell.x + offset.x,
                                          cell.y + offset.y) ? 1 : 0;
            offRouteJunctions += degree >= 3 ? 1 : 0;
        }
        if (offRouteJunctions == 0) continue;
        if (!WalkScenario(detector, *scenario)) return false;
        for (std::size_t i = 1; i < path.size(); ++i) {
            if (detector.update(path[i], 0.0) ||
                detector.wrongRouteDepth() !=
                    detector.distanceFromValidRoute(path[i])) return false;
            if (i + 1 < path.size() && !detector.hasPending()) return false;
        }
        if (!detector.isOnValidRoute() || detector.hasPending() ||
            detector.confirmationCount() != 0) return false;
        std::cout << "Alternate-loop return seed: " << seed
                  << " off-route junctions: " << offRouteJunctions << '\n';
        return true;
    }
    std::cerr << "No alternate-loop return found in 600 seeds\n";
    return false;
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
                !TestCooldownFrameRates(maze, detector, *normal) ||
                !TestCooldownExpiryAndCancellation(
                    maze, detector, *normal, *later)) {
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
    if (normalCases < 3 || deadEndCases < 3 || cooldownCases < 3 ||
        !TestIndependentDepthHistory() || !TestRetreatAndOtherBranch() ||
        !TestAlternateLoopReturn()) {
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
