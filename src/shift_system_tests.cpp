#include "shift_system.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <set>
#include <sstream>
#include <vector>

bool VerifyShiftCollision(const Maze& before, const Maze& after,
                          MazePosition closed, MazePosition opened);
bool VerifyShiftMatrixSnapshots(const Maze& before, const Maze& after);
bool ReportShiftOutcome(const Maze& maze, const ShiftOutcome& result,
                        const MazeValidation& beforeValidation,
                        MazePosition player,
                        const std::filesystem::path& endMatrixPath,
                        std::ostream& output);

namespace {
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) * maze.width() + cell.x;
}

struct Scenario {
    MisstepConfirmed event;
    ShiftContext context;
    std::vector<MazePosition> routePrefix;
    std::vector<MazePosition> wrongPath;
};

std::vector<Scenario> Scenarios(const Maze& maze,
                                MazePosition origin = {1, 1}) {
    MisstepDetector detector;
    detector.reset(maze, origin);
    const auto& route = detector.validRoute();
    std::vector<Scenario> scenarios;
    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              maze.height();
    for (std::size_t i = 2; i + 1 < route.size(); ++i) {
        const MazePosition junction = route[i];
        int degree = 0;
        for (auto offset : kNeighbors)
            degree += maze.isWalkable(junction.x + offset.x,
                                      junction.y + offset.y) ? 1 : 0;
        if (degree < 3) continue;
        for (auto offset : kNeighbors) {
            const MazePosition branch{junction.x + offset.x,
                                      junction.y + offset.y};
            if (!maze.isWalkable(branch.x, branch.y) ||
                branch == route[i - 1] || branch == route[i + 1] ||
                detector.distanceFromValidRoute(branch) == 0) continue;
            std::vector<int> parent(count, -1);
            std::deque<MazePosition> queue{branch};
            parent[Index(maze, branch)] = static_cast<int>(Index(maze, junction));
            while (!queue.empty()) {
                const MazePosition cell = queue.front();
                queue.pop_front();
                const int depth = detector.distanceFromValidRoute(cell);
                if (depth >= 1) {
                    std::vector<MazePosition> wrongPath;
                    MazePosition cursor = cell;
                    for (;;) {
                        wrongPath.push_back(cursor);
                        if (cursor == branch) break;
                        const std::size_t back = static_cast<std::size_t>(
                            parent[Index(maze, cursor)]);
                        cursor = {
                            static_cast<int>(back % maze.width()),
                            static_cast<int>(back / maze.width())};
                    }
                    std::reverse(wrongPath.begin(), wrongPath.end());
                    const std::size_t parentIndex =
                        static_cast<std::size_t>(parent[Index(maze, cell)]);
                    const MazePosition previous{
                        static_cast<int>(parentIndex % maze.width()),
                        static_cast<int>(parentIndex / maze.width())};
                    const ShiftContext context{
                        cell, previous, std::nullopt,
                        (cell.x - (maze.width() - 1) * 0.5f) * 3.0f,
                        (cell.y - (maze.height() - 1) * 0.5f) * 3.0f,
                        3.0f, 0.64f};
                    scenarios.push_back({
                        {cell, junction, branch, depth, MisstepReason::Normal, 5.0},
                        context,
                        {route.begin(), route.begin() + i + 1},
                        std::move(wrongPath)});
                }
                for (auto nextOffset : kNeighbors) {
                    const MazePosition next{cell.x + nextOffset.x,
                                            cell.y + nextOffset.y};
                    if (!maze.isWalkable(next.x, next.y) ||
                        detector.distanceFromValidRoute(next) <= 0 ||
                        parent[Index(maze, next)] >= 0) continue;
                    parent[Index(maze, next)] =
                        static_cast<int>(Index(maze, cell));
                    queue.push_back(next);
                }
            }
        }
    }
    return scenarios;
}

std::optional<Scenario> FirstSuccessful(const Maze& source) {
    for (const auto& scenario : Scenarios(source)) {
        Maze trial = source;
        ShiftSystem shift(trial);
        if (shift.attempt(scenario.event, scenario.context).success)
            return scenario;
    }
    return std::nullopt;
}

bool ValidResult(const Maze& before, const Maze& after,
                 const ShiftOutcome& outcome, MazePosition player) {
    if (!outcome.success || after.seed() != before.seed() ||
        after.start() != before.start() || after.exit() != before.exit() ||
        !after.validate().ok() || !after.isWalkable(player.x, player.y) ||
        !FindShortestPath(after, player, after.exit()).size()) return false;
    int changed = 0;
    for (int y = 0; y < before.height(); ++y)
        for (int x = 0; x < before.width(); ++x)
            changed += before.cell(x, y) != after.cell(x, y) ? 1 : 0;
    if (changed != 2 || before.cell(outcome.closedCell.x,
                                    outcome.closedCell.y) != 1 ||
        after.cell(outcome.closedCell.x, outcome.closedCell.y) != 0 ||
        before.cell(outcome.openedCell.x, outcome.openedCell.y) != 0 ||
        after.cell(outcome.openedCell.x, outcome.openedCell.y) != 1)
        return false;
    RouteTracker route;
    route.update(before, player);
    route.reset();
    route.update(after, player);
    return !route.path().empty() && route.path().back() == after.exit();
}

bool CheckSeed(int width, int height, std::uint64_t seed) {
    Maze original(width, height);
    original.generate(seed);
    const auto scenario = FirstSuccessful(original);
    if (!scenario) {
        std::cerr << "No valid SHIFT scenario for " << width << 'x' << height
                  << " seed " << seed << '\n';
        return false;
    }
    Maze first = original;
    Maze repeated = original;
    ShiftSystem shift(first);
    ShiftSystem sameShift(repeated);
    const ShiftOutcome outcome = shift.attempt(scenario->event,
                                                scenario->context);
    const ShiftOutcome same = sameShift.attempt(scenario->event,
                                                scenario->context);
    Maze qualityMaze = original;
    ShiftSystem quality(qualityMaze, ShiftStrategy::Quality);
    const ShiftOutcome qualityOutcome = quality.attempt(scenario->event,
                                                         scenario->context);
    Maze qualityRepeatedMaze = original;
    ShiftSystem qualityRepeated(qualityRepeatedMaze, ShiftStrategy::Quality);
    const ShiftOutcome qualityAgain = qualityRepeated.attempt(
        scenario->event, scenario->context);
    if (!ValidResult(original, first, outcome, scenario->event.playerCell) ||
        !ValidResult(original, qualityMaze, qualityOutcome,
                     scenario->event.playerCell) ||
        !qualityAgain.success || qualityMaze.grid() != qualityRepeatedMaze.grid() ||
        qualityOutcome.closedCell != qualityAgain.closedCell ||
        qualityOutcome.openedCell != qualityAgain.openedCell ||
        qualityOutcome.openDistance > 3 ||
        qualityOutcome.closeDistance > 4 ||
        !VerifyShiftMatrixSnapshots(original, first) ||
        !VerifyShiftCollision(original, first, outcome.closedCell,
                              outcome.openedCell) ||
        !same.success || first.grid() != repeated.grid() ||
        outcome.closedCell != same.closedCell ||
        outcome.openedCell != same.openedCell ||
        outcome.candidatePairsTried !=
            outcome.candidatePairsRejected + 1 ||
        outcome.topologyRejections > outcome.candidatePairsRejected ||
        shift.topologyRevision() != 1 || shift.successCount() != 1 ||
        shift.failureCount() != 0 || shift.attemptCount() != 1 ||
        !shift.isShiftWall(outcome.closedCell)) return false;

    const auto afterFirst = first.grid();
    shift.attempt(scenario->event, scenario->context);
    if (shift.attemptCount() != 1 || first.grid() != afterFirst) return false;

    if (width >= 31) {
        const Maze beforeSecond = first;
        bool secondSucceeded = false;
        for (const auto& next : Scenarios(first)) {
            const ShiftOutcome second = shift.attempt(next.event, next.context);
            if (!second.success) continue;
            if (!ValidResult(beforeSecond, first, second,
                             next.event.playerCell) ||
                !VerifyShiftCollision(beforeSecond, first, second.closedCell,
                                      second.openedCell) ||
                shift.topologyRevision() != 2 || shift.successCount() != 2 ||
                !shift.isShiftWall(outcome.closedCell) ||
                !shift.isShiftWall(second.closedCell)) return false;
            secondSucceeded = true;
            break;
        }
        if (!secondSucceeded) {
            std::cerr << "No second valid SHIFT for seed " << seed << '\n';
            return false;
        }
    }

    const MazePosition start = original.start();
    const MazePosition exit = original.exit();
    if (original.shiftedCopy(start, outcome.openedCell,
                             scenario->event.playerCell) ||
        original.shiftedCopy(exit, outcome.openedCell,
                             scenario->event.playerCell) ||
        original.shiftedCopy({0, 1}, outcome.openedCell,
                             scenario->event.playerCell) ||
        original.shiftedCopy(scenario->event.playerCell,
                             outcome.openedCell, scenario->event.playerCell))
        return false;

    Maze rejected = original;
    ShiftSystem failed(rejected);
    auto badContext = scenario->context;
    badContext.playerRadius = badContext.cellSize;
    const auto failure = failed.attempt(scenario->event, badContext);
    if (failure.success || rejected.grid() != original.grid() ||
        failure.candidatePairsTried != failure.candidatePairsRejected ||
        failed.failureCount() != 1 || failed.topologyRevision() != 0)
        return false;

    Maze occupied = original;
    ShiftSystem occupiedShift(occupied);
    auto overlapping = scenario->context;
    overlapping.playerWorldX =
        (outcome.closedCell.x - (original.width() - 1) * 0.5f) *
        overlapping.cellSize;
    overlapping.playerWorldZ =
        (outcome.closedCell.y - (original.height() - 1) * 0.5f) *
        overlapping.cellSize;
    const ShiftOutcome alternate = occupiedShift.attempt(
        scenario->event, overlapping);
    if (alternate.success) {
        const float closedX = (alternate.closedCell.x -
            (original.width() - 1) * 0.5f) * overlapping.cellSize;
        const float closedZ = (alternate.closedCell.y -
            (original.height() - 1) * 0.5f) * overlapping.cellSize;
        const float reach = overlapping.cellSize * 0.5f +
            overlapping.playerRadius;
        if (alternate.closedCell == outcome.closedCell ||
            (std::abs(overlapping.playerWorldX - closedX) < reach &&
             std::abs(overlapping.playerWorldZ - closedZ) < reach))
            return false;
    } else if (occupied.grid() != original.grid()) {
        return false;
    }

    // Rebuilding the same seed after a run discards every persistent change.
    first.generate(seed);
    shift.reset();
    if (first.grid() != original.grid() || shift.topologyRevision() != 0 ||
        shift.successCount() != 0 || shift.attemptCount() != 0)
        return false;
    return true;
}

bool TestDetectorIntegration(const Maze& source) {
    for (const auto& scenario : Scenarios(source)) {
        if (scenario.event.wrongRouteDepth < 4) continue;
        Maze maze = source;
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        bool validWalk = true;
        for (std::size_t i = 1; i < scenario.routePrefix.size(); ++i)
            validWalk &= !detector.update(scenario.routePrefix[i], 0.0);
        for (MazePosition cell : scenario.wrongPath)
            validWalk &= !detector.update(cell, 0.0);
        if (!validWalk || !detector.confirmationActive()) continue;
        const auto event = detector.update(scenario.event.playerCell, 5.0);
        if (!event || !detector.cooldownActive() ||
            detector.cooldownRemaining() != 15.0) return false;
        ShiftSystem shift(maze);
        const auto result = shift.attempt(*event, scenario.context);
        if (!result.success) continue;
        if (shift.attemptCount() != 1 || shift.successCount() != 1 ||
            detector.update(event->playerCell, 1.0) ||
            detector.confirmationCount() != 1 ||
            detector.cooldownRemaining() != 14.0) return false;
        RouteTracker route;
        route.update(maze, event->playerCell);
        detector.recalculatePath(maze, event->playerCell,
                                 shift.topologyRevision());
        return detector.cooldownActive() &&
            detector.validRoute() == route.path() &&
            shift.topologyRevision() == 1 && maze.validate().ok();
    }
    std::cerr << "No confirmed MISSTEP produced a SHIFT on seed "
              << source.seed() << '\n';
    return false;
}

std::string ReadFile(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file),
            std::istreambuf_iterator<char>()};
}

std::string MarkedMatrix(const Maze& maze) {
    std::string matrix = maze.toBinaryMatrix();
    const int stride = maze.width() + 1;
    matrix[maze.start().y * stride + maze.start().x] = 'S';
    matrix[maze.exit().y * stride + maze.exit().x] = 'E';
    return matrix;
}

bool TestCommittedMatrixReporting() {
    Maze maze(31, 25);
    maze.generate(12622638950133811360ULL);
    const Maze original = maze;
    const auto firstScenario = FirstSuccessful(maze);
    if (!firstScenario) return false;

    const auto directory = std::filesystem::temp_directory_path() /
        ("misstep_shift_reporting_" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directory(directory);
    const auto startPath = directory / "start_matrix.txt";
    const auto visualPath = directory / "start_matrix_visual.txt";
    const auto endPath = directory / "end_matrix.txt";
    const auto write = [](const std::filesystem::path& path,
                          const std::string& data) {
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        file << data;
        return file.good();
    };
    const std::string startBinary = original.toBinaryMatrix();
    const std::string startVisual = MarkedMatrix(original);
    bool good = write(startPath, startBinary) &&
                write(visualPath, startVisual) && write(endPath, startBinary);

    ShiftSystem shift(maze);
    std::ostringstream console;
    const auto inspect = [&](const ShiftOutcome& outcome, MazePosition player,
                             const Maze& previous) {
        const std::size_t begin = console.str().size();
        if (!ReportShiftOutcome(maze, outcome, previous.validate(), player,
                                endPath, console))
            return false;
        const std::string printed = console.str().substr(begin);
        const std::string marked = MarkedMatrix(maze);
        const MazeMetrics before = previous.validate().metrics;
        const MazeMetrics after = maze.validate().metrics;
        std::ostringstream expectedMetrics;
        expectedMetrics << "Topology before -> after: walkable "
            << before.walkableCells << " -> " << after.walkableCells
            << ", dead ends " << before.deadEnds << " -> " << after.deadEnds
            << ", junctions " << before.junctions << " -> " << after.junctions
            << ", cycles " << before.independentCycles << " -> "
            << after.independentCycles
            << ", start-exit BFS " << before.shortestPathLength << " -> "
            << after.shortestPathLength
            << ", open 2x2 " << before.openTwoByTwoBlocks << " -> "
            << after.openTwoByTwoBlocks;
        int differences = 0;
        for (int y = 0; y < maze.height(); ++y)
            for (int x = 0; x < maze.width(); ++x)
                differences += previous.cell(x, y) != maze.cell(x, y);
        return differences == 2 &&
            std::count(marked.begin(), marked.end(), 'S') == 1 &&
            std::count(marked.begin(), marked.end(), 'E') == 1 &&
            previous.cell(outcome.closedCell.x, outcome.closedCell.y) == 1 &&
            maze.cell(outcome.closedCell.x, outcome.closedCell.y) == 0 &&
            previous.cell(outcome.openedCell.x, outcome.openedCell.y) == 0 &&
            maze.cell(outcome.openedCell.x, outcome.openedCell.y) == 1 &&
            printed.find("========== SHIFT #" +
                         std::to_string(outcome.topologyRevision) +
                         " ==========") == 0 &&
            printed.find("Seed: " + std::to_string(maze.seed()) + "\n") !=
                std::string::npos &&
            printed.find("Player: (" + std::to_string(player.x) + "," +
                         std::to_string(player.y) + ")\n") != std::string::npos &&
            printed.find("Closed: (" + std::to_string(outcome.closedCell.x) +
                         "," + std::to_string(outcome.closedCell.y) +
                         ") [1 -> 0]\n") != std::string::npos &&
            printed.find("Opened: (" + std::to_string(outcome.openedCell.x) +
                         "," + std::to_string(outcome.openedCell.y) +
                         ") [0 -> 1]\n") != std::string::npos &&
            printed.find("Validation: OK\n") != std::string::npos &&
            printed.find(expectedMetrics.str()) != std::string::npos &&
            printed.find("CURRENT MAZE:\n" + marked +
                         "\n========== SHIFT_SUCCESS ==========") !=
                std::string::npos &&
            ReadFile(endPath) == maze.toBinaryMatrix() &&
            ReadFile(startPath) == startBinary &&
            ReadFile(visualPath) == startVisual;
    };

    const ShiftOutcome first = shift.attempt(firstScenario->event,
                                             firstScenario->context);
    good &= first.success && inspect(first, firstScenario->event.playerCell,
                                     original);
    const Maze afterFirst = maze;
    bool secondSucceeded = false;
    std::optional<MisstepConfirmed> secondEvent;
    for (const auto& scenario : Scenarios(maze)) {
        const ShiftOutcome second = shift.attempt(scenario.event,
                                                  scenario.context);
        if (!second.success) continue;
        secondSucceeded = inspect(second, scenario.event.playerCell, afterFirst) &&
                          second.topologyRevision == 2 &&
                          maze.cell(first.closedCell.x, first.closedCell.y) == 0;
        secondEvent = scenario.event;
        break;
    }
    good &= secondSucceeded;

    const std::string beforeFailure = maze.toBinaryMatrix();
    const std::string endBeforeFailure = ReadFile(endPath);
    std::optional<ShiftOutcome> failure;
    MazePosition failedPlayer{};
    for (const auto& scenario : Scenarios(maze)) {
        const auto sameBranch = [](const MisstepConfirmed& a,
                                   const MisstepConfirmed& b) {
            return a.junction == b.junction && a.wrongBranch == b.wrongBranch;
        };
        if (sameBranch(scenario.event, firstScenario->event) ||
            (secondEvent && sameBranch(scenario.event, *secondEvent))) continue;
        auto badContext = scenario.context;
        badContext.playerRadius = badContext.cellSize;
        failure = shift.attempt(scenario.event, badContext);
        failedPlayer = badContext.playerCell;
        break;
    }
    const std::size_t consoleBeforeFailure = console.str().size();
    good &= failure && !failure->success &&
            failure->reason == "invalid closure context" &&
            ReportShiftOutcome(maze, *failure, maze.validate(), failedPlayer,
                               endPath, console) &&
            console.str().substr(consoleBeforeFailure).find("SHIFT_FAILED") == 0 &&
            console.str().substr(consoleBeforeFailure).find("CURRENT MAZE:") ==
                std::string::npos &&
            shift.topologyRevision() == 2 &&
            maze.toBinaryMatrix() == beforeFailure &&
            ReadFile(endPath) == endBeforeFailure &&
            ReadFile(startPath) == startBinary &&
            ReadFile(visualPath) == startVisual;

    std::filesystem::remove(startPath);
    std::filesystem::remove(visualPath);
    std::filesystem::remove(endPath);
    std::filesystem::remove(directory);
    return good;
}
} // namespace

bool RunShiftTests() {
    const std::array<std::array<std::uint64_t, 3>, 3> cases{{
        {{15, 15, 42}}, {{31, 25, 12622638950133811360ULL}},
        {{41, 31, 1337}},
    }};
    for (const auto& item : cases) {
        if (!CheckSeed(static_cast<int>(item[0]), static_cast<int>(item[1]),
                       item[2])) return false;
    }
    Maze integration(31, 25);
    integration.generate(12622638950133811360ULL);
    if (!TestDetectorIntegration(integration) ||
        !TestCommittedMatrixReporting()) return false;
    std::cout << "PASS: SHIFT atomic pairs, topology/footprint guards, "
                 "determinism, confirmed-MISSTEP integration, route rebuilding, "
                 "revision, duplicate guard, complete console/end-matrix "
                 "snapshots across two commits and one failure, "
                 "and same-seed restart across small/large mazes.\n";
    return true;
}

bool RunShiftTopologyAudit() {
    const std::uint64_t regressionSeed = 12840075339830510552ULL;
    Maze replay(31, 25);
    replay.generate(regressionSeed);
    const std::array<std::pair<MazePosition, MazePosition>, 4> logged{{
        {{1, 3}, {5, 2}}, {{13, 2}, {14, 3}},
        {{15, 13}, {20, 13}}, {{11, 1}, {7, 2}},
    }};
    struct Expected { int deadEnds, junctions, cycles, path; };
    const std::array<Expected, 5> expected{{
        {37, 45, 5, 63}, {39, 45, 4, 63},
        {40, 45, 4, 63}, {42, 47, 4, 63},
        {43, 48, 4, 79},
    }};
    const auto report = [](const char* series, std::uint64_t seed,
                           int revision, const Maze& maze,
                           MazePosition closed, MazePosition opened) {
        const MazeValidation v = maze.validate();
        const MazeMetrics& m = v.metrics;
        int nearbyJunctions = 0;
        int reachableJunctions = 0;
        for (int y = 1; y < maze.height() - 1; ++y)
            for (int x = 1; x < maze.width() - 1; ++x) {
                if (!maze.isWalkable(x, y)) continue;
                int degree = 0;
                for (MazePosition d : kNeighbors)
                    degree += maze.isWalkable(x + d.x, y + d.y);
                if (degree < 3) continue;
                const auto path = FindShortestPath(maze, maze.start(), {x, y});
                if (!path.empty()) {
                    ++reachableJunctions;
                    nearbyJunctions += path.size() - 1 <= 20;
                }
            }
        std::cout << series << ',' << seed << ',' << revision << ','
                  << closed.x << ':' << closed.y << ',' << opened.x << ':'
                  << opened.y << ',' << m.walkableCells << ',' << m.deadEnds
                  << ',' << m.junctions << ',' << m.independentCycles << ','
                  << m.shortestPathLength << ',' << m.longestCorridorSegment
                  << ',' << m.openTwoByTwoBlocks << ',' << reachableJunctions
                  << ',' << nearbyJunctions << ',' << (v.ok() ? "OK" : "FAIL")
                  << '\n';
        return v.ok();
    };
    std::cout << "series,seed,revision,closed,opened,walkable,dead_ends,"
                 "junctions,cycles,start_exit_bfs,longest_corridor,open_2x2,"
                 "reachable_junctions,junctions_within_20_from_start,validation\n";
    bool valid = report("logged", regressionSeed, 0, replay, {}, {});
    const auto expectedRevision = [&](std::size_t revision) {
        const auto& m = replay.validate().metrics;
        const auto& e = expected[revision];
        return m.walkableCells == 364 && m.deadEnds == e.deadEnds &&
            m.junctions == e.junctions && m.independentCycles == e.cycles &&
            m.shortestPathLength == e.path && m.openTwoByTwoBlocks == 0;
    };
    valid &= expectedRevision(0);
    for (std::size_t i = 0; i < logged.size(); ++i) {
        const auto [closed, opened] = logged[i];
        auto next = replay.shiftedCopy(closed, opened, replay.start());
        if (!next) {
            std::cerr << "Logged transaction " << i + 1
                      << " rejected by current topology validation\n";
            return false;
        }
        replay = std::move(*next);
        valid &= report("logged", regressionSeed, static_cast<int>(i + 1),
                        replay, closed, opened);
        valid &= expectedRevision(i + 1);
    }
    const auto& final = replay.validate().metrics;
    valid &= final.walkableCells == 364 && final.independentCycles == 4 &&
             final.deadEnds == 43 && final.junctions == 48 &&
             final.shortestPathLength == 79 && final.openTwoByTwoBlocks == 0;

    const std::array<std::uint64_t, 12> seeds{{
        42ULL, 1337ULL, 2024ULL, 12345ULL,
        12622638950133811360ULL, regressionSeed,
        10839698101351714703ULL, 110524283019084735ULL,
        456789ULL, 987654321ULL, 314159265ULL, 271828182ULL,
    }};
    int successful = 0;
    int attempts = 0;
    int seedsWithFour = 0;
    for (const std::uint64_t seed : seeds) {
        Maze maze(31, 25);
        maze.generate(seed);
        ShiftSystem shift(maze);
        valid &= report("candidate", seed, 0, maze, {}, {});
        int successesThisSeed = 0;
        for (int revision = 1; revision <= 4; ++revision) {
            bool changed = false;
            for (const auto& scenario : Scenarios(maze)) {
                if (scenario.event.wrongRouteDepth < 4) continue;
                const ShiftOutcome outcome = shift.attempt(
                    scenario.event, scenario.context);
                ++attempts;
                if (!outcome.success) continue;
                changed = true;
                ++successful;
                ++successesThisSeed;
                valid &= report("candidate", seed, revision, maze,
                                outcome.closedCell, outcome.openedCell);
                break;
            }
            if (!changed) break;
        }
        seedsWithFour += successesThisSeed == 4;
    }
    std::cout << "AUDIT SUMMARY seeds=" << seeds.size()
              << " attempts=" << attempts << " successes=" << successful
              << " seeds_with_four=" << seedsWithFour << '\n';
    std::cout << (valid ? "PASS" : "FAIL")
              << ": logged SHIFT replay and candidate-context topology audit\n";
    return valid;
}

struct StressSummary {
    int confirmed = 0;
    int successes = 0;
    int failures = 0;
    int runsWith15 = 0;
    std::size_t rejectedPairs = 0;
    std::size_t topologyRejections = 0;
};

bool RunStressBatch(ShiftStrategy strategy, std::ostream& csv,
                    bool writeHeader, bool abFormat,
                    StressSummary& summary) {
    const char* strategyName = strategy == ShiftStrategy::Original
        ? "ORIGINAL" : "QUALITY";
    if (writeHeader) {
    if (abFormat) csv << "experiment,strategy,";
    csv << "seed,record_type,event_index,shift_index,player_x,player_y,"
           "closed_x,closed_y,opened_x,opened_y,walkable,connected_components,"
           "dead_ends,junctions,cycles,longest_corridor,start_exit_bfs,"
           "player_exit_bfs,player_exit_bfs_before,open_2x2,candidate_pairs_tried,"
           "candidate_pairs_rejected,topology_rejections,failure_reason,"
           "validation_ok";
    if (abFormat) csv << ",selection_ms,open_distance,close_distance,"
                          "close_to_wrong_branch,on_decision_path";
    csv << '\n';
    }
    const auto components = [](const Maze& maze) {
        std::vector<unsigned char> seen(maze.grid().size(), 0);
        int count = 0;
        for (int y = 0; y < maze.height(); ++y)
            for (int x = 0; x < maze.width(); ++x) {
                const MazePosition origin{x, y};
                if (!maze.isWalkable(x, y) || seen[Index(maze, origin)])
                    continue;
                ++count;
                std::deque<MazePosition> queue{origin};
                seen[Index(maze, origin)] = 1;
                while (!queue.empty()) {
                    const MazePosition cell = queue.front();
                    queue.pop_front();
                    for (MazePosition d : kNeighbors) {
                        const MazePosition next{cell.x + d.x, cell.y + d.y};
                        if (!maze.isWalkable(next.x, next.y) ||
                            seen[Index(maze, next)]) continue;
                        seen[Index(maze, next)] = 1;
                        queue.push_back(next);
                    }
                }
            }
        return count;
    };
    const auto write = [&](std::uint64_t seed, const char* type,
                           int eventIndex, const Maze& maze,
                           MazePosition player, const ShiftOutcome* outcome,
                           int playerDistanceBefore) {
        const MazeValidation v = maze.validate();
        const MazeMetrics& m = v.metrics;
        const auto playerPath = FindShortestPath(maze, player, maze.exit());
        const int componentCount = components(maze);
        const int playerDistance = playerPath.empty() ? -1 :
            static_cast<int>(playerPath.size()) - 1;
        if (abFormat) csv << "independent," << strategyName << ',';
        csv << seed << ',' << type << ',' << eventIndex << ','
            << (outcome ? outcome->topologyRevision : 0) << ','
            << player.x << ',' << player.y << ',';
        if (outcome && outcome->success)
            csv << outcome->closedCell.x << ',' << outcome->closedCell.y
                << ',' << outcome->openedCell.x << ',' << outcome->openedCell.y;
        else csv << ",,,";
        csv << ',' << m.walkableCells << ',' << componentCount << ','
            << m.deadEnds << ',' << m.junctions << ',' << m.independentCycles
            << ',' << m.longestCorridorSegment << ',' << m.shortestPathLength
            << ',' << playerDistance << ',' << playerDistanceBefore << ','
            << m.openTwoByTwoBlocks << ','
            << (outcome ? outcome->candidatePairsTried : 0) << ','
            << (outcome ? outcome->candidatePairsRejected : 0) << ','
            << (outcome ? outcome->topologyRejections : 0) << ','
            << (outcome && !outcome->success ? outcome->reason : "") << ','
            << (v.ok() && componentCount == 1 && playerDistance >= 0 ? 1 : 0);
        if (abFormat) csv << ','
            << (outcome ? outcome->selectionMilliseconds : 0.0) << ','
            << (outcome ? outcome->openDistance : -1) << ','
            << (outcome ? outcome->closeDistance : -1) << ','
            << (outcome ? outcome->closeToWrongBranch : -1) << ','
            << (outcome && outcome->closeOnDecisionPath ? 1 : 0);
        csv << '\n';
        return v.ok() && componentCount == 1 && playerDistance >= 0;
    };
    const auto walk = [](MisstepDetector& detector,
                         const std::vector<MazePosition>& path,
                         MazePosition& current) {
        for (std::size_t i = 1; i < path.size(); ++i) {
            // Cell-by-cell movement uses zero elapsed virtual time. Grace and
            // cooldown are advanced explicitly; this is not a speed simulation.
            if (detector.update(path[i], 0.0)) return false;
            current = path[i];
        }
        return true;
    };

    int confirmed = 0, successes = 0, failures = 0, runsWith15 = 0;
    std::size_t rejectedPairs = 0, topologyRejections = 0;
    bool valid = true;
    for (int run = 0; run < 200; ++run) {
        const std::uint64_t seed = run == 0 ? 12840075339830510552ULL :
            run == 1 ? 5129419251716789091ULL :
            static_cast<std::uint64_t>(100000 + run - 2);
        Maze maze(31, 25);
        maze.generate(seed);
        if (run <= 1) {
            const auto& baseline = maze.validate().metrics;
            valid &= baseline.deadEnds == 37 &&
                     baseline.junctions == (run == 0 ? 45 : 41) &&
                     baseline.independentCycles == (run == 0 ? 5 : 6) &&
                     baseline.shortestPathLength == (run == 0 ? 63 : 62);
        }
        MisstepDetector detector;
        detector.reset(maze, maze.start());
        ShiftSystem shift(maze, strategy);
        RouteTracker route;
        route.update(maze, maze.start());
        MazePosition current = maze.start();
        valid &= write(seed, "baseline", 0, maze, current, nullptr,
                       static_cast<int>(maze.validate().metrics.shortestPathLength));
        std::set<std::array<int, 4>> usedBranches;
        int eventsThisRun = 0;
        for (int slot = 0; slot < 15; ++slot) {
            if (detector.cooldownActive()) {
                detector.update(current, detector.cooldownRemaining());
                if (detector.cooldownActive()) { valid = false; break; }
            }
            const auto& validRoute = detector.validRoute();
            if (validRoute.empty()) { valid = false; break; }
            const MazePosition routeOrigin = validRoute.front();
            bool gotEvent = false;
            for (const Scenario& scenario : Scenarios(maze, routeOrigin)) {
                if (scenario.event.wrongRouteDepth < 4) continue;
                const auto key = std::array<int, 4>{
                    scenario.event.junction.x, scenario.event.junction.y,
                    scenario.event.wrongBranch.x,
                    scenario.event.wrongBranch.y};
                if (usedBranches.contains(key)) continue;
                const auto returnPath = FindShortestPath(maze, current,
                                                         routeOrigin);
                if (returnPath.empty() ||
                    !walk(detector, returnPath, current) ||
                    !walk(detector, scenario.routePrefix, current) ||
                    scenario.wrongPath.empty() ||
                    detector.update(scenario.wrongPath.front(), 0.0)) {
                    valid = false;
                    break;
                }
                current = scenario.wrongPath.front();
                if (!walk(detector, scenario.wrongPath, current)) {
                    valid = false;
                    break;
                }
                const auto event = detector.update(current, 5.0);
                if (!event) continue;
                if (!detector.cooldownActive() ||
                    event->playerCell != current) {
                    valid = false;
                    break;
                }
                usedBranches.insert(key);
                gotEvent = true;
                ++confirmed;
                ++eventsThisRun;
                ShiftContext context = scenario.context;
                context.playerCell = current;
                context.previousCell = detector.previousCell();
                context.playerWorldX =
                    (current.x - (maze.width() - 1) * 0.5f) * 3.0f;
                context.playerWorldZ =
                    (current.y - (maze.height() - 1) * 0.5f) * 3.0f;
                const Maze before = maze;
                const auto beforePlayerPath = FindShortestPath(
                    before, current, before.exit());
                const int beforePlayerDistance = beforePlayerPath.empty() ? -1 :
                    static_cast<int>(beforePlayerPath.size()) - 1;
                const ShiftOutcome outcome = shift.attempt(*event, context);
                rejectedPairs += outcome.candidatePairsRejected;
                topologyRejections += outcome.topologyRejections;
                if (outcome.success) {
                    ++successes;
                    valid &= ValidResult(before, maze, outcome, current);
                    detector.recalculatePath(maze, current,
                                             shift.topologyRevision());
                    route.reset();
                    route.update(maze, current);
                    valid &= !route.path().empty() &&
                             route.path().back() == maze.exit();
                } else {
                    ++failures;
                    valid &= before.grid() == maze.grid();
                }
                valid &= write(seed, outcome.success ? "success" : "failure",
                               eventsThisRun, maze, current, &outcome,
                               beforePlayerDistance);
                break;
            }
            if (!valid || !gotEvent) break;
        }
        runsWith15 += eventsThisRun == 15;
        if (!valid) break;
    }
    csv.flush();
    valid &= csv.good() && confirmed == successes + failures;
    summary = {confirmed, successes, failures, runsWith15,
               rejectedPairs, topologyRejections};
    return valid;
}

bool RunShiftStressTest() {
    const std::filesystem::path csvPath =
        std::filesystem::path("debug") / "shift_stress_test.csv";
    std::filesystem::create_directories(csvPath.parent_path());
    std::ofstream csv(csvPath, std::ios::binary | std::ios::trunc);
    if (!csv) return false;
    StressSummary summary;
    const bool valid = RunStressBatch(ShiftStrategy::Original, csv,
                                      true, false, summary);
    std::cout << "STRESS SUMMARY runs=200 confirmed=" << summary.confirmed
              << " success=" << summary.successes
              << " failed=" << summary.failures
              << " runs_with_15=" << summary.runsWith15
              << " rejected_pairs=" << summary.rejectedPairs
              << " topology_rejections=" << summary.topologyRejections
              << " csv=" << csvPath.string() << '\n'
              << (valid ? "PASS" : "FAIL")
              << ": connected, reachable, collision-safe cumulative SHIFTs\n";
    return valid;
}

bool RunShiftQualityAB() {
    const std::filesystem::path path =
        std::filesystem::path("debug") / "shift_quality_ab.csv";
    std::filesystem::create_directories(path.parent_path());
    std::ofstream csv(path, std::ios::binary | std::ios::trunc);
    if (!csv) return false;
    StressSummary original, quality;
    bool valid = RunStressBatch(ShiftStrategy::Original, csv,
                                true, true, original);
    std::cout << "A/B ORIGINAL: confirmed=" << original.confirmed
              << " success=" << original.successes
              << " failed=" << original.failures << std::endl;
    if (!valid) return false;
    valid &= RunStressBatch(ShiftStrategy::Quality, csv,
                             false, true, quality);
    std::cout << "A/B QUALITY: confirmed=" << quality.confirmed
              << " success=" << quality.successes
              << " failed=" << quality.failures << std::endl;
    if (!valid) return false;

    int paired = 0, differentPairs = 0;
    const auto writePaired = [&](std::uint64_t seed, const char* strategy,
                                 const char* recordType, const Maze& maze,
                                 MazePosition player,
                                 const ShiftOutcome* outcome,
                                 int beforePlayerDistance) {
        const MazeValidation v = maze.validate();
        const MazeMetrics& m = v.metrics;
        const auto playerPath = FindShortestPath(maze, player, maze.exit());
        const int playerDistance = playerPath.empty() ? -1 :
            static_cast<int>(playerPath.size()) - 1;
        csv << "paired," << strategy << ',' << seed << ',' << recordType
            << ",1," << (outcome ? outcome->topologyRevision : 0)
            << ',' << player.x << ',' << player.y << ',';
        if (outcome && outcome->success)
            csv << outcome->closedCell.x << ',' << outcome->closedCell.y
                << ',' << outcome->openedCell.x << ',' << outcome->openedCell.y;
        else csv << ",,,";
        csv << ',' << m.walkableCells << ','
            << (v.allWalkableConnected ? 1 : 2) << ',' << m.deadEnds
            << ',' << m.junctions << ',' << m.independentCycles
            << ',' << m.longestCorridorSegment << ',' << m.shortestPathLength
            << ',' << playerDistance << ',' << beforePlayerDistance
            << ',' << m.openTwoByTwoBlocks << ','
            << (outcome ? outcome->candidatePairsTried : 0) << ','
            << (outcome ? outcome->candidatePairsRejected : 0) << ','
            << (outcome ? outcome->topologyRejections : 0) << ','
            << (outcome && !outcome->success ? outcome->reason : "")
            << ',' << (v.ok() && playerDistance >= 0 ? 1 : 0)
            << ',' << (outcome ? outcome->selectionMilliseconds : 0.0)
            << ',' << (outcome ? outcome->openDistance : -1)
            << ',' << (outcome ? outcome->closeDistance : -1)
            << ',' << (outcome ? outcome->closeToWrongBranch : -1)
            << ',' << (outcome && outcome->closeOnDecisionPath ? 1 : 0)
            << '\n';
        return v.ok() && playerDistance >= 0;
    };
    for (int run = 0; run < 200; ++run) {
        const std::uint64_t seed = run == 0 ? 12840075339830510552ULL :
            run == 1 ? 5129419251716789091ULL :
            static_cast<std::uint64_t>(100000 + run - 2);
        Maze base(31, 25);
        base.generate(seed);
        std::optional<MisstepConfirmed> confirmedEvent;
        ShiftContext context;
        for (const Scenario& scenario : Scenarios(base)) {
            if (scenario.event.wrongRouteDepth < 4) continue;
            MisstepDetector detector;
            detector.reset(base, base.start());
            for (std::size_t i = 1; i < scenario.routePrefix.size(); ++i)
                detector.update(scenario.routePrefix[i], 0.0);
            for (MazePosition cell : scenario.wrongPath)
                detector.update(cell, 0.0);
            confirmedEvent = detector.update(scenario.event.playerCell, 5.0);
            if (!confirmedEvent) continue;
            context = scenario.context;
            context.previousCell = detector.previousCell();
            break;
        }
        if (!confirmedEvent) {
            std::cerr << "No paired MISSTEP event for seed " << seed << '\n';
            return false;
        }
        const auto beforePath = FindShortestPath(
            base, confirmedEvent->playerCell, base.exit());
        if (beforePath.empty()) return false;
        const int playerDistance = static_cast<int>(beforePath.size()) - 1;
        Maze originalMaze = base, qualityMaze = base;
        ShiftSystem originalShift(originalMaze, ShiftStrategy::Original);
        ShiftSystem qualityShift(qualityMaze, ShiftStrategy::Quality);
        valid &= writePaired(seed, "ORIGINAL", "baseline", base,
                             confirmedEvent->playerCell, nullptr,
                             playerDistance);
        valid &= writePaired(seed, "QUALITY", "baseline", base,
                             confirmedEvent->playerCell, nullptr,
                             playerDistance);
        const ShiftOutcome o = originalShift.attempt(*confirmedEvent, context);
        const ShiftOutcome q = qualityShift.attempt(*confirmedEvent, context);
        valid &= o.success == q.success;
        valid &= o.success
            ? ValidResult(base, originalMaze, o, confirmedEvent->playerCell)
            : originalMaze.grid() == base.grid();
        valid &= q.success
            ? ValidResult(base, qualityMaze, q, confirmedEvent->playerCell)
            : qualityMaze.grid() == base.grid();
        valid &= writePaired(seed, "ORIGINAL",
                             o.success ? "success" : "failure", originalMaze,
                             confirmedEvent->playerCell, &o, playerDistance);
        valid &= writePaired(seed, "QUALITY",
                             q.success ? "success" : "failure", qualityMaze,
                             confirmedEvent->playerCell, &q, playerDistance);
        differentPairs += o.success && q.success &&
            (o.closedCell != q.closedCell || o.openedCell != q.openedCell);
        ++paired;
    }
    csv.flush();
    valid &= csv.good() && paired == 200;
    std::cout << "A/B PAIRED: contexts=" << paired
              << " differing_pairs=" << differentPairs
              << " csv=" << path.string() << '\n'
              << (valid ? "PASS" : "FAIL")
              << ": strategy comparison and topology invariants\n";
    return valid;
}
