#include "enemy_roam.hpp"
#include "game_lifecycle.hpp"
#include "misstep_detector.hpp"
#include "route_tracker.hpp"
#include "shift_system.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <optional>
#include <vector>

namespace {
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

int Distance(MazePosition a, MazePosition b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) * maze.width() + cell.x;
}

MazePosition CellAt(const Maze& maze, std::size_t index) {
    return {static_cast<int>(index % maze.width()),
            static_cast<int>(index / maze.width())};
}

float WorldX(const Maze& maze, MazePosition cell) {
    return (cell.x - (maze.width() - 1) * 0.5f) * 3.0f;
}

float WorldZ(const Maze& maze, MazePosition cell) {
    return (cell.y - (maze.height() - 1) * 0.5f) * 3.0f;
}

bool ValidPath(const Maze& maze, const EnemyRoam& enemy) {
    const auto& path = enemy.path();
    if (path.empty() || !enemy.targetCell() ||
        path.back() != *enemy.targetCell() ||
        std::find(path.begin(), path.end(), enemy.currentCell(maze)) ==
            path.end() || enemy.waypointIndex() > path.size()) return false;
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (!maze.isWalkable(path[i].x, path[i].y)) return false;
        if (i && Distance(path[i], path[i - 1]) != 1) return false;
    }
    return true;
}

bool TestSpawnAndPatrol() {
    for (std::uint64_t seed : {42ULL, 1337ULL, 12622638950133811360ULL}) {
        Maze maze(31, 25);
        maze.generate(seed);
        EnemyRoam enemy;
        enemy.reset(maze, seed);
        if (!maze.isWalkable(enemy.spawnCell().x, enemy.spawnCell().y) ||
            enemy.spawnCell() == maze.start() ||
            enemy.spawnCell() == maze.exit() ||
            !enemy.footprintClear(maze) || !ValidPath(maze, enemy)) return false;
        const int spawnDistance = static_cast<int>(FindShortestPath(
            maze, maze.start(), enemy.spawnCell()).size()) - 1;
        const auto baseline = FindShortestPath(maze, maze.start(), maze.exit());
        if (enemy.knownPatrolRoute().size() != (baseline.size() + 1) / 2 ||
            !std::equal(enemy.knownPatrolRoute().begin(),
                        enemy.knownPatrolRoute().end(), baseline.begin()) ||
            enemy.spawnCell() != enemy.knownPatrolRoute().back() ||
            std::find(enemy.knownPatrolRoute().begin(),
                      enemy.knownPatrolRoute().end(), *enemy.targetCell()) ==
                enemy.knownPatrolRoute().end()) return false;
        if (spawnDistance < 10 || enemy.speed() != 3.8f) return false;
        const int patrolDistance = static_cast<int>(enemy.path().size()) - 1;
        if (patrolDistance < 4 || patrolDistance > 12) return false;

        EnemyRoam replay;
        replay.reset(maze, seed);
        if (replay.spawnCell() != enemy.spawnCell() ||
            replay.targetCell() != enemy.targetCell() ||
            replay.path() != enemy.path()) return false;
        for (int frame = 0; frame < 12000; ++frame) {
            enemy.update(maze, 1.0 / 120.0);
            replay.update(maze, 1.0 / 120.0);
            if (enemy.currentCell(maze) != replay.currentCell(maze) ||
                enemy.state() != EnemyState::Roam ||
                enemy.targetCell() != replay.targetCell() ||
                (enemy.targetCell() &&
                 std::find(enemy.knownPatrolRoute().begin(),
                           enemy.knownPatrolRoute().end(), *enemy.targetCell()) ==
                     enemy.knownPatrolRoute().end()) ||
                std::abs(enemy.worldX() - replay.worldX()) > 1e-6f ||
                std::abs(enemy.worldZ() - replay.worldZ()) > 1e-6f ||
                !enemy.footprintClear(maze)) return false;
        }
        if (enemy.targetsChosen() < 3 || !ValidPath(maze, enemy)) return false;
        enemy.reset(maze, seed);
        if (enemy.spawnCell() != replay.spawnCell() ||
            enemy.targetsChosen() != 1) return false;
        EnemyRoam fresh;
        fresh.reset(maze, seed);
        if (enemy.targetCell() != fresh.targetCell() ||
            enemy.path() != fresh.path()) return false;
    }
    return true;
}

bool TestFrameRatesAndScale() {
    Maze maze(31, 25);
    maze.generate(42);
    std::array<EnemyRoam, 3> enemies;
    const std::array<int, 3> rates{{30, 60, 144}};
    for (EnemyRoam& enemy : enemies) enemy.reset(maze, maze.seed());
    for (std::size_t i = 0; i < enemies.size(); ++i) {
        for (int frame = 0; frame < rates[i] * 30; ++frame)
            enemies[i].update(maze, 1.0 / rates[i]);
    }
    for (std::size_t i = 1; i < enemies.size(); ++i) {
        const float difference = std::hypot(
            enemies[0].worldX() - enemies[i].worldX(),
            enemies[0].worldZ() - enemies[i].worldZ());
        if (difference > 0.12f ||
            enemies[0].targetCell() != enemies[i].targetCell()) {
            std::cerr << "Frame-rate difference=" << difference
                      << " rates=30/" << rates[i] << " targets="
                      << enemies[0].targetsChosen() << '/'
                      << enemies[i].targetsChosen() << " positions=("
                      << enemies[0].worldX() << ',' << enemies[0].worldZ()
                      << ")/(" << enemies[i].worldX() << ','
                      << enemies[i].worldZ() << ")\n";
            return false;
        }
    }
    const MazePosition before = enemies[0].currentCell(maze);
    enemies[0].setCellSize(1.5f);
    if (enemies[0].currentCell(maze) != before ||
        !enemies[0].footprintClear(maze)) {
        std::cerr << "Small-scale coordinate/footprint failure\n";
        return false;
    }
    enemies[0].setCellSize(4.0f);
    if (enemies[0].currentCell(maze) != before ||
        !enemies[0].footprintClear(maze)) {
        std::cerr << "Large-scale coordinate/footprint failure\n";
        return false;
    }
    return true;
}

struct ShiftScenario {
    MisstepConfirmed event;
    ShiftContext context;
};

std::optional<ShiftScenario> FindShiftScenario(const Maze& maze) {
    MisstepDetector detector;
    detector.reset(maze, maze.start());
    const auto route = detector.validRoute();
    const std::size_t count = static_cast<std::size_t>(maze.width()) *
                              maze.height();
    for (std::size_t i = 2; i + 1 < route.size(); ++i) {
        const MazePosition junction = route[i];
        int degree = 0;
        for (MazePosition offset : kNeighbors)
            degree += maze.isWalkable(junction.x + offset.x,
                                      junction.y + offset.y) ? 1 : 0;
        if (degree < 3) continue;
        for (MazePosition offset : kNeighbors) {
            const MazePosition branch{junction.x + offset.x,
                                      junction.y + offset.y};
            if (!maze.isWalkable(branch.x, branch.y) ||
                branch == route[i - 1] || branch == route[i + 1] ||
                detector.distanceFromValidRoute(branch) <= 0) continue;
            std::vector<int> parent(count, -1);
            std::deque<MazePosition> queue{branch};
            parent[Index(maze, branch)] = static_cast<int>(Index(maze, junction));
            while (!queue.empty()) {
                const MazePosition cell = queue.front();
                queue.pop_front();
                if (detector.distanceFromValidRoute(cell) >= 4 &&
                    !detector.isDeadEnd(cell)) {
                    std::vector<MazePosition> wrongPath;
                    std::size_t cursor = Index(maze, cell);
                    for (;;) {
                        wrongPath.push_back(CellAt(maze, cursor));
                        if (cursor == Index(maze, branch)) break;
                        cursor = static_cast<std::size_t>(parent[cursor]);
                    }
                    std::reverse(wrongPath.begin(), wrongPath.end());
                    detector.reset(maze, maze.start());
                    for (std::size_t n = 1; n <= i; ++n)
                        detector.update(route[n], 0.0);
                    for (MazePosition step : wrongPath)
                        detector.update(step, 0.0);
                    const auto event = detector.update(cell, 5.0);
                    if (!event) return std::nullopt;
                    const MazePosition previous = wrongPath.size() > 1
                        ? wrongPath[wrongPath.size() - 2] : junction;
                    return ShiftScenario{*event,
                        {cell, previous, std::nullopt,
                         WorldX(maze, cell), WorldZ(maze, cell), 3.0f, 0.64f}};
                }
                for (MazePosition nextOffset : kNeighbors) {
                    const MazePosition next{cell.x + nextOffset.x,
                                            cell.y + nextOffset.y};
                    if (!maze.isWalkable(next.x, next.y) ||
                        detector.distanceFromValidRoute(next) <= 0 ||
                        parent[Index(maze, next)] >= 0) continue;
                    parent[Index(maze, next)] = static_cast<int>(Index(maze, cell));
                    queue.push_back(next);
                }
            }
        }
    }
    return std::nullopt;
}

bool TestShiftIntegration() {
    for (std::uint64_t seed : {12622638950133811360ULL, 42ULL, 1337ULL}) {
        Maze original(31, 25);
        original.generate(seed);
        const auto scenario = FindShiftScenario(original);
        if (!scenario) continue;
        EnemyRoam enemy;
        enemy.reset(original, seed);
        enemy.update(original, 0.5);
        Maze maze = original;
        ShiftSystem shift(maze);
        ShiftContext context = scenario->context;
        context.enemyCell = enemy.currentCell(maze);
        context.enemyWorldX = enemy.worldX();
        context.enemyWorldZ = enemy.worldZ();
        context.enemyRadius = enemy.collisionRadius();
        const auto initialTarget = enemy.targetCell();
        const ShiftOutcome outcome = shift.attempt(scenario->event, context);
        if (!outcome.success) continue;
        if (!maze.isWalkable(context.enemyCell->x, context.enemyCell->y) ||
            !enemy.footprintClear(maze)) return false;
        enemy.onTopologyChanged(maze);
        if (!ValidPath(maze, enemy) ||
            enemy.targetCell() != initialTarget ||
            enemy.navigationReason() != "SHIFT repath") return false;
        for (int i = 0; i < 600; ++i) {
            enemy.update(maze, 1.0 / 60.0);
            if (!enemy.footprintClear(maze)) return false;
        }

        // A closure adjacent to a cell can still overlap an enemy near the
        // shared edge. The same candidate must be skipped in that case.
        for (MazePosition offset : kNeighbors) {
            const MazePosition adjacent{outcome.closedCell.x + offset.x,
                                        outcome.closedCell.y + offset.y};
            if (!original.isWalkable(adjacent.x, adjacent.y) ||
                adjacent == scenario->event.playerCell) continue;
            Maze physicalTrial = original;
            ShiftSystem physicalShift(physicalTrial);
            ShiftContext nearWall = scenario->context;
            nearWall.enemyCell = adjacent;
            nearWall.enemyWorldX = WorldX(original, outcome.closedCell) +
                offset.x * 1.6f;
            nearWall.enemyWorldZ = WorldZ(original, outcome.closedCell) +
                offset.y * 1.6f;
            nearWall.enemyRadius = 0.4f;
            const ShiftOutcome guarded = physicalShift.attempt(
                scenario->event, nearWall);
            if (guarded.success) {
                const float reach = 1.5f + nearWall.enemyRadius;
                if (std::abs(*nearWall.enemyWorldX -
                             WorldX(original, guarded.closedCell)) < reach &&
                    std::abs(*nearWall.enemyWorldZ -
                             WorldZ(original, guarded.closedCell)) < reach)
                    return false;
            }
            return true;
        }
    }
    std::cerr << "No enemy-aware SHIFT scenario found\n";
    return false;
}

bool TestInvalidPatrolTargetRecovery() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    const MazePosition oldTarget = *enemy.targetCell();
    const auto baselinePatrol = enemy.knownPatrolRoute();
    const MazePosition occupied = enemy.currentCell(maze);
    for (int y = 1; y < maze.height() - 1; ++y) {
        for (int x = 1; x < maze.width() - 1; ++x) {
            if (maze.isWalkable(x, y)) continue;
            auto changed = maze.shiftedCopy(oldTarget, {x, y}, occupied);
            if (!changed || !enemy.footprintClear(*changed)) continue;
            enemy.onTopologyChanged(*changed);
            return enemy.targetCell() && *enemy.targetCell() != oldTarget &&
                   enemy.navigationReason() == "SHIFT target invalid" &&
                   enemy.knownPatrolRoute() == baselinePatrol &&
                   std::find(baselinePatrol.begin(), baselinePatrol.end(),
                             *enemy.targetCell()) != baselinePatrol.end() &&
                   ValidPath(*changed, enemy);
        }
    }
    std::cerr << "No valid transaction closing patrol target found\n";
    return false;
}

EnemyPlayerPosition At(const Maze& maze, MazePosition cell) {
    return {WorldX(maze, cell), WorldZ(maze, cell)};
}

bool TestPerceptionAndChase() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    if (enemy.path().size() < 2) return false;
    const EnemyPlayerPosition ahead = At(maze, enemy.path()[1]);
    if (!enemy.canSeePlayer(maze, ahead)) { std::cerr << "Ahead invisible\n"; return false; }

    bool wallCase = false, fovCase = false;
    const EnemyPlayerPosition outOfRange{
        enemy.worldX() + enemy.facingX() * 20.1f,
        enemy.worldZ() + enemy.facingZ() * 20.1f};
    const bool rangeCase = !enemy.canSeePlayer(maze, outOfRange);
    std::optional<EnemyPlayerPosition> hidden;
    for (int y = 1; y < maze.height() - 1; ++y)
        for (int x = 1; x < maze.width() - 1; ++x) {
            if (!maze.isWalkable(x, y)) continue;
            const EnemyPlayerPosition candidate = At(maze, {x, y});
            const float dx = candidate.x - enemy.worldX();
            const float dz = candidate.z - enemy.worldZ();
            const float distance = std::hypot(dx, dz);
            if (distance < 0.1f) continue;
            const float facing = (dx * enemy.facingX() +
                                  dz * enemy.facingZ()) / distance;
            if (distance <= enemy.viewDistance() && facing < 0.5f &&
                !enemy.canSeePlayer(maze, candidate)) fovCase = true;
            if (distance <= enemy.viewDistance() && facing >= 0.5f &&
                !enemy.canSeePlayer(maze, candidate)) {
                wallCase = true;
                hidden = candidate;
            }
        }
    if (!wallCase || !fovCase || !rangeCase) {
        std::cerr << "Missing wall/FOV/range perception fixture: "
                  << wallCase << '/' << fovCase << '/' << rangeCase << '\n';
        return false;
    }

    enemy.update(maze, 0.2, ahead);
    if (enemy.state() != EnemyState::Spotting ||
        enemy.hasConfirmedVisualContact() ||
        !enemy.playerVisible() || enemy.spottingProgress() < 0.39) {
        std::cerr << "Partial spotting failed\n"; return false;
    }
    enemy.update(maze, 0.05, hidden);
    if (enemy.state() != EnemyState::Roam ||
        enemy.playerVisible() || enemy.spottingProgress() != 0.0) {
        std::cerr << "Spotting reset failed\n"; return false;
    }
    enemy.reset(maze, maze.seed());
    enemy.update(maze, 0.25, ahead);
    enemy.update(maze, 0.25, ahead);
    if (enemy.state() != EnemyState::Chase ||
        !enemy.hasConfirmedVisualContact() ||
        enemy.currentSpeed() != 4.6f ||
        enemy.lastKnownPlayerCell() != enemy.path()[1] ||
        enemy.targetCell() != enemy.lastKnownPlayerCell()) {
        std::cerr << "Chase transition failed: state=" << enemy.stateName()
                  << " speed=" << enemy.currentSpeed() << '\n'; return false;
    }
    const auto remembered = enemy.lastKnownPlayerCell();
    EnemyRoam movingPlayer = enemy;
    bool followedNewObservation = false;
    for (int y = 1; y < maze.height() - 1 && !followedNewObservation; ++y)
        for (int x = 1; x < maze.width() - 1; ++x) {
            const MazePosition cell{x, y};
            if (!maze.isWalkable(x, y) || cell == *remembered) continue;
            const auto position = At(maze, cell);
            if (!movingPlayer.canSeePlayer(maze, position)) continue;
            movingPlayer.update(maze, 0.3, position);
            followedNewObservation = movingPlayer.lastKnownPlayerCell() == cell &&
                movingPlayer.targetCell() == cell &&
                ValidPath(maze, movingPlayer);
            if (followedNewObservation) break;
        }
    if (!followedNewObservation) {
        std::cerr << "CHASE did not repath to a newly observed cell\n";
        return false;
    }
    enemy.update(maze, 0.25, hidden);
    if (enemy.playerVisible() || enemy.lastKnownPlayerCell() != remembered ||
        enemy.state() != EnemyState::Chase ||
        std::abs(enemy.timeSinceLastSeen() - 0.25) > 1e-6) {
        std::cerr << "Chase memory failed\n"; return false;
    }
    enemy.update(maze, 0.75, hidden);
    if ((enemy.state() != EnemyState::LostSight &&
         enemy.state() != EnemyState::Investigate) ||
        enemy.lastKnownPlayerCell() != remembered) {
        std::cerr << "Lost sight transition failed state=" << enemy.stateName()
                  << " visible=" << enemy.playerVisible() << '\n'; return false;
    }
    enemy.update(maze, 0.2, std::nullopt);
    if (enemy.lastKnownPlayerCell() != remembered ||
        std::abs(enemy.timeSinceLastSeen() - 1.2) > 1e-6) return false;
    enemy.update(maze, 0.25, ahead);
    if (enemy.state() != EnemyState::Chase ||
        !enemy.hasConfirmedVisualContact() ||
        enemy.lastKnownPlayerCell() != remembered) {
        std::cerr << "Reacquire start failed state=" << enemy.stateName()
                  << " visible=" << enemy.playerVisible() << '\n'; return false;
    }
    const EnemyPlayerPosition reacquired{
        enemy.worldX() + enemy.facingX() * 0.2f,
        enemy.worldZ() + enemy.facingZ() * 0.2f};
    enemy.update(maze, 0.25, reacquired);
    if (enemy.state() != EnemyState::Chase ||
        enemy.lastKnownPlayerCell() != WorldToMazeCell(
            maze, reacquired.x, reacquired.z, 3.0f)) {
        std::cerr << "Reacquire finish failed state=" << enemy.stateName()
                  << " visible=" << enemy.playerVisible() << '\n'; return false;
    }
    enemy.reset(maze, maze.seed());
    return enemy.state() == EnemyState::Roam &&
           !enemy.lastKnownPlayerCell() && !enemy.playerVisible() &&
           enemy.timeSinceLastSeen() == 0.0;
}

bool TestChaseShiftRepath() {
    Maze original(31, 25);
    original.generate(12622638950133811360ULL);
    const auto scenario = FindShiftScenario(original);
    if (!scenario) return false;
    EnemyRoam visible;
    visible.reset(original, original.seed());
    if (visible.path().size() < 2) return false;
    const EnemyPlayerPosition observed = At(original, visible.path()[1]);
    visible.update(original, 0.25, observed);
    visible.update(original, 0.25, observed);
    if (visible.state() != EnemyState::Chase) return false;
    EnemyRoam hidden = visible;
    hidden.update(original, 0.25, std::nullopt);
    const auto lastKnown = hidden.lastKnownPlayerCell();
    Maze changed = original;
    ShiftSystem shift(changed);
    ShiftContext context = scenario->context;
    context.enemyCell = visible.currentCell(original);
    context.enemyWorldX = visible.worldX();
    context.enemyWorldZ = visible.worldZ();
    context.enemyRadius = visible.collisionRadius();
    const auto result = shift.attempt(scenario->event, context);
    if (!result.success) {
        std::cerr << "No chase SHIFT fixture: " << result.reason << '\n';
        return false;
    }
    visible.onTopologyChanged(changed);
    hidden.onTopologyChanged(changed);
    if (visible.lastKnownPlayerCell() != lastKnown ||
        hidden.lastKnownPlayerCell() != lastKnown ||
        !ValidPath(changed, visible) || !ValidPath(changed, hidden)) return false;
    hidden.update(changed, 0.25, std::nullopt);
    if (hidden.lastKnownPlayerCell() != lastKnown) return false;
    visible.update(changed, 0.1, observed);
    return visible.lastKnownPlayerCell() == lastKnown &&
           visible.footprintClear(changed) && hidden.footprintClear(changed);
}

bool TestSpottingFrameRates() {
    Maze maze(31, 25);
    maze.generate(42);
    std::array<EnemyRoam, 3> results;
    std::size_t index = 0;
    for (int rate : {30, 60, 144}) {
        EnemyRoam enemy;
        enemy.reset(maze, maze.seed());
        const EnemyPlayerPosition ahead = At(maze, enemy.path()[1]);
        for (int frame = 0; frame < rate / 2; ++frame)
            enemy.update(maze, 1.0 / rate, ahead);
        if (enemy.state() != EnemyState::Chase ||
            enemy.lastKnownPlayerCell() != enemy.targetCell()) {
            std::cerr << "Frame spotting failed rate=" << rate
                      << " state=" << enemy.stateName() << '\n';
            return false;
        }
        results[index++] = enemy;
    }
    for (std::size_t i = 1; i < results.size(); ++i)
        if (std::hypot(results[i].worldX() - results[0].worldX(),
                       results[i].worldZ() - results[0].worldZ()) > 0.12f)
            return false;
    return true;
}

bool TestFacingAtTurns() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    const float initialX = enemy.facingX();
    const float initialZ = enemy.facingZ();
    if (enemy.path().size() < 2 ||
        !enemy.canSeePlayer(maze, At(maze, enemy.path()[1]))) return false;
    enemy.update(maze, 0.0);
    if (enemy.facingX() != initialX || enemy.facingZ() != initialZ) return false;
    bool turned = false, behindChecked = false;
    for (int frame = 0; frame < 12000 && (!turned || !behindChecked); ++frame) {
        const float oldX = enemy.facingX();
        const float oldZ = enemy.facingZ();
        enemy.update(maze, 1.0 / 120.0);
        if (enemy.path().size() > enemy.waypointIndex() &&
            std::abs(oldX * enemy.facingX() + oldZ * enemy.facingZ()) < 0.5f) {
            const auto next = At(maze, enemy.path()[enemy.waypointIndex()]);
            if (!enemy.canSeePlayer(maze, next)) return false;
            turned = true;
        }
        const EnemyPlayerPosition behind{
            enemy.worldX() - enemy.facingX() * 3.0f,
            enemy.worldZ() - enemy.facingZ() * 3.0f};
        if (enemy.hasClearLine(maze, behind)) {
            if (enemy.canSeePlayer(maze, behind)) return false;
            behindChecked = true;
        }
    }
    return turned && behindChecked;
}

bool TestShiftAlertLifecycle() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    const auto baselinePatrol = enemy.knownPatrolRoute();
    if (enemy.state() != EnemyState::Roam ||
        enemy.knowledgeSource() != EnemyKnowledgeSource::None ||
        enemy.lastKnownPlayerCell() || enemy.shiftAlertCount() != 0) return false;
    const MazePosition snapshot = maze.start();
    enemy.onShiftAlert(maze, snapshot);
    if (enemy.state() != EnemyState::ShiftAlert ||
        enemy.knowledgeSource() != EnemyKnowledgeSource::ShiftAlert ||
        enemy.lastKnownPlayerCell() != snapshot ||
        enemy.shiftSnapshotCell() != snapshot ||
        enemy.targetCell() != snapshot || enemy.shiftAlertCount() != 1 ||
        !ValidPath(maze, enemy)) return false;
    const EnemyPlayerPosition hidden = At(maze, maze.exit());
    if (!enemy.canSeePlayer(maze, hidden))
        enemy.update(maze, 0.1, hidden);
    else enemy.update(maze, 0.1, std::nullopt);
    if (enemy.lastKnownPlayerCell() != snapshot ||
        enemy.shiftSnapshotCell() != snapshot) return false;
    for (int frame = 0; frame < 6000 && enemy.state() != EnemyState::Roam;
         ++frame) enemy.update(maze, 1.0 / 60.0);
    if (enemy.state() != EnemyState::Roam ||
        enemy.shiftSnapshotCell() || enemy.shiftAlertCount() != 1 ||
        enemy.knownPatrolRoute() != baselinePatrol ||
        !enemy.targetCell() || !ValidPath(maze, enemy)) return false;
    enemy.onShiftAlert(maze, maze.exit());
    if (enemy.shiftAlertCount() != 2 ||
        enemy.shiftSnapshotCell() != maze.exit() ||
        enemy.lastKnownPlayerCell() != maze.exit()) return false;
    enemy.reset(maze, maze.seed());
    if (enemy.shiftAlertCount() != 0 || enemy.shiftSnapshotCell() ||
        enemy.lastKnownPlayerCell() ||
        enemy.knownPatrolRoute() != baselinePatrol) return false;
    return true;
}

bool TestShiftAlertCommitGateAndVision() {
    Maze maze(31, 25);
    maze.generate(12622638950133811360ULL);
    const auto scenario = FindShiftScenario(maze);
    if (!scenario) return false;
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    const auto baselinePatrol = enemy.knownPatrolRoute();
    ShiftSystem shift(maze);
    ShiftContext bad = scenario->context;
    bad.playerCell = maze.start();
    const auto failed = shift.attempt(scenario->event, bad);
    if (failed.success || enemy.shiftAlertCount() != 0 ||
        enemy.knowledgeSource() != EnemyKnowledgeSource::None) return false;
    // The invalid attempt consumes its decision, so a fresh ShiftSystem is
    // used for the separate successful transaction on the unchanged grid.
    ShiftSystem validShift(maze);
    ShiftContext context = scenario->context;
    context.enemyCell = enemy.currentCell(maze);
    context.enemyWorldX = enemy.worldX();
    context.enemyWorldZ = enemy.worldZ();
    context.enemyRadius = enemy.collisionRadius();
    const auto committed = validShift.attempt(scenario->event, context);
    if (!committed.success) return false;
    enemy.onTopologyChanged(maze);
    enemy.onShiftAlert(maze, context.playerCell);
    if (enemy.shiftAlertCount() != 1 ||
        enemy.lastKnownPlayerCell() != context.playerCell ||
        enemy.knownPatrolRoute() != baselinePatrol || !ValidPath(maze, enemy))
        return false;
    // Vision is allowed to supersede the old SHIFT snapshot only after the
    // same normal spotting delay as a ROAM sighting.
    if (enemy.path().size() < 2) return false;
    const auto visible = At(maze, enemy.path()[1]);
    if (!enemy.canSeePlayer(maze, visible)) return false;
    enemy.update(maze, 0.25, visible);
    enemy.update(maze, 0.25, visible);
    return enemy.state() == EnemyState::Chase &&
           enemy.knowledgeSource() == EnemyKnowledgeSource::Vision &&
           enemy.lastVisualCell() == enemy.targetCell() &&
           enemy.shiftSnapshotCell() == context.playerCell;
}

bool TestSweptCapture() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    const EnemyPlayerPosition center{enemy.worldX(), enemy.worldZ()};
    const float dx = enemy.facingX();
    const float dz = enemy.facingZ();
    const EnemyPlayerPosition near{center.x + dx * 0.5f,
                                   center.z + dz * 0.5f};
    if (!enemy.sweptContact(maze, center, near, near, 0.64f)) return false;
    const EnemyPlayerPosition before{center.x + dx * 1.2f,
                                     center.z + dz * 1.2f};
    const EnemyPlayerPosition after{center.x - dx * 1.2f,
                                    center.z - dz * 1.2f};
    if (!enemy.sweptContact(maze, center, before, after, 0.64f)) return false;
    bool wallCase = false;
    for (int y = 1; y < maze.height() - 1; ++y)
        for (int x = 1; x < maze.width() - 1; ++x) {
            if (!maze.isWalkable(x, y)) continue;
            const auto behindWall = At(maze, {x, y});
            if (enemy.hasClearLine(maze, behindWall)) continue;
            if (!enemy.sweptContact(maze, center, behindWall, center, 0.64f))
                wallCase = true;
        }
    if (!wallCase) return false;
    GameLifecycle run;
    run.advance(2.0);
    if (!run.catchPlayer() || run.catchPlayer() ||
        !run.isCaught() || run.isPlaying()) return false;
    run.advance(1.0);
    if (run.elapsedSeconds() != 2.0 ||
        !run.requestRestart() || !run.completeRestart() || run.isCaught())
        return false;
    return true;
}

bool TestCloseRangeAwareness() {
    Maze maze(31, 25);
    maze.generate(42);
    EnemyRoam enemy;
    enemy.reset(maze, maze.seed());
    enemy.update(maze, 0.5);
    const EnemyPlayerPosition behindNear{
        enemy.worldX() - enemy.facingX() * 1.5f,
        enemy.worldZ() - enemy.facingZ() * 1.5f};
    const EnemyPlayerPosition behindFar{
        enemy.worldX() - enemy.facingX() * 3.0f,
        enemy.worldZ() - enemy.facingZ() * 3.0f};
    const EnemyPlayerPosition justOutside{
        enemy.worldX() - enemy.facingX() * 2.01f,
        enemy.worldZ() - enemy.facingZ() * 2.01f};
    if (!enemy.hasClearLine(maze, behindNear) ||
        !enemy.hasClearLine(maze, behindFar) ||
        enemy.canSeePlayer(maze, behindNear) ||
        enemy.canSeePlayer(maze, behindFar) ||
        !enemy.canDetectByProximity(maze, behindNear) ||
        enemy.canDetectByProximity(maze, behindFar) ||
        enemy.canDetectByProximity(maze, justOutside)) {
        std::cerr << "Behind-distance perception fixture failed\n";
        return false;
    }
    EnemyRoam far = enemy;
    far.update(maze, 0.01, behindFar);
    if (far.state() != EnemyState::Roam || far.proximityDetection() ||
        far.normalVisualDetection() || far.lastKnownPlayerCell()) return false;
    enemy.update(maze, 0.01, behindNear);
    if (enemy.state() != EnemyState::Chase ||
        !enemy.proximityDetection() || enemy.normalVisualDetection() ||
        enemy.knowledgeSource() != EnemyKnowledgeSource::Proximity ||
        enemy.lastKnownPlayerCell() != WorldToMazeCell(
            maze, behindNear.x, behindNear.z, 3.0f) ||
        enemy.spottingProgress() != 0.0) return false;
    const auto remembered = enemy.lastKnownPlayerCell();
    enemy.update(maze, 0.2, behindFar);
    if (enemy.proximityDetection() || enemy.normalVisualDetection() ||
        enemy.lastKnownPlayerCell() != remembered ||
        enemy.timeSinceLastSeen() <= 0.0) return false;
    enemy.update(maze, 0.8, std::nullopt);
    if (enemy.state() != EnemyState::LostSight &&
        enemy.state() != EnemyState::Investigate) return false;
    const EnemyPlayerPosition nearby{enemy.worldX(), enemy.worldZ()};
    enemy.update(maze, 0.01, nearby);
    if (enemy.state() != EnemyState::Chase ||
        !enemy.proximityDetection() ||
        enemy.knowledgeSource() != EnemyKnowledgeSource::Proximity) return false;

    EnemyRoam wallEnemy;
    wallEnemy.reset(maze, maze.seed());
    bool wallChecked = false;
    for (MazePosition offset : kNeighbors) {
        const MazePosition wall{wallEnemy.spawnCell().x + offset.x,
                                wallEnemy.spawnCell().y + offset.y};
        if (maze.isWalkable(wall.x, wall.y)) continue;
        const EnemyPlayerPosition obstructed{
            wallEnemy.worldX() + offset.x * 1.5f,
            wallEnemy.worldZ() + offset.y * 1.5f};
        if (wallEnemy.hasClearLine(maze, obstructed) ||
            wallEnemy.canDetectByProximity(maze, obstructed)) return false;
        wallEnemy.update(maze, 0.01, obstructed);
        if (wallEnemy.proximityDetection() ||
            !wallEnemy.lineOfSightBlocked() ||
            wallEnemy.state() != EnemyState::Roam) return false;
        wallChecked = true;
        break;
    }
    if (!wallChecked) return false;

    bool sideChecked = false;
    EnemyRoam sideEnemy;
    sideEnemy.reset(maze, maze.seed());
    for (int frame = 0; frame < 12000 && !sideChecked; ++frame) {
        const MazePosition cell = sideEnemy.currentCell(maze);
        const float centerDistance = std::hypot(
            sideEnemy.worldX() - WorldX(maze, cell),
            sideEnemy.worldZ() - WorldZ(maze, cell));
        if (centerDistance < 0.12f) {
            for (float sign : {-1.0f, 1.0f}) {
                const EnemyPlayerPosition side{
                    sideEnemy.worldX() - sign * sideEnemy.facingZ() * 1.5f,
                    sideEnemy.worldZ() + sign * sideEnemy.facingX() * 1.5f};
                if (!sideEnemy.hasClearLine(maze, side) ||
                    sideEnemy.canSeePlayer(maze, side) ||
                    !sideEnemy.canDetectByProximity(maze, side)) continue;
                EnemyRoam trial = sideEnemy;
                trial.update(maze, 0.01, side);
                sideChecked = trial.state() == EnemyState::Chase &&
                    trial.knowledgeSource() == EnemyKnowledgeSource::Proximity;
                if (sideChecked) break;
            }
        }
        sideEnemy.update(maze, 1.0 / 120.0);
    }
    if (!sideChecked) std::cerr << "No clear 1.5-unit side fixture found\n";
    return sideChecked;
}
} // namespace

bool RunEnemyRoamTests() {
    if (!TestSpawnAndPatrol()) {
        std::cerr << "Enemy spawn/patrol test failed\n";
        return false;
    }
    if (!TestFrameRatesAndScale()) {
        std::cerr << "Enemy frame-rate/scale test failed\n";
        return false;
    }
    if (!TestShiftIntegration()) {
        std::cerr << "Enemy SHIFT integration test failed\n";
        return false;
    }
    if (!TestInvalidPatrolTargetRecovery()) {
        std::cerr << "Enemy invalid-target recovery test failed\n";
        return false;
    }
    if (!TestPerceptionAndChase() || !TestSpottingFrameRates() ||
        !TestFacingAtTurns() ||
        !TestChaseShiftRepath()) {
        std::cerr << "Enemy perception/chase test failed\n";
        return false;
    }
    if (!TestShiftAlertLifecycle() || !TestShiftAlertCommitGateAndVision() ||
        !TestSweptCapture() || !TestCloseRangeAwareness()) {
        std::cerr << "Enemy route alert/capture test failed\n";
        return false;
    }
    std::cout << "PASS: enemy ROAM spawn distance, seeded patrols, BFS waypoints, "
                 "arrival/reselection, frame rates, wall/corner safety, "
                 "restart, SHIFT repath/alert, vision, immediate proximity chase, and swept capture.\n";
    return true;
}
