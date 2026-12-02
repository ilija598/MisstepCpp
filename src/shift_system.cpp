#include "shift_system.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <tuple>
#include <utility>

namespace {
constexpr int kOpenMaxDistance = 3;
constexpr int kCloseMaxDistance = 4;
constexpr int kMaxPairsPerOpenDistance = 64;
constexpr float kCollisionSkin = 0.025f;
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

int Distance(MazePosition a, MazePosition b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

bool Interior(const Maze& maze, MazePosition cell) {
    return cell.x > 0 && cell.y > 0 &&
           cell.x < maze.width() - 1 && cell.y < maze.height() - 1;
}

int OpenNeighbors(const Maze& maze, MazePosition cell) {
    int count = 0;
    for (const auto offset : kNeighbors)
        count += maze.isWalkable(cell.x + offset.x,
                                 cell.y + offset.y) ? 1 : 0;
    return count;
}

float WorldX(const Maze& maze, MazePosition cell, float cellSize) {
    return (cell.x - (maze.width() - 1) * 0.5f) * cellSize;
}

float WorldZ(const Maze& maze, MazePosition cell, float cellSize) {
    return (cell.y - (maze.height() - 1) * 0.5f) * cellSize;
}

bool PlayerClearOfClosure(const Maze& maze, MazePosition closed,
                          MazePosition clearance, const ShiftContext& context) {
    const int dx = clearance.x - closed.x;
    const int dz = clearance.y - closed.y;
    if (std::abs(dx) + std::abs(dz) != 1 ||
        context.playerCell == closed || context.cellSize <= 0.0f)
        return false;
    const float centerX = WorldX(maze, closed, context.cellSize);
    const float centerZ = WorldZ(maze, closed, context.cellSize);
    const float planeX = centerX + dx * context.cellSize * 0.5f;
    const float planeZ = centerZ + dz * context.cellSize * 0.5f;
    const float signedDistance =
        (context.playerWorldX - planeX) * dx +
        (context.playerWorldZ - planeZ) * dz;
    if (signedDistance < context.playerRadius + kCollisionSkin)
        return false;
    // Raylib's wall primitive occupies the entire square cell. Check the
    // existing player's square XZ footprint against that exact new cube.
    const float reach = context.cellSize * 0.5f + context.playerRadius;
    return std::abs(context.playerWorldX - centerX) >= reach ||
           std::abs(context.playerWorldZ - centerZ) >= reach;
}

bool EnemyClearOfClosure(const Maze& maze, MazePosition closed,
                         const ShiftContext& context) {
    if (!context.enemyWorldX || !context.enemyWorldZ ||
        context.enemyRadius <= 0.0f) return true;
    const float centerX = WorldX(maze, closed, context.cellSize);
    const float centerZ = WorldZ(maze, closed, context.cellSize);
    const float reach = context.cellSize * 0.5f + context.enemyRadius;
    return std::abs(*context.enemyWorldX - centerX) >= reach ||
           std::abs(*context.enemyWorldZ - centerZ) >= reach;
}

struct CloseOption {
    MazePosition cell;
    MazePosition clearance;
    bool onDecisionPath;
};

std::vector<CloseOption> CloseCandidates(const Maze& maze,
                                         MazePosition player,
                                         MazePosition decision,
                                         std::optional<MazePosition> enemy) {
    const auto path = FindShortestPath(maze, decision, player);
    std::vector<CloseOption> options;
    const auto eligible = [&](MazePosition cell) {
        return Interior(maze, cell) && maze.isWalkable(cell.x, cell.y) &&
               cell != player && cell != maze.start() && cell != maze.exit() &&
               (!enemy || cell != *enemy) &&
               Distance(cell, player) <= kCloseMaxDistance;
    };
    for (std::size_t i = 0; i + 1 < path.size(); ++i)
        if (eligible(path[i])) options.push_back({path[i], path[i + 1], true});

    struct Other { int distance; MazePosition cell; MazePosition clearance; };
    std::vector<Other> others;
    for (int y = 1; y < maze.height() - 1; ++y) {
        for (int x = 1; x < maze.width() - 1; ++x) {
            const MazePosition cell{x, y};
            if (!eligible(cell) || std::any_of(options.begin(), options.end(),
                [&](const CloseOption& item) { return item.cell == cell; }))
                continue;
            const auto toPlayer = FindShortestPath(maze, cell, player);
            if (toPlayer.size() >= 2)
                others.push_back({Distance(cell, player), cell, toPlayer[1]});
        }
    }
    std::sort(others.begin(), others.end(), [](const Other& a, const Other& b) {
        if (a.distance != b.distance) return a.distance < b.distance;
        if (a.cell.y != b.cell.y) return a.cell.y < b.cell.y;
        return a.cell.x < b.cell.x;
    });
    for (const auto& other : others)
        options.push_back({other.cell, other.clearance, false});
    return options;
}

struct OpenOption { int distance; int behind; MazePosition cell; };

std::vector<OpenOption> OpenCandidates(
    const Maze& maze, MazePosition player,
    std::optional<MazePosition> previous,
    const std::vector<MazePosition>& permanentlyClosed) {
    const int moveX = previous ? player.x - previous->x : 0;
    const int moveY = previous ? player.y - previous->y : 0;
    std::vector<OpenOption> options;
    for (int y = 1; y < maze.height() - 1; ++y) {
        for (int x = 1; x < maze.width() - 1; ++x) {
            const MazePosition cell{x, y};
            const int distance = Distance(cell, player);
            if (distance < 1 || distance > kOpenMaxDistance ||
                maze.isWalkable(x, y) || OpenNeighbors(maze, cell) < 2 ||
                std::find(permanentlyClosed.begin(),
                          permanentlyClosed.end(), cell) !=
                    permanentlyClosed.end()) continue;
            const int behind =
                ((x - player.x) * moveX + (y - player.y) * moveY) < 0 ? 1 : 0;
            options.push_back({distance, behind, cell});
        }
    }
    std::sort(options.begin(), options.end(),
        [](const OpenOption& a, const OpenOption& b) {
            if (a.distance != b.distance) return a.distance < b.distance;
            if (a.behind != b.behind) return a.behind < b.behind;
            if (a.cell.y != b.cell.y) return a.cell.y < b.cell.y;
            return a.cell.x < b.cell.x;
        });
    return options;
}
} // namespace

void ShiftSystem::reset() {
    successCount_ = failureCount_ = attemptCount_ = topologyRevision_ = 0;
    lastOpened_.reset();
    lastClosed_.reset();
    lastFailureReason_.clear();
    permanentClosed_.clear();
    attemptedBranches_.clear();
}

bool ShiftSystem::isShiftWall(MazePosition cell) const {
    return std::find(permanentClosed_.begin(), permanentClosed_.end(), cell) !=
           permanentClosed_.end();
}

ShiftOutcome ShiftSystem::attempt(const MisstepConfirmed& event,
                                  const ShiftContext& context,
                                  ShiftTrace* trace) {
    if (trace) trace->candidates.clear();
    const auto started = std::chrono::steady_clock::now();
    ShiftOutcome outcome;
    const auto finish = [&](ShiftOutcome value) {
        value.selectionMilliseconds = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        return value;
    };
    outcome.topologyRevision = topologyRevision_;
    const auto branch = std::make_pair(event.junction, event.wrongBranch);
    if (std::find(attemptedBranches_.begin(), attemptedBranches_.end(),
                  branch) != attemptedBranches_.end()) {
        outcome.reason = "duplicate confirmation branch";
        return finish(outcome);
    }
    attemptedBranches_.push_back(branch);
    ++attemptCount_;
    const auto fail = [&](const char* reason) {
        ++failureCount_;
        lastFailureReason_ = reason;
        outcome.reason = reason;
        return finish(outcome);
    };
    const MazePosition player = context.playerCell;
    if (player != event.playerCell || player == event.junction ||
        !maze_.isWalkable(player.x, player.y) ||
        !maze_.isWalkable(event.junction.x, event.junction.y) ||
        !maze_.isWalkable(event.wrongBranch.x, event.wrongBranch.y) ||
        event.junction == maze_.start() || event.junction == maze_.exit() ||
        context.cellSize <= 2.0f * (context.playerRadius + kCollisionSkin))
        return fail("invalid closure context");

    const auto oldPath = FindShortestPath(maze_, player, maze_.exit());
    if (oldPath.empty()) return fail("exit already unreachable");
    const auto closes = CloseCandidates(maze_, player, event.junction,
                                       context.enemyCell);
    const auto opens = OpenCandidates(maze_, player, context.previousCell,
                                      permanentClosed_);
    if (closes.empty() || opens.empty()) return fail("no safe visible local pair");

    using QualityScore = std::tuple<int, int, int, int, int, int, int,
                                    int, int, int, int>;
    struct Selected {
        Maze maze;
        CloseOption closed;
        OpenOption opened;
        int pathLength;
        QualityScore score;
    };
    std::optional<Selected> selected;
    const std::optional<MazeMetrics> baseline =
        strategy_ == ShiftStrategy::Quality
            ? std::optional<MazeMetrics>{maze_.validate().metrics}
            : std::nullopt;
    const auto commit = [&](Maze candidate, const CloseOption& closed,
                            const OpenOption& opened, int pathLength) {
        if (trace) {
            for (auto it = trace->candidates.rbegin();
                 it != trace->candidates.rend(); ++it) {
                if (it->closed == closed.cell && it->opened == opened.cell) {
                    it->selected = true;
                    break;
                }
            }
        }
        maze_ = std::move(candidate);
        permanentClosed_.push_back(closed.cell);
        lastClosed_ = closed.cell;
        lastOpened_ = opened.cell;
        lastFailureReason_.clear();
        ++successCount_;
        ++topologyRevision_;
        --outcome.candidatePairsRejected;
        outcome.success = true;
        outcome.closedCell = closed.cell;
        outcome.openedCell = opened.cell;
        outcome.oldPathLength = static_cast<int>(oldPath.size()) - 1;
        outcome.newPathLength = pathLength;
        outcome.openDistance = opened.distance;
        outcome.closeDistance = Distance(closed.cell, player);
        outcome.closeToWrongBranch =
            Distance(closed.cell, event.wrongBranch);
        outcome.closeOnDecisionPath = closed.onDecisionPath;
        outcome.reason = "topology and physical clearance OK";
        outcome.topologyRevision = topologyRevision_;
        return finish(outcome);
    };
    bool foundLogicalPair = false;
    for (int distance = 1; distance <= kOpenMaxDistance; ++distance) {
        int attempts = 0;
        for (const auto& opened : opens) {
            if (opened.distance != distance) continue;
            for (const auto& closed : closes) {
                if (attempts++ >= kMaxPairsPerOpenDistance) break;
                ++outcome.candidatePairsTried;
                ++outcome.candidatePairsRejected;
                const auto reject = [&](const std::string& why) {
                    if (trace) trace->candidates.push_back(
                        {closed.cell, opened.cell, distance, why});
                };
                std::string validationReason;
                auto candidate = maze_.shiftedCopy(closed.cell, opened.cell,
                                                   player,
                                                   trace ? &validationReason : nullptr);
                if (!candidate) {
                    ++outcome.topologyRejections;
                    reject(validationReason);
                    continue;
                }
                if (OpenNeighbors(*candidate, opened.cell) < 2) {
                    reject("opened cell has fewer than two walkable neighbors");
                    continue;
                }
                const auto newPath = FindShortestPath(*candidate, player,
                                                      candidate->exit());
                if (newPath.empty()) { reject("player-to-exit route missing"); continue; }
                if (newPath == oldPath) { reject("player-to-exit route unchanged"); continue; }
                if (oldPath.size() > 1 &&
                    (newPath.size() - 1) * 100 < (oldPath.size() - 1) * 70) {
                    reject("new route is shorter than 70% of old route");
                    continue;
                }
                if (context.enemyCell &&
                    candidate->isWalkable(context.enemyCell->x,
                                          context.enemyCell->y) &&
                    FindShortestPath(*candidate, *context.enemyCell, player)
                        .empty()) {
                    reject("enemy-to-player route disconnected");
                    continue;
                }
                foundLogicalPair = true;
                if (!PlayerClearOfClosure(maze_, closed.cell,
                                          closed.clearance, context)) {
                    reject("player physical footprint overlaps closure");
                    continue;
                }
                if (!EnemyClearOfClosure(maze_, closed.cell, context)) {
                    reject("enemy physical footprint overlaps closure");
                    continue;
                }
                const int pathLength = static_cast<int>(newPath.size()) - 1;
                // ORIGINAL commits the first safe pair in its existing order.
                if (strategy_ == ShiftStrategy::Original) {
                    if (trace) trace->candidates.push_back(
                        {closed.cell, opened.cell, distance, "accepted"});
                    return commit(std::move(*candidate), closed, opened,
                                  pathLength);
                }

                const MazeMetrics& before = *baseline;
                const MazeMetrics after = candidate->validate().metrics;
                const int deadDelta = static_cast<int>(after.deadEnds) -
                    static_cast<int>(before.deadEnds);
                const int cycleDelta =
                    static_cast<int>(after.independentCycles) -
                    static_cast<int>(before.independentCycles);
                const int junctionDelta = static_cast<int>(after.junctions) -
                    static_cast<int>(before.junctions);
                const int startPathDelta =
                    static_cast<int>(after.shortestPathLength) -
                    static_cast<int>(before.shortestPathLength);
                // Lexicographic, lowest wins. The path from the confirmed
                // decision to the player keeps SHIFT tied to the wrong turn;
                // topology costs follow, then branch/locality preferences.
                // Existing enumeration order resolves exact ties.
                const QualityScore score{
                    closed.onDecisionPath ? 0 : 1,
                    std::max(0, deadDelta), std::max(0, -cycleDelta),
                    deadDelta, -cycleDelta, std::max(0, -junctionDelta),
                    std::abs(startPathDelta),
                    Distance(closed.cell, event.wrongBranch),
                    opened.behind, opened.distance,
                    Distance(closed.cell, player)};
                if (trace) trace->candidates.push_back({
                    closed.cell, opened.cell, distance, "valid candidate",
                    std::apply([](auto... values) {
                        return std::array<int, 11>{values...};
                    }, score)});
                if (!selected || score < selected->score)
                    selected = Selected{std::move(*candidate), closed, opened,
                                        pathLength, score};
            }
            if (attempts >= kMaxPairsPerOpenDistance) break;
        }
        // Never expand the opening radius once a safe pair exists locally.
        if (strategy_ == ShiftStrategy::Quality && selected) break;
    }
    if (selected)
        return commit(std::move(selected->maze), selected->closed,
                      selected->opened, selected->pathLength);
    return fail(foundLogicalPair ? "occupied footprint blocks local closure" :
                                  "no safe visible local pair");
}
