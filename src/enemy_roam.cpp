#include "enemy_roam.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iostream>

namespace {
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};
constexpr float kWaypointTolerance = 0.00001f;
constexpr double kSpottingDelay = 0.5;
constexpr double kLostSightGrace = 1.0;
constexpr double kChaseRepathInterval = 0.25;
constexpr double kSnapshotInvestigationTime = 1.0;

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) * maze.width() + cell.x;
}

float WorldX(const Maze& maze, MazePosition cell, float cellSize) {
    return (cell.x - (maze.width() - 1) * 0.5f) * cellSize;
}

float WorldZ(const Maze& maze, MazePosition cell, float cellSize) {
    return (cell.y - (maze.height() - 1) * 0.5f) * cellSize;
}

struct ReachableCell { MazePosition cell; int distance; };

std::vector<ReachableCell> Reachable(const Maze& maze, MazePosition origin) {
    if (!maze.isWalkable(origin.x, origin.y)) return {};
    std::vector<int> distances(static_cast<std::size_t>(maze.width()) *
                               maze.height(), -1);
    std::deque<MazePosition> queue{origin};
    distances[Index(maze, origin)] = 0;
    std::vector<ReachableCell> result;
    while (!queue.empty()) {
        const MazePosition cell = queue.front();
        queue.pop_front();
        const int distance = distances[Index(maze, cell)];
        result.push_back({cell, distance});
        for (MazePosition offset : kNeighbors) {
            const MazePosition next{cell.x + offset.x, cell.y + offset.y};
            if (!maze.isWalkable(next.x, next.y)) continue;
            int& nextDistance = distances[Index(maze, next)];
            if (nextDistance >= 0) continue;
            nextDistance = distance + 1;
            queue.push_back(next);
        }
    }
    return result;
}

// Segment versus a closed wall square. Inclusive slab boundaries block exact
// corner contacts, so a diagonal sightline cannot leak between two walls.
bool SegmentHitsWall(float x0, float z0, float x1, float z1,
                     float centerX, float centerZ, float halfSize) {
    const float dx = x1 - x0;
    const float dz = z1 - z0;
    float enter = 0.0f;
    float leave = 1.0f;
    const auto clip = [&](float origin, float delta, float low, float high) {
        if (std::abs(delta) < 1e-7f) return origin >= low && origin <= high;
        float a = (low - origin) / delta;
        float b = (high - origin) / delta;
        if (a > b) std::swap(a, b);
        enter = std::max(enter, a);
        leave = std::min(leave, b);
        return enter <= leave;
    };
    return clip(x0, dx, centerX - halfSize, centerX + halfSize) &&
           clip(z0, dz, centerZ - halfSize, centerZ + halfSize) &&
           leave >= 0.0f && enter <= 1.0f;
}

bool WallFreeSegment(const Maze& maze, float cellSize,
                     float x0, float z0, float x1, float z1) {
    const float half = cellSize * 0.5f;
    for (int y = 0; y < maze.height(); ++y)
        for (int x = 0; x < maze.width(); ++x) {
            if (maze.isWalkable(x, y)) continue;
            const float cx = WorldX(maze, {x, y}, cellSize);
            const float cz = WorldZ(maze, {x, y}, cellSize);
            if (cx + half < std::min(x0, x1) ||
                cx - half > std::max(x0, x1) ||
                cz + half < std::min(z0, z1) ||
                cz - half > std::max(z0, z1)) continue;
            if (SegmentHitsWall(x0, z0, x1, z1, cx, cz, half)) return false;
        }
    return true;
}
} // namespace

std::size_t EnemyRoam::sample(std::size_t count) {
    if (count <= 1) return 0;
    const std::uint64_t bound = static_cast<std::uint64_t>(count);
    const std::uint64_t threshold = -bound % bound;
    std::uint64_t value;
    do { value = rng_(); } while (value < threshold);
    return static_cast<std::size_t>(value % bound);
}

void EnemyRoam::reset(const Maze& maze, std::uint64_t seed, float cellSize) {
    cellSize_ = cellSize > 0.0f ? cellSize : 3.0f;
    rng_.seed(seed ^ 0x454e454d59524f41ULL);
    targetCell_.reset();
    path_.clear();
    waypointIndex_ = targetsChosen_ = 0;
    state_ = EnemyState::Roam;
    playerVisible_ = false;
    normalVisualDetection_ = proximityDetection_ = lineOfSightBlocked_ = false;
    distanceToPlayer_ = -1.0f;
    hasConfirmedVisualContact_ = false;
    spottingOrigin_ = EnemyState::Roam;
    facingX_ = 0.0f;
    facingZ_ = -1.0f;
    spottingElapsed_ = lostSightElapsed_ = repathCooldown_ = 0.0;
    lastKnownPlayerCell_.reset();
    lastVisualCell_.reset();
    shiftSnapshotCell_.reset();
    patrolTarget_.reset();
    knowledgeSource_ = EnemyKnowledgeSource::None;
    snapshotAge_ = investigationElapsed_ = 0.0;
    shiftAlertCount_ = 0;
    const MazePosition start = maze.start();
    knownPatrolRoute_ = FindShortestPath(maze, start, maze.exit());
    knownPatrolRoute_.resize((knownPatrolRoute_.size() + 1) / 2);
    spawnCell_ = knownPatrolRoute_.empty() ? start : knownPatrolRoute_.back();
    worldX_ = WorldX(maze, spawnCell_, cellSize_);
    worldZ_ = WorldZ(maze, spawnCell_, cellSize_);
    chooseRoamTarget(maze, "spawn");
    faceNextWaypoint(maze);
}

float EnemyRoam::currentSpeed() const {
    return (state_ == EnemyState::Chase || state_ == EnemyState::LostSight ||
            state_ == EnemyState::ShiftAlert
        ? 4.6f : 3.8f) * cellSize_ / 3.0f;
}

const char* EnemyRoam::stateName() const {
    switch (state_) {
    case EnemyState::Roam: return "ROAM";
    case EnemyState::Spotting: return "SPOTTING";
    case EnemyState::Chase: return "CHASE";
    case EnemyState::LostSight: return "LOST_SIGHT";
    case EnemyState::ShiftAlert: return "SHIFT_ALERT";
    case EnemyState::Investigate: return "INVESTIGATE";
    }
    return "UNKNOWN";
}

const char* EnemyRoam::knowledgeSourceName() const {
    switch (knowledgeSource_) {
    case EnemyKnowledgeSource::None: return "NONE";
    case EnemyKnowledgeSource::Vision: return "VISION";
    case EnemyKnowledgeSource::Proximity: return "PROXIMITY";
    case EnemyKnowledgeSource::ShiftAlert: return "SHIFT_ALERT";
    }
    return "NONE";
}

bool EnemyRoam::canSeePlayer(const Maze& maze, EnemyPlayerPosition player) const {
    const float dx = player.x - worldX_;
    const float dz = player.z - worldZ_;
    const float distance = std::hypot(dx, dz);
    if (distance > viewDistance()) return false;
    if (distance > 1e-5f &&
        (dx * facingX_ + dz * facingZ_) / distance < 0.5f) return false;
    return hasClearLine(maze, player);
}

bool EnemyRoam::canDetectByProximity(
    const Maze& maze, EnemyPlayerPosition player) const {
    return std::hypot(player.x - worldX_, player.z - worldZ_) <=
               proximityAwarenessDistance() && hasClearLine(maze, player);
}

bool EnemyRoam::hasClearLine(const Maze& maze, EnemyPlayerPosition player) const {
    const MazePosition playerCell = WorldToMazeCell(
        maze, player.x, player.z, cellSize_);
    if (!maze.isWalkable(playerCell.x, playerCell.y)) return false;
    return WallFreeSegment(maze, cellSize_, worldX_, worldZ_,
                           player.x, player.z);
}

bool EnemyRoam::sweptContact(const Maze& maze,
                             EnemyPlayerPosition previousEnemy,
                             EnemyPlayerPosition previousPlayer,
                             EnemyPlayerPosition currentPlayer,
                             float playerRadius) const {
    const EnemyPlayerPosition currentEnemy{worldX_, worldZ_};
    if (!WallFreeSegment(maze, cellSize_, previousEnemy.x, previousEnemy.z,
                         currentEnemy.x, currentEnemy.z) ||
        !WallFreeSegment(maze, cellSize_, previousPlayer.x, previousPlayer.z,
                         currentPlayer.x, currentPlayer.z)) return false;
    const float rx = previousPlayer.x - previousEnemy.x;
    const float rz = previousPlayer.z - previousEnemy.z;
    const float vx = (currentPlayer.x - previousPlayer.x) -
                     (currentEnemy.x - previousEnemy.x);
    const float vz = (currentPlayer.z - previousPlayer.z) -
                     (currentEnemy.z - previousEnemy.z);
    const float velocitySquared = vx * vx + vz * vz;
    const float t = velocitySquared > 1e-10f
        ? std::clamp(-(rx * vx + rz * vz) / velocitySquared, 0.0f, 1.0f)
        : 0.0f;
    const EnemyPlayerPosition enemyAt{
        previousEnemy.x + t * (currentEnemy.x - previousEnemy.x),
        previousEnemy.z + t * (currentEnemy.z - previousEnemy.z)};
    const EnemyPlayerPosition playerAt{
        previousPlayer.x + t * (currentPlayer.x - previousPlayer.x),
        previousPlayer.z + t * (currentPlayer.z - previousPlayer.z)};
    if (std::hypot(playerAt.x - enemyAt.x, playerAt.z - enemyAt.z) >
        captureDistance(playerRadius)) return false;
    return WallFreeSegment(maze, cellSize_, enemyAt.x, enemyAt.z,
                           playerAt.x, playerAt.z);
}

MazePosition EnemyRoam::currentCell(const Maze& maze) const {
    return WorldToMazeCell(maze, worldX_, worldZ_, cellSize_);
}

std::size_t EnemyRoam::remainingPathLength() const {
    return waypointIndex_ >= path_.size() ? 0 : path_.size() - waypointIndex_;
}

bool EnemyRoam::repath(const Maze& maze, MazePosition destination,
                       const char* reason) {
    if (!maze.isWalkable(destination.x, destination.y)) return false;
    const MazePosition current = currentCell(maze);
    auto nextPath = FindShortestPath(maze, current, destination);
    if (nextPath.empty()) return false;
    path_ = std::move(nextPath);
    targetCell_ = destination;
    const float dx = worldX_ - WorldX(maze, current, cellSize_);
    const float dz = worldZ_ - WorldZ(maze, current, cellSize_);
    waypointIndex_ = dx * dx + dz * dz >
        kWaypointTolerance * kWaypointTolerance ? 0 : 1;
    navigationReason_ = reason;
    faceNextWaypoint(maze);
    return true;
}

void EnemyRoam::faceNextWaypoint(const Maze& maze) {
    if (waypointIndex_ >= path_.size()) return;
    const float dx = WorldX(maze, path_[waypointIndex_], cellSize_) - worldX_;
    const float dz = WorldZ(maze, path_[waypointIndex_], cellSize_) - worldZ_;
    const float distance = std::hypot(dx, dz);
    if (distance > kWaypointTolerance) {
        facingX_ = dx / distance;
        facingZ_ = dz / distance;
    }
}

bool EnemyRoam::chooseRoamTarget(const Maze& maze, const char* reason) {
    const MazePosition current = currentCell(maze);
    const auto reachable = Reachable(maze, current);
    std::vector<MazePosition> preferred;
    std::vector<MazePosition> fallback;
    for (MazePosition known : knownPatrolRoute_) {
        if (!maze.isWalkable(known.x, known.y) || known == current) continue;
        for (const ReachableCell& item : reachable) {
            if (item.cell != known) continue;
            fallback.push_back(known);
            if (item.distance >= 4 && item.distance <= 12)
                preferred.push_back(known);
            break;
        }
    }
    const auto& choices = preferred.empty() ? fallback : preferred;
    if (choices.empty()) {
        targetCell_.reset();
        path_.clear();
        waypointIndex_ = 0;
        navigationReason_ = "no reachable patrol target";
        return false;
    }
    const MazePosition chosen = choices[sample(choices.size())];
    if (!repath(maze, chosen, reason)) {
        targetCell_.reset();
        path_.clear();
        waypointIndex_ = 0;
        navigationReason_ = "unreachable patrol target";
        return false;
    }
    ++targetsChosen_;
    patrolTarget_ = chosen;
    return true;
}

void EnemyRoam::returnToPatrol(const Maze& maze, const char* reason) {
    state_ = EnemyState::Roam;
    spottingElapsed_ = lostSightElapsed_ = investigationElapsed_ = 0.0;
    shiftSnapshotCell_.reset();
    targetCell_.reset();
    chooseRoamTarget(maze, reason);
}

bool EnemyRoam::footprintClearAt(const Maze& maze, float x, float z) const {
    const MazePosition nearest = WorldToMazeCell(maze, x, z, cellSize_);
    if (!maze.isWalkable(nearest.x, nearest.y)) return false;
    const float reach = cellSize_ * 0.5f + collisionRadius();
    for (int y = nearest.y - 1; y <= nearest.y + 1; ++y) {
        for (int cellX = nearest.x - 1; cellX <= nearest.x + 1; ++cellX) {
            if (maze.isWalkable(cellX, y)) continue;
            if (std::abs(x - WorldX(maze, {cellX, y}, cellSize_)) < reach &&
                std::abs(z - WorldZ(maze, {cellX, y}, cellSize_)) < reach)
                return false;
        }
    }
    return true;
}

bool EnemyRoam::footprintClear(const Maze& maze) const {
    return footprintClearAt(maze, worldX_, worldZ_);
}

void EnemyRoam::update(const Maze& maze, double deltaSeconds,
                       std::optional<EnemyPlayerPosition> player) {
    if (!(deltaSeconds > 0.0) || !footprintClear(maze)) return;
    if (shiftSnapshotCell_) snapshotAge_ += deltaSeconds;
    repathCooldown_ = std::max(0.0, repathCooldown_ - deltaSeconds);
    const bool wasProximityDetected = proximityDetection_;
    distanceToPlayer_ = player
        ? std::hypot(player->x - worldX_, player->z - worldZ_) : -1.0f;
    lineOfSightBlocked_ = player && !hasClearLine(maze, *player);
    normalVisualDetection_ = player && !lineOfSightBlocked_ &&
        canSeePlayer(maze, *player);
    proximityDetection_ = player && !lineOfSightBlocked_ &&
        distanceToPlayer_ <= proximityAwarenessDistance();
    playerVisible_ = normalVisualDetection_ || proximityDetection_;
    if (proximityDetection_ && !wasProximityDetected)
        std::cout << "ENEMY_PROXIMITY_DETECTED distance="
                  << distanceToPlayer_ << "\n";
    else if (!proximityDetection_ && wasProximityDetected)
        std::cout << "ENEMY_PROXIMITY_LOST\n";
    if (playerVisible_) {
        const MazePosition observed = WorldToMazeCell(
            maze, player->x, player->z, cellSize_);
        lastKnownPlayerCell_ = observed;
        if (normalVisualDetection_) lastVisualCell_ = observed;
        knowledgeSource_ = proximityDetection_
            ? EnemyKnowledgeSource::Proximity : EnemyKnowledgeSource::Vision;
        lostSightElapsed_ = 0.0;
        if (proximityDetection_) {
            if (state_ != EnemyState::Chase) {
                state_ = EnemyState::Chase;
                spottingElapsed_ = 0.0;
                repath(maze, observed, "proximity contact");
                repathCooldown_ = kChaseRepathInterval;
                std::cout << "ENEMY_SPOTTED cell=(" << observed.x << ','
                          << observed.y << ") source=PROXIMITY\n";
            } else if (targetCell_ != observed && repathCooldown_ <= 0.0) {
                repath(maze, observed, "proximity observation");
                repathCooldown_ = kChaseRepathInterval;
            }
        } else if ((state_ == EnemyState::LostSight ||
             state_ == EnemyState::Investigate) &&
            hasConfirmedVisualContact_) {
            state_ = EnemyState::Chase;
            spottingElapsed_ = 0.0;
            repath(maze, observed, "visual reacquisition");
            repathCooldown_ = kChaseRepathInterval;
            std::cout << "ENEMY_SPOTTED cell=(" << observed.x << ','
                      << observed.y << ") reacquired=1\n";
        } else if (state_ != EnemyState::Chase) {
            if (state_ != EnemyState::Spotting)
                spottingOrigin_ = state_;
            state_ = EnemyState::Spotting;
            spottingElapsed_ += deltaSeconds;
            if (spottingElapsed_ + 1e-9 >= kSpottingDelay) {
                state_ = EnemyState::Chase;
                hasConfirmedVisualContact_ = true;
                spottingElapsed_ = 0.0;
                repath(maze, observed, "player spotted");
                repathCooldown_ = kChaseRepathInterval;
                std::cout << "ENEMY_SPOTTED cell=(" << observed.x << ','
                          << observed.y << ")\n";
            }
        } else if (targetCell_ != observed && repathCooldown_ <= 0.0) {
            repath(maze, observed, "observed player cell");
            repathCooldown_ = kChaseRepathInterval;
        }
    } else if (state_ == EnemyState::Spotting) {
        spottingElapsed_ = 0.0;
        state_ = spottingOrigin_;
    } else if (state_ == EnemyState::Chase) {
        if (lostSightElapsed_ == 0.0)
            std::cout << "ENEMY_LOST_SIGHT last=("
                      << (lastKnownPlayerCell_ ? lastKnownPlayerCell_->x : -1)
                      << ',' << (lastKnownPlayerCell_ ? lastKnownPlayerCell_->y : -1)
                      << ")\n";
        lostSightElapsed_ += deltaSeconds;
        if (lastKnownPlayerCell_ && targetCell_ != lastKnownPlayerCell_)
            repath(maze, *lastKnownPlayerCell_, "last observed cell");
        if (lostSightElapsed_ + 1e-9 >= kLostSightGrace) {
            state_ = EnemyState::LostSight;
            navigationReason_ = "lost sight grace expired";
        }
    } else if (state_ == EnemyState::LostSight ||
               state_ == EnemyState::Investigate) {
        lostSightElapsed_ += deltaSeconds;
    }
    if (state_ == EnemyState::Investigate) {
        investigationElapsed_ += deltaSeconds;
        if (investigationElapsed_ + 1e-9 >= kSnapshotInvestigationTime)
            returnToPatrol(maze, "investigation finished");
        else return;
    }
    double remaining = static_cast<double>(currentSpeed()) * deltaSeconds;
    int segments = 0;
    while (remaining > 1e-8 && ++segments <= 1024) {
        if (waypointIndex_ >= path_.size()) {
            if (state_ == EnemyState::ShiftAlert ||
                state_ == EnemyState::LostSight) {
                if (state_ == EnemyState::ShiftAlert)
                    std::cout << "ENEMY_REACHED_SNAPSHOT cell=("
                              << (shiftSnapshotCell_ ? shiftSnapshotCell_->x : -1)
                              << ',' << (shiftSnapshotCell_ ? shiftSnapshotCell_->y : -1)
                              << ")\n";
                state_ = EnemyState::Investigate;
                investigationElapsed_ = 0.0;
                navigationReason_ = "checking remembered location";
                return;
            }
            if (state_ != EnemyState::Roam &&
                state_ != EnemyState::Spotting) return;
            if (!chooseRoamTarget(maze, "patrol target reached")) return;
        }
        const MazePosition waypoint = path_[waypointIndex_];
        const float targetX = WorldX(maze, waypoint, cellSize_);
        const float targetZ = WorldZ(maze, waypoint, cellSize_);
        const double dx = static_cast<double>(targetX) - worldX_;
        const double dz = static_cast<double>(targetZ) - worldZ_;
        const double distance = std::hypot(dx, dz);
        if (distance <= kWaypointTolerance) {
            worldX_ = targetX;
            worldZ_ = targetZ;
            remaining = std::max(0.0, remaining - distance);
            ++waypointIndex_;
            faceNextWaypoint(maze);
            continue;
        }
        const double step = std::min(remaining, distance);
        const float nextX = static_cast<float>(worldX_ + dx * step / distance);
        const float nextZ = static_cast<float>(worldZ_ + dz * step / distance);
        if (!footprintClearAt(maze, nextX, nextZ)) {
            if (!targetCell_ || !repath(maze, *targetCell_, "blocked waypoint"))
                chooseRoamTarget(maze, "blocked target");
            return;
        }
        worldX_ = nextX;
        worldZ_ = nextZ;
        facingX_ = static_cast<float>(dx / distance);
        facingZ_ = static_cast<float>(dz / distance);
        remaining -= step;
        if (step >= distance - 1e-7) {
            worldX_ = targetX;
            worldZ_ = targetZ;
            ++waypointIndex_;
            faceNextWaypoint(maze);
        }
    }
}

void EnemyRoam::onShiftAlert(const Maze& maze, MazePosition snapshot) {
    if (!maze.isWalkable(snapshot.x, snapshot.y)) return;
    shiftSnapshotCell_ = snapshot;
    snapshotAge_ = 0.0;
    ++shiftAlertCount_;
    lastKnownPlayerCell_ = snapshot;
    knowledgeSource_ = EnemyKnowledgeSource::ShiftAlert;
    state_ = EnemyState::ShiftAlert;
    spottingElapsed_ = lostSightElapsed_ = investigationElapsed_ = 0.0;
    repathCooldown_ = 0.0;
    repath(maze, snapshot, "SHIFT alert snapshot");
    std::cout << "ENEMY_SHIFT_ALERT cell=(" << snapshot.x << ','
              << snapshot.y << ")\n";
}

void EnemyRoam::onTopologyChanged(const Maze& maze) {
    if (!footprintClear(maze)) {
        navigationReason_ = "occupied footprint blocked after SHIFT";
        return;
    }
    const auto target = state_ == EnemyState::Roam ||
        (state_ == EnemyState::Spotting && spottingOrigin_ == EnemyState::Roam)
        ? targetCell_ : state_ == EnemyState::ShiftAlert ||
          (state_ == EnemyState::Spotting &&
           spottingOrigin_ == EnemyState::ShiftAlert)
        ? shiftSnapshotCell_ : lastKnownPlayerCell_;
    if (target && repath(maze, *target, "SHIFT repath")) return;
    if (state_ == EnemyState::Roam ||
        (state_ == EnemyState::Spotting && spottingOrigin_ == EnemyState::Roam))
        chooseRoamTarget(maze, "SHIFT target invalid");
    else {
        path_.clear();
        waypointIndex_ = 0;
        targetCell_.reset();
        navigationReason_ = "last known cell invalid after SHIFT";
    }
}

void EnemyRoam::setCellSize(float cellSize) {
    if (!(cellSize > 0.0f)) return;
    const float ratio = cellSize / cellSize_;
    worldX_ *= ratio;
    worldZ_ *= ratio;
    cellSize_ = cellSize;
}
