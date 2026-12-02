#pragma once

#include "maze.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

// World coordinates use the centered grid convention shared by the player.
// Player coordinates enter navigation only after a successful visibility check.
struct EnemyPlayerPosition { float x; float z; };

enum class EnemyState { Roam, Spotting, Chase, LostSight, ShiftAlert, Investigate };
enum class EnemyKnowledgeSource { None, Vision, Proximity, ShiftAlert };

class EnemyRoam {
public:
    void reset(const Maze& maze, std::uint64_t seed, float cellSize = 3.0f);
    void update(const Maze& maze, double deltaSeconds,
                std::optional<EnemyPlayerPosition> player = std::nullopt);
    bool canSeePlayer(const Maze& maze, EnemyPlayerPosition player) const;
    bool canDetectByProximity(const Maze& maze,
                              EnemyPlayerPosition player) const;
    bool hasClearLine(const Maze& maze, EnemyPlayerPosition player) const;
    void onTopologyChanged(const Maze& maze);
    void onShiftAlert(const Maze& maze, MazePosition snapshot);
    void setCellSize(float cellSize);

    MazePosition spawnCell() const { return spawnCell_; }
    MazePosition currentCell(const Maze& maze) const;
    std::optional<MazePosition> targetCell() const { return targetCell_; }
    const std::vector<MazePosition>& path() const { return path_; }
    std::size_t waypointIndex() const { return waypointIndex_; }
    std::size_t remainingPathLength() const;
    std::size_t targetsChosen() const { return targetsChosen_; }
    const std::string& navigationReason() const { return navigationReason_; }
    float worldX() const { return worldX_; }
    float worldZ() const { return worldZ_; }
    float cellSize() const { return cellSize_; }
    float collisionRadius() const { return 0.4f * cellSize_ / 3.0f; }
    float speed() const { return 3.8f * cellSize_ / 3.0f; }
    float currentSpeed() const;
    EnemyState state() const { return state_; }
    const char* stateName() const;
    bool playerVisible() const { return playerVisible_; }
    bool normalVisualDetection() const { return normalVisualDetection_; }
    bool proximityDetection() const { return proximityDetection_; }
    bool lineOfSightBlocked() const { return lineOfSightBlocked_; }
    float distanceToPlayer() const { return distanceToPlayer_; }
    bool hasConfirmedVisualContact() const { return hasConfirmedVisualContact_; }
    float facingX() const { return facingX_; }
    float facingZ() const { return facingZ_; }
    float viewDistance() const { return 20.0f; }
    float fieldOfViewDegrees() const { return 120.0f; }
    float proximityAwarenessDistance() const { return 2.0f; }
    double spottingProgress() const { return spottingElapsed_ / 0.5; }
    double timeSinceLastSeen() const { return lostSightElapsed_; }
    double chaseRepathCooldown() const { return repathCooldown_; }
    std::optional<MazePosition> lastKnownPlayerCell() const { return lastKnownPlayerCell_; }
    std::optional<MazePosition> lastVisualCell() const { return lastVisualCell_; }
    std::optional<MazePosition> shiftSnapshotCell() const { return shiftSnapshotCell_; }
    EnemyKnowledgeSource knowledgeSource() const { return knowledgeSource_; }
    const char* knowledgeSourceName() const;
    double snapshotAge() const { return snapshotAge_; }
    bool targetIsObserved() const {
        return playerVisible_ && state_ == EnemyState::Chase &&
               lastKnownPlayerCell_ && targetCell_ == lastKnownPlayerCell_;
    }
    const std::vector<MazePosition>& knownPatrolRoute() const { return knownPatrolRoute_; }
    std::optional<MazePosition> patrolTarget() const { return patrolTarget_; }
    std::size_t shiftAlertCount() const { return shiftAlertCount_; }
    float captureDistance(float playerRadius) const { return playerRadius + collisionRadius(); }
    bool sweptContact(const Maze& maze, EnemyPlayerPosition previousEnemy,
                      EnemyPlayerPosition previousPlayer,
                      EnemyPlayerPosition currentPlayer, float playerRadius) const;
    bool footprintClear(const Maze& maze) const;

private:
    MazePosition spawnCell_{};
    std::optional<MazePosition> targetCell_;
    std::vector<MazePosition> path_;
    std::size_t waypointIndex_ = 0;
    std::size_t targetsChosen_ = 0;
    std::mt19937_64 rng_{};
    float worldX_ = 0.0f;
    float worldZ_ = 0.0f;
    float cellSize_ = 3.0f;
    std::string navigationReason_ = "not initialized";
    EnemyState state_ = EnemyState::Roam;
    bool playerVisible_ = false;
    bool normalVisualDetection_ = false;
    bool proximityDetection_ = false;
    bool lineOfSightBlocked_ = false;
    float distanceToPlayer_ = -1.0f;
    bool hasConfirmedVisualContact_ = false;
    EnemyState spottingOrigin_ = EnemyState::Roam;
    float facingX_ = 0.0f;
    float facingZ_ = -1.0f;
    double spottingElapsed_ = 0.0;
    double lostSightElapsed_ = 0.0;
    double repathCooldown_ = 0.0;
    std::optional<MazePosition> lastKnownPlayerCell_;
    std::optional<MazePosition> lastVisualCell_;
    std::optional<MazePosition> shiftSnapshotCell_;
    std::optional<MazePosition> patrolTarget_;
    std::vector<MazePosition> knownPatrolRoute_;
    EnemyKnowledgeSource knowledgeSource_ = EnemyKnowledgeSource::None;
    double snapshotAge_ = 0.0;
    double investigationElapsed_ = 0.0;
    std::size_t shiftAlertCount_ = 0;

    bool chooseRoamTarget(const Maze& maze, const char* reason);
    bool repath(const Maze& maze, MazePosition destination,
                const char* reason);
    bool footprintClearAt(const Maze& maze, float x, float z) const;
    void faceNextWaypoint(const Maze& maze);
    void returnToPatrol(const Maze& maze, const char* reason);
    std::size_t sample(std::size_t count);
};
