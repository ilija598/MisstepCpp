#pragma once

#include "maze.hpp"
#include "misstep_detector.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

struct ShiftContext {
    MazePosition playerCell;
    std::optional<MazePosition> previousCell;
    std::optional<MazePosition> enemyCell;
    float playerWorldX = 0.0f;
    float playerWorldZ = 0.0f;
    float cellSize = 3.0f;
    float playerRadius = 0.64f;
    std::optional<float> enemyWorldX;
    std::optional<float> enemyWorldZ;
    float enemyRadius = 0.0f;
};

struct ShiftOutcome {
    bool success = false;
    MazePosition closedCell{};
    MazePosition openedCell{};
    int oldPathLength = -1;
    int newPathLength = -1;
    std::string reason;
    std::size_t topologyRevision = 0;
    std::size_t candidatePairsTried = 0;
    std::size_t candidatePairsRejected = 0;
    std::size_t topologyRejections = 0;
    double selectionMilliseconds = 0.0;
    int openDistance = -1;
    int closeDistance = -1;
    int closeToWrongBranch = -1;
    bool closeOnDecisionPath = false;
};

enum class ShiftStrategy { Original, Quality };

// Optional laboratory instrumentation. A null trace leaves gameplay behavior
// and candidate ordering unchanged.
struct ShiftCandidateRecord {
    MazePosition closed{};
    MazePosition opened{};
    int openingTier = 0;
    std::string result;
    std::optional<std::array<int, 11>> qualityScore;
    bool selected = false;
};
struct ShiftTrace {
    std::vector<ShiftCandidateRecord> candidates;
};

class ShiftSystem {
public:
    explicit ShiftSystem(Maze& maze,
                         ShiftStrategy strategy = ShiftStrategy::Original)
        : maze_(maze), strategy_(strategy) {}
    ShiftOutcome attempt(const MisstepConfirmed& event,
                         const ShiftContext& context,
                         ShiftTrace* trace = nullptr);
    void reset();

    std::size_t successCount() const { return successCount_; }
    std::size_t failureCount() const { return failureCount_; }
    std::size_t attemptCount() const { return attemptCount_; }
    std::size_t topologyRevision() const { return topologyRevision_; }
    std::optional<MazePosition> lastOpenedCell() const { return lastOpened_; }
    std::optional<MazePosition> lastClosedCell() const { return lastClosed_; }
    const std::string& lastFailureReason() const { return lastFailureReason_; }
    bool isShiftWall(MazePosition cell) const;

private:
    Maze& maze_;
    ShiftStrategy strategy_;
    std::size_t successCount_ = 0;
    std::size_t failureCount_ = 0;
    std::size_t attemptCount_ = 0;
    std::size_t topologyRevision_ = 0;
    std::optional<MazePosition> lastOpened_;
    std::optional<MazePosition> lastClosed_;
    std::string lastFailureReason_;
    std::vector<MazePosition> permanentClosed_;
    std::vector<std::pair<MazePosition, MazePosition>> attemptedBranches_;
};
