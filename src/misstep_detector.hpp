#pragma once

#include "maze.hpp"

#include <cstddef>
#include <optional>
#include <vector>

constexpr float MISSTEP_COOLDOWN = 15.0f;

struct MisstepConfig {
    int shiftDistance = 4;
    double confirmTime = 5.0;
    double deadEndConfirmTime = 5.0;
    // Python chase settings are recorded for parity but remain inactive until
    // enemy AI supplies CHASE state and a current enemy cell.
    double deadEndChaseConfirmTime = 1.5;
    int deadEndChaseMaxGraphDistance = 5;
};

enum class MisstepReason { Normal, DeadEnd };

struct MisstepConfirmed {
    MazePosition playerCell;
    MazePosition junction;
    MazePosition wrongBranch;
    int wrongRouteDepth = 0;
    MisstepReason reason = MisstepReason::Normal;
    double elapsed = 0.0;
};

class MisstepDetector {
public:
    explicit MisstepDetector(MisstepConfig config = {});
    void reset(const Maze& maze, MazePosition initialCell);
    void recalculatePath(const Maze& maze, MazePosition currentCell,
                         std::size_t topologyRevision = 0);
    std::optional<MisstepConfirmed> update(MazePosition cell, double delta);

    MazePosition currentCell() const { return currentCell_; }
    std::optional<MazePosition> previousCell() const { return previousCell_; }
    const std::vector<MazePosition>& validRoute() const { return validRoute_; }
    bool isOnValidRoute() const;
    int wrongRouteDepth() const { return wrongRouteDepth_; }
    int distanceFromValidRoute(MazePosition cell) const;
    bool isDeadEnd(MazePosition cell) const;
    bool hasPending() const { return pending_.has_value(); }
    bool excursionConfirmed() const { return excursionConfirmed_; }
    bool confirmationActive() const;
    double confirmationElapsed() const;
    double confirmationTime() const;
    const char* pendingReason() const;
    std::size_t confirmationCount() const { return confirmationCount_; }
    bool cooldownActive() const { return cooldownRemaining_ > 0.0; }
    double cooldownRemaining() const { return cooldownRemaining_; }
    double cooldownDuration() const { return MISSTEP_COOLDOWN; }
    bool cooldownIncidentTracked() const { return cooldownActive() && pending_.has_value(); }
    std::size_t referenceRouteRevision() const { return topologyRevision_; }
    std::optional<MazePosition> activeJunction() const;
    std::optional<MazePosition> activeBranch() const;
    const char* stateName() const;
    const char* suppressionReason() const;

private:
    struct Decision {
        MazePosition junction;
        MazePosition arrival;
        MazePosition correct;
        std::vector<MazePosition> choices;
    };
    struct Pending {
        Decision decision;
        MazePosition wrongBranch;
        double elapsed = 0.0;
        double confirmTime = 0.0;
        bool graceActive = false;
        std::optional<MisstepReason> reason;
    };
    struct Consumed {
        MazePosition junction;
        MazePosition wrongBranch;
    };

    MisstepConfig config_;
    const Maze* maze_ = nullptr;
    MazePosition currentCell_{};
    std::optional<MazePosition> previousCell_;
    std::optional<Decision> activeDecision_;
    std::optional<MazePosition> resolvedJunction_;
    std::optional<Pending> pending_;
    std::vector<Consumed> consumed_;
    std::optional<Consumed> currentConsumed_;
    std::vector<MazePosition> validRoute_;
    std::vector<int> routeDistances_;
    int wrongRouteDepth_ = 0;
    bool excursionConfirmed_ = false;
    std::size_t confirmationCount_ = 0;
    double cooldownRemaining_ = 0.0;
    std::size_t topologyRevision_ = 0;

    std::vector<MazePosition> walkableNeighbors(MazePosition cell) const;
    void beginJunction(MazePosition cell, MazePosition arrival);
    void resolveActive(MazePosition chosen, bool armGrace = true);
    std::optional<MisstepConfirmed> updatePending(MazePosition cell,
                                                   double delta);
    bool wasConsumed(MazePosition junction, MazePosition branch) const;
    void updateLocalLockout(MazePosition cell);
    void cancelPendingAtRoute(MazePosition cell);
    void rebuildValidRoute();
    void logTransition(const char* name,
                       std::optional<MazePosition> junction = std::nullopt,
                       std::optional<MazePosition> branch = std::nullopt,
                       double graceElapsed = -1.0) const;
};
