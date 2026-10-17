#include "misstep_detector.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <utility>

namespace {
constexpr std::array<MazePosition, 4> kNeighbors{{
    {0, -1}, {0, 1}, {-1, 0}, {1, 0},
}};

std::size_t Index(const Maze& maze, MazePosition cell) {
    return static_cast<std::size_t>(cell.y) * maze.width() + cell.x;
}
} // namespace

MisstepDetector::MisstepDetector(MisstepConfig config) : config_(config) {}

void MisstepDetector::reset(const Maze& maze, MazePosition initialCell) {
    maze_ = &maze;
    currentCell_ = initialCell;
    previousCell_.reset();
    activeDecision_.reset();
    resolvedJunction_.reset();
    pending_.reset();
    consumed_.clear();
    wrongRouteDepth_ = 0;
    excursionConfirmed_ = false;
    confirmationCount_ = 0;
    cooldownRemaining_ = 0.0;

    validRoute_ = FindShortestPath(maze, initialCell, maze.exit());
    routeDistances_.assign(static_cast<std::size_t>(maze.width()) *
                           maze.height(), -1);
    std::deque<MazePosition> queue;
    for (MazePosition cell : validRoute_) {
        routeDistances_[Index(maze, cell)] = 0;
        queue.push_back(cell);
    }
    while (!queue.empty()) {
        const MazePosition cell = queue.front();
        queue.pop_front();
        const int nextDistance = routeDistances_[Index(maze, cell)] + 1;
        for (MazePosition neighbor : walkableNeighbors(cell)) {
            int& distance = routeDistances_[Index(maze, neighbor)];
            if (distance >= 0) continue;
            distance = nextDistance;
            queue.push_back(neighbor);
        }
    }
}

std::vector<MazePosition> MisstepDetector::walkableNeighbors(
    MazePosition cell) const {
    std::vector<MazePosition> neighbors;
    for (MazePosition offset : kNeighbors) {
        const MazePosition next{cell.x + offset.x, cell.y + offset.y};
        if (maze_->isWalkable(next.x, next.y)) neighbors.push_back(next);
    }
    return neighbors;
}

int MisstepDetector::distanceFromValidRoute(MazePosition cell) const {
    if (!maze_ || !maze_->isWalkable(cell.x, cell.y)) return -1;
    return routeDistances_[Index(*maze_, cell)];
}

bool MisstepDetector::isOnValidRoute() const {
    return distanceFromValidRoute(currentCell_) == 0;
}

bool MisstepDetector::isDeadEnd(MazePosition cell) const {
    return maze_ && cell != maze_->start() && cell != maze_->exit() &&
           maze_->isWalkable(cell.x, cell.y) &&
           walkableNeighbors(cell).size() == 1;
}

bool MisstepDetector::confirmationActive() const {
    return pending_ && pending_->graceActive;
}

double MisstepDetector::confirmationElapsed() const {
    return confirmationActive() ? pending_->elapsed : 0.0;
}

double MisstepDetector::confirmationTime() const {
    return confirmationActive() ? pending_->confirmTime : 0.0;
}

const char* MisstepDetector::pendingReason() const {
    if (!confirmationActive()) return "none";
    return pending_->reason == MisstepReason::DeadEnd ? "dead end" : "normal";
}

void MisstepDetector::updateLocalLockout(MazePosition cell) {
    if (!resolvedJunction_) return;
    const int distance = std::abs(cell.x - resolvedJunction_->x) +
                         std::abs(cell.y - resolvedJunction_->y);
    if (distance > 1) resolvedJunction_.reset();
}

void MisstepDetector::beginJunction(MazePosition cell,
                                   MazePosition arrival) {
    if (resolvedJunction_ == cell) return;
    const auto neighbors = walkableNeighbors(cell);
    if (neighbors.size() < 3) return;
    std::vector<MazePosition> choices;
    for (MazePosition neighbor : neighbors) {
        if (neighbor != arrival) choices.push_back(neighbor);
    }
    if (choices.size() < 2) return;
    const auto path = FindShortestPath(*maze_, cell, maze_->exit());
    if (path.size() < 2 ||
        std::find(choices.begin(), choices.end(), path[1]) == choices.end())
        return;
    activeDecision_ = Decision{cell, arrival, path[1], std::move(choices)};
}

bool MisstepDetector::wasConsumed(MazePosition junction,
                                 MazePosition branch) const {
    return std::any_of(consumed_.begin(), consumed_.end(),
        [=](const Consumed& item) {
            return item.junction == junction && item.wrongBranch == branch;
        });
}

void MisstepDetector::resolveActive(MazePosition chosen) {
    if (!activeDecision_) return;
    Decision decision = std::move(*activeDecision_);
    activeDecision_.reset();
    if (std::find(decision.choices.begin(), decision.choices.end(), chosen) ==
        decision.choices.end()) return;
    resolvedJunction_ = decision.junction;
    if (chosen == decision.correct ||
        wasConsumed(decision.junction, chosen)) return;
    pending_ = Pending{std::move(decision), chosen};
    wrongRouteDepth_ = distanceFromValidRoute(chosen);
    updatePending(chosen, 0.0);
}

std::optional<MisstepConfirmed> MisstepDetector::updatePending(
    MazePosition cell, double delta) {
    if (!pending_) return std::nullopt;
    Pending& pending = *pending_;
    const int depth = distanceFromValidRoute(cell);
    wrongRouteDepth_ = depth;
    if (depth == 0) {
        pending_.reset();
        return std::nullopt;
    }

    const bool deadEnd = isDeadEnd(cell);
    if (deadEnd && (!pending.reason ||
                    pending.reason == MisstepReason::Normal)) {
        if (pending.graceActive) {
            // Python keeps elapsed time and the existing deadline when a
            // normal grace becomes a dead-end grace.
            pending.reason = MisstepReason::DeadEnd;
        } else {
            pending.graceActive = true;
            pending.reason = MisstepReason::DeadEnd;
            pending.confirmTime = config_.deadEndConfirmTime;
            pending.elapsed = 0.0;
        }
        return std::nullopt;
    }

    const bool deadEndGrace = pending.reason == MisstepReason::DeadEnd;
    if (depth < config_.shiftDistance && !deadEndGrace) {
        pending.elapsed = 0.0;
        pending.graceActive = false;
        pending.reason.reset();
        pending.confirmTime = 0.0;
        return std::nullopt;
    }
    if (!pending.graceActive) {
        pending.graceActive = true;
        pending.reason = MisstepReason::Normal;
        pending.confirmTime = config_.confirmTime;
        pending.elapsed = 0.0;
        return std::nullopt;
    }

    pending.elapsed += std::max(0.0, delta);
    if (pending.elapsed < pending.confirmTime) return std::nullopt;

    const MisstepConfirmed event{cell, pending.decision.junction,
        pending.wrongBranch, depth, *pending.reason, pending.elapsed};
    pending_.reset();
    if (wasConsumed(event.junction, event.wrongBranch)) return std::nullopt;
    consumed_.push_back({event.junction, event.wrongBranch});
    excursionConfirmed_ = true;
    ++confirmationCount_;
    cooldownRemaining_ = MISSTEP_COOLDOWN;
    return event;
}

std::optional<MisstepConfirmed> MisstepDetector::update(
    MazePosition cell, double delta) {
    if (!maze_ || !maze_->isWalkable(cell.x, cell.y)) return std::nullopt;
    if (cooldownActive()) {
        cooldownRemaining_ = std::max(0.0,
            cooldownRemaining_ - std::max(0.0, delta));
        if (cooldownRemaining_ < 1e-9) cooldownRemaining_ = 0.0;
        // Continue cell/route diagnostics, but do not arm a decision or grace
        // while cooldown is active. The confirmed excursion remains latched
        // until the player returns to the valid route.
        if (cell != currentCell_) {
            const MazePosition oldCell = currentCell_;
            previousCell_ = oldCell;
            currentCell_ = cell;
            updateLocalLockout(cell);
            wrongRouteDepth_ = distanceFromValidRoute(cell);
            if (wrongRouteDepth_ == 0) excursionConfirmed_ = false;
            if (!cooldownActive() && !excursionConfirmed_)
                beginJunction(cell, oldCell);
        }
        return std::nullopt;
    }
    if (cell == currentCell_) return updatePending(cell, delta);

    const MazePosition oldCell = currentCell_;
    previousCell_ = oldCell;
    currentCell_ = cell;
    updateLocalLockout(cell);
    if (pending_) return updatePending(cell, delta);
    if (excursionConfirmed_) {
        wrongRouteDepth_ = distanceFromValidRoute(cell);
        if (wrongRouteDepth_ == 0) excursionConfirmed_ = false;
        else return std::nullopt;
    }
    const bool hadActiveDecision = activeDecision_.has_value();
    resolveActive(cell);
    if (!hadActiveDecision && !pending_) beginJunction(cell, oldCell);
    return std::nullopt;
}
