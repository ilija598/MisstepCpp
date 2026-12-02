#include "misstep_detector.hpp"
#include "route_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>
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
    currentConsumed_.reset();
    wrongRouteDepth_ = 0;
    excursionConfirmed_ = false;
    confirmationCount_ = 0;
    cooldownRemaining_ = 0.0;
    topologyRevision_ = 0;

    rebuildValidRoute();
}

void MisstepDetector::recalculatePath(const Maze& maze,
                                      MazePosition currentCell,
                                      std::size_t topologyRevision) {
    maze_ = &maze;
    currentCell_ = currentCell;
    activeDecision_.reset();
    pending_.reset();
    currentConsumed_.reset();
    resolvedJunction_.reset();
    excursionConfirmed_ = false;
    wrongRouteDepth_ = 0;
    // Only a changed topology invalidates old junction/branch keys.
    if (topologyRevision != topologyRevision_) consumed_.clear();
    topologyRevision_ = topologyRevision;
    rebuildValidRoute();
}

void MisstepDetector::logTransition(
    const char* name, std::optional<MazePosition> junction,
    std::optional<MazePosition> branch, double graceElapsed) const {
    std::ostringstream line;
    line << '[' << name << "] player=(" << currentCell_.x << ','
         << currentCell_.y << ") junction=";
    if (junction) line << '(' << junction->x << ',' << junction->y << ')';
    else line << "--";
    line << " branch=";
    if (branch) line << '(' << branch->x << ',' << branch->y << ')';
    else line << "--";
    line << " depth=" << wrongRouteDepth_ << std::fixed
         << std::setprecision(3) << " cooldown=" << cooldownRemaining_
         << "s grace=" << (graceElapsed >= 0.0 ? graceElapsed
                                                : confirmationElapsed())
         << "s revision=" << topologyRevision_;
    std::cout << line.str() << '\n';
}

void MisstepDetector::rebuildValidRoute() {
    const Maze& maze = *maze_;
    validRoute_ = FindShortestPath(maze, currentCell_, maze.exit());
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

std::optional<MazePosition> MisstepDetector::activeJunction() const {
    if (pending_) return pending_->decision.junction;
    if (activeDecision_) return activeDecision_->junction;
    if (currentConsumed_) return currentConsumed_->junction;
    return std::nullopt;
}

std::optional<MazePosition> MisstepDetector::activeBranch() const {
    if (pending_) return pending_->wrongBranch;
    if (currentConsumed_) return currentConsumed_->wrongBranch;
    return std::nullopt;
}

const char* MisstepDetector::stateName() const {
    if (cooldownActive()) return "COOLDOWN";
    if (confirmationActive()) return "PENDING";
    if (currentConsumed_) return "CONSUMED";
    return isOnValidRoute() ? "ON_ROUTE" : "OFF_ROUTE";
}

const char* MisstepDetector::suppressionReason() const {
    if (cooldownActive()) return "cooldown";
    if (excursionConfirmed_) return "confirmed excursion";
    if (currentConsumed_) return "consumed branch";
    if (pending_ && !pending_->graceActive) return "below depth threshold";
    if (!pending_ && !isOnValidRoute()) return "no active branch decision";
    return "none";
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

void MisstepDetector::cancelPendingAtRoute(MazePosition cell) {
    const Decision decision = pending_->decision;
    logTransition("MISSTEP_PENDING_CANCELLED", decision.junction,
                  pending_->wrongBranch);
    pending_.reset();
    currentConsumed_.reset();
    resolvedJunction_.reset();
    activeDecision_.reset();
    // A retreat to the original junction can be followed by any outgoing
    // branch, including the same unconfirmed branch.
    if (cell == decision.junction) activeDecision_ = decision;
    else if (previousCell_ && cell != *previousCell_)
        beginJunction(cell, *previousCell_);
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

void MisstepDetector::resolveActive(MazePosition chosen, bool armGrace) {
    if (!activeDecision_) return;
    Decision decision = std::move(*activeDecision_);
    activeDecision_.reset();
    if (std::find(decision.choices.begin(), decision.choices.end(), chosen) ==
        decision.choices.end()) return;
    resolvedJunction_ = decision.junction;
    if (chosen == decision.correct) return;
    if (wasConsumed(decision.junction, chosen)) {
        currentConsumed_ = Consumed{decision.junction, chosen};
        logTransition("MISSTEP_DECISION_CONSUMED", decision.junction, chosen);
        return;
    }
    currentConsumed_.reset();
    pending_ = Pending{std::move(decision), chosen};
    wrongRouteDepth_ = distanceFromValidRoute(chosen);
    if (armGrace) updatePending(chosen, 0.0);
}

std::optional<MisstepConfirmed> MisstepDetector::updatePending(
    MazePosition cell, double delta) {
    if (!pending_) return std::nullopt;
    Pending& pending = *pending_;
    const int depth = distanceFromValidRoute(cell);
    wrongRouteDepth_ = depth;
    if (depth == 0) {
        cancelPendingAtRoute(cell);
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
            logTransition("MISSTEP_PENDING", pending.decision.junction,
                          pending.wrongBranch);
        }
        return std::nullopt;
    }

    const bool deadEndGrace = pending.reason == MisstepReason::DeadEnd;
    if (depth < config_.shiftDistance && !deadEndGrace) {
        if (pending.graceActive)
            logTransition("MISSTEP_PENDING_CANCELLED",
                          pending.decision.junction, pending.wrongBranch);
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
        logTransition("MISSTEP_PENDING", pending.decision.junction,
                      pending.wrongBranch);
        return std::nullopt;
    }

    pending.elapsed += std::max(0.0, delta);
    if (pending.elapsed < pending.confirmTime) return std::nullopt;

    const MisstepConfirmed event{cell, pending.decision.junction,
        pending.wrongBranch, depth, *pending.reason, pending.elapsed};
    pending_.reset();
    if (wasConsumed(event.junction, event.wrongBranch)) return std::nullopt;
    consumed_.push_back({event.junction, event.wrongBranch});
    currentConsumed_ = Consumed{event.junction, event.wrongBranch};
    excursionConfirmed_ = true;
    ++confirmationCount_;
    cooldownRemaining_ = MISSTEP_COOLDOWN;
    logTransition("MISSTEP_CONFIRMED", event.junction, event.wrongBranch,
                  event.elapsed);
    logTransition("MISSTEP_COOLDOWN_STARTED", event.junction,
                  event.wrongBranch, event.elapsed);
    return event;
}

std::optional<MisstepConfirmed> MisstepDetector::update(
    MazePosition cell, double delta) {
    if (!maze_ || !maze_->isWalkable(cell.x, cell.y)) return std::nullopt;
    wrongRouteDepth_ = distanceFromValidRoute(cell);
    if (wrongRouteDepth_ == 0) currentConsumed_.reset();
    if (cooldownActive()) {
        const double remainingBefore = cooldownRemaining_;
        cooldownRemaining_ = std::max(0.0,
            cooldownRemaining_ - std::max(0.0, delta));
        if (cooldownRemaining_ < 1e-9) cooldownRemaining_ = 0.0;
        // Keep the incident's junction and branch while suppressing grace.
        // Otherwise expiry while stationary has no decision to reevaluate.
        if (cell != currentCell_) {
            const MazePosition oldCell = currentCell_;
            previousCell_ = oldCell;
            currentCell_ = cell;
            updateLocalLockout(cell);
            wrongRouteDepth_ = distanceFromValidRoute(cell);
            if (wrongRouteDepth_ == 0) {
                excursionConfirmed_ = false;
                if (pending_) cancelPendingAtRoute(cell);
            }
            if (!excursionConfirmed_ && !pending_) {
                const bool hadActiveDecision = activeDecision_.has_value();
                resolveActive(cell, false);
                if (!hadActiveDecision && !pending_) beginJunction(cell, oldCell);
            }
        }
        if (cooldownActive()) return std::nullopt;
        logTransition("MISSTEP_COOLDOWN_EXPIRED",
                      pending_ ? std::optional(pending_->decision.junction)
                               : std::nullopt,
                      pending_ ? std::optional(pending_->wrongBranch)
                               : std::nullopt);
        if (!excursionConfirmed_ && pending_) {
            // Only time after expiry can contribute to the new grace period.
            updatePending(cell, 0.0);
            return updatePending(cell,
                std::max(0.0, delta - remainingBefore));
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
