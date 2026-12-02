#pragma once

#include <cstdint>

enum class GameLifecycleState {
    Playing,
    Completed,
    Caught,
    RestartPending,
    Closing,
};

// Small run-level transition model. The maze and gameplay systems remain owned
// by the application; this class only gates restart and close transitions.
class GameLifecycle {
public:
    GameLifecycleState state() const { return state_; }
    std::uint64_t runNumber() const { return runNumber_; }
    bool isPlaying() const { return state_ == GameLifecycleState::Playing; }
    bool isCompleted() const { return state_ == GameLifecycleState::Completed; }
    bool isCaught() const { return state_ == GameLifecycleState::Caught; }
    double elapsedSeconds() const { return elapsedSeconds_; }

    void advance(double deltaSeconds) {
        if (isPlaying() && deltaSeconds > 0.0) elapsedSeconds_ += deltaSeconds;
    }

    bool completeRun() {
        if (!isPlaying()) return false;
        state_ = GameLifecycleState::Completed;
        return true;
    }

    bool catchPlayer() {
        if (!isPlaying()) return false;
        state_ = GameLifecycleState::Caught;
        return true;
    }

    bool requestRestart() {
        if (state_ != GameLifecycleState::Playing &&
            state_ != GameLifecycleState::Completed &&
            state_ != GameLifecycleState::Caught) return false;
        state_ = GameLifecycleState::RestartPending;
        return true;
    }

    bool completeRestart() {
        if (state_ != GameLifecycleState::RestartPending) return false;
        ++runNumber_;
        elapsedSeconds_ = 0.0;
        state_ = GameLifecycleState::Playing;
        return true;
    }

    void close() { state_ = GameLifecycleState::Closing; }

private:
    GameLifecycleState state_ = GameLifecycleState::Playing;
    std::uint64_t runNumber_ = 1;
    double elapsedSeconds_ = 0.0;
};
