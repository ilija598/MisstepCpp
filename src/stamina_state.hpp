#pragma once

#include <algorithm>

enum class StaminaMode { Normal, Fatigued, Exhausted };

// Finite stamina uses the approved MISSTEP fatigue rules. Values are supplied
// by the game; unlimited mode remains available for development tests.
struct StaminaState {
    double maximum;
    double drainRate;
    double regenRate;
    double regenDelay;
    double recoveryThreshold;
    double exhaustedRegenRate;
    bool unlimited = false;

    double current;
    double timeSinceSprint = 0.0;
    StaminaMode mode = StaminaMode::Normal;
    bool sprinting = false;
    bool sprintRearmRequired = false;

    StaminaState(double maximum, double drainRate, double regenRate,
                 double regenDelay, double recoveryThreshold,
                 double exhaustedRegenRate,
                 bool unlimited = false)
        : maximum(maximum), drainRate(drainRate), regenRate(regenRate),
          regenDelay(regenDelay), recoveryThreshold(recoveryThreshold),
          exhaustedRegenRate(exhaustedRegenRate),
          unlimited(unlimited), current(maximum) {}

    bool update(double delta, bool moving, bool sprintRequested) {
        delta = std::max(0.0, delta);
        if (unlimited) {
            current = maximum;
            mode = StaminaMode::Normal;
            timeSinceSprint = 0.0;
            sprintRearmRequired = false;
            sprinting = moving && sprintRequested;
            return sprinting;
        }

        sprinting = false;
        if (mode == StaminaMode::Exhausted) {
            if (sprintRequested) return false;

            const double threshold = maximum * recoveryThreshold / 100.0;
            const double toThreshold = std::max(0.0, threshold - current) /
                                       exhaustedRegenRate;
            const double exhaustedTime = std::min(delta, toThreshold);
            current = std::min(threshold,
                               current + exhaustedRegenRate * exhaustedTime);
            timeSinceSprint += exhaustedTime;
            if (delta <= toThreshold + 1e-9) return false;

            mode = StaminaMode::Fatigued;
            sprintRearmRequired = false; // Shift is released at recovery.
            delta -= exhaustedTime;
            const double before = timeSinceSprint;
            timeSinceSprint += delta;
            const double activeTime = std::max(0.0, timeSinceSprint - regenDelay) -
                                      std::max(0.0, before - regenDelay);
            current = std::min(maximum, current + regenRate * activeTime);
            mode = current > maximum * 0.5 ? StaminaMode::Normal
                                           : StaminaMode::Fatigued;
            return false;
        }

        if (!sprintRequested) sprintRearmRequired = false;
        if (moving && sprintRequested && !sprintRearmRequired && current > 0.0) {
            // Split at 50% so crossing the fatigue threshold does not depend
            // on frame length.
            const double half = maximum * 0.5;
            if (current > half) {
                const double normalTime = std::min(delta,
                    (current - half) / drainRate);
                current -= drainRate * normalTime;
                delta -= normalTime;
            }
            if (delta > 0.0)
                current = std::max(0.0, current - drainRate * 1.25 * delta);
            timeSinceSprint = 0.0;
            if (current <= 0.0) {
                current = 0.0;
                mode = StaminaMode::Exhausted;
                sprintRearmRequired = true;
                return false;
            }
            mode = current > half ? StaminaMode::Normal : StaminaMode::Fatigued;
            sprinting = true;
            return true;
        }

        const double before = timeSinceSprint;
        timeSinceSprint += delta;
        const double activeTime = std::max(0.0, timeSinceSprint - regenDelay) -
                                  std::max(0.0, before - regenDelay);
        current = std::min(maximum, current + regenRate * activeTime);
        mode = current > maximum * 0.5 ? StaminaMode::Normal
                                       : StaminaMode::Fatigued;
        return false;
    }

    double ratio() const { return maximum > 0.0 ? current / maximum : 0.0; }

    double movementSpeed(double walkSpeed, double sprintSpeed) const {
        if (mode == StaminaMode::Exhausted) return walkSpeed * 0.7;
        if (!sprinting) return walkSpeed;
        const double staminaFraction = std::clamp(ratio(), 0.5, 1.0);
        return walkSpeed + (sprintSpeed - walkSpeed) * staminaFraction;
    }

    const char* modeName() const {
        switch (mode) {
        case StaminaMode::Normal: return "NORMAL";
        case StaminaMode::Fatigued: return "FATIGUED";
        case StaminaMode::Exhausted: return "EXHAUSTED";
        }
        return "UNKNOWN";
    }
};
