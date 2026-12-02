#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct MazePosition {
    int x = 0;
    int y = 0;
    bool operator==(const MazePosition&) const = default;
};

struct MazeGenerationConfig {
    double deadEndRemovalRatio = 0.15;
    double growingTreeNewestBias = 0.50;
    int maxCorridorSegmentSmall = 14;
    int maxCorridorSegmentLarge = 16;
    int maxGenerationAttempts = 20;
    int minimumExitPathLength = 26;

};

struct MazeMetrics {
    std::size_t walkableCells = 0;
    std::size_t wallCells = 0;
    std::size_t edges = 0;
    std::size_t deadEnds = 0;
    std::size_t junctions = 0;
    std::size_t independentCycles = 0;
    std::size_t shortestPathLength = 0;
    std::size_t openTwoByTwoBlocks = 0;
    std::size_t loopsAdded = 0;
    std::size_t loopTarget = 0;
    std::size_t deadEndsBeforeLoops = 0;
    std::size_t deadEndsRemoved = 0;
    std::size_t generationAttempts = 0;
    std::size_t longestCorridorSegment = 0;
    double walkablePercentage = 0.0;
    double deadEndRatio = 0.0;
    double averageDegree = 0.0;
    bool minimumExitPathMet = false;
    bool qualityFallback = false;
};

struct MazeValidation {
    bool boundariesClosed = false;
    bool startReachesExit = false;
    bool allWalkableConnected = false;
    bool noOpenTwoByTwo = false;
    bool cycleCountCorrect = false;
    MazeMetrics metrics;
    bool ok() const;
    std::vector<std::string> failures() const;
};

class Maze {
public:
    Maze(int width, int height,
         MazeGenerationConfig config = MazeGenerationConfig{});
    void generate(std::uint64_t seed);
    int width() const { return width_; }
    int height() const { return height_; }
    bool inBounds(int x, int y) const;
    bool isWalkable(int x, int y) const;
    int cell(int x, int y) const;
    MazePosition start() const { return start_; }
    MazePosition exit() const { return exit_; }
    std::uint64_t seed() const { return seed_; }
    const std::vector<int>& grid() const { return grid_; }
    MazeValidation validate() const;
    std::string toBinaryMatrix() const;
    // Builds and validates a separate complete topology; the caller commits
    // the returned maze only after physical clearance also succeeds.
    std::optional<Maze> shiftedCopy(MazePosition closed, MazePosition opened,
                                    MazePosition player,
                                    std::string* rejection = nullptr) const;

private:
    int width_;
    int height_;
    MazeGenerationConfig config_;
    std::vector<int> grid_;
    MazePosition start_;
    MazePosition exit_;
    std::uint64_t seed_ = 0;
    std::size_t loopsAdded_ = 0;
    std::size_t loopTarget_ = 0;
    std::size_t deadEndsBeforeLoops_ = 0;
    std::size_t deadEndsRemoved_ = 0;
    std::size_t generationAttempts_ = 0;
    std::size_t longestCorridorSegment_ = 0;
    bool qualityFallback_ = false;

    std::size_t indexOf(int x, int y) const;
    void setWalkable(int x, int y);
    std::size_t shortestPathLength() const;
};
