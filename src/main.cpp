#include "maze.hpp"
#include "game_lifecycle.hpp"
#include "exit_placement.hpp"
#include "route_tracker.hpp"
#include "stamina_state.hpp"
#include "misstep_detector.hpp"
#include "shift_system.hpp"
#include "enemy_roam.hpp"
#include "raylib.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

bool RunMisstepTests();
bool RunShiftTests();
bool RunShiftTopologyAudit();
bool RunShiftStressTest();
bool RunShiftQualityAB();
bool RunEnemyRoamTests();

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kMazeWidth = 31;
constexpr int kMazeHeight = 25;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kEyeHeight = 1.65f;
constexpr float kBasePlayerRadius = 0.32f;
constexpr float kReferenceCellSize = 3.0f;
constexpr float kExitReachDistance = 1.4f;
constexpr int kMinimumExitBfsDistance = 26;
constexpr const char* kBuildId = __DATE__ " " __TIME__;
constexpr float kFloorY = -0.04f;
constexpr float kGuideY = kFloorY + 0.03f;
constexpr float kGuideWidth = 0.12f;
constexpr float kGuideThickness = 0.012f;

// Python config.py movement and stamina values. Finite stamina is enabled for
// this playable milestone; Python's current testing flag sets unlimited=True.
constexpr float kMouseSensitivity = 0.0025f;
constexpr float kWalkSpeed = 5.0f;
constexpr float kSprintSpeed = 8.0f;
constexpr double kMaxStamina = 100.0;
constexpr double kStaminaDrain = 25.0;
constexpr double kStaminaRegen = 18.0;
constexpr double kStaminaRegenDelay = 1.0;
constexpr double kStaminaRecoveryThreshold = 25.0;
constexpr double kExhaustedRegen = 5.0;

StaminaState NewStaminaState() {
    return {kMaxStamina, kStaminaDrain, kStaminaRegen,
            kStaminaRegenDelay, kStaminaRecoveryThreshold,
            kExhaustedRegen};
}

struct WorldScalePreset {
    const char* name;
    float cellSize;
    float wallHeight;
};

constexpr std::array<WorldScalePreset, 3> kWorldScales{{
    {"Small", 1.5f, 3.0f},
    {"Medium", 3.0f, 3.0f},
    {"Large", 4.0f, 3.0f},
}};

struct Direction {
    int x;
    int y;
    float yaw;
};

constexpr std::array<Direction, 4> kFacingDirections{{
    {0, -1, 0.0f}, {1, 0, kPi / 2.0f},
    {0, 1, kPi}, {-1, 0, -kPi / 2.0f},
}};

float GridToWorld(float gridCoordinate, int dimension, float cellSize) {
    return (gridCoordinate - (dimension - 1) * 0.5f) * cellSize;
}

float WorldToGrid(float worldCoordinate, int dimension, float cellSize) {
    return worldCoordinate / cellSize + (dimension - 1) * 0.5f;
}

Vector3 CellWorldPosition(const Maze& maze, int x, int y,
                          const WorldScalePreset& scale, float worldY) {
    return {GridToWorld(static_cast<float>(x), maze.width(), scale.cellSize),
            worldY,
            GridToWorld(static_cast<float>(y), maze.height(), scale.cellSize)};
}

float PlayerRadius(const WorldScalePreset& scale) {
    return kBasePlayerRadius * scale.cellSize / 1.5f;
}

bool CollidesAt(const Maze& maze, float x, float z,
                const WorldScalePreset& scale) {
    const float gridX = WorldToGrid(x, maze.width(), scale.cellSize);
    const float gridY = WorldToGrid(z, maze.height(), scale.cellSize);
    const int baseX = static_cast<int>(std::floor(gridX));
    const int baseY = static_cast<int>(std::floor(gridY));

    for (int cellY = baseY - 1; cellY <= baseY + 1; ++cellY) {
        for (int cellX = baseX - 1; cellX <= baseX + 1; ++cellX) {
            if (!maze.inBounds(cellX, cellY) || maze.isWalkable(cellX, cellY)) {
                continue;
            }
            const Vector3 wall = CellWorldPosition(maze, cellX, cellY, scale, 0.0f);
            const float wallX = wall.x;
            const float wallZ = wall.z;
            const float reach = scale.cellSize * 0.5f + PlayerRadius(scale);
            if (std::abs(x - wallX) < reach && std::abs(z - wallZ) < reach) {
                return true;
            }
        }
    }
    return false;
}

void MoveWithWallSliding(const Maze& maze, Vector3& position, float dx, float dz,
                         const WorldScalePreset& scale) {
    const float nextX = position.x + dx;
    if (!CollidesAt(maze, nextX, position.z, scale)) {
        position.x = nextX;
    }

    const float nextZ = position.z + dz;
    if (!CollidesAt(maze, position.x, nextZ, scale)) {
        position.z = nextZ;
    }
}

float SpawnYaw(const Maze& maze) {
    const MazePosition start = maze.start();
    for (const Direction direction : kFacingDirections) {
        if (maze.isWalkable(start.x + direction.x, start.y + direction.y)) {
            return direction.yaw;
        }
    }
    return 0.0f;
}

void PlacePlayerAtStart(const Maze& maze, Vector3& position,
                        float& yaw, float& pitch,
                        const WorldScalePreset& scale) {
    const MazePosition start = maze.start();
    position = CellWorldPosition(maze, start.x, start.y, scale, kEyeHeight);
    yaw = SpawnYaw(maze);
    pitch = 0.0f;
}

void ApplyWorldScale(const Maze& maze, const WorldScalePreset& oldScale,
                     const WorldScalePreset& newScale, Vector3& position) {
    // Scale around the maze origin so continuous grid coordinates are preserved.
    const float gridX = WorldToGrid(position.x, maze.width(), oldScale.cellSize);
    const float gridY = WorldToGrid(position.z, maze.height(), oldScale.cellSize);
    float worldX = GridToWorld(gridX, maze.width(), newScale.cellSize);
    float worldZ = GridToWorld(gridY, maze.height(), newScale.cellSize);
    if (CollidesAt(maze, worldX, worldZ, newScale)) {
        // Floating point edge cases should never leave the player inside a wall.
        int bestX = maze.start().x;
        int bestY = maze.start().y;
        float bestDistance = INFINITY;
        for (int y = 0; y < maze.height(); ++y) {
            for (int x = 0; x < maze.width(); ++x) {
                if (!maze.isWalkable(x, y)) continue;
                const float dx = static_cast<float>(x) - gridX;
                const float dz = static_cast<float>(y) - gridY;
                const float distance = dx * dx + dz * dz;
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestX = x;
                    bestY = y;
                }
            }
        }
        const Vector3 safe = CellWorldPosition(maze, bestX, bestY, newScale, 0.0f);
        worldX = safe.x;
        worldZ = safe.z;
    }
    position.x = worldX;
    position.z = worldZ;
}

bool CheckScaleCoordinateConversions(const Maze& maze) {
    const MazePosition positions[]{maze.start(), maze.exit()};
    const std::vector<int> originalGrid = maze.grid();
    const MazePosition originalExit = maze.exit();
    const MazeValidation originalValidation = maze.validate();
    for (const WorldScalePreset& scale : kWorldScales) {
        for (const MazePosition p : positions) {
            const Vector3 world = CellWorldPosition(maze, p.x, p.y, scale, 0.0f);
            const float gx = WorldToGrid(world.x, maze.width(), scale.cellSize);
            const float gy = WorldToGrid(world.z, maze.height(), scale.cellSize);
            if (std::abs(gx - p.x) > 0.0001f || std::abs(gy - p.y) > 0.0001f)
                return false;
        }
    }
    // Collision decisions should be identical at equal logical coordinates.
    const WorldScalePreset& reference = kWorldScales[0];
    for (int y = 0; y < maze.height(); ++y) {
        for (int x = 0; x < maze.width(); ++x) {
            for (const float offsetZ : {-0.49f, -0.25f, 0.0f, 0.25f, 0.49f}) {
                for (const float offsetX : {-0.49f, -0.25f, 0.0f, 0.25f, 0.49f}) {
                    const float logicalX = static_cast<float>(x) + offsetX;
                    const float logicalZ = static_cast<float>(y) + offsetZ;
                    const bool referenceCollision = CollidesAt(
                        maze, GridToWorld(logicalX, maze.width(), reference.cellSize),
                        GridToWorld(logicalZ, maze.height(), reference.cellSize), reference);
                    for (const WorldScalePreset& scale : kWorldScales) {
                        const bool scaledCollision = CollidesAt(
                            maze, GridToWorld(logicalX, maze.width(), scale.cellSize),
                            GridToWorld(logicalZ, maze.height(), scale.cellSize), scale);
                        if (scaledCollision != referenceCollision) return false;
                    }
                }
            }
        }
    }
    const MazeValidation after = maze.validate();
    return maze.grid() == originalGrid && maze.exit() == originalExit &&
           after.metrics.walkableCells == originalValidation.metrics.walkableCells &&
           after.metrics.wallCells == originalValidation.metrics.wallCells &&
           after.metrics.deadEnds == originalValidation.metrics.deadEnds &&
           after.metrics.junctions == originalValidation.metrics.junctions &&
           after.metrics.independentCycles == originalValidation.metrics.independentCycles &&
           after.metrics.shortestPathLength == originalValidation.metrics.shortestPathLength;
}

std::uint64_t NewSeed(std::uint64_t previousSeed) {
    std::random_device random;
    const auto ticks = static_cast<std::uint64_t>(
        std::chrono::high_resolution_clock::now().time_since_epoch().count());
    std::uint64_t seed = (static_cast<std::uint64_t>(random()) << 32) ^
                         static_cast<std::uint64_t>(random()) ^ ticks;
    if (seed == previousSeed) ++seed;
    return seed;
}

std::string AnnotatedMatrix(const Maze& maze) {
    std::string matrix = maze.toBinaryMatrix();
    const MazePosition start = maze.start();
    const MazePosition exit = maze.exit();
    if (start == exit || !maze.isWalkable(start.x, start.y) ||
        !maze.isWalkable(exit.x, exit.y))
        throw std::logic_error("maze start and exit must be distinct walkable cells");
    const auto offset = [&maze](MazePosition cell) {
        return static_cast<std::size_t>(cell.y * (maze.width() + 1) + cell.x);
    };
    matrix[offset(start)] = 'S';
    matrix[offset(exit)] = 'E';
    return matrix;
}

void PrintMaze(const Maze& maze) {
    const MazePosition start = maze.start();
    const MazePosition exit = maze.exit();
    std::cout << "Seed: " << maze.seed() << "\nSize: " << maze.width()
              << 'x' << maze.height() << "\nStart: (" << start.x << ','
              << start.y << ")\nExit: (" << exit.x << ',' << exit.y
              << ")\n\n" << AnnotatedMatrix(maze) << std::flush;
}

bool SaveMatrix(const std::string& matrix, const std::filesystem::path& path) {
    try {
        std::filesystem::create_directories(path.parent_path());
        std::ofstream file(path, std::ios::binary | std::ios::trunc);
        if (!file) throw std::runtime_error("could not open file");
        file << matrix;
        if (!file) throw std::runtime_error("could not write file");
        std::cout << "[MAZE DEBUG] " << path.string() << " saved\n";
        return true;
    } catch (const std::exception& error) {
        std::cerr << "[MAZE DEBUG] Failed to save " << path.string()
                  << ": " << error.what() << '\n';
        return false;
    }
}

std::filesystem::path MatrixPath(const char* filename) {
    const std::filesystem::path source(__FILE__);
    return source.parent_path().parent_path() / "debug" / filename;
}

void SaveStartMatrices(const Maze& maze) {
    SaveMatrix(maze.toBinaryMatrix(), MatrixPath("start_matrix.txt"));
    SaveMatrix(AnnotatedMatrix(maze), MatrixPath("start_matrix_visual.txt"));
}

void SaveEndMatrix(const Maze& maze) {
    SaveMatrix(maze.toBinaryMatrix(), MatrixPath("end_matrix.txt"));
}

bool RunMatrixTests() {
    const auto path = std::filesystem::temp_directory_path() /
        ("misstep_matrix_test_" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()) +
         ".txt");
    const auto visualPath = path.parent_path() /
        (path.stem().string() + "_visual.txt");
    Maze maze(31, 25);
    std::string firstMatrix;
    std::string firstVisual;
    for (const std::uint64_t seed : {42ULL, 43ULL}) {
        maze.generate(seed);
        const std::string expected = maze.toBinaryMatrix();
        if (expected.size() != static_cast<std::size_t>(
                                   maze.height() * (maze.width() + 1)))
            return false;
        for (int y = 0; y < maze.height(); ++y) {
            for (int x = 0; x < maze.width(); ++x) {
                const char value = expected[static_cast<std::size_t>(
                    y * (maze.width() + 1) + x)];
                if (value != (maze.cell(x, y) == 1 ? '1' : '0')) return false;
            }
            if (expected[static_cast<std::size_t>(
                    y * (maze.width() + 1) + maze.width())] != '\n')
                return false;
        }
        const std::string visual = AnnotatedMatrix(maze);
        if (std::count(visual.begin(), visual.end(), 'S') != 1 ||
            std::count(visual.begin(), visual.end(), 'E') != 1)
            return false;
        const auto offset = [&maze](MazePosition cell) {
            return static_cast<std::size_t>(cell.y * (maze.width() + 1) + cell.x);
        };
        if (expected[offset(maze.start())] != '1' ||
            expected[offset(maze.exit())] != '1' ||
            visual[offset(maze.start())] != 'S' ||
            visual[offset(maze.exit())] != 'E')
            return false;
        std::string restored = visual;
        restored[offset(maze.start())] = '1';
        restored[offset(maze.exit())] = '1';
        if (restored != expected || maze.toBinaryMatrix() != expected)
            return false;
        if (!SaveMatrix(expected, path) || !SaveMatrix(visual, visualPath))
            return false;
        std::ifstream file(path, std::ios::binary);
        const std::string saved((std::istreambuf_iterator<char>(file)),
                                std::istreambuf_iterator<char>());
        if (!file.is_open() || saved != expected) return false;
        std::ifstream visualFile(visualPath, std::ios::binary);
        const std::string savedVisual(
            (std::istreambuf_iterator<char>(visualFile)),
            std::istreambuf_iterator<char>());
        if (!visualFile.is_open() || savedVisual != visual) return false;
        if (seed == 42ULL) {
            firstMatrix = saved;
            firstVisual = savedVisual;
        } else if (saved == firstMatrix || savedVisual == firstVisual) {
            return false;
        }
    }
    std::error_code error;
    std::filesystem::remove(path, error);
    std::filesystem::remove(visualPath, error);
    std::cout << "PASS: binary and annotated matrices match the grid and "
                 "overwrite the prior run.\n";
    return true;
}

void PrintMetrics(const Maze& maze, const MazeValidation& validation) {
    const MazeMetrics& m = validation.metrics;
    const MazePosition start = maze.start();
    const MazePosition exit = maze.exit();
    const int manhattan = ExitManhattanDistance(start, exit);
    const bool inRegion = IsPreferredExitRegion(
        maze.width(), maze.height(), exit);
    std::cout << "Metrics " << maze.width() << 'x' << maze.height()
              << " seed=" << maze.seed()
              << " | start=(" << start.x << ',' << start.y << ") exit=("
              << exit.x << ',' << exit.y << ") bfs=" << m.shortestPathLength
              << " manhattan=" << manhattan
              << " exit-zone=(x>=" << PreferredExitMinX(maze.width())
              << ",y>=" << PreferredExitMinY(maze.height()) << ')'
              << " in-zone=" << (inRegion ? "yes" : "no")
              << " exit-selection=" << ExitPlacementLabel(
                     maze.width(), maze.height(), exit,
                     static_cast<int>(m.shortestPathLength),
                     kMinimumExitBfsDistance)
              << " | walkable=" << m.walkableCells << " (" << m.walkablePercentage
              << "%) walls=" << m.wallCells
              << " | dead-ends=" << m.deadEnds << " (" << 100.0 * m.deadEndRatio
              << "%) junctions=" << m.junctions
              << " cycles=" << m.independentCycles
              << " longest-corridor=" << m.longestCorridorSegment
              << " path=" << m.shortestPathLength
              << " open-2x2=" << m.openTwoByTwoBlocks
              << " | loops=" << m.loopsAdded << '/' << m.loopTarget
              << " dead-ends-removed=" << m.deadEndsRemoved << '/'
              << m.deadEndsBeforeLoops
              << " attempts=" << m.generationAttempts
              << " fallback=" << (m.qualityFallback ? "yes" : "no")
              << " connected=" << (validation.allWalkableConnected ? "yes" : "no")
              << '\n';
}
std::size_t IndependentCycleReference(const Maze& maze) {
    std::size_t vertices = 0;
    std::size_t edges = 0;
    for (int y = 0; y < maze.height(); ++y) {
        for (int x = 0; x < maze.width(); ++x) {
            if (!maze.isWalkable(x, y)) continue;
            ++vertices;
            if (x + 1 < maze.width() && maze.isWalkable(x + 1, y)) ++edges;
            if (y + 1 < maze.height() && maze.isWalkable(x, y + 1)) ++edges;
        }
    }
    return vertices == 0 || edges + 1 < vertices ? 0 : edges - vertices + 1;
}

std::vector<int> ReachableDistances(const Maze& maze) {
    std::vector<int> distances(static_cast<std::size_t>(maze.width()) *
                                static_cast<std::size_t>(maze.height()), -1);
    const auto index = [&maze](MazePosition p) {
        return static_cast<std::size_t>(p.y) *
                   static_cast<std::size_t>(maze.width()) +
               static_cast<std::size_t>(p.x);
    };
    constexpr std::array<MazePosition, 4> offsets{{
        {0, -1}, {0, 1}, {-1, 0}, {1, 0},
    }};
    std::deque<MazePosition> queue;
    const MazePosition start = maze.start();
    if (!maze.inBounds(start.x, start.y) ||
        !maze.isWalkable(start.x, start.y)) return distances;
    distances[index(start)] = 0;
    queue.push_back(start);
    while (!queue.empty()) {
        const MazePosition current = queue.front();
        queue.pop_front();
        for (const MazePosition offset : offsets) {
            const MazePosition next{current.x + offset.x,
                                    current.y + offset.y};
            if (!maze.inBounds(next.x, next.y) ||
                !maze.isWalkable(next.x, next.y) || distances[index(next)] >= 0)
                continue;
            distances[index(next)] = distances[index(current)] + 1;
            queue.push_back(next);
        }
    }
    return distances;
}

bool CheckExitSelection(const Maze& maze, bool& preferredFeasible,
                        bool& minimumFeasible) {
    const std::vector<int> distances = ReachableDistances(maze);
    const auto index = [&maze](MazePosition p) {
        return static_cast<std::size_t>(p.y) *
                   static_cast<std::size_t>(maze.width()) +
               static_cast<std::size_t>(p.x);
    };
    const MazePosition start = maze.start();
    const MazePosition exit = maze.exit();
    int preferredMinimumMax = -1;
    int anyMinimumMax = -1;
    int preferredReachableMax = -1;
    int anyReachableMax = -1;
    for (int y = 1; y < maze.height() - 1; ++y) {
        for (int x = 1; x < maze.width() - 1; ++x) {
            const MazePosition candidate{x, y};
            const int bfs = distances[index(candidate)];
            if (bfs < 0 || !maze.isWalkable(x, y)) continue;
            const bool preferred = IsPreferredExitRegion(
                maze.width(), maze.height(), candidate);
            anyReachableMax = std::max(anyReachableMax, bfs);
            if (preferred)
                preferredReachableMax = std::max(preferredReachableMax, bfs);
            if (bfs >= kMinimumExitBfsDistance) {
                anyMinimumMax = std::max(anyMinimumMax, bfs);
                if (preferred)
                    preferredMinimumMax = std::max(preferredMinimumMax, bfs);
            }
        }
    }
    preferredFeasible = preferredMinimumMax >= 0;
    minimumFeasible = anyMinimumMax >= 0;
    if (exit.x <= 0 || exit.y <= 0 || exit.x >= maze.width() - 1 ||
        exit.y >= maze.height() - 1 || !maze.isWalkable(exit.x, exit.y) ||
        distances[index(exit)] < 0 || start != MazePosition{1, 1})
        return false;
    const bool inRegion = IsPreferredExitRegion(
        maze.width(), maze.height(), exit);
    const int selectedBfs = distances[index(exit)];
    if (preferredFeasible)
        return inRegion && selectedBfs == preferredMinimumMax;
    if (minimumFeasible)
        return selectedBfs == anyMinimumMax;
    if (preferredReachableMax >= 0)
        return inRegion && selectedBfs == preferredReachableMax;
    return selectedBfs == anyReachableMax;
}

bool CheckBoundsHandling(const Maze& maze) {
    if (maze.inBounds(-1, 0) || maze.inBounds(maze.width(), 0) ||
        maze.inBounds(0, maze.height()) || maze.isWalkable(-1, 0) ||
        maze.isWalkable(maze.width(), 0)) {
        return false;
    }
    try {
        (void)maze.cell(-1, 0);
    } catch (const std::out_of_range&) {
        try {
            (void)maze.cell(maze.width(), 0);
        } catch (const std::out_of_range&) {
            return true;
        }
    }
    return false;
}

bool CheckGuidePath(const Maze& maze, const RouteTracker& route,
                    MazePosition currentCell) {
    const std::vector<MazePosition>& path = route.path();
    if (path.empty() || path.front() != currentCell ||
        path.back() != maze.exit()) return false;
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (!maze.isWalkable(path[i].x, path[i].y)) return false;
        if (i > 0 && std::abs(path[i - 1].x - path[i].x) +
                         std::abs(path[i - 1].y - path[i].y) != 1) return false;
    }
    return true;
}

bool RunValidationSweep() {
    constexpr std::array<std::array<int, 2>, 6> dimensions{{
        {{5, 5}}, {{7, 9}}, {{15, 15}}, {{21, 17}}, {{31, 25}}, {{32, 24}},
    }};
    constexpr int seedsPerSize = 100;
    std::size_t total = 0;
    double deadEndSum = 0, junctionSum = 0, cycleSum = 0;
    double longestSum = 0, pathSum = 0, attemptSum = 0;
    std::size_t fallbackCount = 0;
    std::size_t exitRegionFailureCount = 0;
    std::size_t exitFallbackCount = 0;
    std::size_t exitBfsFailureCount = 0;
    for (const auto& size : dimensions) {
        const int width = size[0], height = size[1];
        Maze maze(width, height), repeated(width, height);
        double deadEnd = 0, junctions = 0, cycles = 0;
        double longest = 0, path = 0, attempts = 0;
        std::size_t fallbacks = 0;
        std::size_t exitRegionFailures = 0;
        std::size_t exitPlacementFallbacks = 0;
        std::size_t bfsSeparationFailures = 0;
        std::size_t outsideWithMinimum = 0;
        std::size_t shortInRegion = 0;
        std::size_t shortOutsideRegion = 0;
        for (int i = 0; i < seedsPerSize; ++i) {
            const std::uint64_t seed = static_cast<std::uint64_t>(
                1000003ULL * (width + height) + i);
            maze.generate(seed);
            repeated.generate(seed);
            const MazeValidation validation = maze.validate();
            const MazeMetrics& metric = validation.metrics;
            if (!validation.ok()) {
                std::cerr << "Validation failed at " << width << 'x' << height
                          << " seed " << seed << '\n';
                for (const std::string& failure : validation.failures())
                    std::cerr << "  - " << failure << '\n';
                return false;
            }
            if (maze.grid() != repeated.grid() || maze.exit() != repeated.exit() ||
                metric.generationAttempts != repeated.validate().metrics.generationAttempts ||
                metric.generationAttempts < 1 || metric.generationAttempts > 20 ||
                metric.deadEndsRemoved > metric.loopTarget ||
                metric.independentCycles != IndependentCycleReference(maze) ||
                metric.openTwoByTwoBlocks != 0) {
                std::cerr << "Determinism or metric failure at " << width << 'x'
                          << height << " seed " << seed << '\n';
                return false;
            }
            RouteTracker guideRoute;
            guideRoute.update(maze, maze.start());
            if (!CheckGuidePath(maze, guideRoute, maze.start())) {
                std::cerr << "Guide path failed at " << width << 'x' << height
                          << " seed " << seed << '\n';
                return false;
            }
            if (i == 0 && !CheckBoundsHandling(maze)) return false;
            if (i == 0 && !CheckScaleCoordinateConversions(maze)) {
                std::cerr << "Scale conversion changed coordinates or maze metrics at "
                          << width << 'x' << height << " seed " << seed << '\n';
                return false;
            }
            bool preferredFeasible = false;
            bool minimumFeasible = false;
            if (!CheckExitSelection(maze, preferredFeasible,
                                    minimumFeasible)) {
                std::cerr << "Exit selection invariant failed at " << width << 'x'
                          << height << " seed " << seed << '\n';
                return false;
            }
            const MazePosition exit = maze.exit();
            const bool inRegion = IsPreferredExitRegion(width, height, exit);
            const bool bfsOkay = metric.shortestPathLength >=
                                 kMinimumExitBfsDistance;
            if (!bfsOkay) ++bfsSeparationFailures;
            if (!inRegion) ++exitRegionFailures;
            if (!preferredFeasible) ++exitPlacementFallbacks;
            if (!inRegion && bfsOkay) ++outsideWithMinimum;
            if (inRegion && !bfsOkay) ++shortInRegion;
            if (!inRegion && !bfsOkay) ++shortOutsideRegion;
            if (preferredFeasible && (!inRegion || !bfsOkay)) return false;
            if (minimumFeasible && !bfsOkay) return false;
            deadEnd += 100.0 * metric.deadEndRatio;
            junctions += metric.junctions;
            cycles += metric.independentCycles;
            longest += metric.longestCorridorSegment;
            path += metric.shortestPathLength;
            attempts += metric.generationAttempts;
            fallbacks += metric.qualityFallback ? 1 : 0;
        }
        const double n = seedsPerSize;
        std::cout << "Validated " << seedsPerSize << " mazes " << width << 'x'
                  << height << " | dead-end=" << deadEnd / n
                  << "% junctions=" << junctions / n
                  << " cycles=" << cycles / n
                  << " longest-corridor=" << longest / n
                  << " start-exit-path=" << path / n
                  << " open-2x2=0 connectivity=100%"
                  << " attempts=" << attempts / n
                  << " quality-fallbacks=" << fallbacks
                  << " exit-region-failures=" << exitRegionFailures
                  << " exit-fallbacks=" << exitPlacementFallbacks
                  << " (outside-with-min=" << outsideWithMinimum
                  << ", short-in-region=" << shortInRegion
                  << ", short-outside=" << shortOutsideRegion << ')'
                  << " below-min-bfs=" << bfsSeparationFailures << '\n';
        deadEndSum += deadEnd; junctionSum += junctions; cycleSum += cycles;
        longestSum += longest; pathSum += path; attemptSum += attempts;
        fallbackCount += fallbacks; total += seedsPerSize;
        exitRegionFailureCount += exitRegionFailures;
        exitFallbackCount += exitPlacementFallbacks;
        exitBfsFailureCount += bfsSeparationFailures;
    }
    std::cout << "PASS: " << total
              << " mazes checked for determinism, closed boundaries, connectivity, "
                 "reachability, cycle rank, loop limits, and no open 2x2 blocks.\n"
              << "Overall averages: dead-end=" << deadEndSum / total
              << "% junctions=" << junctionSum / total
              << " cycles=" << cycleSum / total
              << " longest-corridor=" << longestSum / total
              << " start-exit-path=" << pathSum / total
              << " attempts=" << attemptSum / total
              << " quality-fallbacks=" << fallbackCount << '\n'
              << "Exit region failures: " << exitRegionFailureCount << '/'
              << total << "; placement fallbacks: " << exitFallbackCount
              << '/' << total << "; below minimum BFS: "
              << exitBfsFailureCount << '/' << total << ".\n";
    return true;
}

bool RunLifecycleTests() {
    GameLifecycle lifecycle;
    if (!lifecycle.isPlaying() || lifecycle.runNumber() != 1 ||
        lifecycle.state() != GameLifecycleState::Playing) {
        std::cerr << "Lifecycle did not start in Playing state.\n";
        return false;
    }
    lifecycle.advance(1.25);
    if (!lifecycle.requestRestart() ||
        lifecycle.state() != GameLifecycleState::RestartPending ||
        lifecycle.requestRestart()) {
        std::cerr << "Lifecycle restart request transition failed.\n";
        return false;
    }
    if (!lifecycle.completeRestart() || !lifecycle.isPlaying() ||
        lifecycle.runNumber() != 2 || lifecycle.elapsedSeconds() != 0.0 ||
        lifecycle.completeRestart()) {
        std::cerr << "Lifecycle restart completion transition failed.\n";
        return false;
    }
    lifecycle.advance(2.5);
    if (!lifecycle.completeRun() || !lifecycle.isCompleted() ||
        lifecycle.completeRun()) {
        std::cerr << "Lifecycle completion transition failed.\n";
        return false;
    }
    const double completedTime = lifecycle.elapsedSeconds();
    lifecycle.advance(10.0);
    if (lifecycle.elapsedSeconds() != completedTime ||
        !lifecycle.requestRestart() || !lifecycle.completeRestart() ||
        !lifecycle.isPlaying() || lifecycle.runNumber() != 3 ||
        lifecycle.elapsedSeconds() != 0.0) {
        std::cerr << "Completed-run restart or frozen timer failed.\n";
        return false;
    }
    lifecycle.advance(1.5);
    if (!lifecycle.catchPlayer() || !lifecycle.isCaught() ||
        lifecycle.catchPlayer() || lifecycle.completeRun()) {
        std::cerr << "Caught transition was not exactly once.\n";
        return false;
    }
    const double caughtTime = lifecycle.elapsedSeconds();
    lifecycle.advance(10.0);
    if (lifecycle.elapsedSeconds() != caughtTime ||
        !lifecycle.requestRestart() || !lifecycle.completeRestart() ||
        !lifecycle.isPlaying() || lifecycle.elapsedSeconds() != 0.0) {
        std::cerr << "Caught-run timer or restart failed.\n";
        return false;
    }
    lifecycle.close();
    if (lifecycle.state() != GameLifecycleState::Closing ||
        lifecycle.isPlaying() || lifecycle.requestRestart() ||
        lifecycle.completeRestart()) {
        std::cerr << "Lifecycle close transition failed.\n";
        return false;
    }
    std::cout << "PASS: lifecycle start, active/completed/caught restart, timer freeze/reset, "
                 "run count, duplicate rejection, and close transitions.\n";
    return true;
}

bool RunStaminaTests() {
    const auto near = [](double a, double b) {
        return std::abs(a - b) < 0.01;
    };
    for (const auto [percent, expectedSpeed] :
         {std::pair{100.0, 8.0}, std::pair{75.0, 7.25},
          std::pair{50.0, 6.5}, std::pair{40.0, 6.5},
          std::pair{25.0, 6.5}, std::pair{0.0, 3.5}}) {
        StaminaState speed = NewStaminaState();
        speed.current = percent;
        speed.mode = percent == 0.0 ? StaminaMode::Exhausted :
            percent <= 50.0 ? StaminaMode::Fatigued : StaminaMode::Normal;
        speed.sprinting = percent > 0.0;
        if (!near(speed.movementSpeed(kWalkSpeed, kSprintSpeed), expectedSpeed))
            return false;
        if (percent > 0.0 && percent <= 50.0) {
            speed.sprinting = false;
            if (!near(speed.movementSpeed(kWalkSpeed, kSprintSpeed), 5.0))
                return false;
        }
    }
    StaminaState stamina = NewStaminaState();
    if (stamina.update(0.5, true, false) || !near(stamina.current, 100.0) ||
        stamina.mode != StaminaMode::Normal ||
        !near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 5.0)) return false;
    if (!stamina.update(1.0, true, true) || !near(stamina.current, 75.0))
        return false;
    if (!near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 7.25))
        return false;
    if (stamina.update(0.5, false, true) || !near(stamina.current, 75.0) ||
        stamina.update(0.49, false, false) || !near(stamina.current, 75.0) ||
        stamina.update(0.01, false, false) || !near(stamina.current, 75.0) ||
        stamina.update(0.01, false, false) || !near(stamina.current, 75.18))
        return false;

    stamina = NewStaminaState();
    StaminaState speedCheck = NewStaminaState();
    if (!speedCheck.update(0.4, true, true) ||
        !near(speedCheck.current, 90.0) ||
        !near(speedCheck.movementSpeed(kWalkSpeed, kSprintSpeed), 7.7))
        return false;
    if (!speedCheck.update(1.1, true, true) ||
        !near(speedCheck.current, 62.5) ||
        !near(speedCheck.movementSpeed(kWalkSpeed, kSprintSpeed), 6.875))
        return false;
    if (!stamina.update(2.0, true, true) || !near(stamina.current, 50.0) ||
        stamina.mode != StaminaMode::Fatigued ||
        !near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 6.5))
        return false;
    if (!stamina.update(1.0, true, true) || !near(stamina.current, 18.75) ||
        !near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 6.5))
        return false;
    if (stamina.update(0.6, true, true) || !near(stamina.current, 0.0) ||
        stamina.mode != StaminaMode::Exhausted ||
        !near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 3.5))
        return false;
    if (stamina.update(3.0, true, true) || !near(stamina.current, 0.0) ||
        stamina.mode != StaminaMode::Exhausted) return false;
    if (stamina.update(5.0, true, false) || !near(stamina.current, 25.0) ||
        stamina.mode != StaminaMode::Exhausted) return false;
    if (stamina.update(0.01, true, false) || stamina.mode != StaminaMode::Fatigued ||
        stamina.current <= 25.0 ||
        !near(stamina.movementSpeed(kWalkSpeed, kSprintSpeed), 5.0))
        return false;
    if (!stamina.update(0.1, true, true) ||
        stamina.mode != StaminaMode::Fatigued) return false;
    stamina.update(0.0, false, false);
    stamina.update(3.0, false, false);
    if (stamina.mode != StaminaMode::Normal || stamina.current <= 50.0)
        return false;

    for (const int fps : {30, 60, 144}) {
        StaminaState frames = NewStaminaState();
        for (int i = 0; i < fps * 3; ++i)
            frames.update(1.0 / fps, true, true);
        if (!near(frames.current, 18.75) ||
            frames.mode != StaminaMode::Fatigued) return false;
        for (int i = 0; i < fps; ++i)
            frames.update(1.0 / fps, false, false);
        if (!near(frames.current, 18.75)) return false;
        for (int i = 0; i < fps; ++i)
            frames.update(1.0 / fps, false, false);
        if (!near(frames.current, 36.75)) return false;
        for (int i = 0; i < fps * 2; ++i)
            frames.update(1.0 / fps, true, true);
        if (frames.mode != StaminaMode::Exhausted ||
            !near(frames.current, 0.0)) return false;
        for (int i = 0; i < fps * 5; ++i)
            frames.update(1.0 / fps, true, false);
        if (!near(frames.current, 25.0) ||
            frames.mode != StaminaMode::Exhausted) return false;
    }

    StaminaState unlimited{kMaxStamina, kStaminaDrain, kStaminaRegen,
                           kStaminaRegenDelay, kStaminaRecoveryThreshold,
                           kExhaustedRegen, true};
    if (!unlimited.update(10.0, true, true) ||
        !near(unlimited.current, kMaxStamina) ||
        unlimited.mode != StaminaMode::Normal ||
        unlimited.update(0.1, false, true)) return false;

    stamina = NewStaminaState();
    if (!near(stamina.current, kMaxStamina) ||
        stamina.mode != StaminaMode::Normal ||
        stamina.sprinting || !near(stamina.timeSinceSprint, 0.0)) return false;
    Maze maze(31, 25);
    maze.generate(42);
    const WorldScalePreset& scale = kWorldScales[1];
    bool slideChecked = false;
    for (int y = 1; y < maze.height() - 1 && !slideChecked; ++y) {
        for (int x = 1; x < maze.width() - 1 && !slideChecked; ++x) {
            if (!maze.isWalkable(x, y) || maze.isWalkable(x + 1, y)) continue;
            Vector3 position = CellWorldPosition(maze, x, y, scale, kEyeHeight);
            const Vector3 original = position;
            MoveWithWallSliding(maze, position, scale.cellSize, 0.3f, scale);
            slideChecked = near(position.x, original.x) &&
                           near(position.z, original.z + 0.3f) &&
                           !CollidesAt(maze, position.x, position.z, scale);
        }
    }
    if (!slideChecked) return false;
    std::cout << "PASS: stamina states, speed and drain, regeneration, Shift "
                 "rearming, 30/60/144 FPS, reset, and wall sliding.\n";
    return true;
}

bool RunRouteTests() {
    Maze maze(31, 25);
    constexpr std::uint64_t seed = 0x4D495353544550ULL;
    maze.generate(seed);
    const std::vector<MazePosition> initialPath =
        FindShortestPath(maze, maze.start(), maze.exit());
    const MazeValidation validation = maze.validate();
    if (!validation.ok() || initialPath.empty() ||
        initialPath.size() != validation.metrics.shortestPathLength + 1 ||
        initialPath.front() != maze.start() || initialPath.back() != maze.exit()) {
        std::cerr << "Start-to-exit BFS path validation failed.\n";
        return false;
    }
    for (const WorldScalePreset& scale : kWorldScales) {
        for (int y = 0; y < maze.height(); ++y) {
            for (int x = 0; x < maze.width(); ++x) {
                const Vector3 world = CellWorldPosition(maze, x, y, scale, 0.0f);
                const MazePosition mapped = WorldToMazeCell(
                    maze, world.x, world.z, scale.cellSize);
                if (mapped != MazePosition{x, y}) {
                    std::cerr << "World-to-cell conversion failed at scale "
                              << scale.name << ".\n";
                    return false;
                }
            }
        }
    }
    const Vector3 exitWorld = CellWorldPosition(
        maze, maze.exit().x, maze.exit().y, kWorldScales[1], 1.0f);
    if (!IsWithinExitDistance(0.0f, 0.0f, 0.0f, 0.0f, kExitReachDistance) ||
        IsWithinExitDistance(kExitReachDistance, 0.0f,
                             0.0f, 0.0f, kExitReachDistance) ||
        !IsWithinExitDistance(kExitReachDistance - 0.001f, 0.0f,
                              0.0f, 0.0f,
                              kExitReachDistance)) {
        std::cerr << "Exit reach-distance boundary test failed.\n";
        return false;
    }

    RouteTracker tracker;
    if (!tracker.update(maze, maze.start()) || tracker.path() != initialPath ||
        !CheckGuidePath(maze, tracker, maze.start()) ||
        tracker.recalculationCount() != 1 ||
        tracker.update(maze, maze.start()) || tracker.recalculationCount() != 1) {
        std::cerr << "Route tracker initial/update-on-cell-change test failed.\n";
        return false;
    }
    const MazePosition nextCell = initialPath.size() > 1
        ? initialPath[1] : initialPath.front();
    if (initialPath.size() > 1 &&
        (!tracker.update(maze, nextCell) || tracker.path().empty() ||
         !CheckGuidePath(maze, tracker, nextCell) ||
         tracker.path().front() != nextCell ||
         tracker.path().back() != maze.exit() ||
         tracker.recalculationCount() != 2)) {
        std::cerr << "Route recalculation on cell transition failed.\n";
        return false;
    }
    Maze repeatedMaze(31, 25);
    repeatedMaze.generate(seed);
    tracker.reset();
    if (repeatedMaze.grid() != maze.grid() ||
        repeatedMaze.exit() != maze.exit() ||
        !tracker.update(repeatedMaze, repeatedMaze.start()) ||
        tracker.path() != initialPath ||
        !CheckGuidePath(repeatedMaze, tracker, repeatedMaze.start())) {
        std::cerr << "Same-seed guide restart failed.\n";
        return false;
    }
    if (!FindShortestPath(maze, {-1, 0}, maze.exit()).empty()) {
        std::cerr << "Invalid-cell route should be empty.\n";
        return false;
    }
    std::cout << "PASS: BFS route, coordinate mapping at all scales, route update, "
                 "and strict exit-radius checks (seed " << seed << ").\n";
    return true;
}

void RunRepresentativeSamples() {
    constexpr std::array<std::array<int, 3>, 3> samples{{
        {{21, 17, 42}}, {{31, 25, 1337}}, {{41, 31, 20261017}},
    }};
    for (const auto& sample : samples) {
        Maze maze(sample[0], sample[1]);
        maze.generate(static_cast<std::uint64_t>(sample[2]));
        const MazeValidation validation = maze.validate();
        PrintMaze(maze);
        PrintMetrics(maze, validation);
    }
}

void DrawMaze(const Maze& maze, const WorldScalePreset& scale,
              const ShiftSystem& shift) {
    const float floorWidth = maze.width() * scale.cellSize;
    const float floorDepth = maze.height() * scale.cellSize;
    DrawPlane({0.0f, kFloorY, 0.0f}, {floorWidth, floorDepth},
              {50, 53, 56, 255});

    for (int y = 0; y < maze.height(); ++y) {
        for (int x = 0; x < maze.width(); ++x) {
            if (maze.isWalkable(x, y)) continue;
            const int variation = ((x * 17 + y * 29) % 13) - 6;
            const unsigned char base = static_cast<unsigned char>(
                std::clamp(83 + variation, 0, 255));
            const Vector3 center = CellWorldPosition(
                maze, x, y, scale, scale.wallHeight * 0.5f);
            const Vector3 size{scale.cellSize, scale.wallHeight, scale.cellSize};
            const Color wallColor = shift.isShiftWall({x, y})
                ? Color{110, 46, 50, 255}
                : Color{base, static_cast<unsigned char>(base + 4),
                        static_cast<unsigned char>(base + 9), 255};
            DrawCubeV(center, size, wallColor);
            DrawCubeWiresV(center, size, {37, 40, 43, 255});
        }
    }
}

void DrawExitMarker(const Maze& maze, const WorldScalePreset& scale,
                    bool completed) {
    const MazePosition exit = maze.exit();
    const Vector3 center = CellWorldPosition(maze, exit.x, exit.y, scale, 1.0f);
    const Vector3 size{1.2f, 2.0f, 1.2f};
    const Color marker = completed ? Color{245, 210, 95, 255}
                                   : Color{75, 220, 170, 255};
    DrawCubeV(center, size, marker);
    DrawCubeWiresV(center, size, {220, 255, 245, 255});
}

void DrawEnemy(const EnemyRoam& enemy, const WorldScalePreset& scale) {
    const float ratio = scale.cellSize / kReferenceCellSize;
    const Vector3 center{enemy.worldX(), 0.9f, enemy.worldZ()};
    const Vector3 size{0.8f * ratio, 1.8f, 0.8f * ratio};
    DrawCubeV(center, size, {190, 58, 58, 255});
    DrawCubeWiresV(center, size, {245, 125, 110, 255});
}

void DrawEnemyHud(const Maze& maze, const EnemyRoam& enemy,
                  float playerRadius, bool visible) {
    DrawText(TextFormat("F7 ENEMY details: %s", visible ? "ON" : "OFF"),
             24, 242, 16, LIGHTGRAY);
    if (!visible) return;
    const MazePosition cell = enemy.currentCell(maze);
    const auto target = enemy.targetCell();
    DrawRectangle(14, 263, 460, 352, Fade(BLACK, 0.65f));
    DrawText(TextFormat("Enemy: %s", enemy.stateName()), 24, 271, 16, RED);
    DrawText(TextFormat("Cell: (%d,%d)  Target: (%d,%d)", cell.x, cell.y,
                        target ? target->x : -1, target ? target->y : -1),
             24, 291, 16, RAYWHITE);
    DrawText(TextFormat("Waypoint: %d  Remaining: %d  Speed: %.2f",
                        static_cast<int>(enemy.waypointIndex()),
                        static_cast<int>(enemy.remainingPathLength()),
                        enemy.currentSpeed()),
             24, 311, 16, RAYWHITE);
    DrawText(TextFormat("Facing: (%.2f, %.2f)",
                        enemy.facingX(), enemy.facingZ()),
             24, 331, 16, RAYWHITE);
    DrawText(TextFormat("Normal vision: %s  Proximity: %s (%.1f)",
                        enemy.normalVisualDetection() ? "YES" : "NO",
                        enemy.proximityDetection() ? "YES" : "NO",
                        enemy.proximityAwarenessDistance()),
             24, 351, 16, RAYWHITE);
    DrawText(TextFormat("Player distance: %.2f  LOS blocked: %s",
                        enemy.distanceToPlayer(),
                        enemy.lineOfSightBlocked() ? "YES" : "NO"),
             24, 371, 16, RAYWHITE);
    DrawText(TextFormat("View: %.1f  FOV: %.0f deg  Spot: %.0f%%",
                        enemy.viewDistance(), enemy.fieldOfViewDegrees(),
                        std::min(100.0, enemy.spottingProgress() * 100.0)),
             24, 391, 16, RAYWHITE);
    const auto known = enemy.lastKnownPlayerCell();
    DrawText(TextFormat("Last known: (%d,%d)  Last seen: %.1fs",
                        known ? known->x : -1, known ? known->y : -1,
                        enemy.timeSinceLastSeen()),
             24, 411, 16, RAYWHITE);
    DrawText(TextFormat("Chase repath: %.2fs",
                        enemy.chaseRepathCooldown()),
             24, 431, 16, RAYWHITE);
    DrawText(TextFormat("Navigation: %s", enemy.navigationReason().c_str()),
             24, 451, 16, GOLD);
    const auto& patrol = enemy.knownPatrolRoute();
    const auto patrolTarget = enemy.patrolTarget();
    DrawText(TextFormat("Patrol route: %d cells  End: (%d,%d)",
                        static_cast<int>(patrol.size()),
                        patrol.empty() ? -1 : patrol.back().x,
                        patrol.empty() ? -1 : patrol.back().y),
             24, 471, 16, LIGHTGRAY);
    DrawText(TextFormat("Patrol target: (%d,%d)  Source: %s",
                        patrolTarget ? patrolTarget->x : -1,
                        patrolTarget ? patrolTarget->y : -1,
                        enemy.knowledgeSourceName()),
             24, 491, 16, LIGHTGRAY);
    const auto sighting = enemy.lastVisualCell();
    const auto snapshot = enemy.shiftSnapshotCell();
    DrawText(TextFormat("Last sight: (%d,%d)  Snapshot: (%d,%d)",
                        sighting ? sighting->x : -1,
                        sighting ? sighting->y : -1,
                        snapshot ? snapshot->x : -1,
                        snapshot ? snapshot->y : -1),
             24, 511, 16, LIGHTGRAY);
    DrawText(TextFormat("Snapshot age: %.1fs  Target: %s",
                        enemy.snapshotAge(),
                        enemy.targetIsObserved() ? "OBSERVED" : "REMEMBERED"),
             24, 531, 16, LIGHTGRAY);
    DrawText(TextFormat("Capture reach: %.2f", enemy.captureDistance(playerRadius)),
             24, 551, 16, LIGHTGRAY);
    DrawText(TextFormat("Confirmed visual contact: %s",
                        enemy.hasConfirmedVisualContact() ? "YES" : "NO"),
             24, 571, 16, LIGHTGRAY);
}

void DrawRouteGuide(const Maze& maze, const RouteTracker& route,
                    const WorldScalePreset& scale) {
    const std::vector<MazePosition>& path = route.path();
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Vector3 from = CellWorldPosition(
            maze, path[i - 1].x, path[i - 1].y, scale, kGuideY);
        const Vector3 to = CellWorldPosition(
            maze, path[i].x, path[i].y, scale, kGuideY);
        const Vector3 center{(from.x + to.x) * 0.5f, kGuideY,
                             (from.z + to.z) * 0.5f};
        const Vector3 size{from.x != to.x ? scale.cellSize : kGuideWidth,
                           kGuideThickness,
                           from.z != to.z ? scale.cellSize : kGuideWidth};
        DrawCubeV(center, size, {75, 220, 255, 255});
    }
}

void DrawStaminaHud(const StaminaState& stamina, float cellSize) {
    const int top = GetScreenHeight() - 76;
    const Color fill = stamina.mode == StaminaMode::Exhausted
        ? Color{190, 75, 65, 255}
        : stamina.mode == StaminaMode::Fatigued
            ? Color{210, 166, 75, 255} : Color{105, 190, 130, 255};
    DrawText(TextFormat("STAMINA %.0f%%  %s  SPEED %.2f",
                        100.0 * stamina.ratio(), stamina.modeName(),
                        stamina.movementSpeed(kWalkSpeed, kSprintSpeed) *
                            cellSize / kReferenceCellSize),
             24, top, 18, RAYWHITE);
    DrawRectangle(24, top + 26, 260, 22, Fade(BLACK, 0.75f));
    DrawRectangle(26, top + 28,
                  static_cast<int>(256 * stamina.ratio()), 18, fill);
}

void DrawMisstepHud(const MisstepDetector& detector, bool visible) {
    const int left = GetScreenWidth() - 475;
    DrawText(TextFormat("F6 MISSTEP details: %s", visible ? "ON" : "OFF"),
             left + 10, 68, 16, LIGHTGRAY);
    DrawRectangle(left, 89, 460, 156, Fade(BLACK, 0.65f));
    const MazePosition cell = detector.currentCell();
    DrawText(TextFormat("MISSTEP: %s", detector.stateName()),
             left + 10, 97, 16, RAYWHITE);
    DrawText(TextFormat("Wrong-route depth: %d", detector.wrongRouteDepth()),
             left + 10, 121, 16, RAYWHITE);
    if (detector.confirmationActive()) {
        DrawText(TextFormat("Grace remaining: %.1f s (%s)",
                            std::max(0.0, detector.confirmationTime() -
                                              detector.confirmationElapsed()),
                            detector.pendingReason()),
                 left + 10, 145, 16, GOLD);
    } else {
        DrawText(detector.cooldownIncidentTracked()
                     ? "Grace remaining: 0.0 s (cooldown)"
                     : detector.hasPending()
                     ? "Grace remaining: 0.0 s (threshold not reached)"
                     : "Grace remaining: 0.0 s",
                 left + 10, 145, 16, GOLD);
    }
    DrawText(TextFormat("Total MISSTEP confirmations: %d",
                        static_cast<int>(detector.confirmationCount())),
             left + 10, 169, 16, GOLD);
    if (visible) {
        DrawText(TextFormat("Cell: (%d,%d)   Dead end: %s", cell.x, cell.y,
                            detector.isDeadEnd(cell) ? "YES" : "NO"),
                 left + 10, 193, 16, LIGHTGRAY);
        DrawRectangle(left, 560, 460, 98, Fade(BLACK, 0.65f));
        const auto junction = detector.activeJunction();
        const auto branch = detector.activeBranch();
        DrawText(TextFormat("Reference revision: %d   Route distance: %d",
                            static_cast<int>(detector.referenceRouteRevision()),
                            detector.distanceFromValidRoute(cell)),
                 left + 10, 568, 16, LIGHTGRAY);
        DrawText(TextFormat("Junction: (%d,%d)   Branch: (%d,%d)",
                            junction ? junction->x : -1,
                            junction ? junction->y : -1,
                            branch ? branch->x : -1,
                            branch ? branch->y : -1),
                 left + 10, 592, 16, LIGHTGRAY);
        DrawText(TextFormat("Suppressed: %s", detector.suppressionReason()),
                 left + 10, 616, 16, LIGHTGRAY);
    }
}

void DrawCooldownHud(const MisstepDetector& detector) {
    const int left = GetScreenWidth() - 475;
    DrawRectangle(left, 257, 460, 125, Fade(BLACK, 0.65f));
    DrawText(TextFormat("MISSTEP cooldown: %s",
                        detector.cooldownActive() ? "ACTIVE" : "READY"),
             left + 10, 265, 16, detector.cooldownActive() ? GOLD : LIME);
    DrawText(TextFormat("Remaining: %.1f / %.1f s",
                        detector.cooldownRemaining(),
                        detector.cooldownDuration()),
             left + 10, 289, 16, RAYWHITE);
    const double progress = 1.0 - detector.cooldownRemaining() /
        detector.cooldownDuration();
    DrawRectangle(left + 10, 315, 438, 16, DARKGRAY);
    DrawRectangle(left + 10, 315,
                  static_cast<int>(438 * std::clamp(progress, 0.0, 1.0)),
                  16, detector.cooldownActive() ? GOLD : LIME);
    DrawRectangleLines(left + 10, 315, 438, 16, GRAY);
    DrawText("SHIFT topology: ACTIVE", left + 10, 345, 16, LIGHTGRAY);
}

void DrawShiftHud(const ShiftSystem& shift) {
    const int left = GetScreenWidth() - 475;
    DrawRectangle(left, 394, 460, 156, Fade(BLACK, 0.65f));
    DrawText(TextFormat("SHIFT success: %d   failed: %d   revision: %d",
                        static_cast<int>(shift.successCount()),
                        static_cast<int>(shift.failureCount()),
                        static_cast<int>(shift.topologyRevision())),
             left + 10, 402, 16, RAYWHITE);
    const auto opened = shift.lastOpenedCell();
    const auto closed = shift.lastClosedCell();
    if (opened)
        DrawText(TextFormat("Last opened: (%d,%d)", opened->x, opened->y),
                 left + 10, 426, 16, LIGHTGRAY);
    else
        DrawText("Last opened: --", left + 10, 426, 16, LIGHTGRAY);
    if (closed)
        DrawText(TextFormat("Last closed: (%d,%d)", closed->x, closed->y),
                 left + 10, 450, 16, LIGHTGRAY);
    else
        DrawText("Last closed: --", left + 10, 450, 16, LIGHTGRAY);
    DrawText(TextFormat("Last failure: %s",
                        shift.lastFailureReason().empty()
                            ? "--" : shift.lastFailureReason().c_str()),
             left + 10, 474, 16, GOLD);
}

} // namespace

bool ReportShiftOutcome(const Maze& maze, const ShiftOutcome& result,
                        const MazeValidation& beforeValidation,
                        MazePosition player,
                        const std::filesystem::path& endMatrixPath,
                        std::ostream& output) {
    if (!result.success) {
        output << "SHIFT_FAILED seed=" << maze.seed() << " player=("
               << player.x << ',' << player.y << ") reason=" << result.reason
               << " revision=" << result.topologyRevision << '\n';
        return true;
    }

    const MazeValidation validation = maze.validate();
    const MazeMetrics& before = beforeValidation.metrics;
    const MazeMetrics& after = validation.metrics;
    const bool saved = SaveMatrix(maze.toBinaryMatrix(), endMatrixPath);
    output << "========== SHIFT #" << result.topologyRevision
           << " ==========\n"
           << "Seed: " << maze.seed() << '\n'
           << "Player: (" << player.x << ',' << player.y << ")\n"
           << "Closed: (" << result.closedCell.x << ','
           << result.closedCell.y << ") [1 -> 0]\n"
           << "Opened: (" << result.openedCell.x << ','
           << result.openedCell.y << ") [0 -> 1]\n"
           << "Revision: " << result.topologyRevision << '\n'
           << "Validation: " << (validation.ok() ? "OK" : "FAIL")
           << "\nTopology before -> after: walkable " << before.walkableCells
           << " -> " << after.walkableCells
           << ", dead ends " << before.deadEnds << " -> " << after.deadEnds
           << ", junctions " << before.junctions << " -> " << after.junctions
           << ", cycles " << before.independentCycles << " -> "
           << after.independentCycles
           << ", start-exit BFS " << before.shortestPathLength << " -> "
           << after.shortestPathLength
           << ", open 2x2 " << before.openTwoByTwoBlocks << " -> "
           << after.openTwoByTwoBlocks
           << "\n\nCURRENT MAZE:\n"
           << AnnotatedMatrix(maze)
           << "\n========== SHIFT_SUCCESS ==========\n" << std::flush;
    return saved;
}

bool VerifyShiftCollision(const Maze& before, const Maze& after,
                          MazePosition closed, MazePosition opened) {
    const WorldScalePreset& scale = kWorldScales[1];
    const Vector3 closedWorld = CellWorldPosition(before, closed.x, closed.y,
                                                   scale, 0.0f);
    const Vector3 openedWorld = CellWorldPosition(before, opened.x, opened.y,
                                                   scale, 0.0f);
    return !CollidesAt(before, closedWorld.x, closedWorld.z, scale) &&
           CollidesAt(after, closedWorld.x, closedWorld.z, scale) &&
           CollidesAt(before, openedWorld.x, openedWorld.z, scale) &&
           !CollidesAt(after, openedWorld.x, openedWorld.z, scale);
}

bool VerifyShiftMatrixSnapshots(const Maze& before, const Maze& after) {
    const auto directory = std::filesystem::temp_directory_path() /
        ("misstep_shift_test_" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto startPath = directory / "start_matrix.txt";
    const auto visualPath = directory / "start_matrix_visual.txt";
    const auto endPath = directory / "end_matrix.txt";
    const bool saved =
        SaveMatrix(before.toBinaryMatrix(), startPath) &&
        SaveMatrix(AnnotatedMatrix(before), visualPath) &&
        SaveMatrix(after.toBinaryMatrix(), endPath);
    const auto read = [](const std::filesystem::path& path) {
        std::ifstream file(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(file),
                           std::istreambuf_iterator<char>());
    };
    const bool matches = saved && read(startPath) == before.toBinaryMatrix() &&
        read(visualPath) == AnnotatedMatrix(before) &&
        read(endPath) == after.toBinaryMatrix() &&
        read(startPath) != read(endPath);
    std::filesystem::remove(startPath);
    std::filesystem::remove(visualPath);
    std::filesystem::remove(endPath);
    std::filesystem::remove(directory);
    return matches;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--build-id") {
        std::cout << "MISSTEP C++ build: " << kBuildId << '\n';
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--lifecycle-test") {
        return RunLifecycleTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--route-test") {
        return RunRouteTests() && RunLifecycleTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--stamina-test") {
        return RunStaminaTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--misstep-test") {
        return RunMisstepTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--shift-test") {
        return RunShiftTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--enemy-test") {
        return RunEnemyRoamTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--shift-audit") {
        return RunShiftTopologyAudit() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--shift-stress-test") {
        return RunShiftStressTest() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--shift-quality-ab") {
        return RunShiftQualityAB() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--matrix-test") {
        return RunMatrixTests() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--validate") {
        return RunValidationSweep() ? 0 : 1;
    }
    if (argc > 1 && std::string(argv[1]) == "--samples") {
        RunRepresentativeSamples();
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--inspect-seed") {
        try {
            if (argc != 3 || argv[2][0] == '-')
                throw std::invalid_argument("seed");
            std::size_t parsed = 0;
            const std::uint64_t seed = std::stoull(argv[2], &parsed);
            if (argv[2][parsed] != '\0') throw std::invalid_argument("seed");
            Maze maze(kMazeWidth, kMazeHeight);
            maze.generate(seed);
            PrintMaze(maze);
            PrintMetrics(maze, maze.validate());
            return 0;
        } catch (const std::exception&) {
            std::cerr << "Expected an unsigned 64-bit seed.\n";
            return 1;
        }
    }

    try {
        Maze maze(kMazeWidth, kMazeHeight);
        maze.generate(NewSeed(0));
        GameLifecycle lifecycle;
        MazeValidation validation = maze.validate();
        if (!validation.ok()) {
            std::cerr << "Initial maze failed validation.\n";
            for (const std::string& failure : validation.failures()) {
                std::cerr << "  - " << failure << '\n';
            }
            return 1;
        }
        PrintMaze(maze);
        SaveStartMatrices(maze);
        SaveEndMatrix(maze);
        PrintMetrics(maze, validation);

        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
        InitWindow(kWindowWidth, kWindowHeight,
                   "MISSTEP - C++ / raylib procedural maze");
        SetExitKey(KEY_NULL);
        SetTargetFPS(144);

        Vector3 playerPosition{};
        float yaw = 0.0f;
        float pitch = 0.0f;
        std::size_t scaleIndex = 1; // Medium is the default world scale.
        StaminaState stamina = NewStaminaState();
        PlacePlayerAtStart(maze, playerPosition, yaw, pitch, kWorldScales[scaleIndex]);
        RouteTracker route;
        route.update(maze, maze.start());
        MisstepDetector misstep;
        misstep.reset(maze, maze.start());
        ShiftSystem shift(maze);
        EnemyRoam enemy;
        enemy.reset(maze, maze.seed(), kWorldScales[scaleIndex].cellSize);
        std::cout << "[ENEMY] Spawn: (" << enemy.spawnCell().x << ','
                  << enemy.spawnCell().y << ") state=ROAM\n";
        bool mouseCaptured = true;
        bool showStats = true;
        bool showRouteGuide = true;
        bool showMisstepDebug = true;
        bool showEnemyDebug = true;
        DisableCursor();

        while (!WindowShouldClose()) {
            const float frameDelta = GetFrameTime();
            const float dt = std::min(frameDelta, 0.05f);
            EnemyPlayerPosition previousPlayer{
                playerPosition.x, playerPosition.z};
            EnemyPlayerPosition previousEnemy{
                enemy.worldX(), enemy.worldZ()};

            if (IsKeyPressed(KEY_F1)) {
                showStats = !showStats;
            }
            if (IsKeyPressed(KEY_F5)) showRouteGuide = !showRouteGuide;
            if (IsKeyPressed(KEY_F6)) showMisstepDebug = !showMisstepDebug;
            if (IsKeyPressed(KEY_F7)) showEnemyDebug = !showEnemyDebug;

            if (IsKeyPressed(KEY_R) || IsKeyPressed(KEY_T)) {
                const bool newSeed = IsKeyPressed(KEY_R);
                if (lifecycle.requestRestart() && lifecycle.completeRestart()) {
                    maze.generate(newSeed ? NewSeed(maze.seed()) : maze.seed());
                    validation = maze.validate();
                    if (!validation.ok()) {
                        std::cerr << "Regenerated maze failed validation.\n";
                        for (const std::string& failure : validation.failures()) {
                            std::cerr << "  - " << failure << '\n';
                        }
                    }
                    PlacePlayerAtStart(maze, playerPosition, yaw, pitch,
                                       kWorldScales[scaleIndex]);
                    stamina = NewStaminaState();
                    route.reset();
                    route.update(maze, maze.start());
                    misstep.reset(maze, maze.start());
                    shift.reset();
                    enemy.reset(maze, maze.seed(),
                                kWorldScales[scaleIndex].cellSize);
                    previousPlayer = {playerPosition.x, playerPosition.z};
                    previousEnemy = {enemy.worldX(), enemy.worldZ()};
                    std::cout << "[ENEMY] Spawn: (" << enemy.spawnCell().x
                              << ',' << enemy.spawnCell().y
                              << ") state=ROAM\n";
                    if (!mouseCaptured) {
                        DisableCursor();
                        mouseCaptured = true;
                    }
                    PrintMaze(maze);
                    SaveStartMatrices(maze);
                    SaveEndMatrix(maze);
                    PrintMetrics(maze, validation);
                }
            }

            if (lifecycle.isPlaying()) {
                lifecycle.advance(dt);
                if (IsKeyPressed(KEY_ESCAPE) && mouseCaptured) {
                    EnableCursor();
                    mouseCaptured = false;
                }
                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !mouseCaptured) {
                    DisableCursor();
                    mouseCaptured = true;
                }
                const std::size_t requestedScale = IsKeyPressed(KEY_F2) ? 0 :
                    (IsKeyPressed(KEY_F3) ? 1 :
                     (IsKeyPressed(KEY_F4) ? 2 : scaleIndex));
                if (requestedScale != scaleIndex) {
                    ApplyWorldScale(maze, kWorldScales[scaleIndex],
                                    kWorldScales[requestedScale], playerPosition);
                    scaleIndex = requestedScale;
                    enemy.setCellSize(kWorldScales[scaleIndex].cellSize);
                    previousPlayer = {playerPosition.x, playerPosition.z};
                    previousEnemy = {enemy.worldX(), enemy.worldZ()};
                }

                if (mouseCaptured) {
                    const Vector2 mouseDelta = GetMouseDelta();
                    yaw += mouseDelta.x * kMouseSensitivity;
                    pitch -= mouseDelta.y * kMouseSensitivity;
                    pitch = std::clamp(pitch, -1.45f, 1.45f);
                }

                const float forwardX = std::sinf(yaw);
                const float forwardZ = -std::cosf(yaw);
                const float rightX = std::cosf(yaw);
                const float rightZ = std::sinf(yaw);

                float moveX = 0.0f;
                float moveZ = 0.0f;
                if (IsKeyDown(KEY_W)) { moveX += forwardX; moveZ += forwardZ; }
                if (IsKeyDown(KEY_S)) { moveX -= forwardX; moveZ -= forwardZ; }
                if (IsKeyDown(KEY_D)) { moveX += rightX; moveZ += rightZ; }
                if (IsKeyDown(KEY_A)) { moveX -= rightX; moveZ -= rightZ; }

                const float moveLength = std::sqrt(moveX * moveX + moveZ * moveZ);
                const bool moving = IsKeyDown(KEY_W) || IsKeyDown(KEY_A) ||
                                    IsKeyDown(KEY_S) || IsKeyDown(KEY_D);
                stamina.update(
                    std::max(static_cast<double>(frameDelta), 1e-5), moving,
                    IsKeyDown(KEY_LEFT_SHIFT));
                if (moveLength > 0.0f) {
                    const float speed = static_cast<float>(
                        stamina.movementSpeed(kWalkSpeed, kSprintSpeed));
                    const float distance = speed *
                        (kWorldScales[scaleIndex].cellSize / kReferenceCellSize) *
                        dt / moveLength;
                    MoveWithWallSliding(maze, playerPosition,
                                        moveX * distance, moveZ * distance,
                                        kWorldScales[scaleIndex]);
                }
                const MazePosition current = WorldToMazeCell(
                    maze, playerPosition.x, playerPosition.z,
                    kWorldScales[scaleIndex].cellSize);
                if (maze.isWalkable(current.x, current.y)) {
                    route.update(maze, current);
                    if (const auto event = misstep.update(
                            current, std::max(0.0, static_cast<double>(frameDelta)))) {
                        std::cout << "[SHIFT_REQUEST] player_cell=("
                                  << event->playerCell.x << ',' << event->playerCell.y
                                  << ") depth=" << event->wrongRouteDepth
                                  << " reason=" << (event->reason == MisstepReason::DeadEnd
                                      ? "dead_end" : "normal")
                                  << " elapsed=" << event->elapsed << "s"
                                  << " junction=(" << event->junction.x << ','
                                  << event->junction.y << ") branch=("
                                  << event->wrongBranch.x << ','
                                  << event->wrongBranch.y << ")\n";
                        const ShiftContext context{
                            current, misstep.previousCell(),
                            enemy.currentCell(maze),
                            playerPosition.x, playerPosition.z,
                            kWorldScales[scaleIndex].cellSize,
                            PlayerRadius(kWorldScales[scaleIndex]),
                            enemy.worldX(), enemy.worldZ(),
                            enemy.collisionRadius()};
                        const MazeValidation beforeShift = maze.validate();
                        const ShiftOutcome result = shift.attempt(*event, context);
                        if (result.success) {
                            enemy.onTopologyChanged(maze);
                            enemy.onShiftAlert(maze, current);
                            route.reset();
                            route.update(maze, current);
                            misstep.recalculatePath(maze, current,
                                                    shift.topologyRevision());
                            validation = maze.validate();
                        }
                        ReportShiftOutcome(maze, result, beforeShift, current,
                                           MatrixPath("end_matrix.txt"), std::cout);
                    }
                }
            }
            if (lifecycle.isPlaying())
                enemy.update(maze, dt, EnemyPlayerPosition{
                    playerPosition.x, playerPosition.z});
            if (lifecycle.isPlaying() && enemy.sweptContact(
                    maze, previousEnemy, previousPlayer,
                    {playerPosition.x, playerPosition.z},
                    PlayerRadius(kWorldScales[scaleIndex])) &&
                lifecycle.catchPlayer()) {
                std::cout << "ENEMY_CAUGHT_PLAYER survival="
                          << lifecycle.elapsedSeconds() << "s\n";
                if (mouseCaptured) { EnableCursor(); mouseCaptured = false; }
            }
            if (lifecycle.isPlaying()) {
                const MazePosition exit = maze.exit();
                const Vector3 exitPosition = CellWorldPosition(
                    maze, exit.x, exit.y, kWorldScales[scaleIndex], 1.0f);
                if (IsWithinExitDistance(playerPosition.x, playerPosition.z,
                                          exitPosition.x, exitPosition.z,
                                          kExitReachDistance) &&
                    lifecycle.completeRun()) {
                    if (mouseCaptured) { EnableCursor(); mouseCaptured = false; }
                    std::cout << "[GAME] Escaped in "
                              << lifecycle.elapsedSeconds() << " seconds.\n";
                }
            }

            const Vector3 lookDirection{
                std::cosf(pitch) * std::sinf(yaw),
                std::sinf(pitch),
                -std::cosf(pitch) * std::cosf(yaw),
            };
            const Camera3D camera{
                playerPosition,
                {playerPosition.x + lookDirection.x,
                 playerPosition.y + lookDirection.y,
                 playerPosition.z + lookDirection.z},
                {0.0f, 1.0f, 0.0f},
                75.0f,
                CAMERA_PERSPECTIVE,
            };

            BeginDrawing();
            ClearBackground({18, 20, 23, 255});
            BeginMode3D(camera);
            DrawMaze(maze, kWorldScales[scaleIndex], shift);
            DrawExitMarker(maze, kWorldScales[scaleIndex], lifecycle.isCompleted());
            DrawEnemy(enemy, kWorldScales[scaleIndex]);
            if (showRouteGuide) DrawRouteGuide(maze, route, kWorldScales[scaleIndex]);
            EndMode3D();

            DrawRectangle(14, 14, 760, showStats ? 222 : 148,
                          Fade(BLACK, 0.58f));
            DrawText("WASD: move   Left Shift: sprint   R: new seed   T: same seed",
                     26, 21, 17, RAYWHITE);
            DrawText(TextFormat("F2: small   F3: medium   F4: large   F1: stats   F5: guide %s",
                                showRouteGuide ? "ON" : "OFF"),
                     26, 44, 17, LIGHTGRAY);
            DrawText(TextFormat("Seed: %llu   Size: %d x %d",
                                static_cast<unsigned long long>(maze.seed()),
                                maze.width(), maze.height()),
                     26, 67, 17, GOLD);
            DrawText(TextFormat("Scale: %s   CELL_SIZE: %.1f   WALL_HEIGHT: %.1f",
                                kWorldScales[scaleIndex].name,
                                kWorldScales[scaleIndex].cellSize,
                                kWorldScales[scaleIndex].wallHeight),
                     26, 90, 17, GOLD);
            DrawText("Mouse: look   ESC: release mouse   Left-click: capture",
                     26, 113, 16, LIGHTGRAY);
            const MazeMetrics& m = validation.metrics;
            DrawText(TextFormat("Loops %d/%d  Removed %d/%d  Dead ends %.1f%%",
                                static_cast<int>(m.loopsAdded),
                                static_cast<int>(m.loopTarget),
                                static_cast<int>(m.deadEndsRemoved),
                                static_cast<int>(m.deadEndsBeforeLoops),
                                100.0 * m.deadEndRatio),
                     26, 137, 16, GOLD);
            if (showStats) {
                DrawText(TextFormat("Walkable %d (%.1f%%)  Walls %d  Dead ends %d (%.1f%%)",
                                    static_cast<int>(m.walkableCells),
                                    m.walkablePercentage,
                                    static_cast<int>(m.wallCells),
                                    static_cast<int>(m.deadEnds),
                                    100.0 * m.deadEndRatio),
                         26, 161, 16, LIGHTGRAY);
                DrawText(TextFormat("Junctions %d  Cycles %d  Path %d  Avg degree %.2f  Open 2x2 %d",
                                    static_cast<int>(m.junctions),
                                    static_cast<int>(m.independentCycles),
                                    static_cast<int>(m.shortestPathLength),
                                    m.averageDegree,
                                    static_cast<int>(m.openTwoByTwoBlocks)),
                         26, 183, 16, LIGHTGRAY);
                DrawText(TextFormat("Longest corridor %d  Attempts %d  Fallback %s  Connectivity %s",
                                    static_cast<int>(m.longestCorridorSegment),
                                    static_cast<int>(m.generationAttempts),
                                    m.qualityFallback ? "yes" : "no",
                                    validation.allWalkableConnected ? "OK" : "FAIL"),
                         26, 205, 16, validation.allWalkableConnected ? LIME : GOLD);
            }
            DrawFPS(GetScreenWidth() - 90, 14);
            DrawText(TextFormat("Build: %s", kBuildId),
                     GetScreenWidth() - 260, 38, 16, LIGHTGRAY);
            DrawStaminaHud(stamina, kWorldScales[scaleIndex].cellSize);
            DrawMisstepHud(misstep, showMisstepDebug);
            DrawCooldownHud(misstep);
            DrawShiftHud(shift);
            DrawEnemyHud(maze, enemy,
                         PlayerRadius(kWorldScales[scaleIndex]),
                         showEnemyDebug);
            if (!mouseCaptured) {
                DrawText("Mouse released - click to capture", 26,
                         showStats ? 229 : 153, 18, GOLD);
            }
            if (lifecycle.isCompleted() || lifecycle.isCaught()) {
                const char* title = lifecycle.isCaught() ? "CAUGHT" : "YOU ESCAPED";
                const int titleSize = 56;
                const int titleWidth = MeasureText(title, titleSize);
                DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(),
                              Fade(BLACK, 0.64f));
                DrawText(title, (GetScreenWidth() - titleWidth) / 2,
                         GetScreenHeight() / 2 - 82, titleSize, RAYWHITE);
                const char* elapsed = TextFormat(
                    "%s: %.2f seconds",
                    lifecycle.isCaught() ? "Survival time" : "Escape time",
                    lifecycle.elapsedSeconds());
                DrawText(elapsed, GetScreenWidth() / 2 - MeasureText(elapsed, 24) / 2,
                         GetScreenHeight() / 2 - 10, 24, GOLD);
                const char* restart = "R: new maze   T: replay this seed";
                DrawText(restart, GetScreenWidth() / 2 - MeasureText(restart, 20) / 2,
                         GetScreenHeight() / 2 + 35, 20, LIGHTGRAY);
            }
            EndDrawing();
        }

        lifecycle.close();
        CloseWindow();
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
