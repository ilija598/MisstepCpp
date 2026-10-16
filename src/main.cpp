#include "raylib.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr float kPi = 3.14159265358979323846f;
constexpr float kEyeHeight = 1.65f;
constexpr float kPlayerRadius = 0.32f;

// Tune these two values to change the feel of the prototype.
constexpr float kMouseSensitivity = 0.0025f;
constexpr float kMoveSpeed = 4.0f;

struct Wall {
    Vector3 center;
    Vector3 size;
    Color color;
};

constexpr std::array<Wall, 8> kWalls{{
    {{-2.0f, 1.5f, -4.0f}, {0.35f, 3.0f, 8.0f}, {82, 87, 93, 255}},
    {{ 2.0f, 1.5f, -4.0f}, {0.35f, 3.0f, 8.0f}, {91, 96, 102, 255}},
    {{ 0.0f, 1.5f, -8.0f}, {4.0f, 3.0f, 0.35f}, {77, 82, 88, 255}},
    {{-3.7f, 1.5f, -1.0f}, {4.0f, 3.0f, 0.35f}, {86, 91, 97, 255}},
    {{ 3.7f, 1.5f, -1.0f}, {4.0f, 3.0f, 0.35f}, {86, 91, 97, 255}},
    {{-5.5f, 1.5f, -4.0f}, {0.35f, 3.0f, 6.0f}, {72, 77, 83, 255}},
    {{ 5.5f, 1.5f, -4.0f}, {0.35f, 3.0f, 6.0f}, {72, 77, 83, 255}},
    {{ 0.0f, 1.5f,  1.9f}, {3.0f, 3.0f, 0.35f}, {98, 102, 107, 255}},
}};

bool CollidesAt(float x, float z) {
    for (const Wall& wall : kWalls) {
        const float minX = wall.center.x - wall.size.x * 0.5f;
        const float maxX = wall.center.x + wall.size.x * 0.5f;
        const float minZ = wall.center.z - wall.size.z * 0.5f;
        const float maxZ = wall.center.z + wall.size.z * 0.5f;
        const bool overlapsX = x + kPlayerRadius > minX && x - kPlayerRadius < maxX;
        const bool overlapsZ = z + kPlayerRadius > minZ && z - kPlayerRadius < maxZ;
        if (overlapsX && overlapsZ) {
            return true;
        }
    }
    return false;
}

void MoveWithWallSliding(Vector3& position, float dx, float dz) {
    const float nextX = position.x + dx;
    if (!CollidesAt(nextX, position.z)) {
        position.x = nextX;
    }

    const float nextZ = position.z + dz;
    if (!CollidesAt(position.x, nextZ)) {
        position.z = nextZ;
    }
}

} // namespace

int main() {
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(kWindowWidth, kWindowHeight, "MISSTEP - C++ / raylib smoke test");
    SetTargetFPS(144);

    Vector3 playerPosition{0.0f, kEyeHeight, 0.0f};
    float yaw = 0.0f;
    float pitch = 0.0f;
    bool mouseCaptured = true;
    DisableCursor();

    while (!WindowShouldClose()) {
        const float dt = std::min(GetFrameTime(), 0.05f);

        if (IsKeyPressed(KEY_ESCAPE) && mouseCaptured) {
            EnableCursor();
            mouseCaptured = false;
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !mouseCaptured) {
            DisableCursor();
            mouseCaptured = true;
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
        if (moveLength > 0.0f) {
            const float distance = kMoveSpeed * dt / moveLength;
            MoveWithWallSliding(playerPosition, moveX * distance, moveZ * distance);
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

        DrawPlane({0.0f, -0.03f, -3.0f}, {30.0f, 30.0f}, {50, 53, 56, 255});
        for (int x = -14; x <= 14; ++x) {
            DrawLine3D({static_cast<float>(x), -0.02f, -18.0f},
                       {static_cast<float>(x), -0.02f, 12.0f}, {62, 65, 68, 255});
        }
        for (int z = -18; z <= 12; ++z) {
            DrawLine3D({-14.0f, -0.02f, static_cast<float>(z)},
                       {14.0f, -0.02f, static_cast<float>(z)}, {62, 65, 68, 255});
        }

        for (const Wall& wall : kWalls) {
            DrawCubeV(wall.center, wall.size, wall.color);
            DrawCubeWiresV(wall.center, wall.size, {35, 38, 41, 255});
        }

        EndMode3D();

        DrawRectangle(14, 14, 450, 76, Fade(BLACK, 0.58f));
        DrawText("WASD: move   Mouse: look", 26, 24, 20, RAYWHITE);
        DrawText("ESC: release mouse   Left-click: capture", 26, 52, 18, LIGHTGRAY);
        DrawText(TextFormat("Sensitivity %.4f   Speed %.1f", kMouseSensitivity, kMoveSpeed),
                 26, 76, 16, GRAY);
        DrawFPS(GetScreenWidth() - 90, 14);
        if (!mouseCaptured) {
            DrawText("Mouse released - click to capture", 26, 106, 18, GOLD);
        }
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
