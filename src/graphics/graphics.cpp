#include "graphics.hpp"
#include "../track.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float metersToPixels = 32.0f;
constexpr float carLength = 0.50f;
constexpr float carWidth = 0.30f;

Vector2 trackBoundaryPoint(double s, int side)
{
    const track::Point p = track::boundary(s, side);
    return {static_cast<float>(p.x), static_cast<float>(p.y)};
}

Vector2 simulationToWorld(float x, float y)
{
    return {x, -y};
}

Vector2 carLocalToWorld(const State& state, float localX, float localY)
{
    const float cosine = std::cos(state[CarModel::yaw]);
    const float sine = std::sin(state[CarModel::yaw]);
    const float x = state[CarModel::px] + localX * cosine - localY * sine;
    const float y = state[CarModel::py] + localX * sine + localY * cosine;
    return simulationToWorld(x, y);
}

void drawWheel(Vector2 position, float rotation, Color color)
{
    constexpr float wheelLength = 0.10f;
    constexpr float wheelWidth = 0.05f;
    DrawRectanglePro(
        {position.x, position.y, wheelLength, wheelWidth},
        {wheelLength * 0.5f, wheelWidth * 0.5f},
        rotation * RAD2DEG,
        color);
}

void drawCar(const State& state, Color bodyColor, Color cabinColor)
{
    const Vector2 center = simulationToWorld(state[CarModel::px], state[CarModel::py]);
    const float rotation = -state[CarModel::yaw];

    drawWheel(carLocalToWorld(state, 0.15f, 0.14f), -(state[CarModel::yaw] + state[CarModel::steer]), DARKGRAY);
    drawWheel(carLocalToWorld(state, 0.15f, -0.14f), -(state[CarModel::yaw] + state[CarModel::steer]), DARKGRAY);
    drawWheel(carLocalToWorld(state, -0.15f, 0.14f), -state[CarModel::yaw], DARKGRAY);
    drawWheel(carLocalToWorld(state, -0.15f, -0.14f), -state[CarModel::yaw], DARKGRAY);

    DrawRectanglePro(
        {center.x, center.y, carLength, carWidth},
        {carLength * 0.5f, carWidth * 0.5f},
        rotation * RAD2DEG,
        bodyColor);
    DrawRectanglePro(
        {center.x + std::cos(static_cast<float>(state[CarModel::yaw])) * 0.03f,
         center.y - std::sin(static_cast<float>(state[CarModel::yaw])) * 0.03f,
         0.18f,
         0.18f},
        {0.09f, 0.09f},
        rotation * RAD2DEG,
        cabinColor);

    const Vector2 nose = carLocalToWorld(state, carLength * 0.5f, 0.0f);
    DrawCircleV(nose, 0.03f, YELLOW);
    DrawCircleV(center, 0.02f, WHITE);
}
}

Graphics::Graphics(SimThread* simThread)
    : simThread(simThread)
{
    camera.zoom = pixelsPerMeter;
}

void Graphics::initRaylib()
{
    InitWindow(1200, 800, "2D Car Simulation");
    SetTargetFPS(60);
    camera.offset = {GetScreenWidth() * 0.5f, GetScreenHeight() * 0.5f};
}

void Graphics::updateCamera()
{
    camera.offset = {GetScreenWidth() * 0.5f, GetScreenHeight() * 0.5f};

    const float zoomDelta = GetMouseWheelMove() * 3.0f;
    camera.zoom = std::clamp(camera.zoom + zoomDelta, 8.0f, 120.0f);

    const float horizontal = static_cast<float>(IsKeyDown(KEY_D) - IsKeyDown(KEY_A));
    const float vertical = static_cast<float>(IsKeyDown(KEY_S) - IsKeyDown(KEY_W));
    const float directionLength = std::hypot(horizontal, vertical);
    if (directionLength > 0.0f) {
        const float distance = 500.0f * GetFrameTime() / camera.zoom / directionLength;
        camera.target.x += horizontal * distance;
        camera.target.y += vertical * distance;
    }
}

void Graphics::cast()
{
    const SimSnapshot snapshot = simThread->getSnapshot();
    updateCamera();

    BeginDrawing();
    ClearBackground({242, 245, 248, 255});
    BeginMode2D(camera);

    constexpr int gridExtent = 200;
    for (int coordinate = -gridExtent; coordinate <= gridExtent; ++coordinate) {
        const float position = static_cast<float>(coordinate);
        const Color color = coordinate % 5 == 0 ? Color{205, 212, 220, 255} : Color{228, 232, 237, 255};
        DrawLineV({position, -static_cast<float>(gridExtent)}, {position, static_cast<float>(gridExtent)}, color);
        DrawLineV({-static_cast<float>(gridExtent), position}, {static_cast<float>(gridExtent), position}, color);
    }

    DrawLineV({-static_cast<float>(gridExtent), 0.0f}, {static_cast<float>(gridExtent), 0.0f}, RED);
    DrawLineV({0.0f, -static_cast<float>(gridExtent)}, {0.0f, static_cast<float>(gridExtent)}, GREEN);

    const Color trackBoundaryColor{40, 120, 90, 255};
    for (int side : {-1, 1}) {
        Vector2 previous{};
        const int count = static_cast<int>(track::length() / 0.1);  // 10 cm palat
        for (int index = 0; index <= count; ++index) {
            const Vector2 boundary = trackBoundaryPoint(track::length() * index / count, side);
            const Vector2 point = simulationToWorld(boundary.x, boundary.y);
            if (index > 0) DrawLineV(previous, point, trackBoundaryColor);
            previous = point;
        }
    }

    const Color carColors[] = {BLUE, RED};
    const Color cabinColors[] = {SKYBLUE, PINK};
    for (std::size_t index = 0; index < snapshot.cars.size(); ++index) {
        const State& opponent = snapshot.cars[1 - index].state;
        DrawCircleLinesV(simulationToWorld(opponent[CarModel::px], opponent[CarModel::py]),
                         static_cast<float>(snapshot.cars[index].safetyRadius), Fade(carColors[index], 0.6f));
        const auto& trajectory = snapshot.cars[index].predictedTrajectory;
        for (std::size_t point = 1; point < trajectory.size(); ++point) {
            DrawLineV(simulationToWorld(trajectory[point - 1].x, trajectory[point - 1].y),
                      simulationToWorld(trajectory[point].x, trajectory[point].y),
                      Fade(carColors[index], 0.8f));
        }
        drawCar(snapshot.cars[index].state, carColors[index], cabinColors[index]);
    }

    EndMode2D();

    DrawText(TextFormat("t: %.2f s  actual %.2fx / target %.2fx%s", snapshot.time, simThread->getActualSpeed(), simThread->getSpeed(),
                        simThread->isPaused() ? "  [PAUSED]" : ""),
             GetScreenWidth() - 480, 18, 20, DARKGRAY);
    for (std::size_t index = 0; index < snapshot.cars.size(); ++index) {
        const CarSnapshot& car = snapshot.cars[index];
        DrawText(TextFormat("Car %i: x %.1f  y %.1f  speed %.1f/%.1f m/s  solver failures %u",
                            static_cast<int>(index + 1), car.state[CarModel::px], car.state[CarModel::py],
                            car.state[CarModel::v], car.maxSpeed, car.solverFailures),
                 20, 18 + static_cast<int>(index) * 28, 20, carColors[index]);
    }
    DrawText(TextFormat("100 Hz sim step: %.2f ms  max: %.2f ms  over 10 ms: %u  FPS: %i",
                        snapshot.updateTimeMs, snapshot.maxUpdateTimeMs, snapshot.slowUpdates, GetFPS()),
             20, 74, 20, DARKGRAY);
    DrawText(TextFormat("2 passes per car at 20 Hz; predicted opponents; physics: %s",
                        snapshot.dynamicPhysics ? "dynamic (tire slip)" : "kinematic (= MPC model)"),
             20, 102, 20, DARKGRAY);
    const double separation = std::hypot(snapshot.cars[0].state[CarModel::px] - snapshot.cars[1].state[CarModel::px],
                                         snapshot.cars[0].state[CarModel::py] - snapshot.cars[1].state[CarModel::py]);
    const double safetyDistance = std::max(snapshot.cars[0].safetyRadius, snapshot.cars[1].safetyRadius);
    DrawText(TextFormat("Center distance: %.2f m  soft limit: %.2f m", separation, safetyDistance),
             20, 130, 20, separation < safetyDistance ? RED : DARKGRAY);
    DrawText("WASD: camera   Mouse wheel: zoom   Space: pause   R: reset   ,/.: speed   Esc: quit",
             20, GetScreenHeight() - 34, 18, GRAY);

    EndDrawing();
}

void Graphics::closeRaylib()
{
    CloseWindow();
}
