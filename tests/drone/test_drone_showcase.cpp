// 6-DOF showcase: plays a scripted sequence of control inputs so the drone
// visibly moves along every degree of freedom (no PID needed).
//
// Run:        ./test_drone_showcase           (opens the window, record this)
// Headless:   ./test_drone_showcase --print   (prints the state after each phase)
#include <cstdio>
#include <cstring>
#include <vector>

#include "raylib.h"
#include "simulator/Drone.hpp"
#include "utility/raylibext.h"

namespace {

constexpr float kDt = 1.0f / 60.0f;
// Throttle at which the 4 rotors exactly cancel gravity (m_total * g = 4 * max_thrust * t^2).
constexpr float kHover = 0.295f;

struct Phase {
    const char* label;
    float duration;  // seconds
    float throttle;
    float roll;
    float pitch;
    float yaw;
};

// The simulator has no damping, so a DOF keeps moving after its input stops. Each DOF is
// therefore excited with a symmetric pulse train (+, -, -, +) that goes out and comes back to rest.
const std::vector<Phase> kScript = {
    {"Spin up",          0.3f, 0.31f,           0.0f,    0.0f,    0.0f},
    {"Hover",            0.7f, kHover,          0.0f,    0.0f,    0.0f},

    {"Z - climb",        0.5f, kHover + 0.04f,  0.0f,    0.0f,    0.0f},
    {"Z - brake",        0.5f, kHover - 0.04f,  0.0f,    0.0f,    0.0f},
    {"Z - descend",      0.5f, kHover - 0.045f,  0.0f,    0.0f,    0.0f},
    {"Z - brake",        0.5f, kHover + 0.04f,  0.0f,    0.0f,    0.0f},
    {"Hover",            1.0f, kHover,          0.0f,    0.0f,    0.0f},

    {"Yaw (Z rotation)", 0.3f, kHover,          0.0f,    0.0f,    0.05f},
    {"Yaw (Z rotation)", 0.3f, kHover,          0.0f,    0.0f,   -0.05f},
    {"Yaw (Z rotation)", 0.3f, kHover,          0.0f,    0.0f,   -0.05f},
    {"Yaw (Z rotation)", 0.3f, kHover,          0.0f,    0.0f,    0.05f},
    {"Hover",            1.0f, kHover,          0.0f,    0.0f,    0.0f},

    {"Roll (X rotation)",0.23f, kHover,         0.005f,  0.0f,    0.0f},
    {"Roll (X rotation)",0.23f, kHover,        -0.005f,  0.0f,    0.0f},
    {"Roll (X rotation)",0.23f, kHover,        -0.005f,  0.0f,    0.0f},
    {"Roll (X rotation)",0.23f, kHover,         0.005f,  0.0f,    0.0f},
    {"Hover",            1.0f, kHover,          0.0f,    0.0f,    0.0f},

    {"Pitch (Y rotation)",0.23f, kHover,        0.0f,    0.005f,  0.0f},
    {"Pitch (Y rotation)",0.23f, kHover,        0.0f,   -0.005f,  0.0f},
    {"Pitch (Y rotation)",0.23f, kHover,        0.0f,   -0.005f,  0.0f},
    {"Pitch (Y rotation)",0.23f, kHover,        0.0f,    0.005f,  0.0f},
    {"Hover",            1.0f, kHover,          0.0f,    0.0f,    0.0f},
};

Drone makeDrone() {
    std::vector<Rotor> rotors;
    rotors.emplace_back(glm::vec3( 0.15f, -0.15f, 0.0f), 0.04f, 18.6f, 3141.0f, 0.02f, -1.0f, 30.0f);  // Front-Left
    rotors.emplace_back(glm::vec3( 0.15f,  0.15f, 0.0f), 0.04f, 18.6f, 3141.0f, 0.02f,  1.0f, 30.0f);  // Front-Right
    rotors.emplace_back(glm::vec3(-0.15f, -0.15f, 0.0f), 0.04f, 18.6f, 3141.0f, 0.02f,  1.0f, 30.0f);  // Rear-Left
    rotors.emplace_back(glm::vec3(-0.15f,  0.15f, 0.0f), 0.04f, 18.6f, 3141.0f, 0.02f, -1.0f, 30.0f);  // Rear-Right
    return Drone(glm::vec3(0.0f, 0.0f, 3.0f), glm::vec3(0.0f), 0.5f, 0.5f, std::move(rotors));
}

void printState(const char* label, const Drone& d) {
    const glm::vec3 p = d.getPosition();
    const glm::vec3 o = d.getOrientation() * RAD2DEG;
    std::printf("%-24s pos(%7.2f %7.2f %7.2f)  rpy(%7.1f %7.1f %7.1f) deg\n",
                label, p.x, p.y, p.z, o.x, o.y, o.z);
}

int runHeadless() {
    Drone drone = makeDrone();
    for (const Phase& ph : kScript) {
        const int steps = static_cast<int>(ph.duration / kDt + 0.5f);
        for (int i = 0; i < steps; ++i) {
            drone.setControlInputs(ph.throttle, ph.roll, ph.pitch, ph.yaw);
            drone.update(kDt);
        }
        printState(ph.label, drone);
    }
    return 0;
}

int runWindow() {
    constexpr int screenWidth = 800;
    constexpr int screenHeight = 600;
    constexpr float sandbox_size = 300.0f;

    InitWindow(screenWidth, screenHeight, "CPP Drone Simulator - 6 DOF showcase");
    const int monitor = GetCurrentMonitor();
    SetWindowPosition((GetMonitorWidth(monitor) - screenWidth) / 2,
                      (GetMonitorHeight(monitor) - screenHeight) / 2);
    SetTargetFPS(60);

    Camera camera = {0};
    camera.up = Vector3{0.0f, 0.0f, 1.0f};
    camera.fovy = 60.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    Drone drone = makeDrone();

    // Gives time to start the screen recorder before anything moves.
    constexpr float kStartDelay = 3.0f;
    float elapsed = -kStartDelay;
    size_t phaseIdx = 0;
    float phaseTime = 0.0f;
    bool finished = false;

    while (!WindowShouldClose()) {
        const char* label = "Ready...";
        if (elapsed < 0.0f) {
            elapsed += kDt;
        } else if (!finished) {
            const Phase& ph = kScript[phaseIdx];
            label = ph.label;
            drone.setControlInputs(ph.throttle, ph.roll, ph.pitch, ph.yaw);
            drone.update(kDt);

            phaseTime += kDt;
            if (phaseTime >= ph.duration) {
                phaseTime = 0.0f;
                if (++phaseIdx >= kScript.size()) finished = true;
            }
        } else {
            label = "Done";
            drone.setControlInputs(kHover, 0.0f, 0.0f, 0.0f);
            drone.update(kDt);
        }

        // Fixed-offset chase camera so every translation and rotation stays in frame.
        const glm::vec3 p = drone.getPosition();
        camera.target = toRaylibVec3(p);
        camera.position = toRaylibVec3(p + glm::vec3(-4.0f, -4.0f, 2.0f));

        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode3D(camera);
        DrawCubeV(Vector3{0.0f, sandbox_size / 2.0f, sandbox_size / 4.0f}, Vector3{sandbox_size, 0.0f, sandbox_size * 0.5f}, LIGHTGRAY);
        DrawCubeV(Vector3{0.0f, -sandbox_size / 2.0f, sandbox_size / 4.0f}, Vector3{sandbox_size, 0.0f, sandbox_size * 0.5f}, LIGHTGRAY);
        DrawCubeV(Vector3{sandbox_size / 2.0f, 0.0f, sandbox_size / 4.0f}, Vector3{0.0f, sandbox_size, sandbox_size * 0.5f}, SKYBLUE);
        DrawCubeV(Vector3{-sandbox_size / 2.0f, 0.0f, sandbox_size / 4.0f}, Vector3{0.0f, sandbox_size, sandbox_size * 0.5f}, SKYBLUE);
        DrawCubeV(Vector3{0.0f, 0.0f, 0.0f}, Vector3{sandbox_size, sandbox_size, 0.0f}, GREEN);
        DrawGrid(40, 1.0f);  // gives a visible reference for translations while the camera follows
        drone.draw();
        EndMode3D();

        DrawText(label, 20, 20, 30, BLACK);
        DrawText(TextFormat("x %.1f  y %.1f  z %.1f", p.x, p.y, p.z), 20, 60, 20, DARKGRAY);
        EndDrawing();
    }
    CloseWindow();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--print") == 0) return runHeadless();
    return runWindow();
}
