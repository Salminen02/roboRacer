#pragma once

#include "../simulation/simThread.hpp"
#include "raylib.h"

class Graphics {
public:
    explicit Graphics(SimThread* simThread);

    void cast();
    void updateCamera();
    void initRaylib();
    void closeRaylib();

private:
    SimThread* simThread;
    Camera2D camera{};
    float pixelsPerMeter = 32.0f;
};
