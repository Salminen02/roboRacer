#pragma once

#include "sim.hpp"

#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

class SimThread {
public:
    explicit SimThread(std::unique_ptr<Simulation> simulation);
    ~SimThread() { stop(); }

    SimThread(const SimThread&) = delete;
    SimThread& operator=(const SimThread&) = delete;

    void start();
    void stop();

    void togglePause() { paused.store(!paused.load()); }
    bool isPaused() const { return paused.load(); }
    void changeSpeed(int quarterSteps);
    float getSpeed() const { return speedQuarterSteps.load() * 0.25f; }
    float getActualSpeed() const { return actualSpeed.load(); }
    void reset();

    SimSnapshot getSnapshot() const;

private:
    void threadLoop();

    std::unique_ptr<Simulation> simulation;
    std::thread thread;
    std::atomic<bool> running{false};
    std::atomic<bool> paused{false};
    std::atomic<int> speedQuarterSteps{4};
    std::atomic<float> actualSpeed{0.0f};
    mutable std::mutex mutex;
    double updateTimeMs = 0.0;
    double maxUpdateTimeMs = 0.0;
    unsigned int slowUpdates = 0;
    static constexpr float updateFrequency = 100.0f;
};
