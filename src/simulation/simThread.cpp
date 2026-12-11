#include "simThread.hpp"

#include <algorithm>
#include <chrono>

SimThread::SimThread(std::unique_ptr<Simulation> sim)
    : simulation(std::move(sim))
{
}

void SimThread::start()
{
    if (running.exchange(true)) {
        return;
    }
    thread = std::thread(&SimThread::threadLoop, this);
}

void SimThread::stop()
{
    running.store(false);
    if (thread.joinable()) {
        thread.join();
    }
}

void SimThread::changeSpeed(int quarterSteps)
{
    int current = speedQuarterSteps.load();
    int desired;
    do {
        desired = std::clamp(current + quarterSteps, 1, 200);
    } while (!speedQuarterSteps.compare_exchange_weak(current, desired));
}

void SimThread::reset()
{
    std::lock_guard<std::mutex> lock(mutex);
    simulation->reset();
    updateTimeMs = 0.0;
    maxUpdateTimeMs = 0.0;
    slowUpdates = 0;
}

SimSnapshot SimThread::getSnapshot() const
{
    std::lock_guard<std::mutex> lock(mutex);
    SimSnapshot snapshot = simulation->getSnapshot();
    snapshot.updateTimeMs = updateTimeMs;
    snapshot.maxUpdateTimeMs = maxUpdateTimeMs;
    snapshot.slowUpdates = slowUpdates;
    return snapshot;
}

void SimThread::threadLoop()
{
    using Clock = std::chrono::steady_clock;
    auto nextTick = Clock::now();
    auto measurementStart = nextTick;
    unsigned int measuredSteps = 0;
    float previousSpeed = getSpeed();
    while (running.load()) {
        if (!paused.load()) {
            std::lock_guard<std::mutex> lock(mutex);
            const auto updateStart = Clock::now();
            simulation->update(1.0f / updateFrequency);
            updateTimeMs = std::chrono::duration<double, std::milli>(Clock::now() - updateStart).count();
            maxUpdateTimeMs = std::max(maxUpdateTimeMs, updateTimeMs);
            if (updateTimeMs > 1000.0 / updateFrequency) ++slowUpdates;
            ++measuredSteps;
        }

        const auto now = Clock::now();
        const float speed = getSpeed();
        if (paused.load()) {
            nextTick = now + std::chrono::milliseconds(10);
        } else {
            if (speed != previousSpeed) nextTick = now;
            const auto period = std::chrono::duration_cast<Clock::duration>(
                std::chrono::duration<float>(1.0f / (updateFrequency * speed)));
            nextTick = std::max(nextTick + period, now - std::chrono::milliseconds(100));
        }
        previousSpeed = speed;
        if (nextTick > now) std::this_thread::sleep_until(nextTick);

        const auto measurementEnd = Clock::now();
        const double elapsed = std::chrono::duration<double>(measurementEnd - measurementStart).count();
        if (elapsed >= 0.5) {
            actualSpeed.store(static_cast<float>(measuredSteps / (updateFrequency * elapsed)));
            measuredSteps = 0;
            measurementStart = measurementEnd;
        }
    }
}
