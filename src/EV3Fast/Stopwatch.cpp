#include "Stopwatch.h"

namespace ev3fast
{
    Stopwatch::Stopwatch() : running(false), elapsed(std::chrono::duration<double>::zero()) {}

    void Stopwatch::start() {
        if (!running) {
            running = true;
            startTime = std::chrono::steady_clock::now();
        }
    }
    void Stopwatch::stop() {
        if (running) {
            elapsed += std::chrono::steady_clock::now() - startTime;
            running = false;
        }
    }
    void Stopwatch::reset() {
        running = false;
        elapsed = std::chrono::duration<double>::zero();
    }
    double Stopwatch::elapsedSeconds() const {
        if (running) {
            return elapsed.count() + std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
        } else {
            return elapsed.count();
        }
    }
}