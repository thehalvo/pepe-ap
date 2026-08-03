#ifndef STICK_PUSHER_H
#define STICK_PUSHER_H

#include <chrono>
#include <memory>

namespace ap {

class StickPusher {
public:
    StickPusher();

    void activate(double force);
    void deactivate();
    bool isActive() const;
    double getForce() const;
    int getActivationCount() const;
    double update();

private:
    bool active_;
    double force_;
    int activation_count_;
    std::chrono::steady_clock::time_point last_update_time_;
};

std::unique_ptr<StickPusher> createStickPusher();

} // namespace ap

#endif
