#pragma once

#include "fcc_board_inventory.h"
#include "hal/board_support_package.h"

#include <mutex>

namespace ap {

class FCCBoardStartup {
public:
    FCCBoardStartup() = default;
    ~FCCBoardStartup() { shutdown(); }

    FCCBoardStartup(const FCCBoardStartup&) = delete;
    FCCBoardStartup& operator=(const FCCBoardStartup&) = delete;

    StatusCode initialize(const FCCBoardInventory& inventory, std::string& error);
    void shutdown() noexcept;

private:
    using Platform = autopilot::hal::platform::PlatformHAL;
    using Board = autopilot::hal::BoardSupportPackage;
    void shutdownLocked() noexcept;

    std::mutex lifecycle_mutex_;
    std::shared_ptr<Platform> application_;
    std::array<std::shared_ptr<Platform>, 2> platforms_;
    std::array<std::shared_ptr<Board>, 2> boards_;
    bool application_owned_ = false;
    std::array<bool, 2> platforms_owned_{};
    std::array<bool, 2> boards_owned_{};
    bool initialized_ = false;
};

}
