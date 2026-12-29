#ifndef FCC_BOARD_LINKS_H
#define FCC_BOARD_LINKS_H

#include "multi_fcc_hardware_architecture.h"

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace ap {

class FCCBoardLinkResources {
public:
    FCCBoardLinkResources() = default;
    ~FCCBoardLinkResources();

    FCCBoardLinkResources(const FCCBoardLinkResources&) = delete;
    FCCBoardLinkResources& operator=(const FCCBoardLinkResources&) = delete;

    StatusCode provision(std::vector<FCCHardwareConfig>& channels,
                         std::string* error = nullptr);
    void reset() noexcept;

private:
    std::array<int, 2> owned_descriptors_{{-1, -1}};
};

}

#endif
