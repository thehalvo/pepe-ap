#include "fcc_board_inventory.h"

#if defined(__linux__)
#include <dlfcn.h>
#endif

namespace ap {
namespace {

StatusCode discoverInstalledHardware(FCCBoardInventory& inventory) {
#if defined(__linux__)
    // The system image owns this driver. Keep its code resident for the
    // lifetime of every HAL and actuator handle returned by discovery.
    static void* const library = dlopen(
        "/usr/lib/pepe/libfcc_hal.so.1", RTLD_NOW | RTLD_LOCAL);
    if (!library) return StatusCode::ERROR_NOT_FOUND;

    dlerror();
    const auto discover = reinterpret_cast<decltype(&pepe_fcc_discover_v1)>(
        dlsym(library, "pepe_fcc_discover_v1"));
    if (dlerror() || !discover) return StatusCode::ERROR_NOT_SUPPORTED;
    return discover(&inventory, sizeof(inventory));
#else
    (void)inventory;
    return StatusCode::ERROR_NOT_SUPPORTED;
#endif
}

}

std::unique_ptr<ProductionFCCBoardPackage> createLinkedProductionFCCBoardPackage() {
    return createProductionFCCBoardPackage(discoverInstalledHardware);
}

}
