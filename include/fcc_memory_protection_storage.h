#pragma once

#include <cstddef>
#include <cstdint>
#include <climits>
#include <utility>

namespace ap {

constexpr size_t fccProtectedRegionSize(size_t object_size) {
    size_t region_size = 4096;
    while (region_size < object_size && region_size <= SIZE_MAX / 2) {
        region_size *= 2;
    }
    return region_size;
}

template <typename T>
struct alignas(fccProtectedRegionSize(sizeof(T))) FCCProtectedObjectMemory {
    static constexpr size_t region_size = fccProtectedRegionSize(sizeof(T));

    template <typename... Args>
    explicit FCCProtectedObjectMemory(Args&&... args)
        : value(std::forward<Args>(args)...) {}

    T value;
};

}
