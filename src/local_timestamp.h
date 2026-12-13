#pragma once

#include <chrono>
#include <ctime>
#include <string>

namespace ap::detail {

inline std::string localTimestamp() {
    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm calendar{};
#ifdef _WIN32
    const bool valid = localtime_s(&calendar, &now) == 0;
#else
    const bool valid = localtime_r(&now, &calendar) != nullptr;
#endif
    char text[32]{};
    if (!valid || std::strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &calendar) == 0) {
        return "Time unavailable";
    }
    return text;
}

} // namespace ap::detail
