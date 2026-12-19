#ifndef AP_SAFERTOS_TASK_STORAGE_H
#define AP_SAFERTOS_TASK_STORAGE_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <utility>

namespace ap::safertos_detail {

// The configured schedule uses 18 slots. Its largest stack is the FCC stack.
constexpr std::size_t kMaximumTaskCount = 24;
constexpr std::uint32_t kMaximumTaskStackSizeBytes = 16U * 1024U;

template <typename TaskControlBlock, typename StackWord>
class TaskStoragePool {
    static_assert(kMaximumTaskStackSizeBytes % sizeof(StackWord) == 0);
    static constexpr std::size_t kStackWordCount =
        kMaximumTaskStackSizeBytes / sizeof(StackWord);

public:
    using Callback = std::function<void()>;

    std::optional<std::size_t> allocate(std::uint32_t bytes, Callback callback) {
        if (!callback || bytes == 0 || bytes > kMaximumTaskStackSizeBytes ||
            (bytes & (bytes - 1U)) != 0 || bytes % sizeof(StackWord) != 0) {
            return std::nullopt;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        for (std::size_t index = 0; index < callbacks_.size(); ++index) {
            if (!callbacks_[index]) {
                callbacks_[index] = std::move(callback);
                return index;
            }
        }
        return std::nullopt;
    }

    // The kernel must have stopped using this slot before it can be released.
    bool release(std::size_t index) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (index >= callbacks_.size() || !callbacks_[index]) {
            return false;
        }
        callbacks_[index] = nullptr;
        return true;
    }

    Callback* context(std::size_t index) { return &callbacks_[index]; }
    TaskControlBlock* taskControlBlock(std::size_t index) { return &control_blocks_[index]; }
    StackWord* stackBuffer(std::size_t index) { return stacks_[index].data(); }

private:
    std::mutex mutex_;
    std::array<Callback, kMaximumTaskCount> callbacks_{};
    std::array<TaskControlBlock, kMaximumTaskCount> control_blocks_{};
    alignas(kMaximumTaskStackSizeBytes)
        std::array<std::array<StackWord, kStackWordCount>, kMaximumTaskCount> stacks_{};
};

}  // namespace ap::safertos_detail

#endif
