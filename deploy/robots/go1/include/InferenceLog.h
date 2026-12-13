#pragma once

#include "Types.h"
#include <array>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace go1
{
struct InferenceFrame
{
    std::uint64_t episode = 0;
    std::uint64_t step = 0;
    std::int64_t inference_start_ns = 0;
    std::int64_t first_send_ns = -1;
    Vector3 command{};
    std::vector<float> observations;
    Joints actions{};
    Joints targets{};

private:
    friend class InferenceLog;
    // InferenceLog owns this flag and reads the frame only after finalization.
    bool finalized = false;
};

class InferenceLog
{
public:
    explicit InferenceLog(const std::filesystem::path& path);
    ~InferenceLog();

    void enqueue(std::shared_ptr<InferenceFrame> frame);
    void finalize(const std::shared_ptr<InferenceFrame>& frame);

private:
    void write();

    std::ofstream file_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::array<std::shared_ptr<InferenceFrame>, 256> queue_{};
    std::size_t head_ = 0;
    std::size_t size_ = 0;
    std::size_t dropped_ = 0;
    bool stopping_ = false;
    bool write_failed_ = false;
    std::thread writer_;
};
}  // namespace go1
