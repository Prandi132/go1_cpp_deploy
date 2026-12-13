#include "InferenceLog.h"
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <stdexcept>
#include <utility>

namespace go1
{
InferenceLog::InferenceLog(const std::filesystem::path& path)
{
    std::filesystem::create_directories(path.parent_path());
    file_.open(path);
    file_.imbue(std::locale::classic());
    file_ << std::setprecision(std::numeric_limits<float>::max_digits10);
    file_ << "episode,step,inference_start_ns,first_send_ns,vx,vy,wz";
    for (std::size_t i = 0; i < history_size; ++i) file_ << ",obs_" << i;
    for (std::size_t i = 0; i < joint_count; ++i) file_ << ",action_" << i;
    for (std::size_t i = 0; i < joint_count; ++i) file_ << ",q_des_" << i;
    file_ << '\n';
    file_.flush();
    if (!file_) throw std::runtime_error("Could not write inference CSV " + path.string());
    writer_ = std::thread([this] { write(); });
}

InferenceLog::~InferenceLog()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    writer_.join();
    if (dropped_) std::clog << "Inference CSV dropped " << dropped_ << " frames.\n";
}

void InferenceLog::enqueue(std::shared_ptr<InferenceFrame> frame)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (write_failed_ || size_ == queue_.size()) {
            ++dropped_;
            return;
        }
        queue_[(head_ + size_) % queue_.size()] = std::move(frame);
        ++size_;
    }
    ready_.notify_one();
}

void InferenceLog::finalize(const std::shared_ptr<InferenceFrame>& frame)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        frame->finalized = true;
    }
    ready_.notify_one();
}

void InferenceLog::write()
{
    while (true) {
        std::shared_ptr<const InferenceFrame> frame;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [this] { return stopping_ || (size_ && queue_[head_]->finalized); });
            if (!size_) break;
            frame = std::move(queue_[head_]);
            head_ = (head_ + 1) % queue_.size();
            --size_;
        }

        file_ << frame->episode << ',' << frame->step << ',' << frame->inference_start_ns << ',';
        if (frame->first_send_ns >= 0) file_ << frame->first_send_ns;
        for (const auto value : frame->command) file_ << ',' << value;
        for (const auto value : frame->observations) file_ << ',' << value;
        for (const auto value : frame->actions) file_ << ',' << value;
        for (const auto value : frame->targets) file_ << ',' << value;
        file_ << '\n';
        if (!file_) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                write_failed_ = true;
                dropped_ += 1 + size_;
            }
            std::clog << "Inference CSV write failed.\n";
            return;
        }
    }
    file_.flush();
    if (!file_) std::clog << "Inference CSV flush failed.\n";
}
}  // namespace go1
