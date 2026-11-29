// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <xr/device/a081_camera_metadata.hpp>
#include <xr/device/a081_camera_pattern.hpp>
#include <array>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>

namespace a081::stock::camera {
struct FrameGroup {
    std::array<TimedFrame, 4> frames;
    std::uint64_t submit_boottime_ns{};
};

// Live, verified QCFT/image pairs only. Sequence numbers are independent
// across cameras. Use the stock1ms stereo tolerance with fixed equal exposure
// and gain; never manufacture a missing view or retime a stale image.
class FrameGroups {
public:
    using Group = std::shared_ptr<const FrameGroup>;
    explicit FrameGroups(std::uint64_t exposure_ns, bool controller_enabled = false)
        : controller_enabled_(controller_enabled), exposure_ns_(exposure_ns) {}
    void gate_high(std::uint64_t after_boottime_ns)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (earliest_ || !after_boottime_ns) throw std::runtime_error("Duplicate/invalid physical camera gate event");
        // Ignore startup and the real gate transition before admitting VIO.
        earliest_ = after_boottime_ns + 200000000ULL;
    }
    void push(unsigned slot, TimedFrame &&frame)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (slot >= 4) throw std::runtime_error("Unknown camera role");
        if (!earliest_ || frame.timing.sof_boottime_ns < earliest_) { ++startup_discard_; return; }
        auto &queue = pending_[slot];
        queue.push_back(std::move(frame));
        if (queue.size() > 4) { queue.pop_front(); ++unmatched_; }
        while (std::all_of(pending_.begin(), pending_.end(), [](const auto &q) { return !q.empty(); })) {
            std::uint64_t latest = 0;
            for (auto &q : pending_) latest = std::max(latest, std::uint64_t(q.front().timing.sof_boottime_ns));
            bool aligned = true;
            for (auto &q : pending_) {
                if (latest - q.front().timing.sof_boottime_ns > 1000000ULL) {
                    q.pop_front(); ++unmatched_; aligned = false;
                }
            }
            if (!aligned) continue;
            FrameGroup group;
            for (unsigned i = 0; i < 4; ++i) { group.frames[i] = std::move(pending_[i].front()); pending_[i].pop_front(); }
            if (!pattern_.admit(group.frames)) { ++exposure_discard_; continue; }
            const auto exposure = frame_exposure_ns(group.frames[0].timing, exposure_ns_);
            if (!exposure) { ++exposure_discard_; continue; }
            StockY8Time time{};
            if (!stock_a081_y8_time(group.frames[0].timing.sof_boottime_ns, exposure, time))
                throw std::runtime_error("Invalid real camera exposure timing");
            group.submit_boottime_ns = time.submit_boottime_ns;
            auto verified = std::make_shared<const FrameGroup>(std::move(group));
            if (controller_enabled_) {
                // Keep at most one full exposure cycle waiting behind the
                // current export. A stalled consumer cannot hold up capture.
                if (controller_ready_.size() == 3) {
                    controller_ready_.pop_front();
                    ++controller_queue_drops_;
                }
                controller_ready_.push_back(verified);
                controller_high_water_ = std::max(controller_high_water_, controller_ready_.size());
                controller_available_.notify_one();
            }
            ready_.push_back(std::move(verified)); ++prepared_;
            available_.notify_one();
            // Bound latency and memory if original RPC processing is slower
            // than the camera. Report these actual drops; never replay them.
            if (ready_.size() > 2) { ready_.pop_front(); ++backpressure_drop_; }
        }
    }
    // A bounded wait also lets the caller observe capture termination when
    // the camera stops before publishing another complete group.
    bool wait_for_group(std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return available_.wait_for(lock, timeout, [this] { return !ready_.empty(); });
    }
    Group take(std::uint64_t latest_imu_ns)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (ready_.empty() || ready_.front()->submit_boottime_ns > latest_imu_ns) return {};
        auto group = std::move(ready_.front());
        ready_.pop_front();
        return group;
    }
    Group wait_controller()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        controller_available_.wait(lock, [this] { return controller_closed_ || !controller_ready_.empty(); });
        if (controller_ready_.empty()) return {};
        auto group = std::move(controller_ready_.front());
        controller_ready_.pop_front();
        ++controller_dequeued_;
        return group;
    }
    void close_controller()
    {
        std::lock_guard<std::mutex> guard(mutex_);
        controller_closed_ = true;
        controller_available_.notify_one();
    }
    bool empty()
    {
        std::lock_guard<std::mutex> guard(mutex_); return ready_.empty();
    }
    void summary()
    {
        std::lock_guard<std::mutex> guard(mutex_);
        std::cout << "stage=camera_group_summary prepared=" << prepared_ << " startup_discard=" << startup_discard_
                  << " exposure_discard=" << exposure_discard_ << " unmatched_views=" << unmatched_ << " backpressure_drop=" << backpressure_drop_
                  << " controller_dequeued=" << controller_dequeued_ << " controller_queue_drops=" << controller_queue_drops_
                  << " controller_high_water=" << controller_high_water_ << " controller_pending=" << controller_ready_.size()
                  << " queued=" << ready_.size() << " tolerance_ns=1000000 same_sequence_required=0" << std::endl;
    }
private:
    ExposurePattern pattern_;
    std::mutex mutex_;
    std::condition_variable available_;
    std::array<std::deque<TimedFrame>, 4> pending_;
    std::deque<Group> ready_, controller_ready_;
    std::condition_variable controller_available_;
    const bool controller_enabled_;
    bool controller_closed_{};
    std::size_t controller_high_water_{};
    std::uint64_t controller_queue_drops_{}, controller_dequeued_{};
    std::uint64_t exposure_ns_, earliest_{}, prepared_{}, startup_discard_{}, unmatched_{}, backpressure_drop_{}, exposure_discard_{};
};
} // namespace a081::stock::camera
