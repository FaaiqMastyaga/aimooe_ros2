#ifndef AIMOOE_ROS2__READ_PACER_HPP_
#define AIMOOE_ROS2__READ_PACER_HPP_

#include <algorithm>
#include <chrono>
#include <optional>

namespace aimooe_ros2
{

// Decides when the tracking thread should start its next camera read.
//
// Aim_GetMarkerAndStatusFromHardware keeps asking the camera (one round trip, 4 KB reply)
// until a new frame exists. Calling it straight after a frame cost ~11 round trips per frame
// (~1,000 requests/s), which crowds out any other client of the camera. So the next read
// starts shortly before the next frame is due: one or two round trips, the same latency.
//
// Two rules keep this from locking onto a wrong rate:
//  - The frame period comes from the camera's frame counter: elapsed time divided by how many
//    frames the camera made, over ~1 s. Timing the gap between two reads instead measures our
//    own schedule whenever a read starts after the frame arrived, and that error only grows
//    (it once settled on 2 x the period: every other frame read, 47.6 Hz).
//  - The lead adapts to the link: if a read starts so late that a frame was missed, start
//    earlier from then on. A link slower than the configured lead (a USB-C Ethernet adapter
//    takes ~2.1 ms per read) then still reads every frame.
class ReadPacer
{
public:
    using Clock = std::chrono::steady_clock;

    // lead_ms: start a read this long before the next frame is due (it grows on slow links)
    explicit ReadPacer(double lead_ms)
    : base_lead_ms_(std::max(0.0, lead_ms)), lead_ms_(base_lead_ms_) {}

    // Call after every read. fetched: the read returned a camera frame.
    // Returns when to start the next read; a default time_point means right away.
    Clock::time_point on_read(bool fetched, unsigned int frame_id, Clock::time_point read_end)
    {
        if (!fetched) {
            forget_frames();
            return {};
        }

        // Same frame as last time: we woke a little early, so read again right away
        if (last_frame_id_.has_value() && frame_id == *last_frame_id_) {
            return {};
        }

        // The counter went backwards (camera restarted) or reads stopped for a while
        // (another mode used the camera): measure the period afresh from here
        const bool counter_reset = last_frame_id_.has_value() && frame_id < *last_frame_id_;
        const bool long_pause = last_frame_id_.has_value() && ms_between(last_read_end_, read_end) > kMaxReadGapMs;
        if (counter_reset || long_pause) {
            window_start_id_.reset();
        }

        // Exactly one frame missed by a paced read: it started too late, so start earlier
        if (period_ms_ > 0.0 && !counter_reset && !long_pause &&
            last_frame_id_.has_value() && frame_id == *last_frame_id_ + 2)
        {
            lead_ms_ = std::min(lead_ms_ + kLeadStepMs, kMaxLeadFraction * period_ms_);
        }

        update_period(frame_id, read_end);
        last_frame_id_ = frame_id;
        last_read_end_ = read_end;

        if (period_ms_ > lead_ms_) {
            return read_end + to_duration(period_ms_ - lead_ms_);
        }
        return {};   // Period not known yet: read right away (the SDK waits for the frame)
    }

    // Forget everything learned (after a reconnect the camera may run at another rate)
    void reset()
    {
        period_ms_ = 0.0;
        lead_ms_ = base_lead_ms_;
        forget_frames();
    }

    double period_ms() const { return period_ms_; }   // 0 = not known yet
    double lead_ms() const { return lead_ms_; }       // Current lead, after any adaptation

private:
    static constexpr unsigned int kFirstWindowFrames = 20;   // First estimate after ~0.2 s
    static constexpr unsigned int kWindowFrames = 100;       // Then refine over ~1 s windows
    static constexpr double kMaxReadGapMs = 100.0;           // Longer gap between reads: start a new window
    static constexpr double kMinPeriodMs = 2.0;              // Sanity bounds for a measured period
    static constexpr double kMaxPeriodMs = 50.0;
    static constexpr double kLeadStepMs = 0.5;               // Lead increase per missed frame
    static constexpr double kMaxLeadFraction = 0.5;          // Lead never exceeds half a period

    void update_period(unsigned int frame_id, Clock::time_point read_end)
    {
        if (!window_start_id_.has_value()) {
            window_start_id_ = frame_id;
            window_start_time_ = read_end;
            return;
        }
        const unsigned int frames = frame_id - *window_start_id_;
        const unsigned int needed = (period_ms_ > 0.0) ? kWindowFrames : kFirstWindowFrames;
        if (frames < needed) {
            return;
        }
        const double sample_ms = ms_between(window_start_time_, read_end) / frames;
        if (sample_ms > kMinPeriodMs && sample_ms < kMaxPeriodMs) {
            // Each window spans ~100 frames, so read-time noise is already divided by ~100
            period_ms_ = (period_ms_ <= 0.0) ? sample_ms : 0.5 * period_ms_ + 0.5 * sample_ms;
        }
        window_start_id_ = frame_id;
        window_start_time_ = read_end;
    }

    void forget_frames()
    {
        last_frame_id_.reset();
        window_start_id_.reset();
    }

    static double ms_between(Clock::time_point a, Clock::time_point b)
    {
        return std::chrono::duration<double, std::milli>(b - a).count();
    }
    static Clock::duration to_duration(double ms)
    {
        return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(ms));
    }

    double base_lead_ms_;
    double lead_ms_;
    double period_ms_{0.0};
    std::optional<unsigned int> last_frame_id_;
    Clock::time_point last_read_end_{};
    std::optional<unsigned int> window_start_id_;   // Frame counter at the start of the window
    Clock::time_point window_start_time_{};
};

} // namespace aimooe_ros2

#endif // AIMOOE_ROS2__READ_PACER_HPP_
