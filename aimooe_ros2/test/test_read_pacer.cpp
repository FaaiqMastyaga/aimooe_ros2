// Simulation tests for ReadPacer: a camera that makes a frame every 10.48 ms, an SDK read
// that asks the camera again (one round trip each) until it gets a frame newer than the
// last one it returned, and the node's tracking loop (sleep at least 1 ms between reads).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

#include "aimooe_ros2/read_pacer.hpp"

using aimooe_ros2::ReadPacer;

namespace
{

constexpr double kFramePeriodMs = 10.48;   // Measured period of the Aimooe camera

struct LinkModel {
    double rtt_ms;            // Round trip of one request (1-byte request, 4 KB reply)
    double jitter_ms{0.0};    // Each round trip is rtt_ms + uniform[0, jitter_ms]
    double stall_at_ms{-1.0}; // Camera answers nothing from here ...
    double stall_ms{0.0};     // ... for this long (it keeps counting frames meanwhile)
};

struct SimResult {
    double fraction_read{0.0};       // Camera frames read / frames made, after the warm-up
    double requests_per_frame{0.0};  // Round trips per frame read, after the warm-up
    double period_ms{0.0};           // Pacer's frame period at the end
};

ReadPacer::Clock::time_point at(double ms)
{
    return ReadPacer::Clock::time_point{} + std::chrono::duration_cast<ReadPacer::Clock::duration>(
        std::chrono::duration<double, std::milli>(ms));
}

double ms_of(ReadPacer::Clock::time_point t)
{
    return std::chrono::duration<double, std::milli>(t.time_since_epoch()).count();
}

SimResult simulate(const LinkModel& link, double lead_ms, double duration_ms, double warmup_ms)
{
    ReadPacer pacer(lead_ms);
    std::mt19937 rng(12345);
    std::uniform_real_distribution<double> jitter(0.0, link.jitter_ms);

    // Start the clock well away from zero so a default time_point always means "right away"
    const double t0 = 1000.0;
    auto latest_frame = [&](double t) { return static_cast<long>(std::floor((t - t0) / kFramePeriodMs)); };

    double now = t0 + 0.37;
    long last_returned = -1;
    long frames_read = 0, requests = 0;
    long first_frame = -1, last_frame = -1;

    while (now < t0 + duration_ms) {
        // --- One SDK read: ask until the camera has a frame newer than the last one returned
        double p = now;
        long frame = -1;
        int round_trips = 0;
        for (;;) {
            const double rtt = link.rtt_ms + (link.jitter_ms > 0.0 ? jitter(rng) : 0.0);
            double answer_at = p + rtt / 2.0;
            if (link.stall_at_ms >= 0.0 && answer_at >= t0 + link.stall_at_ms &&
                answer_at < t0 + link.stall_at_ms + link.stall_ms) {
                answer_at = t0 + link.stall_at_ms + link.stall_ms;   // Reply held until the stall ends
            }
            const long f = latest_frame(answer_at);
            p = answer_at + rtt / 2.0;
            round_trips++;
            if (f > last_returned) {
                frame = f;
                break;
            }
        }
        const double read_end = p;
        last_returned = frame;

        const auto next = pacer.on_read(true, static_cast<unsigned int>(frame), at(read_end));

        if (read_end >= t0 + warmup_ms) {
            if (first_frame < 0) first_frame = frame;
            last_frame = frame;
            frames_read++;
            requests += round_trips;
        }

        // --- Node loop: publish (~0.1 ms), then sleep at least 1 ms or until the pacer's time
        const double wake_min = read_end + 0.1 + 1.0;
        now = std::max(wake_min, next == ReadPacer::Clock::time_point{} ? 0.0 : ms_of(next));
    }

    SimResult r;
    const long frames_made = last_frame - first_frame + 1;
    r.fraction_read = frames_made > 0 ? static_cast<double>(frames_read) / frames_made : 0.0;
    r.requests_per_frame = frames_read > 0 ? static_cast<double>(requests) / frames_read : 0.0;
    r.period_ms = pacer.period_ms();
    return r;
}

}  // namespace

// The built-in Ethernet port and the USB link: a read takes less than the 1.5 ms lead
TEST(ReadPacer, LowLatencyLinkReadsEveryFrame)
{
    const auto r = simulate({0.6, 0.2}, 1.5, 60000.0, 5000.0);
    EXPECT_GE(r.fraction_read, 0.999);
    EXPECT_LE(r.requests_per_frame, 4.0);   // Paced: not ~11 requests per frame
    EXPECT_NEAR(r.period_ms, kFramePeriodMs, 0.05);
}

// USB-C Ethernet adapter (RTL8152): one read takes ~2.1 ms, longer than the 1.5 ms lead.
// The old pacer measured its own late reads as the frame period, ratcheted the period up
// to 2 x 10.48 ms and then read only every other frame (47.6 Hz) for good.
TEST(ReadPacer, SlowLinkReadsEveryFrame)
{
    const auto r = simulate({2.0, 0.3}, 1.5, 60000.0, 10000.0);
    EXPECT_GE(r.fraction_read, 0.99);
    EXPECT_LE(r.requests_per_frame, 4.0);
    EXPECT_NEAR(r.period_ms, kFramePeriodMs, 0.05);
}

// Read time that varies a lot from read to read
TEST(ReadPacer, JitteryLinkReadsEveryFrame)
{
    const auto r = simulate({0.5, 2.5}, 1.5, 60000.0, 10000.0);
    EXPECT_GE(r.fraction_read, 0.99);
    EXPECT_LE(r.requests_per_frame, 5.0);
    EXPECT_NEAR(r.period_ms, kFramePeriodMs, 0.1);
}

// A 1.4 s camera stall (seen with two TCP clients) must not leave the pacer on a wrong period
TEST(ReadPacer, RecoversAfterCameraStall)
{
    LinkModel link{2.0, 0.3};
    link.stall_at_ms = 20000.0;
    link.stall_ms = 1400.0;
    const auto r = simulate(link, 1.5, 60000.0, 30000.0);
    EXPECT_GE(r.fraction_read, 0.99);
    EXPECT_NEAR(r.period_ms, kFramePeriodMs, 0.05);
}

// After a skipped read the pacer must not lose the period it learned
TEST(ReadPacer, DuplicateFrameMeansReadAgainNow)
{
    ReadPacer pacer(1.5);
    pacer.on_read(true, 10, at(1000.0));
    pacer.on_read(true, 11, at(1010.48));
    EXPECT_EQ(pacer.on_read(true, 11, at(1012.0)), ReadPacer::Clock::time_point{});
}

TEST(ReadPacer, NoFrameMeansReadAgainNow)
{
    ReadPacer pacer(1.5);
    EXPECT_EQ(pacer.on_read(false, 0, at(1000.0)), ReadPacer::Clock::time_point{});
}
