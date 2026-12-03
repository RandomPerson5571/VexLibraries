#pragma once
#include "guanlog/telemetry.hpp"
#include "pros/rtos.hpp"
#include <atomic>

namespace guanlog {
// Own this for longer than all producer tasks and the single service task.
// SD and serial I/O happen ONLY in service(), never in publish().
template <std::size_t Channels = 32, std::size_t Capacity = 512>
class Telemetry {
    Buffer<Channels, Capacity> buffer_;
    pros::Mutex mutex_;
    std::atomic<std::uint32_t> busy_{0};
    std::FILE* sd_ = nullptr;
    std::uint32_t last_stream_ = 0, last_flush_ = 0;
    bool io_error_ = false;
    static bool write(std::FILE* file, const Sample& s) {
        char line[128];
        const int n = encode(s, line, sizeof(line));
        return n > 0 && static_cast<std::size_t>(n) < sizeof(line) &&
            std::fwrite(line, 1, n, file) == static_cast<std::size_t>(n);
    }
public:
    Telemetry() = default;
    Telemetry(const Telemetry&) = delete;
    Telemetry& operator=(const Telemetry&) = delete;
    ~Telemetry() { closeLog(); }
    bool publish(const char* name, double value, bool live = true) {
        if (!mutex_.take(0)) { ++busy_; return false; }
        const bool ok = buffer_.publish(name, value, pros::millis(), live);
        mutex_.give();
        return ok;
    }
    // Call log lifecycle methods only from the service task or before it starts.
    // Append preserves earlier runs; use a new filename per boot for replay.
    bool openLog(const char* path) {
        closeLog(); sd_ = std::fopen(path, "a"); io_error_ = !sd_; return sd_ != nullptr;
    }
    void closeLog() {
        if (sd_) { if (std::fclose(sd_) != 0) io_error_ = true; sd_ = nullptr; }
    }
    bool ioError() const { return io_error_; } // service task only
    std::uint32_t busyDrops() const { return busy_.load(); }
    std::uint32_t queueDrops() {
        if (!mutex_.take(5)) return UINT32_MAX; // unavailable, not a valid count
        const auto n = buffer_.dropped(); mutex_.give(); return n;
    }
    // Call every ~10 ms from ONE caller-owned background task. Bound draining
    // so continuously active producers cannot starve the stream/flush work.
    void service(std::uint32_t stream_period_ms = 100) {
        Sample sample;
        for (std::size_t i = 0; i < Capacity; ++i) {
            if (!mutex_.take(5)) break;
            const bool present = buffer_.pop(sample); mutex_.give();
            if (!present) break;
            if (sd_ && !write(sd_, sample)) io_error_ = true;
        }
        const auto now = pros::millis();
        if (stream_period_ms && static_cast<std::uint32_t>(now - last_stream_) >= stream_period_ms) {
            std::array<Sample, Channels> samples;
            if (mutex_.take(5)) {
                const auto n = buffer_.snapshot(samples); mutex_.give();
                for (std::size_t i = 0; i < n; ++i) if (!write(stdout, samples[i])) io_error_ = true;
                if (n && std::fflush(stdout) != 0) io_error_ = true;
                last_stream_ = now;
            }
        }
        if (sd_ && static_cast<std::uint32_t>(now - last_flush_) >= 1000) {
            if (std::fflush(sd_) != 0) io_error_ = true;
            last_flush_ = now;
        }
    }
};
} // namespace guanlog
