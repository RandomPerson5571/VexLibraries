#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace guanlog {
struct Sample {
    std::uint32_t time_ms = 0, sequence = 0;
    char name[48]{};
    double value = 0;
};
inline bool validName(const char* name) {
    if (!name || !*name) return false;
    unsigned n = 0;
    for (; *name; ++name) {
        if (++n >= 48 || !((*name >= 'a' && *name <= 'z') ||
            (*name >= 'A' && *name <= 'Z') || (*name >= '0' && *name <= '9') ||
            *name == '.' || *name == '_' || *name == '-')) return false;
    }
    return true;
}
inline int encode(const Sample& s, char* out, std::size_t capacity) {
    return std::snprintf(out, capacity, "GT1,%lu,%lu,%s,%.17g\n",
        static_cast<unsigned long>(s.time_ms), static_cast<unsigned long>(s.sequence), s.name, s.value);
}
// Portable storage. External synchronization is required; see pros.hpp.
template <std::size_t Channels = 32, std::size_t Capacity = 512>
class Buffer {
    static_assert(Channels > 0 && Capacity > 0, "Capacity must be positive");
    struct Channel { Sample latest; bool live = true, dirty = false; };
    std::array<Channel, Channels> channels_{};
    std::array<Sample, Capacity> queue_{};
    std::size_t count_ = 0, head_ = 0, size_ = 0;
    std::uint32_t sequence_ = 0, dropped_ = 0;
public:
    bool publish(const char* name, double value, std::uint32_t now, bool live = true) {
        if (!validName(name) || !std::isfinite(value)) return false;
        std::size_t i = 0;
        for (; i < count_; ++i) if (std::strcmp(channels_[i].latest.name, name) == 0) break;
        if (i == count_) {
            if (count_ == Channels) return false;
            ++count_;
            std::strcpy(channels_[i].latest.name, name);
        }
        auto& channel = channels_[i];
        channel.latest.time_ms = now;
        channel.latest.sequence = sequence_++;
        channel.latest.value = value;
        channel.live = live;
        channel.dirty = true;
        if (size_ == Capacity) { head_ = (head_ + 1) % Capacity; --size_; ++dropped_; }
        queue_[(head_ + size_++) % Capacity] = channel.latest;
        return true;
    }
    bool pop(Sample& out) {
        if (!size_) return false;
        out = queue_[head_]; head_ = (head_ + 1) % Capacity; --size_; return true;
    }
    std::size_t snapshot(std::array<Sample, Channels>& out) {
        std::size_t n = 0;
        for (auto& c : channels_) if (c.dirty && c.live) { out[n++] = c.latest; c.dirty = false; }
        return n;
    }
    std::uint32_t dropped() const { return dropped_; }
};
} // namespace guanlog
