#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

#define PROS_ERR INT32_MAX
#define PROS_ERR_F (std::numeric_limits<double>::infinity())
#define TIMEOUT_MAX UINT32_MAX

namespace sim {
using Clock = std::chrono::steady_clock;
inline const auto started = Clock::now();
inline std::atomic<bool> disabled{false}, autonomous{true}, validSensors{true};
inline std::atomic<unsigned> liveTasks{0}, rangeStamp{1}, rangeReads{0};
inline std::atomic<int> rangeMm{508};
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double wheelMetersPerRpm = pi * 0.06985 * 0.6 / 60;
inline constexpr double trackingDiameter = 0.06985;
inline constexpr double track = 0.3302;

struct Plant {
    std::mutex mutex;
    Clock::time_point updated = Clock::now();
    std::array<double, 22> rpm{};
    std::array<int, 22> voltage{};
    double distance = 0, yaw = 0, yawRate = 0;
    bool hold = false;
    unsigned failedPort = 0;

    void integrate() {
        const auto now = Clock::now();
        const double dt = std::chrono::duration<double>(now - updated).count();
        updated = now;
        const double left = rpm[1] * wheelMetersPerRpm;
        const double right = -rpm[2] * wheelMetersPerRpm; // right motor is wired in reverse
        yawRate = hold ? 0 : (right - left) / track;
        distance += hold ? 0 : dt * (left + right) / 2;
        yaw += dt * yawRate;
    }
};

inline Plant plant;
inline void reset() {
    std::lock_guard guard(plant.mutex);
    plant.updated = Clock::now();
    plant.rpm = {};
    plant.voltage = {};
    plant.distance = plant.yaw = plant.yawRate = 0;
    plant.hold = false;
    plant.failedPort = 0;
    disabled = false;
    autonomous = true;
    validSensors = true;
}
inline std::array<int, 2> output() {
    std::lock_guard guard(plant.mutex);
    return {plant.voltage[1], plant.voltage[2]};
}
} // namespace sim

namespace pros {
inline std::uint32_t millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(sim::Clock::now() - sim::started).count();
}
inline void delay(std::uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

class Task {
public:
    template<class Function>
    Task(Function fn, const char*) : thread_([fn = std::move(fn)] {
        ++sim::liveTasks;
        fn();
        --sim::liveTasks;
    }) {}
    void join() { thread_.join(); }
    static void delay_until(std::uint32_t* tick, std::uint32_t period) {
        *tick += period;
        const auto remaining = static_cast<std::int32_t>(*tick - millis());
        if (remaining > 0) delay(remaining);
    }
private:
    std::thread thread_;
};

class Mutex {
public:
    bool take(std::uint32_t) { mutex_.lock(); return true; }
    bool give() { mutex_.unlock(); return true; }
private:
    std::mutex mutex_;
};

namespace competition {
inline bool is_disabled() { return sim::disabled; }
inline bool is_autonomous() { return sim::autonomous; }
}

enum motor_brake_mode_e_t { E_MOTOR_BRAKE_COAST, E_MOTOR_BRAKE_BRAKE, E_MOTOR_BRAKE_HOLD };
class Motor {
public:
    explicit Motor(std::int8_t port) : port_(port) {}
    double get_actual_velocity() const {
        std::lock_guard guard(sim::plant.mutex);
        if (sim::plant.failedPort == index()) return PROS_ERR_F;
        return sim::plant.rpm[index()] * sign();
    }
    std::int32_t move_voltage(int voltage) const { return write(voltage / 20.0, voltage); }
    std::int32_t move_velocity(int velocity) const { return write(velocity, velocity * 20); }
    std::int32_t brake() const { return write(0, 0); }
    std::int32_t set_brake_mode(motor_brake_mode_e_t) const { return 1; }
private:
    std::int8_t port_;
    unsigned index() const { return std::abs(port_); }
    int sign() const { return port_ < 0 ? -1 : 1; }
    std::int32_t write(double rpm, int volts) const {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.integrate();
        if (sim::plant.failedPort == index()) return PROS_ERR;
        sim::plant.rpm[index()] = rpm * sign();
        sim::plant.voltage[index()] = volts * sign();
        return 1;
    }
};

class MotorGroup {
public:
    MotorGroup(std::initializer_list<std::int8_t> ports) : ports_(ports) {}
    std::int8_t size() const { return ports_.size(); }
    std::int8_t get_port(std::uint8_t index) const { return ports_.at(index); }
    std::vector<double> get_actual_velocity_all() const {
        std::vector<double> velocities;
        for (auto port : ports_) velocities.push_back(Motor(port).get_actual_velocity());
        return velocities;
    }
private:
    std::vector<std::int8_t> ports_;
};

class Imu {
public:
    explicit Imu(std::uint8_t) {}
    int reset(bool) {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.integrate();
        offset_ = sim::plant.yaw;
        return sim::validSensors ? 1 : PROS_ERR;
    }
    bool is_calibrating() const { return false; }
    double get_rotation() const {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.integrate();
        return sim::validSensors ? -(sim::plant.yaw - offset_) * 180 / sim::pi : PROS_ERR_F;
    }
    struct Gyro { double z; };
    Gyro get_gyro_rate() const {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.integrate();
        return {sim::validSensors ? -sim::plant.yawRate * 180 / sim::pi : PROS_ERR_F};
    }
private:
    double offset_ = 0;
};

class Rotation {
public:
    explicit Rotation(std::uint8_t port) : port_(port) {}
    std::uint8_t get_port() const { return port_; }
    std::int32_t get_position() const {
        std::lock_guard guard(sim::plant.mutex);
        sim::plant.integrate();
        if (!sim::validSensors) return PROS_ERR;
        return std::lround(sim::plant.distance * 36000 / (sim::pi * sim::trackingDiameter));
    }
private:
    std::uint8_t port_;
};

class Distance {
public:
    explicit Distance(std::uint8_t port) : port_(port) {}
    std::uint8_t get_port() const { return port_; }
    int get() const { ++sim::rangeReads; return sim::rangeMm; }
    int get_confidence() const { return 63; }
private:
    std::uint8_t port_;
};

} // namespace pros
