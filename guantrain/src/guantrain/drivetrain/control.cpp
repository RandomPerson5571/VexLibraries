#include "internal.hpp"

#include <cmath>

namespace guantrain {
using detail::Lock;
using motion::FollowResult;
using motion::FollowStatus;
namespace {
constexpr std::uint32_t pollMs = 5;

bool isTrajectory(GuanTrain::Owner owner) {
    return owner == GuanTrain::Owner::Ramsete || owner == GuanTrain::Owner::LtvLqr;
}
} // namespace

void GuanTrain::stopLocked(bool clearQueue) {
    // Revoke output before applying the stop. A worker finishing this ticket
    // cannot stop or write motors once a newer owner has the drivetrain.
    ++generation_;
    if (active_ && isTrajectory(owner_)) {
        trajectoryResult_.status = FollowStatus::Cancelled;
        if (config_.publishTelemetry)
            config_.publishTelemetry("trajectory.status", static_cast<int>(FollowStatus::Cancelled), pros::millis());
    }
    if (clearQueue) {
        for (const auto& ticket : queue_) {
            ticket->result.status = FollowStatus::Cancelled;
            ticket->done.store(true);
            if (isTrajectory(ticket->owner)) trajectoryResult_ = ticket->result;
        }
        queue_.clear();
    }
    motors_.stop();
    owner_ = Owner::Idle;
}

void GuanTrain::cancelMotion() {
    Lock lock(controlMutex_);
    if (active_ && (owner_ == Owner::Motion || isTrajectory(owner_))) {
        stopLocked(false);
    } else if (!queue_.empty()) {
        const auto& ticket = queue_.front();
        ticket->result.status = FollowStatus::Cancelled;
        ticket->done.store(true);
        if (isTrajectory(ticket->owner)) trajectoryResult_ = ticket->result;
        queue_.pop_front();
    }
}

void GuanTrain::cancelAllMotions() {
    Lock lock(controlMutex_);
    stopLocked();
}

GuanTrain::Owner GuanTrain::owner() {
    Lock lock(controlMutex_);
    return owner_;
}

FollowResult GuanTrain::submit(Motion run, Owner owner, bool async) {
    auto ticket = std::make_shared<MotionTicket>();
    ticket->run = std::move(run);
    ticket->owner = owner;
    {
        Lock lock(controlMutex_);
        if (shutdown_.load()) return {FollowStatus::Cancelled};
        if (!motionTask_ || !localizationReady()) {
            if (isTrajectory(owner)) trajectoryResult_ = {FollowStatus::InvalidPose};
            return {FollowStatus::InvalidPose};
        }
        if (isTrajectory(owner) || owner_ == Owner::Driver || owner_ == Owner::WheelVelocity) stopLocked();
        queue_.push_back(ticket);
        if (isTrajectory(owner)) trajectoryResult_ = {FollowStatus::Running};
    }
    if (async) return {FollowStatus::Running};
    while (!ticket->done.load()) pros::delay(pollMs);
    return ticket->result;
}

void GuanTrain::motionLoop() {
    while (!shutdown_.load()) {
        std::shared_ptr<MotionTicket> ticket;
        std::uint32_t token = 0;
        {
            Lock lock(controlMutex_);
            if (!queue_.empty()) {
                active_ = ticket = queue_.front();
                queue_.pop_front();
                token = ++generation_;
                owner_ = ticket->owner;
            }
        }
        if (!ticket) {
            pros::delay(pollMs);
            continue;
        }
        FollowResult result;
        try {
            result = ticket->run(token);
        } catch (...) {
            // Release synchronous waiters and apply generation-aware cleanup
            // if a controller, path generator, or callback throws.
            result.status = FollowStatus::InvalidInput;
        }
        {
            Lock lock(controlMutex_);
            if (token == generation_) {
                if (!motors_.stop()) result.status = FollowStatus::OutputFailed;
                owner_ = Owner::Idle;
                if (isTrajectory(ticket->owner)) {
                    trajectoryResult_ = result;
                    if (config_.publishTelemetry)
                        config_.publishTelemetry("trajectory.status", static_cast<int>(result.status), pros::millis());
                }
            } else {
                result.status = FollowStatus::Cancelled;
            }
            ticket->result = result;
            ticket->done.store(true);
            active_.reset();
        }
    }
}

bool GuanTrain::ownsMotion(std::uint32_t token) {
    Lock lock(controlMutex_);
    return token == generation_;
}

FollowStatus GuanTrain::writeMotionVoltage(std::uint32_t token, double left, double right, double progress) {
    Lock lock(controlMutex_);
    if (token != generation_) return FollowStatus::Cancelled;
    active_->progressIn = progress;
    return motors_.writeVoltage(left, right) ? FollowStatus::Running : FollowStatus::OutputFailed;
}

bool GuanTrain::isInMotion() {
    Lock lock(controlMutex_);
    return active_ || !queue_.empty();
}

void GuanTrain::waitUntilDone() {
    while (isInMotion()) pros::delay(pollMs);
}

void GuanTrain::waitUntil(double distance) {
    if (!std::isfinite(distance) || distance <= 0) return;
    std::shared_ptr<MotionTicket> ticket;
    {
        Lock lock(controlMutex_);
        ticket = active_ ? active_ : queue_.empty() ? nullptr : queue_.front();
    }
    while (ticket && !ticket->done.load()) {
        {
            Lock lock(controlMutex_);
            if (ticket->progressIn >= distance) return;
        }
        pros::delay(pollMs);
    }
}

bool GuanTrain::waitUntilWithin(Pose target, double distance) {
    if (!std::isfinite(target.x) || !std::isfinite(target.y) ||
        !std::isfinite(distance) || distance < 0) return false;
    while (true) {
        const auto pose = getPose();
        if (!pose) return false;
        if (std::hypot(target.x - pose->x, target.y - pose->y) <= distance) return true;
        if (!isInMotion()) return false;
        pros::delay(pollMs);
    }
}

FollowResult GuanTrain::trajectoryResult() {
    Lock lock(controlMutex_);
    return trajectoryResult_;
}
} // namespace guantrain
