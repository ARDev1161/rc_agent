#pragma once
// Transport-independent, fail-closed v2 velocity admission gate.
// The gRPC handler must authenticate the session and grant/revoke the lease;
// constructing this gate does not enable remote motion.
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <mutex>
#include "rc_api_v2.pb.h"

namespace rc::api::v2 {
class VelocityGate {
public:
    using Clock = std::chrono::steady_clock;
    bool grant(const std::string& session, const std::string& lease, Clock::time_point now, std::chrono::milliseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        revokeLocked();
        if (session.empty() || lease.empty() || pending_stop_ ||
            duration.count() <= 0 || duration > std::chrono::seconds(60)) return false;
        session_ = session;
        lease_ = lease;
        lease_started_ = now;
        lease_deadline_ = now + duration;
        active_ = true;
        return true;
    }
    // Sliding renewal of the *current* lease while the operator keeps the deadman held and
    // valid commands keep flowing. Same session/lease identity only; never revives a revoked,
    // expired or stop-pending lease, and the 60 s cap per extension still applies.
    bool renew(const std::string& session, const std::string& lease, Clock::time_point now,
               std::chrono::milliseconds duration) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!active_ || pending_stop_ || session.empty() || session != session_ || lease != lease_ ||
            now < lease_started_ || now >= lease_deadline_ ||
            duration.count() <= 0 || duration > std::chrono::seconds(60)) return false;
        lease_deadline_ = std::max(lease_deadline_, now + duration);
        return true;
    }
    void revoke() {
        std::lock_guard<std::mutex> lock(mutex_);
        revokeLocked();
    }
    bool admit(const Velocity& cmd, const std::string& session,
               const std::string& lease, bool deadman, Clock::time_point now) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_stop_ || !active_ || !deadman || session != session_ || lease != lease_ ||
            now < lease_started_ || now >= lease_deadline_ ||
            (has_sequence_ && now < last_accepted_) ||
            (has_sequence_ && now >= deadline_) ||
            cmd.valid_for_ms() == 0 || cmd.valid_for_ms() > 1000 ||
            (has_sequence_ && cmd.sequence() <= last_sequence_) ||
            cmd.frame_id().empty()) {
            revokeLocked(); // never retain a stale motion lease after an invalid command
            return false;
        }
        const auto finite = [](const Vector3& v) {
            return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
        };
        if (!finite(cmd.linear()) || !finite(cmd.angular())) {
            revokeLocked();
            return false;
        }
        deadline_ = std::min(lease_deadline_, now + std::chrono::milliseconds(cmd.valid_for_ms()));
        last_accepted_ = now;
        last_sequence_ = cmd.sequence();
        has_sequence_ = true;
        return true;
    }
    bool expired(Clock::time_point now) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return !active_ || !has_sequence_ || now >= deadline_ || now >= lease_deadline_;
    }
    // Called by the eventual ROS watchdog on a monotonic timer. Returns true
    // exactly once when an admitted motion command has timed out; the caller
    // MUST publish a zero Twist and revoke its authenticated transport lease.
    // No ROS publisher is owned by this transport-independent primitive.
    // Two-phase watchdog API: keep the stop latched until the ROS publisher
    // has actually accepted the zero-velocity publish operation. A failed
    // publish must never silently unlock a new lease.
    bool stopPending(Clock::time_point now) {
        std::lock_guard<std::mutex> lock(mutex_);
        // A monotonic clock regression is unsafe even without a new command.
        if (active_ && has_sequence_ && (now < last_accepted_ || now >= deadline_ || now >= lease_deadline_)) revokeLocked();
        return pending_stop_;
    }
    void acknowledgeStopPublished() {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_stop_ = false;
    }

private:
    // Caller holds mutex_. Never nest public locking methods.
    void revokeLocked() {
        if (active_ && has_sequence_) pending_stop_ = true;
        active_ = false;
        session_.clear();
        lease_.clear();
        has_sequence_ = false;
        last_accepted_ = Clock::time_point{};
        last_sequence_ = 0;
        deadline_ = Clock::time_point{};
        lease_deadline_ = Clock::time_point{};
    }
    mutable std::mutex mutex_;
    std::string session_, lease_;
    Clock::time_point lease_started_{}, lease_deadline_{}, deadline_{}, last_accepted_{};
    std::uint64_t last_sequence_ = 0;
    bool active_ = false, has_sequence_ = false, pending_stop_ = false;
};
} // namespace rc::api::v2
