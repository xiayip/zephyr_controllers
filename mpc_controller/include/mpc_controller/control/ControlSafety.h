// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <Eigen/Core>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <type_traits>
#include <vector>

namespace zephyr::mpc {

struct PolicyIssue {
    const char* reason{nullptr};
    long knot{-1};
};

/** Validate a newly received policy before indexing or interpolating it. */
template<class Times, class States, class Inputs>
PolicyIssue checkPolicy(const Times& times, const States& states, const Inputs& inputs,
                        Eigen::Index state_dim, Eigen::Index input_dim) {
    if (times.size() < 2) return {"too few time knots"};
    if (states.size() != times.size()) return {"state and time counts differ"};
    if (inputs.size() != times.size()) return {"input and time counts differ"};
    if (state_dim <= 0 || input_dim <= 0) return {"invalid expected dimension"};
    for (size_t i = 0; i < times.size(); ++i) {
        const auto knot = static_cast<long>(i);
        if (!std::isfinite(times[i])) return {"nonfinite knot time", knot};
        if (i && times[i] < times[i - 1]) return {"decreasing knot time", knot};
        if (states[i].size() != state_dim) return {"wrong state dimension", knot};
        if (inputs[i].size() != input_dim) return {"wrong input dimension", knot};
        if (!states[i].allFinite()) return {"nonfinite state", knot};
        if (!inputs[i].allFinite()) return {"nonfinite input", knot};
    }
    if (!(times.back() > times.front())) return {"empty time span"};
    return {};
}

template<class Times, class States, class Inputs>
bool validPolicy(const Times& times, const States& states, const Inputs& inputs,
                 Eigen::Index state_dim, Eigen::Index input_dim) {
    return !checkPolicy(times, states, inputs, state_dim, input_dim).reason;
}

/** Both ROS time and monotonic receipt age must be valid; never extrapolate. */
inline const char* policyTimingError(double now, double sample, double begin, double end,
                                     double wall_age, double max_age) {
    if (!std::isfinite(now) || !std::isfinite(sample) || !std::isfinite(begin) ||
        !std::isfinite(end) || !std::isfinite(wall_age) || !std::isfinite(max_age))
        return "nonfinite policy timing";
    if (max_age <= 0 || end <= begin) return "invalid policy time window or age limit";
    if (now < begin) return "policy starts in the future";
    if (sample < now) return "sample precedes control time";
    if (sample > end) return "sample exceeds policy horizon";
    if (wall_age < 0) return "negative monotonic receipt age";
    if (wall_age > max_age) return "last policy receipt is stale";
    if (now - begin > max_age) return "policy start is stale";
    return nullptr;
}

inline bool usablePolicy(double now, double sample, double begin, double end,
                         double wall_age, double max_age) {
    return !policyTimingError(now, sample, begin, end, wall_age, max_age);
}

/** Gather only named arm DoFs, never the leading mobile-base generalized forces. */
inline bool selectJointTorques(const Eigen::VectorXd& full, const std::vector<int>& indices,
                              Eigen::VectorXd& arm) {
    if (!full.allFinite() || arm.size() != static_cast<Eigen::Index>(indices.size())) return false;
    for (int index : indices) if (index < 0 || index >= full.size()) return false;
    for (size_t i = 0; i < indices.size(); ++i) arm(i) = full(indices[i]);
    return true;
}

/** Fixed-size RT -> non-RT mailbox. A busy consumer never makes the RT writer wait.
 * T must be a bounded value without owning dynamically allocated storage.
 */
template<class T> class TryWriteMailbox {
public:
    static_assert(std::is_trivially_copyable_v<T>);
    bool tryWrite(const T& value) {
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock()) return false;
        value_ = value;
        return true;
    }
    T read() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return value_;
    }
private:
    mutable std::mutex mutex_;
    T value_{};
};

/** Lifecycle/update are the sole writer. Old callbacks may not cross a stop
 * and reinitialization, even if waiting for TF or the non-RT reference mutex.
 */
class TargetSession {
public:
    void setAccepting(bool accept) {
        const auto current = generation_.load(std::memory_order_relaxed);
        if (static_cast<bool>(current & 1) != accept)
            generation_.store(current + 1, std::memory_order_release);
    }
    uint64_t token() const {
        const auto current = generation_.load(std::memory_order_acquire);
        return current & 1 ? current : 0;
    }
    bool accepts(uint64_t token) const {
        return token != 0 && token == generation_.load(std::memory_order_acquire);
    }
private:
    std::atomic<uint64_t> generation_{0};
};

enum class CollisionStatus { Pending, Safe, Collision, Invalid, Stale, FeedbackUnavailable };

/** One atomic word keeps status and observation timestamp coherent. Timestamps
 * are monotonic microseconds, not completion times: rechecking an old observation
 * must never refresh the watchdog. The worker is joined before reset().
 */
class CollisionWatchdog {
public:
    void reset() { result_.store(0, std::memory_order_release); }
    void record(bool valid, bool collision, int64_t observation_us) {
        const uint64_t status = !valid ? 3 : collision ? 2 : 1;
        result_.store((static_cast<uint64_t>(observation_us) << 2) | status,
                      std::memory_order_release);
    }
    CollisionStatus status(int64_t now_us, int64_t started_us, int64_t timeout_us,
                           bool feedback_ready = true) const {
        const auto value = result_.load(std::memory_order_acquire);
        const auto code = value & 3;
        if (code == 3) return CollisionStatus::Invalid;
        if (code == 2) return CollisionStatus::Collision;
        const bool starting = now_us >= started_us && now_us - started_us <= timeout_us;
        if (!feedback_ready) return starting ? CollisionStatus::Pending : CollisionStatus::FeedbackUnavailable;
        if (!value) return starting ? CollisionStatus::Pending : CollisionStatus::Stale;
        const auto observed = static_cast<int64_t>(value >> 2);
        if (now_us < observed || now_us - observed > timeout_us) return CollisionStatus::Stale;
        return CollisionStatus::Safe;
    }
private:
    static_assert(std::atomic<uint64_t>::is_always_lock_free);
    std::atomic<uint64_t> result_{0};
};
} // namespace zephyr::mpc
