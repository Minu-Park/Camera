#ifndef CAMERA_GRAB_DIAGNOSTICS_H
#define CAMERA_GRAB_DIAGNOSTICS_H

#include <cstddef>

namespace CameraGrabDiagnostics {

/**
 * @brief Selects the first and periodic grab failure for diagnostic logging.
 * @param failureCount One-based failure count for the current grab run.
 * @return `true` for the first failure and every 100th failure thereafter.
 * @note This bounds repeated-failure logging to one message per 100 results
 *       after the first, while retaining an immediate diagnostic.
 */
inline constexpr bool shouldReportFailure(const std::size_t failureCount) noexcept
{
    return failureCount == 1U || (failureCount > 1U && failureCount % 100U == 0U);
}

/** Worker-local accounting of received results. A timeout is not a failed
 * frame. A Single target consumes the first returned result, even if that
 * result cannot be delivered to a consumer. */
class RunProgress
{
public:
    explicit RunProgress(const std::size_t target) noexcept : target_(target) {}

    bool deliveredFrame() noexcept { ++delivered_; return targetReached(); }
    bool failedFrame() noexcept { incompleteFrame(); return target_ != 0U; }
    /** Counts a failed result whose image is delivered nevertheless; deliveredFrame() follows. */
    void incompleteFrame() noexcept { ++failed_; ++diagnosticEvents_; }
    void noResult() noexcept { ++diagnosticEvents_; }

    [[nodiscard]] std::size_t delivered() const noexcept { return delivered_; }
    [[nodiscard]] std::size_t failed() const noexcept { return failed_; }
    [[nodiscard]] std::size_t diagnosticEvents() const noexcept { return diagnosticEvents_; }
    [[nodiscard]] bool targetReached() const noexcept
    {
        return target_ != 0U && delivered_ >= target_;
    }

private:
    std::size_t target_;
    std::size_t delivered_ = 0;
    std::size_t failed_ = 0;
    std::size_t diagnosticEvents_ = 0;
};

/** Both callbacks for a single grab run execute on the grab worker.
 * A successful Single failure notification is terminal for that source;
 * the generic run-finished notification must not overwrite it. Live frame
 * failures remain non-terminal. Explicit stop/close suppresses notifications. */
class RunNotifications
{
public:
    explicit RunNotifications(const bool single) noexcept : single_(single) {}

    template<typename Notify>
    void frameFailure(const bool cancelled, Notify&& notify)
    {
        if (cancelled || terminal_) return;
        notify();
        if (single_) terminal_ = true;
    }

    template<typename Notify>
    void finished(const bool cancelled, const std::size_t delivered, Notify&& notify)
    {
        if (cancelled || terminal_) return;
        terminal_ = true;
        if (!(single_ && delivered != 0U)) notify();
    }

private:
    bool single_;
    bool terminal_ = false;
};

} // namespace CameraGrabDiagnostics

#endif // CAMERA_GRAB_DIAGNOSTICS_H
