#include "CameraGrabDiagnostics.h"

#include <cassert>
#include <string>
#include <stdexcept>
#include <vector>

int main()
{
    assert(!CameraGrabDiagnostics::shouldReportFailure(0U));
    assert(CameraGrabDiagnostics::shouldReportFailure(1U));
    assert(!CameraGrabDiagnostics::shouldReportFailure(2U));
    assert(!CameraGrabDiagnostics::shouldReportFailure(99U));
    assert(CameraGrabDiagnostics::shouldReportFailure(100U));
    assert(!CameraGrabDiagnostics::shouldReportFailure(101U));
    assert(CameraGrabDiagnostics::shouldReportFailure(200U));
    using CameraGrabDiagnostics::RunProgress;
    using CameraGrabDiagnostics::RunNotifications;

    // Returned Single failure consumes the one attempt and must not count as
    // a delivered frame. A timeout delivers no result and never counts.
    RunProgress single(1U);
    single.noResult();
    assert(single.failed() == 0U && single.delivered() == 0U && !single.targetReached());
    assert(single.failedFrame());
    assert(single.failed() == 1U && single.delivered() == 0U && !single.targetReached());
    assert(single.diagnosticEvents() == 2U);

    // A normal Single success still completes through its delivered source.
    RunProgress goodSingle(1U);
    assert(goodSingle.deliveredFrame() && goodSingle.targetReached());
    assert(goodSingle.delivered() == 1U && goodSingle.failed() == 0U);

    // An incomplete image counts as failed, and as the one delivered frame of a Single.
    RunProgress incompleteSingle(1U);
    incompleteSingle.incompleteFrame();
    assert(incompleteSingle.failed() == 1U && incompleteSingle.diagnosticEvents() == 1U);
    assert(incompleteSingle.deliveredFrame() && incompleteSingle.delivered() == 1U);

    RunProgress live(0U);
    assert(!live.failedFrame());
    live.noResult();
    assert(!live.deliveredFrame());
    assert(!live.failedFrame());
    assert(!live.targetReached() && live.delivered() == 1U && live.failed() == 2U
           && live.diagnosticEvents() == 3U);

    // The worker's frame failure precedes generic completion. A Single error
    // must retain its actual reason; Live reports every failed frame.
    const std::string detail = "Incomplete grab result errorCode=1 description=Incomplete";
    const std::string container = "GetDataContainer failed: no container";
    std::vector<std::string> messages;
    RunNotifications failedSingle(true);
    failedSingle.frameFailure(false, [&] { messages.push_back(detail); });
    failedSingle.finished(false, single.delivered(), [&] { messages.push_back("generic completion"); });
    failedSingle.finished(false, 0U, [&] { messages.push_back("duplicate completion"); });
    assert((messages == std::vector<std::string>{detail}));

    messages.clear();
    RunNotifications successfulSingle(true);
    successfulSingle.finished(false, goodSingle.delivered(), [&] { messages.push_back("generic completion"); });
    assert(messages.empty());
    successfulSingle.finished(false, 0U, [&] { messages.push_back("duplicate completion"); });
    assert(messages.empty());

    // A notification callback that cannot report does not consume the Single
    // terminal reason; the ordinary finished fallback may still report it.
    RunNotifications throwingSingle(true);
    try {
        throwingSingle.frameFailure(false, [] { throw std::runtime_error("notification callback failed"); });
        assert(false);
    } catch (const std::runtime_error&) {}
    throwingSingle.finished(false, 0U, [&] { messages.push_back(detail); });
    throwingSingle.finished(false, 0U, [&] { messages.push_back("duplicate completion"); });
    assert((messages == std::vector<std::string>{detail}));
    messages.clear();

    RunNotifications liveNotifications(false);
    liveNotifications.frameFailure(false, [&] { messages.push_back(detail); });
    liveNotifications.frameFailure(false, [&] { messages.push_back(container); });
    liveNotifications.finished(false, live.delivered(), [&] { messages.push_back("capture ended"); });
    assert((messages == std::vector<std::string>{detail, container, "capture ended"}));

    // Stop/close and prior-run state cannot produce a second notification.
    messages.clear();
    RunNotifications cancelledSingle(true);
    cancelledSingle.frameFailure(true, [&] { messages.push_back(detail); });
    cancelledSingle.finished(true, 0U, [&] { messages.push_back("completion after stop"); });
    assert(messages.empty());
    RunNotifications nextSingle(true);
    nextSingle.finished(false, 0U, [&] { messages.push_back("camera stopped"); });
    assert((messages == std::vector<std::string>{"camera stopped"}));

    return 0;
}
