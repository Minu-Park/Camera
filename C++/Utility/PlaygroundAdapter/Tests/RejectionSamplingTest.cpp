#include "CameraSourceController.h"
#include "CameraSystem.h"
#include <pylon/PylonImage.h>
#include "DeviceRuntime/Contract/DeviceImageDiagnostics.h"
#include "PylonAssemblyRejection.h"
#include "DeviceRuntime/Contract/DeviceFrame.h"

#include <QObject>
#include <QtTest>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace {
std::mutex observationMutex;
std::vector<DeviceImageRejectionObservation> imageObservations;
std::vector<DeviceRangeRejectionObservation> rangeObservations;

struct LifetimeSentinel {
    explicit LifetimeSentinel(std::atomic<int>* ended) noexcept : ended(ended) {}
    ~LifetimeSentinel() { ended->fetch_add(1, std::memory_order_relaxed); }
    std::atomic<int>* ended;
};

bool waitUntil(const std::function<bool()>& ready, const std::chrono::milliseconds limit)
{
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!ready()) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

/**
 * @brief Runs consumer lifetime probes through external references.
 * @note After a reentrant clear or an overlapping replacement, the baseline destroys the
 *       closure while it is still executing. The helper only accesses its own external state
 *       after that point, so the probe never reads a destroyed capture.
 */
class CallbackLifetimeProbe {
public:
    enum class OldAction { ClearReentrantly, BlockUntilReleased };

    void oldConsumer()
    {
        oldCalls.fetch_add(1, std::memory_order_relaxed);
        if (oldAction == OldAction::ClearReentrantly) {
            if (controller) controller->setFrameConsumer({});
            aliveAfterReentrantClear.store(!oldSentinel.expired(), std::memory_order_release);
            return;
        }
        std::unique_lock<std::mutex> lock(mutex);
        entered = true;
        condition.notify_all();
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        if (!condition.wait_until(lock, deadline, [this] { return released; })) timedOut = true;
    }

    void newConsumer(const unsigned sourceIndex)
    {
        lastSourceIndex.store(sourceIndex, std::memory_order_relaxed);
        newCalls.fetch_add(1, std::memory_order_relaxed);
    }

    bool waitEntered(const std::chrono::milliseconds limit)
    {
        std::unique_lock<std::mutex> lock(mutex);
        return condition.wait_for(lock, limit, [this] { return entered; });
    }

    void release()
    {
        std::lock_guard<std::mutex> lock(mutex);
        released = true;
        condition.notify_all();
    }

    OldAction oldAction = OldAction::ClearReentrantly;
    CameraSourceController* controller = nullptr;
    std::weak_ptr<LifetimeSentinel> oldSentinel;
    std::atomic<int> oldLifetimeEnds{0};
    std::atomic<int> oldCalls{0};
    std::atomic<int> newCalls{0};
    std::atomic<unsigned> lastSourceIndex{0U};
    std::atomic<bool> aliveAfterReentrantClear{false};
    std::mutex mutex;
    std::condition_variable condition;
    bool entered = false;
    bool released = false;
    bool timedOut = false;
};

void collectImage(const DeviceImageRejectionObservation& observation) noexcept
{
    try {
        std::lock_guard<std::mutex> lock(observationMutex);
        imageObservations.push_back(observation);
    } catch (...) {
    }
}

void collectRange(const DeviceRangeRejectionObservation& observation) noexcept
{
    try {
        std::lock_guard<std::mutex> lock(observationMutex);
        rangeObservations.push_back(observation);
    } catch (...) {
    }
}

PylonImageRejection truncatedImage()
{
    PylonImageRejection evidence;
    evidence.reason = PylonImageRejection::Reason::TruncatedBytes;
    evidence.conversion = PylonImageRejection::Conversion::Copy;
    evidence.width = 64U;
    evidence.height = 48U;
    evidence.frameSequence = 412U;
    evidence.pixelFormat = 0x01100007ULL;
    evidence.reportedStride = 128U;
    evidence.effectiveStride = 128U;
    evidence.minimumRowBytes = 128U;
    evidence.readableBytes = 1000U;
    evidence.requiredBytes = 6144U;
    return evidence;
}
} // namespace

class ScriptedSource final : public GraphicsFrameContextSource
{
public:
    GraphicsFrameError error = GraphicsFrameError::None;
    int calls = 0;
    GraphicsResult<GraphicsFrameContext> beginFrame(std::size_t) noexcept override {
        ++calls;
        if (error != GraphicsFrameError::None) return error;
        return GraphicsFrameContext::local();
    }
};

class CameraRejectionSamplingTest : public QObject
{
    Q_OBJECT
private slots:
    void init() {
        std::lock_guard<std::mutex> lock(observationMutex);
        imageObservations.clear();
        rangeObservations.clear();
    }

    void readinessAndOldRunFencing() {
        CameraSystem system([](Pylon::DeviceInfoList_t&) {});
        Camera camera(&system);
        CameraSourceController controller(&camera, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, &collectImage, nullptr);
        auto source = std::make_shared<ScriptedSource>();
        controller.setFrameContextSource(source);
        int published = 0;
        controller.setFrameConsumer([&](DeviceFrame&&, unsigned) { ++published; });
        controller.beginRejectionRun(false);
        QVERIFY(!camera._grabCallbacks.empty());
        auto oldCallback = camera._grabCallbacks.begin()->second;
        auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
        source->error = GraphicsFrameError::NoReadyCredit;
        oldCallback(image, 1U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 1);
        QCOMPARE(controller._droppedFrames.load(), std::uint64_t{1});
        QCOMPARE(published, 0);
        source->error = GraphicsFrameError::ClassRefused;
        oldCallback(image, 2U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 2);
        QCOMPARE(controller._refusedFrames.load(), std::uint64_t{1});
        QCOMPARE(controller._droppedFrames.load(), std::uint64_t{2});
        {
            std::lock_guard<std::mutex> lock(observationMutex);
            QVERIFY(!imageObservations.empty());
            QCOMPARE(imageObservations.back().reason, DeviceImageRejection::StorageRefused);
        }
        // A refusal drops that frame only: the next frame tries again and is counted.
        oldCallback(image, 3U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 3);
        QCOMPARE(controller._refusedFrames.load(), std::uint64_t{2});
        QCOMPARE(controller._droppedFrames.load(), std::uint64_t{3});
        QCOMPARE(published, 0);
        source->error = GraphicsFrameError::None;
        oldCallback(image, 4U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 4);
        QCOMPARE(published, 1);
        controller.cancelFrameRun();
        controller.beginRejectionRun(false);
        oldCallback(image, 5U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 4);
        QCOMPARE(published, 1);
        QVERIFY(!camera._grabCallbacks.empty());
        auto newCallback = camera._grabCallbacks.begin()->second;
        newCallback(image, 6U, CameraCaptureFacts{});
        QCOMPARE(source->calls, 5);
        QCOMPARE(published, 2);
    }

    void deliversSameGrabChunkFactsAndPreservesFrameSeq() {
        CameraSystem system([](Pylon::DeviceInfoList_t&) {});
        Camera camera(&system);
        CameraSourceController controller(&camera, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, nullptr, nullptr);
        auto source = std::make_shared<ScriptedSource>();
        controller.setFrameContextSource(source);
        struct Delivered {
            DeviceFrameMetadata metadata;
            DeviceFrameFieldDictionary dictionary;
            std::uint64_t frameSeq = 0;
            std::uint64_t payloadSeq = 0;
            unsigned sourceIndex = 1U;
            bool valid = false;
        };
        std::vector<Delivered> delivered;
        controller.setFrameConsumer([&delivered](DeviceFrame&& frame, unsigned sourceIndex) {
            Delivered item;
            item.metadata = std::move(frame.metadata);
            item.dictionary = std::move(frame.frameFieldDictionary);
            item.frameSeq = frame.frameSeq;
            item.sourceIndex = sourceIndex;
            item.valid = frame.payload.isValid() && frame.payload.hasImage();
            if (frame.payload.hasImage())
                item.payloadSeq = frame.payload.images().front().payload.frameSequence;
            delivered.push_back(std::move(item));
        });
        controller.beginRejectionRun(false);
        QVERIFY(!camera._grabCallbacks.empty());
        const auto grab = camera._grabCallbacks.begin()->second;
        auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);

        CameraCaptureFacts zeroFacts;
        zeroFacts.frameId = 0U;
        zeroFacts.timestampTicks = 0U;
        grab(image, 55U, zeroFacts);
        grab(image, 56U, CameraCaptureFacts{});
        CameraCaptureFacts maximumFacts;
        maximumFacts.frameId = (std::numeric_limits<std::uint64_t>::max)();
        maximumFacts.timestampTicks = (std::numeric_limits<std::uint64_t>::max)();
        grab(image, 57U, maximumFacts);

        QCOMPARE(delivered.size(), std::size_t{3});
        for (std::size_t index = 0; index < delivered.size(); ++index) {
            QCOMPARE(delivered[index].sourceIndex, 0U);
            QCOMPARE(delivered[index].frameSeq, static_cast<std::uint64_t>(index));
            QCOMPARE(delivered[index].payloadSeq, std::uint64_t{55U + index});
            QVERIFY(delivered[index].valid);
            QVERIFY(delivered[index].dictionary.same(standardDeviceFrameFieldDictionary()));
        }
        DeviceFrameMetadataReader zeroReader;
        QVERIFY(!delivered[0].metadata.empty());
        QVERIFY(DeviceFrameMetadataReader::open(
            delivered[0].metadata, delivered[0].dictionary, &zeroReader));
        QCOMPARE(zeroReader.fieldCount(), std::size_t{2});
        std::uint64_t value = 7U;
        QVERIFY(zeroReader.readUInt64(deviceFrameFieldCaptureFrameId, &value));
        QCOMPARE(value, std::uint64_t{0});
        value = 7U;
        QVERIFY(zeroReader.readUInt64(deviceFrameFieldCaptureTimestampTicks, &value));
        QCOMPARE(value, std::uint64_t{0});

        DeviceFrameMetadataReader emptyReader;
        QVERIFY(delivered[1].metadata.empty());
        QVERIFY(DeviceFrameMetadataReader::open(
            delivered[1].metadata, delivered[1].dictionary, &emptyReader));
        QCOMPARE(emptyReader.fieldCount(), std::size_t{0});

        DeviceFrameMetadataReader maximumReader;
        QVERIFY(DeviceFrameMetadataReader::open(
            delivered[2].metadata, delivered[2].dictionary, &maximumReader));
        value = 0U;
        QVERIFY(maximumReader.readUInt64(deviceFrameFieldCaptureFrameId, &value));
        QCOMPARE(value, (std::numeric_limits<std::uint64_t>::max)());
        value = 0U;
        QVERIFY(maximumReader.readUInt64(deviceFrameFieldCaptureTimestampTicks, &value));
        QCOMPARE(value, (std::numeric_limits<std::uint64_t>::max)());
    }

    void frameConsumerClearRetainsEnteredInvocation() {
        CallbackLifetimeProbe probe;
        CameraSystem system([](Pylon::DeviceInfoList_t&) {});
        Camera camera(&system);
        CameraSourceController controller(&camera, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, nullptr, nullptr);
        auto source = std::make_shared<ScriptedSource>();
        controller.setFrameContextSource(source);
        probe.oldAction = CallbackLifetimeProbe::OldAction::ClearReentrantly;
        probe.controller = &controller;
        auto sentinel = std::make_shared<LifetimeSentinel>(&probe.oldLifetimeEnds);
        probe.oldSentinel = sentinel;
        controller.setFrameConsumer([&probe, sentinel](DeviceFrame&&, unsigned) {
            (void)sentinel;
            probe.oldConsumer();
        });
        sentinel.reset();
        QVERIFY(!probe.oldSentinel.expired());

        controller.beginRejectionRun(false);
        QVERIFY(!camera._grabCallbacks.empty());
        const auto grab = camera._grabCallbacks.begin()->second;
        auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
        grab(image, 1U, CameraCaptureFacts{});
        QCOMPARE(probe.oldCalls.load(), 1);
        QVERIFY2(probe.aliveAfterReentrantClear.load(),
            "A reentrant clear destroyed the entered consumer's captures before it returned.");
        QVERIFY(probe.oldSentinel.expired());
        QCOMPARE(probe.oldLifetimeEnds.load(), 1);

        // The cleared slot delivers nothing until a replacement is installed.
        grab(image, 2U, CameraCaptureFacts{});
        QCOMPARE(probe.oldCalls.load(), 1);
        controller.setFrameConsumer([&probe](DeviceFrame&&, unsigned sourceIndex) {
            probe.newConsumer(sourceIndex);
        });
        grab(image, 3U, CameraCaptureFacts{});
        QCOMPARE(probe.oldCalls.load(), 1);
        QCOMPARE(probe.newCalls.load(), 1);
        QCOMPARE(probe.lastSourceIndex.load(), 0U);

        // The previous run's callback stays fenced after the next run begins.
        controller.cancelFrameRun();
        controller.beginRejectionRun(false);
        QVERIFY(!camera._grabCallbacks.empty());
        const auto currentGrab = camera._grabCallbacks.begin()->second;
        grab(image, 4U, CameraCaptureFacts{});
        QCOMPARE(probe.newCalls.load(), 1);
        currentGrab(image, 5U, CameraCaptureFacts{});
        QCOMPARE(probe.newCalls.load(), 2);

        // Normal stop cancellation ends delivery without destroying the consumer early.
        controller.stop();
        currentGrab(image, 6U, CameraCaptureFacts{});
        QCOMPARE(probe.newCalls.load(), 2);
        QVERIFY(!controller.isGrabbing());
    }

    void frameConsumerReplacementOverlapsInFlightInvocation() {
        CallbackLifetimeProbe probe;
        CameraSystem system([](Pylon::DeviceInfoList_t&) {});
        Camera camera(&system);
        CameraSourceController controller(&camera, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, nullptr, nullptr);
        auto source = std::make_shared<ScriptedSource>();
        controller.setFrameContextSource(source);
        probe.oldAction = CallbackLifetimeProbe::OldAction::BlockUntilReleased;
        auto sentinel = std::make_shared<LifetimeSentinel>(&probe.oldLifetimeEnds);
        probe.oldSentinel = sentinel;
        controller.setFrameConsumer([&probe, sentinel](DeviceFrame&&, unsigned) {
            (void)sentinel;
            probe.oldConsumer();
        });
        sentinel.reset();

        controller.beginRejectionRun(false);
        QVERIFY(!camera._grabCallbacks.empty());
        const auto grab = camera._grabCallbacks.begin()->second;
        std::thread inFlight([grab] {
            auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
            grab(image, 1U, CameraCaptureFacts{});
        });
        const bool entered = probe.waitEntered(std::chrono::milliseconds(5000));
        std::atomic<bool> setterDone{false};
        std::thread setter;
        bool setterReturned = false;
        bool aliveBeforeRelease = false;
        bool replacedDuringOverlap = false;
        if (entered) {
            setter = std::thread([&controller, &probe, &setterDone] {
                controller.setFrameConsumer([&probe](DeviceFrame&& frame, unsigned sourceIndex) {
                    (void)frame;
                    probe.newConsumer(sourceIndex);
                });
                setterDone.store(true, std::memory_order_release);
            });
            setterReturned = waitUntil([&setterDone] {
                return setterDone.load(std::memory_order_acquire);
            }, std::chrono::milliseconds(2000));
            aliveBeforeRelease = !probe.oldSentinel.expired();
            if (setterReturned) {
                auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
                grab(image, 2U, CameraCaptureFacts{});
                replacedDuringOverlap = probe.newCalls.load() == 1
                    && probe.oldCalls.load() == 1
                    && probe.lastSourceIndex.load() == 0U
                    && !probe.oldSentinel.expired();
            }
        }
        probe.release();
        if (setter.joinable()) setter.join();
        if (inFlight.joinable()) inFlight.join();

        QVERIFY2(entered, "The scripted grab never entered the consumer.");
        QVERIFY2(setterReturned, "setFrameConsumer waited for an in-flight callback.");
        QVERIFY2(aliveBeforeRelease,
            "Replacing the consumer destroyed the in-flight invocation's captures.");
        QVERIFY2(replacedDuringOverlap,
            "The replacement did not take effect while the old invocation was in flight.");
        QVERIFY(!probe.timedOut);
        QCOMPARE(probe.oldCalls.load(), 1);
        QCOMPARE(probe.newCalls.load(), 1);
        QVERIFY(probe.oldSentinel.expired());
        QCOMPARE(probe.oldLifetimeEnds.load(), 1);

        auto image = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
        grab(image, 3U, CameraCaptureFacts{});
        QCOMPARE(probe.newCalls.load(), 2);
        QCOMPARE(probe.oldCalls.load(), 1);
    }

    void singleEmitsEveryFailure() {
        CameraSourceController controller(nullptr, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, &collectImage, &collectRange);
        controller.beginRejectionRun(true);
        const auto evidence = truncatedImage();
        for (int i = 0; i < 5; ++i) controller.reportImageRejection(evidence);
        std::lock_guard<std::mutex> lock(observationMutex);
        QCOMPARE(imageObservations.size(), std::size_t{5});
        const auto& first = imageObservations.front();
        QCOMPARE(first.reason, DeviceImageRejection::TruncatedBytes);
        QCOMPARE(first.conversion, DeviceImageConversion::Copy);
        QCOMPARE(first.frameSequence, std::uint64_t{412});
        QCOMPARE(first.width, std::uint32_t{64});
        QCOMPARE(first.height, std::uint32_t{48});
        QCOMPARE(first.pixelFormat, std::uint64_t{0x01100007});
        QCOMPARE(first.requiredBytes, std::uint64_t{6144});
        QCOMPARE(first.directInput, false);
    }

    void liveSamplesFirstAndEveryHundredthPerReason() {
        CameraSourceController controller(nullptr, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, &collectImage, nullptr);
        controller.beginRejectionRun(false);
        const auto evidence = truncatedImage();
        for (int i = 0; i < 250; ++i) controller.reportImageRejection(evidence);
        {
            std::lock_guard<std::mutex> lock(observationMutex);
            QCOMPARE(imageObservations.size(), std::size_t{3});
        }
        auto other = evidence;
        other.reason = PylonImageRejection::Reason::StorageRefused;
        controller.reportImageRejection(other);
        {
            std::lock_guard<std::mutex> lock(observationMutex);
            QCOMPARE(imageObservations.size(), std::size_t{4});
            QCOMPARE(imageObservations.back().reason, DeviceImageRejection::StorageRefused);
        }
        controller.beginRejectionRun(false);
        controller.reportImageRejection(evidence);
        std::lock_guard<std::mutex> lock(observationMutex);
        QCOMPARE(imageObservations.size(), std::size_t{5});
        QCOMPARE(imageObservations.back().reason, DeviceImageRejection::TruncatedBytes);
    }

    void countsEveryMultipartAnomaly() {
        CameraSourceController controller(nullptr, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, nullptr, &collectRange);
        controller.beginRejectionRun(true);
        PylonRangeRejection first;
        first.reason = PylonRangeRejection::Reason::TruncatedData;
        first.affectedPart = 1U;
        PylonRangeRejection second;
        second.reason = PylonRangeRejection::Reason::InvalidDimensions;
        second.affectedPart = 2U;
        controller.reportRangeRejection(first);
        controller.reportRangeRejection(second);
        QCOMPARE(controller._rangeRejectionCounts[static_cast<std::size_t>(DeviceRangeRejection::TruncatedData)].load(), std::uint64_t{1});
        QCOMPARE(controller._rangeRejectionCounts[static_cast<std::size_t>(DeviceRangeRejection::InvalidDimensions)].load(), std::uint64_t{1});
        std::lock_guard<std::mutex> lock(observationMutex);
        QCOMPARE(rangeObservations.size(), std::size_t{2});
        QCOMPARE(rangeObservations[0].affectedPart, std::uint32_t{1});
        QCOMPARE(rangeObservations[1].affectedPart, std::uint32_t{2});
    }

    void mapsRangeEvidenceAndRetention() {
        CameraSourceController controller(nullptr, nullptr, nullptr, nullptr,
            CameraSourceController::InitialTargetsPolicy::Cached, nullptr, &collectRange);
        controller.beginRejectionRun(true);
        PylonRangeRejection evidence;
        evidence.reason = PylonRangeRejection::Reason::StorageRefused;
        evidence.partCount = 3U;
        evidence.affectedPart = 2U;
        evidence.width = 320U;
        evidence.height = 240U;
        evidence.frameSequence = 77U;
        evidence.pixelFormat = 0x012000bdULL;
        evidence.requestedStorageBytes = 4096U;
        controller.reportRangeRejection(evidence);
        evidence.reason = PylonRangeRejection::Reason::InvalidLayout;
        evidence.frameRetained = true;
        evidence.imageRetained = true;
        controller.reportRangeRejection(evidence);

        std::lock_guard<std::mutex> lock(observationMutex);
        QCOMPARE(rangeObservations.size(), std::size_t{2});
        const auto& refused = rangeObservations.front();
        QCOMPARE(refused.reason, DeviceRangeRejection::StorageRefused);
        QCOMPARE(refused.frameSequence, std::uint64_t{77});
        QCOMPARE(refused.partCount, std::uint32_t{3});
        QCOMPARE(refused.affectedPart, std::uint32_t{2});
        QCOMPARE(refused.requestedStorageBytes, std::uint64_t{4096});
        QCOMPARE(refused.frameRetained, false);
        const auto& retained = rangeObservations.back();
        QCOMPARE(retained.reason, DeviceRangeRejection::InvalidLayout);
        QCOMPARE(retained.frameRetained, true);
        QCOMPARE(retained.imageRetained, true);
        QCOMPARE(retained.rangeRetained, false);
    }
};

QTEST_GUILESS_MAIN(CameraRejectionSamplingTest)
#include "RejectionSamplingTest.moc"
