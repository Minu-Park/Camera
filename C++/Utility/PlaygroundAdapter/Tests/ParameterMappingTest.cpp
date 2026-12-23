#ifdef NDEBUG
#undef NDEBUG
#endif
#include "CameraParameters.h"
#include "CameraSystem.h"

#include <pylon/PylonIncludes.h>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

namespace {

/// CTest reports this result as skipped (SKIP_RETURN_CODE), never as passed.
constexpr int kSkipped = 77;

[[nodiscard]] bool isSafeWriteName(const std::string& name)
{
    static const std::set<std::string> allowed{
        "Width", "Height", "OffsetX", "OffsetY", "ExposureTime", "ExposureTimeRaw",
        "Gain", "BlackLevel", "AcquisitionFrameRate"};
    return allowed.count(name) > 0;
}

} // namespace

int main()
{
    CameraSystem system;
    Pylon::DeviceInfoList_t devices;
    Pylon::DeviceInfoList_t filter;
    Pylon::CDeviceInfo emulator;
    emulator.SetDeviceClass("BaslerCamEmu");
    filter.push_back(emulator);
    Pylon::CTlFactory::GetInstance().EnumerateDevices(devices, filter);
    if (devices.empty()) {
        std::printf("Camera parameter mapping test skipped: no pylon camera emulator found.\n");
        return kSkipped;
    }

    Camera camera(&system);
    std::string error;
    if (!camera.open(devices.front(), &error)) {
        std::fprintf(stderr, "The pylon camera emulator did not open: %s\n", error.c_str());
        return 1;
    }

    std::size_t described = 0;
    bool sawTextEditor = false;
    bool sawSelector = false;
    bool sawShared = false;
    bool sawHidden = false;
    std::string writableName;
    playground::ParameterValue writableOriginal;
    playground::ParameterValue writableChanged;
    bool haveWritable = false;

    const bool accessed = camera.accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
        GenApi::NodeList_t nodes;
        map.GetNodes(nodes);
        std::set<std::string> names;
        for (auto* node : nodes) names.insert(node->GetName().c_str());
        for (auto* node : nodes) {
            if (!CameraParameters::supported(node)) continue;
            const auto description = CameraParameters::describe(node);
            assert(description.has_value());
            assert(!description->parameter.name.empty());
            assert(description->parameter.group.size() <= CameraParameters::detail::categoryDepthLimit);
            for (const auto& segment : description->parameter.group) {
                assert(!segment.empty());
                assert(segment.size() <= CameraParameters::detail::categorySegmentLimit);
            }
            using playground::ParameterEditor;
            using playground::ParameterLevel;
            assert(description->parameter.level == ParameterLevel::Basic
                || description->parameter.level == ParameterLevel::Advanced
                || description->parameter.level == ParameterLevel::Expert
                || description->parameter.level == ParameterLevel::Hidden);
            if (description->parameter.level == ParameterLevel::Hidden) sawHidden = true;
            if (description->parameter.editor == ParameterEditor::Text) sawTextEditor = true;
            if (description->parameter.shared) sawShared = true;
            for (const auto& selector : description->parameter.selectors) {
                assert(names.count(selector) > 0);
                sawSelector = true;
            }
            ++described;

            if (haveWritable || !isSafeWriteName(description->parameter.name)) continue;
            if (!GenApi::IsAvailable(node) || !GenApi::IsWritable(node) || !GenApi::IsReadable(node)) continue;
            if (!description->parameter.selectors.empty()) continue;
            try {
                auto value = CameraParameters::readValue(node);
                if (!value) continue;
                if (const auto* integer = std::get_if<std::int64_t>(&*value)) {
                    auto number = GenApi::CIntegerPtr(node);
                    const auto step = number->GetInc();
                    if (step <= 0 || *integer > number->GetMax() - step) continue;
                    writableName = description->parameter.name;
                    writableOriginal = *value;
                    writableChanged = *integer + step;
                    haveWritable = true;
                } else if (const auto* real = std::get_if<double>(&*value)) {
                    auto number = GenApi::CFloatPtr(node);
                    if (!(*real < number->GetMax())) continue;
                    writableName = description->parameter.name;
                    writableOriginal = *value;
                    writableChanged = number->GetMax();
                    haveWritable = true;
                }
            } catch (...) {
                // An unreadable candidate is skipped; the write below proves the chosen one.
            }
        }
        if (haveWritable) {
            auto* node = map.GetNode(writableName.c_str());
            assert(node != nullptr);
            CameraParameters::writeValue(node, writableChanged);
            const auto written = CameraParameters::readValue(node);
            assert(written.has_value());
            if (const auto* expected = std::get_if<double>(&writableChanged)) {
                const auto* actual = std::get_if<double>(&*written);
                assert(actual != nullptr && std::fabs(*actual - *expected) <=
                    std::fabs(*expected) * 1e-9 + 1e-12);
            } else {
                assert(*written == writableChanged);
            }
            CameraParameters::writeValue(node, writableOriginal);
            const auto restored = CameraParameters::readValue(node);
            assert(restored.has_value() && *restored == writableOriginal);
        }
    });
    assert(accessed);
    camera.close();

    std::printf("Camera parameter mapping: %zu features described, textEditor=%d selector=%d shared=%d hidden=%d writableRoundtrip=%d (%s)\n",
                described, sawTextEditor ? 1 : 0, sawSelector ? 1 : 0, sawShared ? 1 : 0,
                sawHidden ? 1 : 0, haveWritable ? 1 : 0, writableName.c_str());
    assert(described > 100U);
    assert(haveWritable);
    return 0;
}
