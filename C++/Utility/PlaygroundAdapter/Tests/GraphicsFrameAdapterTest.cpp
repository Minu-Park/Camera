#ifdef NDEBUG
#undef NDEBUG
#endif
#include "PylonGraphicsFrameAdapter.h"
#include "PylonSourceComponent.h"
#include "FixedBufferFactory.h"

using GraphicsAllocation = graphics_frame_detail::GraphicsAllocation;
using GraphicsAllocationOrigin = graphics_frame_detail::GraphicsAllocationOrigin;
using GraphicsAllocationRef = graphics_frame_detail::GraphicsAllocationRef;
using GraphicsAllocationSlice = graphics_frame_detail::GraphicsAllocationSlice;
using GraphicsAllocationState = graphics_frame_detail::GraphicsAllocationState;
using GraphicsFrameContentPool = graphics_frame_detail::GraphicsFrameContentPool;
using GraphicsFrameContext = graphics_frame_detail::GraphicsFrameContext;
using GraphicsFrameAllocator = graphics_frame_detail::GraphicsFrameAllocator;

#include <pylon/PylonBase.h>
#include <pylon/PylonDataContainer.h>
#include <pylon/PylonImage.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace {

/** The registers of a stand-in for a camera, which can refuse the read of any of them. */
class RegisterPort final : public GenApi::IPort
{
public:
    static constexpr std::int64_t frequency = 0;
    static constexpr std::int64_t scale = 8;
    static constexpr std::int64_t baseline = 16;
    static constexpr std::int64_t focalLength = 24;
    static constexpr std::int64_t principalPointU = 32;
    static constexpr std::int64_t principalPointV = 40;
    static constexpr std::int64_t offset = 48;

    std::vector<std::int64_t> refused;
    std::optional<std::array<double, 3>> axisMarkers;

    GenApi::EAccessMode GetAccessMode() const override { return GenApi::RW; }

    void Read(void* buffer, std::int64_t address, std::int64_t length) override
    {
        if (std::find(refused.begin(), refused.end(), address) != refused.end())
            throw RUNTIME_EXCEPTION("The camera refused to tell the value.");
        assert(length == 8);
        const std::int64_t ticks = 125000000;
        const double value = axisMarkers && address >= offset && address <= offset + 16
            ? (*axisMarkers)[static_cast<std::size_t>((address - offset) / 8)] : address == scale ? 0.0625 : address == baseline ? 0.08
            : address == focalLength ? 1200.0 : address == principalPointV ? 480.0 : 0.0;
        if (address == frequency) std::memcpy(buffer, &ticks, sizeof(ticks));
        else std::memcpy(buffer, &value, sizeof(value));
    }

    void Write(const void*, std::int64_t, std::int64_t) override {}
};

constexpr const char* captureSettingsXml = R"(<?xml version="1.0" encoding="utf-8"?>
<RegisterDescription ModelName="StandIn" VendorName="Test" StandardNameSpace="None"
    SchemaMajorVersion="1" SchemaMinorVersion="1" SchemaSubMinorVersion="0"
    MajorVersion="1" MinorVersion="0" SubMinorVersion="0"
    ProductGuid="0A2C9D6F-3E1B-4B1C-9B58-6B3B0C2D5E10" VersionGuid="0A2C9D6F-3E1B-4B1C-9B58-6B3B0C2D5E11"
    xmlns="http://www.genicam.org/GenApi/Version_1_1"
    xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
    xsi:schemaLocation="http://www.genicam.org/GenApi/Version_1_1 http://www.genicam.org/GenApi/GenApiSchema_Version_1_1.xsd">
  <IntReg Name="GevTimestampTickFrequency"><Address>0</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Sign>Signed</Sign><Endianess>LittleEndian</Endianess></IntReg>
  <FloatReg Name="Scan3dCoordinateScale"><Address>8</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>
  <FloatReg Name="Scan3dBaseline"><Address>16</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>
  <FloatReg Name="Scan3dFocalLength"><Address>24</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>
  <FloatReg Name="Scan3dPrincipalPointU"><Address>32</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>
  <FloatReg Name="Scan3dPrincipalPointV"><Address>40</Address><Length>8</Length><AccessMode>RO</AccessMode>
    <pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>
  <Port Name="Device"/>
</RegisterDescription>)";

std::atomic<bool> gCountNew{false};
std::atomic<std::size_t> gNewCount{0};

void* allocUnaligned(const std::size_t size) noexcept
{
    if (gCountNew.load(std::memory_order_relaxed))
    {
        gNewCount.fetch_add(1U, std::memory_order_relaxed);

    }
    return std::malloc(size == 0U ? 1U : size);
}

void* allocAligned(const std::size_t size, const std::align_val_t alignment) noexcept
{
    if (gCountNew.load(std::memory_order_relaxed))
    {
        gNewCount.fetch_add(1U, std::memory_order_relaxed);
    }
    const std::size_t alignVal = static_cast<std::size_t>(alignment);
#ifdef _WIN32
    return _aligned_malloc(size == 0U ? 1U : size, alignVal < sizeof(void*) ? sizeof(void*) : alignVal);
#else
    const std::size_t effectiveAlign = alignVal < sizeof(void*) ? sizeof(void*) : alignVal;
    const std::size_t requested = size == 0U ? 1U : size;
    const std::size_t padded = ((requested + effectiveAlign - 1U) / effectiveAlign) * effectiveAlign;
    void* ptr = nullptr;
    if (posix_memalign(&ptr, effectiveAlign, padded) != 0) return nullptr;
    return ptr;
#endif
}

void freeAligned(void* ptr) noexcept
{
#ifdef _WIN32
    _aligned_free(ptr);
#else
    std::free(ptr);
#endif
}

} // namespace

void* operator new(const std::size_t size)
{
    if (void* ptr = allocUnaligned(size)) return ptr;
    throw std::bad_alloc();
}

void* operator new[](const std::size_t size) { return ::operator new(size); }
void* operator new(const std::size_t size, const std::nothrow_t&) noexcept { return allocUnaligned(size); }
void* operator new[](const std::size_t size, const std::nothrow_t&) noexcept { return allocUnaligned(size); }
void* operator new(const std::size_t size, const std::align_val_t alignment)
{
    if (void* ptr = allocAligned(size, alignment)) return ptr;
    throw std::bad_alloc();
}
void* operator new[](const std::size_t size, const std::align_val_t alignment) { return ::operator new(size, alignment); }
void* operator new(const std::size_t size, const std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return allocAligned(size, alignment);
}
void* operator new[](const std::size_t size, const std::align_val_t alignment, const std::nothrow_t&) noexcept
{
    return allocAligned(size, alignment);
}
void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete[](void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, const std::nothrow_t&) noexcept { std::free(ptr); }
void operator delete[](void* ptr, const std::nothrow_t&) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept { freeAligned(ptr); }
void operator delete[](void* ptr, std::align_val_t) noexcept { freeAligned(ptr); }
void operator delete(void* ptr, std::size_t, std::align_val_t) noexcept { freeAligned(ptr); }
void operator delete[](void* ptr, std::size_t, std::align_val_t) noexcept { freeAligned(ptr); }
void operator delete(void* ptr, std::align_val_t, const std::nothrow_t&) noexcept { freeAligned(ptr); }
void operator delete[](void* ptr, std::align_val_t, const std::nothrow_t&) noexcept { freeAligned(ptr); }

class TestAllocation final : public GraphicsAllocation
{
public:
    TestAllocation(std::shared_ptr<std::uint8_t> data, std::size_t bytes)
        : GraphicsAllocation(reinterpret_cast<std::byte*>(data.get()), bytes,
                             GraphicsAllocationOrigin::Managed, 0U, GraphicsAllocationState::Writable),
          _data(std::move(data)) {}
private:
    void destroy() noexcept override { delete this; }
    std::shared_ptr<std::uint8_t> _data;
};

class TestStorageProvider final : public GraphicsFrameAllocator
{
public:
    explicit TestStorageProvider(std::function<std::shared_ptr<std::uint8_t>(std::size_t)> acquire)
        : _acquire(std::move(acquire)) {}
    GraphicsResult<GraphicsAllocationSlice> allocate(std::size_t bytes, std::size_t alignment) noexcept override
    {
        auto data = _acquire(bytes);
        if (!data || reinterpret_cast<std::uintptr_t>(data.get()) % alignment != 0U)
            return GraphicsFrameError::Allocation;
        auto* allocation = new (std::nothrow) TestAllocation(std::move(data), bytes);
        if (!allocation) return GraphicsFrameError::Allocation;
        return GraphicsAllocationSlice{GraphicsAllocationRef::adoptNew(allocation), 0U, bytes};
    }
private:
    std::function<std::shared_ptr<std::uint8_t>(std::size_t)> _acquire;
};

static GraphicsFrameContext testContext(
    std::function<std::shared_ptr<std::uint8_t>(std::size_t)> acquire)
{
    return GraphicsFrameContext(std::make_shared<TestStorageProvider>(std::move(acquire)));
}

// Isolate producer and content work from the Local test allocator's backing allocation.
class UncountedLocalBacking final : public GraphicsFrameAllocator
{
public:
    GraphicsResult<GraphicsAllocationSlice> allocate(std::size_t bytes, std::size_t alignment) noexcept override {
        const bool counting = gCountNew.exchange(false, std::memory_order_acq_rel);
        auto result = GraphicsFrameContext::local().allocate(bytes, alignment);
        gCountNew.store(counting, std::memory_order_release);
        return result;
    }
};

class TrackedContextSource final : public GraphicsFrameContextSource
{
public:
    explicit TrackedContextSource(GraphicsFrameContext context) : context(std::move(context)) {}
    GraphicsResult<GraphicsFrameContext> beginFrame(std::size_t bytes) noexcept override
    {
        ++calls;
        requestedBytes = bytes;
        if (error != GraphicsFrameError::NoError) return error;
        return context;
    }
    std::shared_ptr<GraphicsFrameContentPool> contentPool() const noexcept override
    {
        return context.contentPool();
    }
    GraphicsFrameContext context;
    GraphicsFrameError error = GraphicsFrameError::NoError;
    std::size_t calls = 0;
    std::size_t requestedBytes = 0;
};

class BudgetAllocator final : public GraphicsFrameAllocator
{
public:
    std::size_t limit = 0U, used = 0U, reserves = 0U;
    GraphicsResult<GraphicsAllocationSlice> allocate(std::size_t bytes, std::size_t alignment) noexcept override {
        std::size_t next = used;
        if (!graphics_frame_detail::appendGraphicsAligned(next, bytes, alignment) || next > limit) return GraphicsFrameError::Capacity;
        auto result = GraphicsFrameContext::local().allocate(bytes, alignment);
        if (result) { used = next; ++reserves; }
        return result;
    }
};

class BudgetSource final : public GraphicsFrameContextSource
{
public:
    std::shared_ptr<BudgetAllocator> allocator = std::make_shared<BudgetAllocator>();
    std::size_t calls = 0U, requested = 0U, shortage = 0U;
    GraphicsResult<GraphicsFrameContext> beginFrame(std::size_t bytes) noexcept override {
        ++calls; requested = bytes; allocator->used = 0U; allocator->reserves = 0U;
        allocator->limit = bytes > shortage ? bytes - shortage : 0U;
        return GraphicsFrameContext(allocator);
    }
};

class FixedTestSource final : public GraphicsFrameContextSource
{
public:
    explicit FixedTestSource(std::size_t cap) : m_storage(cap, 0x00U), m_alloc(std::make_shared<Alloc>(m_storage.data(), cap)) {}
    std::uint8_t* data() noexcept { return m_storage.data(); }
    std::size_t size() const noexcept { return m_storage.size(); }
private:
    class Ref final : public graphics_frame_detail::GraphicsAllocation
    {
    public:
        Ref(std::byte* p, std::size_t n) noexcept
            : GraphicsAllocation(p, n, graphics_frame_detail::GraphicsAllocationOrigin::Managed, 0U,
                                 graphics_frame_detail::GraphicsAllocationState::Writable) {}
        void destroy() noexcept override { delete this; }
    };
    class Alloc final : public graphics_frame_detail::GraphicsFrameAllocator
    {
    public:
        Alloc(std::uint8_t* p, std::size_t n) noexcept : m_p(p), m_n(n) {}
        GraphicsResult<graphics_frame_detail::GraphicsAllocationSlice> allocate(std::size_t b, std::size_t) noexcept override
        {
            if (b > m_n) return GraphicsFrameError::Capacity;
            return graphics_frame_detail::GraphicsAllocationSlice{
                graphics_frame_detail::GraphicsAllocationRef::adoptNew(new Ref(reinterpret_cast<std::byte*>(m_p), m_n)), 0U, b};
        }
        std::uint8_t* m_p;
        std::size_t m_n;
    };
    GraphicsResult<graphics_frame_detail::GraphicsFrameContext> beginFrame(std::size_t b) noexcept override
    {
        return b <= m_storage.size()
            ? GraphicsResult<graphics_frame_detail::GraphicsFrameContext>(graphics_frame_detail::GraphicsFrameContext(m_alloc, m_pool))
            : GraphicsResult<graphics_frame_detail::GraphicsFrameContext>(GraphicsFrameError::Capacity);
    }
    std::shared_ptr<graphics_frame_detail::GraphicsFrameContentPool> contentPool() const noexcept override { return m_pool; }
    std::size_t fixedBufferBytes() const noexcept override { return m_storage.size(); }
    std::vector<std::uint8_t> m_storage;
    std::shared_ptr<Alloc> m_alloc;
    std::shared_ptr<graphics_frame_detail::GraphicsFrameContentPool> m_pool = graphics_frame_detail::GraphicsFrameContentPool::create(4U);
};

// ---------------------------------------------------------------------------
// Frame inspection helpers

static void require(const bool condition, const char* const message)
{
    if (!condition)
    {
        std::fprintf(stderr, "Check failed: %s\n", message);
        std::abort();
    }
}

[[nodiscard]] static GraphicsFrame publishValid(GraphicsFrameBuilder& builder)
{
    auto published = builder.publish();
    if (!published)
    {
        std::fprintf(stderr, "Frame publish failed: %s\n", published.reason().c_str());
        std::abort();
    }
    return std::move(published).value();
}

[[nodiscard]] static const GraphicsSampleComponentResource& sourceById(
    const GraphicsFrame& frame, const std::string_view id)
{
    for (const auto& source : frame.sourceComponents())
        if (source.descriptor.id == id) return source;
    std::fprintf(stderr, "Source component not found: %.*s\n", int(id.size()), id.data());
    std::abort();
}

[[nodiscard]] static const GraphicsImageResource& imageById(
    const GraphicsFrame& frame, const std::string_view id)
{
    for (const auto& image : frame.images())
        if (image.descriptor.id == id) return image;
    std::fprintf(stderr, "Image not found: %.*s\n", int(id.size()), id.data());
    std::abort();
}

[[nodiscard]] static const GraphicsRangeResource& firstRange(const GraphicsFrame& frame)
{
    require(!frame.ranges().empty(), "frame has a range");
    return frame.ranges().front();
}

[[nodiscard]] static GraphicsChannelReader readImageRole(
    const GraphicsFrame& frame, const GraphicsImageResource& image, const GraphicsChannelRole role)
{
    for (const auto& reference : image.payload.channels)
    {
        if (!reference) continue;
        const auto reader = frame.read(reference);
        if (reader && reader.channel().role == role) return reader;
    }
    std::fprintf(stderr, "Image channel role not found: %d\n", int(role));
    std::abort();
}

[[nodiscard]] static double storedValue(const GraphicsChannelReader& reader, const int x, const int y)
{
    const auto value = reader.value(x, y);
    require(value.has_value(), "stored sample exists");
    return *value;
}

[[nodiscard]] static double physicalValue(const GraphicsFrame& frame, const GraphicsField& field,
                                          const int x, const int y)
{
    const auto value = frame.read(field).physical(x, y);
    require(value.has_value(), "physical sample is valid");
    return *value;
}

[[nodiscard]] static bool hasPhysical(const GraphicsFrame& frame, const GraphicsField& field,
                                      const int x, const int y)
{
    return frame.read(field).physical(x, y).has_value();
}

[[nodiscard]] static bool hasSourceAnomaly(const PylonFrameAnomalies& anomalies,
                                           const PylonRangeRejection::Reason reason,
                                           const std::uint32_t partIndex)
{
    for (std::size_t i = 0; i < anomalies.count; ++i)
        if (anomalies.entries[i].reason == reason && anomalies.entries[i].affectedPart == partIndex)
            return true;
    return false;
}

// ---------------------------------------------------------------------------
// 2D original sample tests

static void verifyBayer8FrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    constexpr unsigned side = 6U;
    constexpr std::uint8_t red = 220U, green = 64U, blue = 8U;
    using Role = GraphicsChannelRole;
    const struct {
        Pylon::EPixelType pylon;
        std::uint32_t code;
        std::array<std::uint8_t, 4> tile;
        std::array<Role, 4> colors;
    } cases[] = {
        {Pylon::PixelType_BayerGR8, 0x01080008U, {green, red, blue, green}, {Role::Green, Role::Red, Role::Blue, Role::Green}},
        {Pylon::PixelType_BayerRG8, 0x01080009U, {red, green, green, blue}, {Role::Red, Role::Green, Role::Green, Role::Blue}},
        {Pylon::PixelType_BayerGB8, 0x0108000AU, {green, blue, red, green}, {Role::Green, Role::Blue, Role::Red, Role::Green}},
        {Pylon::PixelType_BayerBG8, 0x0108000BU, {blue, green, green, red}, {Role::Blue, Role::Green, Role::Green, Role::Red}},
    };
    for (const auto& test : cases) {
        auto image = Pylon::CPylonImage::Create(test.pylon, side, side, 3U);
        std::size_t stride = 0U;
        assert(image.GetStride(stride) && stride == side + 3U);
        auto* bytes = static_cast<std::uint8_t*>(image.GetBuffer());
        std::memset(bytes, 0xee, image.GetImageSize());
        for (unsigned y = 0; y < side; ++y)
            for (unsigned x = 0; x < side; ++x)
                bytes[y * stride + x] = test.tile[(y % 2U) * 2U + x % 2U];

        TrackedContextSource storage(GraphicsFrameContext::local());
        std::optional<PylonImageRejection> diagnostic;
        GraphicsFrameError error = GraphicsFrameError::NoError;
        const auto delivered = adapter.convertGraphicsImageFrame(
            image, {}, storage, 101U, &diagnostic, &error);
        assert(delivered && delivered->hasImage() && error == GraphicsFrameError::NoError && !diagnostic);
        assert(delivered->sourceComponents().size() == 1U && delivered->images().size() == 1U);
        const auto& source = sourceById(*delivered, "source-image");
        const auto& out = imageById(*delivered, "image");
        assert(source.payload.layout.format && source.payload.layout.format->authority == GraphicsFormatAuthority::Vendor);
        assert(source.payload.layout.format->vendorAuthority == "Basler.pylon.EPixelType");
        assert(source.payload.layout.format->code == static_cast<std::uint32_t>(test.pylon));
        assert(source.payload.layout.standardLayoutFormat
            && source.payload.layout.standardLayoutFormat->authority == GraphicsFormatAuthority::Pfnc);
        assert(source.payload.layout.standardLayoutFormat->code == test.code);
        const auto layout = graphicsChannelLayout(source.payload.layout);
        assert(layout.problem == nullptr && layout.channels.size() == 1U);
        assert(layout.channels[0].role == Role::Mosaic && layout.mosaic.has_value());
        for (unsigned y = 0; y < side; ++y)
            for (unsigned x = 0; x < side; ++x)
                assert(layout.mosaic->at(x, y) == test.colors[(y % 2U) * 2U + x % 2U]);
        assert(source.payload.partBytes[0].size() == image.GetImageSize());
        assert(std::memcmp(source.payload.partBytes[0].data(), bytes, image.GetImageSize()) == 0);
        assert(source.payload.partBytes[0].data() != bytes);
        assert(out.descriptor.displayName == "Image" && out.payload.width == 6 && out.payload.height == 6);
        assert(out.payload.channels[0].componentId == "source-image" && out.payload.channels[0].channel == 0U);
        assert(out.descriptor.derivedFromSources.empty());
        const auto reader = readImageRole(*delivered, out, Role::Mosaic);
        for (unsigned y = 0; y < side; ++y)
            for (unsigned x = 0; x < side; ++x)
                assert(storedValue(reader, int(x), int(y)) == test.tile[(y % 2U) * 2U + x % 2U]);
        assert(storage.calls == 1U && storage.requestedBytes == image.GetImageSize());

        // The published frame owns its copy of the original samples.
        std::memset(bytes, 0, image.GetImageSize());
        for (unsigned y = 0; y < side; ++y)
            for (unsigned x = 0; x < side; ++x)
                assert(storedValue(reader, int(x), int(y)) == test.tile[(y % 2U) * 2U + x % 2U]);
    }
}

static void verifyDirectFixedImageDelivery()
{
    using Role = GraphicsChannelRole;
    FixedTestSource fixed(16U);
    const std::uint8_t raw[4] = {1U, 2U, 3U, 4U};
    std::memcpy(fixed.data(), raw, sizeof(raw));
    CameraStereoPartView part;
    part.valid = true; part.data = fixed.data(); part.bytes = 4U;
    part.width = 2U; part.height = 2U; part.pixelType = Pylon::PixelType_Mono8;
    part.hasStride = true; part.stride = 2U; part.paddingReported = true;
    part.orientation = Pylon::ImageOrientation_TopDown;
    GraphicsFrameBuilder builder(fixed);
    require(PylonGraphicsFrameAdapter{}.addDirectImageViewToBuilder(part, builder, {}, 11U), "direct fixed image admitted");
    const auto frame = publishValid(builder);
    assert(frame.hasImage() && frame.sourceComponents().size() == 1U);
    const auto& source = sourceById(frame, "source-image");
    assert(source.payload.partBytes[0].data() == fixed.data());
    assert(source.payload.partBytes[0].size() == sizeof(raw));
    const auto& image = imageById(frame, "image");
    assert(image.payload.channels[0].componentId == "source-image");
    const auto reader = readImageRole(frame, image, Role::Mono);
    assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 0) == 2.0);
    assert(storedValue(reader, 0, 1) == 3.0 && storedValue(reader, 1, 1) == 4.0);
    assert(std::memcmp(fixed.data(), raw, sizeof(raw)) == 0);
}

static void verifyWordAlignedBayerFrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    constexpr unsigned width = 6U, height = 4U, rowBytes = 2U * width;
    const struct { Pylon::EPixelType pylon; std::uint32_t code; unsigned bits; } cases[] = {
        {Pylon::PixelType_BayerGR10, 0x0110000CU, 10U},
        {Pylon::PixelType_BayerRG10, 0x0110000DU, 10U},
        {Pylon::PixelType_BayerGB10, 0x0110000EU, 10U},
        {Pylon::PixelType_BayerBG10, 0x0110000FU, 10U},
        {Pylon::PixelType_BayerGR12, 0x01100010U, 12U},
        {Pylon::PixelType_BayerRG12, 0x01100011U, 12U},
        {Pylon::PixelType_BayerGB12, 0x01100012U, 12U},
        {Pylon::PixelType_BayerBG12, 0x01100013U, 12U},
    };
    for (const auto& test : cases) {
        auto image = Pylon::CPylonImage::Create(test.pylon, width, height, 4U);
        std::size_t stride = 0U;
        assert(image.GetStride(stride) && stride == rowBytes + 4U);
        auto* bytes = static_cast<std::uint8_t*>(image.GetBuffer());
        std::memset(bytes, 0xee, image.GetImageSize());
        const auto wordAt = [&](unsigned x, unsigned y) {
            return static_cast<std::uint16_t>((1U << test.bits) - 1U - 83U * y - 41U * x);
        };
        for (unsigned y = 0; y < height; ++y)
            for (unsigned x = 0; x < width; ++x) {
                const auto word = wordAt(x, y);
                std::memcpy(bytes + y * stride + 2U * x, &word, sizeof(word));
            }
        TrackedContextSource storage(GraphicsFrameContext::local());
        std::optional<PylonImageRejection> diagnostic;
        const auto delivered = adapter.convertGraphicsImageFrame(image, {}, storage, 102U, &diagnostic);
        assert(delivered && delivered->hasImage() && !diagnostic);
        const auto& source = sourceById(*delivered, "source-image");
        const auto& out = imageById(*delivered, "image");
        assert(source.payload.layout.standardLayoutFormat
            && source.payload.layout.standardLayoutFormat->authority == GraphicsFormatAuthority::Pfnc
            && source.payload.layout.standardLayoutFormat->code == test.code);
        assert(source.payload.layout.parts[0].raster
            && source.payload.layout.parts[0].raster->rowStrideBits == std::uint64_t{stride} * 8U);
        assert(source.payload.partBytes[0].size() == image.GetImageSize());
        assert(std::memcmp(source.payload.partBytes[0].data(), bytes, image.GetImageSize()) == 0);
        const auto reader = readImageRole(*delivered, out, GraphicsChannelRole::Mosaic);
        assert(reader.channel().bits == test.bits);
        for (unsigned y = 0; y < height; ++y)
            for (unsigned x = 0; x < width; ++x)
                assert(storedValue(reader, int(x), int(y)) == wordAt(x, y));
        assert(storage.calls == 1U && storage.requestedBytes == image.GetImageSize());
    }
}

static void verifyPackedFrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    const struct {
        Pylon::EPixelType pylon;
        std::uint32_t code;
        const char* authority;
        unsigned bits;
        bool gigEPacked;
    } cases[] = {
        {Pylon::PixelType_Mono10p, 0x010A0046U, GraphicsFormatAuthority::Pfnc, 10U, false},
        {Pylon::PixelType_Mono12p, 0x010C0047U, GraphicsFormatAuthority::Pfnc, 12U, false},
        {Pylon::PixelType_Mono10packed, 0x010C0004U, GraphicsFormatAuthority::GigEVision, 10U, true},
        {Pylon::PixelType_Mono12packed, 0x010C0006U, GraphicsFormatAuthority::GigEVision, 12U, true},
        {Pylon::PixelType_BayerGR10p, 0x010A0056U, GraphicsFormatAuthority::Pfnc, 10U, false},
        {Pylon::PixelType_BayerRG10p, 0x010A0058U, GraphicsFormatAuthority::Pfnc, 10U, false},
        {Pylon::PixelType_BayerGB10p, 0x010A0054U, GraphicsFormatAuthority::Pfnc, 10U, false},
        {Pylon::PixelType_BayerBG10p, 0x010A0052U, GraphicsFormatAuthority::Pfnc, 10U, false},
        {Pylon::PixelType_BayerGR12p, 0x010C0057U, GraphicsFormatAuthority::Pfnc, 12U, false},
        {Pylon::PixelType_BayerRG12p, 0x010C0059U, GraphicsFormatAuthority::Pfnc, 12U, false},
        {Pylon::PixelType_BayerGB12p, 0x010C0055U, GraphicsFormatAuthority::Pfnc, 12U, false},
        {Pylon::PixelType_BayerBG12p, 0x010C0053U, GraphicsFormatAuthority::Pfnc, 12U, false},
        {Pylon::PixelType_BayerGR12Packed, 0x010C002AU, GraphicsFormatAuthority::GigEVision, 12U, true},
        {Pylon::PixelType_BayerRG12Packed, 0x010C002BU, GraphicsFormatAuthority::GigEVision, 12U, true},
        {Pylon::PixelType_BayerGB12Packed, 0x010C002CU, GraphicsFormatAuthority::GigEVision, 12U, true},
        {Pylon::PixelType_BayerBG12Packed, 0x010C002DU, GraphicsFormatAuthority::GigEVision, 12U, true},
    };
    const auto put = [](std::uint8_t* const bytes, const unsigned index, const unsigned code, const auto& test) {
        if (test.gigEPacked) {
            const unsigned low = test.bits - 8U;
            auto* const pair = bytes + index / 2U * 3U;
            pair[index % 2U * 2U] = static_cast<std::uint8_t>(code >> low);
            pair[1] = static_cast<std::uint8_t>(pair[1] | (code & ((1U << low) - 1U)) << (index % 2U * 4U));
            return;
        }
        for (unsigned bit = 0; bit < test.bits; ++bit)
            if (code >> bit & 1U) {
                const unsigned position = index * test.bits + bit;
                bytes[position / 8U] = static_cast<std::uint8_t>(bytes[position / 8U] | 1U << position % 8U);
            }
    };
    for (const auto& test : cases) {
        const unsigned storedBits = test.gigEPacked ? 12U : test.bits;
        for (const unsigned width : {8U, 7U, 1U}) {
            constexpr unsigned height = 4U;
            const auto codeAt = [&](unsigned index) { return ((1U << test.bits) - 1U) - 97U * index % 1000U; };
            auto image = Pylon::CPylonImage::Create(test.pylon, width, height);
            auto* const bytes = static_cast<std::uint8_t*>(image.GetBuffer());
            assert(image.GetImageSize() == (width * height * storedBits + 7U) / 8U);
            std::memset(bytes, 0, image.GetImageSize());
            for (unsigned index = 0; index < width * height; ++index)
                put(bytes, index, codeAt(index), test);
            TrackedContextSource storage(GraphicsFrameContext::local());
            std::optional<PylonImageRejection> diagnostic;
            const auto delivered = adapter.convertGraphicsImageFrame(image, {}, storage, 103U, &diagnostic);
            assert(delivered && delivered->hasImage() && !diagnostic);
            const auto& source = sourceById(*delivered, "source-image");
            const auto& out = imageById(*delivered, "image");
            assert(source.payload.layout.standardLayoutFormat
                && source.payload.layout.standardLayoutFormat->authority == test.authority
                && source.payload.layout.standardLayoutFormat->code == test.code);
            assert(source.payload.layout.parts[0].raster);
            const bool rowAligned = (width * storedBits) % 8U == 0U;
            assert(source.payload.layout.parts[0].raster->boundary
                == (rowAligned ? GraphicsSampleRowBoundary::LinePadded : GraphicsSampleRowBoundary::ImageContinuous));
            assert(source.payload.partBytes[0].size() == image.GetImageSize());
            assert(std::memcmp(source.payload.partBytes[0].data(), bytes, image.GetImageSize()) == 0);
            assert(out.payload.width == int(width) && out.payload.height == int(height));
            const auto reader = delivered->read(out.payload.channels[0]);
            assert(reader && reader.isComplete());
            for (unsigned y = 0; y < height; ++y)
                for (unsigned x = 0; x < width; ++x)
                    assert(storedValue(reader, int(x), int(y)) == codeAt(y * width + x));
        }
    }
}

static void verifyYuv422Delivery(const PylonGraphicsFrameAdapter& adapter)
{
    using Role = GraphicsChannelRole;
    const struct {
        Pylon::EPixelType pylon;
        std::uint32_t code;
        std::array<std::uint8_t, 4> first;
        std::array<std::uint8_t, 4> second;
    } cases[] = {
        {Pylon::PixelType_YUV422packed, 0x0210001FU, {90, 82, 240, 82}, {240, 41, 110, 41}},
        {Pylon::PixelType_YUV422_YUYV_Packed, 0x02100032U, {82, 90, 82, 240}, {41, 240, 41, 110}},
    };
    for (const auto& test : cases) {
        for (const unsigned padding : {0U, 4U}) {
            auto input = Pylon::CPylonImage::Create(test.pylon, 2U, 2U, padding);
            std::size_t stride = 0U;
            assert(input.GetStride(stride));
            auto* const bytes = static_cast<std::uint8_t*>(input.GetBuffer());
            assert(input.GetImageSize() == stride * 2U);
            std::memcpy(bytes, test.first.data(), 4U);
            std::memcpy(bytes + stride, test.second.data(), 4U);
            TrackedContextSource storage(GraphicsFrameContext::local());
            std::optional<PylonImageRejection> diagnostic;
            const auto frame = adapter.convertGraphicsImageFrame(input, {}, storage, 106U, &diagnostic);
            assert(frame && frame->hasImage() && !diagnostic);
            const auto& source = sourceById(*frame, "source-image");
            const auto& image = imageById(*frame, "image");
            assert(source.payload.layout.format->code == static_cast<std::uint32_t>(test.pylon));
            assert(source.payload.layout.standardLayoutFormat
                && source.payload.layout.standardLayoutFormat->authority == GraphicsFormatAuthority::Pfnc
                && source.payload.layout.standardLayoutFormat->code == test.code);
            assert(source.payload.partBytes[0].size() == input.GetImageSize());
            assert(std::memcmp(source.payload.partBytes[0].data(), bytes, input.GetImageSize()) == 0);
            assert(image.payload.width == 2 && image.payload.height == 2);
            assert(image.descriptor.derivedFromSources.empty());
            assert(image.payload.channels[2].componentId == "source-image");
            const auto layout = graphicsChannelLayout(source.payload.layout);
            assert(layout.problem == nullptr && layout.channels.size() == 3U);
            const auto luma = readImageRole(*frame, image, Role::Luma);
            const auto chromaBlue = readImageRole(*frame, image, Role::ChromaBlue);
            const auto chromaRed = readImageRole(*frame, image, Role::ChromaRed);
            const bool uyvy = test.pylon == Pylon::PixelType_YUV422packed;
            assert(storedValue(luma, 0, 0) == (uyvy ? test.first[1] : test.first[0]));
            assert(storedValue(luma, 1, 0) == (uyvy ? test.first[3] : test.first[2]));
            assert(storedValue(chromaBlue, 0, 0) == (uyvy ? test.first[0] : test.first[1]));
            assert(storedValue(chromaRed, 0, 0) == (uyvy ? test.first[2] : test.first[3]));
            assert(storedValue(luma, 0, 1) == (uyvy ? test.second[1] : test.second[0]));
            assert(storedValue(luma, 1, 1) == (uyvy ? test.second[3] : test.second[2]));
        }
        // Odd declared width stays declared; no cropped copy is made.
        auto odd = Pylon::CPylonImage::Create(test.pylon, 3U, 2U, 0U);
        std::size_t stride = 0U;
        const bool hasStride = odd.GetStride(stride);
        std::memset(odd.GetBuffer(), 0, odd.GetImageSize());
        std::memcpy(odd.GetBuffer(), test.first.data(), 4U);
        CameraStereoPartView view;
        view.valid = true; view.data = odd.GetBuffer(); view.bytes = odd.GetImageSize();
        view.width = odd.GetWidth(); view.height = odd.GetHeight(); view.pixelType = test.pylon;
        view.hasStride = hasStride; view.stride = stride; view.padding = odd.GetPaddingX();
        view.paddingReported = true; view.orientation = odd.GetOrientation();
        FixedTestSource fixed(odd.GetImageSize());
        std::memcpy(fixed.data(), odd.GetBuffer(), odd.GetImageSize());
        view.data = fixed.data();
        GraphicsFrameBuilder oddBuilder(fixed);
        require(adapter.addDirectImageViewToBuilder(view, oddBuilder, {}, 107U), "odd width YUV422 admitted");
        const auto oddFrame = publishValid(oddBuilder);
        const auto& oddSource = sourceById(oddFrame, "source-image");
        assert(oddSource.payload.partBytes[0].data() == fixed.data());
        assert(oddSource.payload.partBytes[0].size() == odd.GetImageSize());
        const auto& oddImage = imageById(oddFrame, "image");
        assert(oddImage.payload.width == 3 && oddImage.payload.height == 2);
    }
    // Direct fixed-buffer view keeps the original bytes in place.
    {
        const auto type = Pylon::PixelType_YUV422packed;
        FixedTestSource fixed(16U);
        std::memcpy(fixed.data(), cases[0].first.data(), 4U);
        std::memcpy(fixed.data() + 4U, cases[0].second.data(), 4U);
        CameraStereoPartView part;
        part.valid = true; part.data = fixed.data(); part.bytes = 8U;
        part.width = 2U; part.height = 2U; part.pixelType = type;
        part.hasStride = true; part.stride = 4U; part.paddingReported = true;
        part.orientation = Pylon::ImageOrientation_TopDown;
        GraphicsFrameBuilder builder(fixed);
        require(adapter.addDirectImageViewToBuilder(part, builder, {}, 108U), "direct YUV422 admitted");
        const auto frame = publishValid(builder);
        const auto& source = sourceById(frame, "source-image");
        assert(source.payload.partBytes[0].data() == fixed.data());
        const auto& image = imageById(frame, "image");
        assert(image.payload.channels[0].componentId == "source-image");
        assert(storedValue(readImageRole(frame, image, Role::Luma), 0, 0) == cases[0].first[1]);
    }
}

static void verifyPlanarRgbDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    using Role = GraphicsChannelRole;
    for (const unsigned padding : {0U, 4U}) {
        auto planar = Pylon::CPylonImage::Create(Pylon::PixelType_RGB8planar, 4U, 3U, padding);
        std::size_t stride = 0U;
        assert(planar.GetStride(stride));
        const auto planeSize = stride * 3U;
        assert(planar.GetImageSize() == planeSize * 3U);
        auto* const bytes = static_cast<std::uint8_t*>(planar.GetBuffer());
        for (std::size_t plane = 0; plane < 3U; ++plane)
            for (std::size_t row = 0; row < 3U; ++row)
                for (std::size_t col = 0; col < 4U; ++col)
                    bytes[plane * planeSize + row * stride + col] =
                        static_cast<std::uint8_t>(plane * 50U + row * 10U + col);
        TrackedContextSource storage(GraphicsFrameContext::local());
        std::optional<PylonImageRejection> diagnostic;
        const auto frame = adapter.convertGraphicsImageFrame(planar, {}, storage, 104U, &diagnostic);
        assert(frame && frame->hasImage() && !diagnostic);
        const auto& source = sourceById(*frame, "source-image");
        const auto& image = imageById(*frame, "image");
        assert(source.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_RGB8planar));
        assert(source.payload.layout.standardLayoutFormat
            && source.payload.layout.standardLayoutFormat->authority == GraphicsFormatAuthority::Pfnc
            && source.payload.layout.standardLayoutFormat->code == 0x02180021U);
        assert(source.payload.layout.parts.size() == 3U);
        for (std::size_t plane = 0; plane < 3U; ++plane) {
            assert(source.payload.partBytes[plane].size() == planeSize);
            assert(std::memcmp(source.payload.partBytes[plane].data(),
                               bytes + plane * planeSize, planeSize) == 0);
        }
        assert(image.payload.width == 4 && image.payload.height == 3);
        assert(image.payload.channels[3].componentId.empty());
        assert(image.descriptor.derivedFromSources.empty());
        const auto red = readImageRole(*frame, image, Role::Red);
        const auto green = readImageRole(*frame, image, Role::Green);
        const auto blue = readImageRole(*frame, image, Role::Blue);
        for (unsigned y = 0; y < 3U; ++y)
            for (unsigned x = 0; x < 4U; ++x) {
                assert(storedValue(red, int(x), int(y)) == 0U + y * 10U + x);
                assert(storedValue(green, int(x), int(y)) == 50U + y * 10U + x);
                assert(storedValue(blue, int(x), int(y)) == 100U + y * 10U + x);
            }
    }
    // Planar fixed buffer: all three planes stay in place.
    {
        FixedTestSource fixed(72U);
        std::size_t offset = 0U;
        for (std::size_t plane = 0; plane < 3U; ++plane) {
            for (std::size_t row = 0; row < 3U; ++row)
                for (std::size_t col = 0; col < 4U; ++col)
                    fixed.data()[offset + row * 4U + col] =
                        static_cast<std::uint8_t>(plane * 50U + row * 10U + col);
            offset += 12U;
        }
        CameraStereoPartView part;
        part.valid = true; part.data = fixed.data(); part.bytes = 36U;
        part.width = 4U; part.height = 3U; part.pixelType = Pylon::PixelType_RGB8planar;
        part.hasStride = true; part.stride = 4U; part.paddingReported = true;
        part.orientation = Pylon::ImageOrientation_TopDown;
        GraphicsFrameBuilder builder(fixed);
        require(adapter.addDirectImageViewToBuilder(part, builder, {}, 105U), "planar direct admitted");
        const auto frame = publishValid(builder);
        const auto& source = sourceById(frame, "source-image");
        assert(source.payload.partBytes.size() == 3U);
        for (std::size_t plane = 0; plane < 3U; ++plane)
            assert(source.payload.partBytes[plane].data() == fixed.data() + plane * 12U);
        const auto& image = imageById(frame, "image");
        assert(storedValue(readImageRole(frame, image, Role::Blue), 3, 2) == 100U + 20U + 3U);
    }
}

static void verifyPartialPlanarRgbDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    for (const auto type : {Pylon::PixelType_RGB8planar, Pylon::PixelType_RGB12planar,
                            Pylon::PixelType_RGB16planar}) {
        const std::size_t sampleBytes = type == Pylon::PixelType_RGB8planar ? 1U : 2U;
        const std::size_t stride = 2U * sampleBytes + 2U; // retain row padding
        const std::size_t planeBytes = 2U * stride;
        std::vector<std::uint8_t> data(planeBytes * 3U + 2U, 0xdeU);
        for (std::size_t i = 0; i < 12U; ++i) {
            const auto pos = (i / 4U) * planeBytes + (i % 4U / 2U) * stride + (i % 2U) * sampleBytes;
            const auto code = i == 0U ? 0U : sampleBytes == 1U ? 10U + i : 2048U + i;
            data[pos] = static_cast<std::uint8_t>(code);
            if (sampleBytes == 2U) data[pos + 1U] = static_cast<std::uint8_t>(code >> 8U);
        }
        for (const std::size_t delivered : {std::size_t{1}, planeBytes - 1U, planeBytes,
                 planeBytes + 1U, 2U * planeBytes, 2U * planeBytes + 1U, 3U * planeBytes,
                 3U * planeBytes + 2U}) {
            CameraStereoPartView part;
            part.valid = part.hasStride = part.paddingReported = true;
            part.data = data.data(); part.bytes = delivered; part.width = part.height = 2U;
            part.stride = stride; part.padding = 2U; part.pixelType = type;
            CameraCaptureFacts facts;
            if (delivered < planeBytes * 3U)
                facts.incomplete = CameraIncompleteImage{delivered, planeBytes * 3U};
            const auto verify = [&](const GraphicsFrame& frame, const std::uint8_t* fixedBase) {
                const auto& source = sourceById(frame, "source-image").payload;
                const auto& image = imageById(frame, "image");
                assert(source.partBytes.size() == 3U && source.layout.parts.size() == 3U);
                assert(image.payload.width == 2 && image.payload.height == 2);
                std::size_t total = 0U;
                for (std::size_t n = 0; n < 3U; ++n) {
                    const std::size_t start = n * planeBytes;
                    const std::size_t count = start >= delivered ? 0U
                        : n == 2U ? delivered - start : (std::min)(planeBytes, delivered - start);
                    assert(source.partBytes[n].size() == count);
                    total += count;
                    if (count) {
                        assert(std::memcmp(source.partBytes[n].data(), data.data() + start, count) == 0);
                        if (fixedBase) assert(source.partBytes[n].data() == fixedBase + start);
                    }
                    const auto reader = frame.read(image.payload.channels[n]);
                    for (int i = 0; i < 4; ++i) {
                        const auto value = reader.value(i % 2, i / 2);
                        const std::size_t offset = static_cast<std::size_t>(i / 2) * stride
                            + static_cast<std::size_t>(i % 2) * sampleBytes;
                        if (offset + sampleBytes <= count) {
                            const auto k = n * 4U + static_cast<std::size_t>(i);
                            const auto code = k == 0U ? 0U : sampleBytes == 1U ? 10U + k : 2048U + k;
                            assert(value && *value == code);
                        } else assert(!value);
                    }
                }
                assert(total == delivered);
                const auto& attrs = image.descriptor.capture.attributes;
                if (facts.incomplete) {
                    assert(attrs.find("incomplete")->integer == 1);
                    assert(attrs.find("receivedBytes")->integer == static_cast<std::int64_t>(delivered));
                    assert(attrs.find("expectedBytes")->integer == static_cast<std::int64_t>(3U * planeBytes));
                } else assert(!attrs.find("incomplete"));
            };
            GraphicsLocalFrameContextSource storage;
            GraphicsFrameBuilder builder(storage);
            assert(adapter.convertImageViewToBuilder(part, builder, facts));
            verify(publishValid(builder), nullptr);
            FixedTestSource fixed(128U);
            std::memcpy(fixed.data(), data.data(), delivered);
            part.data = fixed.data();
            GraphicsFrameBuilder fixedBuilder(fixed);
            assert(adapter.addDirectImageViewToBuilder(part, fixedBuilder, facts));
            verify(publishValid(fixedBuilder), fixed.data());
        }
    }
}

static void verifyMono8SignedAndCustomFormat(const PylonGraphicsFrameAdapter& adapter)
{
    {
        auto signedImage = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8signed, 2U, 2U);
        const std::uint8_t codes[] = {0x80, 0xff, 0x00, 0x7f};
        std::memcpy(signedImage.GetBuffer(), codes, sizeof(codes));
        TrackedContextSource storage(GraphicsFrameContext::local());
        std::optional<PylonImageRejection> rejection;
        const auto delivered = adapter.convertGraphicsImageFrame(signedImage, {}, storage, 1007U, &rejection);
        assert(delivered && delivered->hasImage() && !rejection);
        const auto& original = sourceById(*delivered, "source-image").payload;
        assert(original.layout.standardLayoutFormat
            && original.layout.standardLayoutFormat->code == 0x01080002U);
        assert(std::memcmp(original.partBytes[0].data(), codes, sizeof(codes)) == 0);
        const auto reader = readImageRole(*delivered, imageById(*delivered, "image"), GraphicsChannelRole::Mono);
        assert(reader.channel().type == GraphicsSampleType::Signed && reader.channel().bits == 8U);
        assert(storedValue(reader, 0, 0) == -128.0 && storedValue(reader, 1, 0) == -1.0);
        assert(storedValue(reader, 0, 1) == 0.0 && storedValue(reader, 1, 1) == 127.0);
    }
    {
        auto custom = Pylon::CPylonImage::Create(Pylon::PixelType_Mono1packed, 8U, 2U);
        const std::uint8_t codes[] = {0x35U, 0xacU};
        assert(custom.GetImageSize() == sizeof(codes));
        std::memcpy(custom.GetBuffer(), codes, sizeof(codes));
        GraphicsLocalFrameContextSource localSource;
        std::optional<PylonImageRejection> rejection;
        const auto raw = adapter.convertGraphicsImageFrame(custom, {}, localSource, 1008U, &rejection);
        assert(raw && raw->images().empty() && raw->sourceComponents().size() == 1U);
        assert(rejection && rejection->reason == PylonImageRejection::Reason::UnsupportedFormat);
        const auto& original = sourceById(*raw, "source-image").payload;
        assert(original.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono1packed));
        assert(!original.layout.standardLayoutFormat);
        assert(original.layout.channels.empty());
        assert(original.layout.parts[0].bitOrder == GraphicsSampleBitOrder::LeastSignificantFirst);
        assert(std::memcmp(original.partBytes[0].data(), codes, sizeof(codes)) == 0);
    }
}

static void verify2DMalformedParts(const PylonGraphicsFrameAdapter& adapter)
{
    std::uint8_t pixels[] = {1, 2, 3, 4, 5, 6};
    CameraStereoPartView part;
    part.valid = true; part.data = pixels; part.width = 2; part.height = 2;
    part.pixelType = Pylon::PixelType_Mono8; part.hasStride = true;
    TrackedContextSource tracked(GraphicsFrameContext::local());
    const auto verify = [&](const std::size_t bytes, const std::size_t stride,
                            const Pylon::EPixelType type,
                            const std::optional<PylonImageRejection::Reason> reason) {
        part.bytes = bytes; part.stride = stride; part.pixelType = type;
        std::optional<PylonImageRejection> diagnostic;
        GraphicsFrameError error = GraphicsFrameError::NoError;
        const auto frame = adapter.convertImageViewFrame(part, tracked, 100U, &diagnostic, &error);
        assert(frame && frame->hasImage() && error == GraphicsFrameError::NoError);
        assert(diagnostic.has_value() == reason.has_value());
        if (reason) assert(diagnostic->reason == *reason);
        return frame;
    };
    {
        const auto frame = verify(3, 2, Pylon::PixelType_Mono8, PylonImageRejection::Reason::TruncatedBytes);
        const auto& source = sourceById(*frame, "source-image");
        assert(source.payload.partBytes[0].size() == 3U);
        assert(std::memcmp(source.payload.partBytes[0].data(), pixels, 3U) == 0);
        const auto reader = readImageRole(*frame, imageById(*frame, "image"), GraphicsChannelRole::Mono);
        assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 0) == 2.0);
        assert(storedValue(reader, 0, 1) == 3.0);
        assert(!reader.value(1, 1).has_value());
    }
    {
        const auto frame = verify(2, 1, Pylon::PixelType_Mono8, PylonImageRejection::Reason::InvalidStride);
        const auto& image = imageById(*frame, "image");
        const auto reader = frame->read(image.payload.channels[0]);
        assert(!reader);
        assert(reader.problem() != nullptr
            && std::string(reader.problem()).find("the distance between rows is shorter than a row") != std::string::npos);
    }
    {
        const auto frame = verify(6, 3, Pylon::PixelType_Mono8, std::nullopt);
        const auto reader = readImageRole(*frame, imageById(*frame, "image"), GraphicsChannelRole::Mono);
        assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 0) == 2.0);
        assert(storedValue(reader, 0, 1) == 4.0 && storedValue(reader, 1, 1) == 5.0);
    }
    // A zero reported stride falls back to packed rows.
    {
        part.width = 2; part.height = 2; part.hasStride = true; part.stride = 0; part.bytes = 4;
        std::optional<PylonImageRejection> rejection;
        const auto frame = adapter.convertImageViewFrame(part, tracked, 103U, &rejection);
        assert(frame && frame->hasImage() && !rejection);
        const auto reader = readImageRole(*frame, imageById(*frame, "image"), GraphicsChannelRole::Mono);
        assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 0) == 2.0);
        assert(storedValue(reader, 0, 1) == 3.0 && storedValue(reader, 1, 1) == 4.0);
    }
    // Degenerate extents keep the original readable bytes and report the invalid dimensions.
    {
        part.width = 0; part.height = 0; part.bytes = 4; part.hasStride = false; part.stride = 0;
        part.pixelType = Pylon::PixelType_Mono8;
        std::optional<PylonImageRejection> degenerate;
        GraphicsFrameError error = GraphicsFrameError::NoError;
        const auto raw = adapter.convertImageViewFrame(part, tracked, 102U, &degenerate, &error);
        assert(raw && !raw->hasImage() && error == GraphicsFrameError::NoError);
        assert(raw->sourceComponents().size() == 1U);
        assert(degenerate && degenerate->reason == PylonImageRejection::Reason::InvalidDimensions);
        const auto& original = sourceById(*raw, "source-image");
        assert(original.payload.partBytes[0].size() == 4U);
        assert(std::memcmp(original.payload.partBytes[0].data(), pixels, 4U) == 0);
    }
    {
        part.valid = true; part.data = pixels; part.bytes = 0; part.width = 2; part.height = 2;
        part.pixelType = Pylon::PixelType_Mono8; part.hasStride = true; part.stride = 2;
        std::optional<PylonImageRejection> missing;
        assert(!adapter.convertImageViewFrame(part, tracked, 101U, &missing));
        assert(missing && missing->reason == PylonImageRejection::Reason::MissingBytes);
    }
}

static void verifyBottomUpSamples(const PylonGraphicsFrameAdapter& adapter)
{
    for (const auto orientation : {Pylon::ImageOrientation_TopDown, Pylon::ImageOrientation_BottomUp}) {
        auto source = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 3U, 2U, 2U, orientation);
        const std::uint8_t top[] = {11U, 12U, 13U, 0xa1U, 0xa2U};
        const std::uint8_t bottom[] = {31U, 32U, 33U, 0xb1U, 0xb2U};
        const bool reversed = orientation == Pylon::ImageOrientation_BottomUp;
        std::uint8_t raw[10];
        std::memcpy(raw, reversed ? bottom : top, 5U);
        std::memcpy(raw + 5U, reversed ? top : bottom, 5U);
        assert(source.GetImageSize() == sizeof(raw));
        std::memcpy(source.GetBuffer(), raw, sizeof(raw));
        GraphicsLocalFrameContextSource storage;
        const auto frame = adapter.convertGraphicsImageFrame(source, {}, storage, 1110U);
        assert(frame && frame->sourceComponents().size() == 1U && frame->images().size() == 1U);
        const auto& original = sourceById(*frame, "source-image");
        const auto& view = imageById(*frame, "image");
        assert(original.payload.partBytes[0].size() == sizeof(raw));
        assert(std::memcmp(original.payload.partBytes[0].data(), raw, sizeof(raw)) == 0);
        const auto* fact = original.descriptor.capture.attributes.find("Basler.pylon.ImageOrientation");
        assert(fact && fact->integer == static_cast<int>(orientation));
        const auto reader = readImageRole(*frame, view, GraphicsChannelRole::Mono);
        for (unsigned y = 0; y < 2U; ++y)
            for (unsigned x = 0; x < 3U; ++x)
                assert(storedValue(reader, int(x), int(y)) == (y == 0U ? top : bottom)[x]);
        assert(std::memcmp(source.GetBuffer(), raw, sizeof(raw)) == 0);
    }
    // Continuous packed rows of an upright image also begin at the last stored row.
    auto packed = Pylon::CPylonImage::Create(Pylon::PixelType_Mono12p, 3U, 2U, 0U, Pylon::ImageOrientation_BottomUp);
    std::size_t packedStride = 0U;
    assert(!packed.GetStride(packedStride));
    const unsigned memoryCodes[] = {0x456U, 0x589U, 0x6abU, 0x123U, 0x234U, 0x345U};
    std::uint8_t rawPacked[9]{};
    for (std::size_t i = 0; i < 6U; ++i)
        for (unsigned bit = 0; bit < 12U; ++bit)
            if ((memoryCodes[i] & (1U << bit)) != 0U)
                rawPacked[(i * 12U + bit) / 8U] |= static_cast<std::uint8_t>(1U << ((i * 12U + bit) % 8U));
    assert(packed.GetImageSize() == sizeof(rawPacked));
    std::memcpy(packed.GetBuffer(), rawPacked, sizeof(rawPacked));
    GraphicsLocalFrameContextSource packedStorage;
    const auto packedFrame = adapter.convertGraphicsImageFrame(packed, {}, packedStorage, 1111U);
    assert(packedFrame && packedFrame->hasImage() && packedFrame->sourceComponents().size() == 1U);
    const auto& packedOriginal = sourceById(*packedFrame, "source-image");
    const auto& packedView = imageById(*packedFrame, "image");
    assert(packedOriginal.payload.layout.parts[0].raster
        && packedOriginal.payload.layout.parts[0].raster->boundary == GraphicsSampleRowBoundary::ImageContinuous);
    assert(packedOriginal.payload.partBytes[0].size() == sizeof(rawPacked));
    assert(std::memcmp(packedOriginal.payload.partBytes[0].data(), rawPacked, sizeof(rawPacked)) == 0);
    const auto packedFact = packedOriginal.descriptor.capture.attributes.find("Basler.pylon.ImageOrientation");
    assert(packedFact && packedFact->integer == static_cast<int>(Pylon::ImageOrientation_BottomUp));
    const auto packedReader = readImageRole(*packedFrame, packedView, GraphicsChannelRole::Mono);
    for (unsigned row = 0; row < 2U; ++row)
        for (unsigned x = 0; x < 3U; ++x)
            assert(storedValue(packedReader, int(x), int(row)) == memoryCodes[(1U - row) * 3U + x]);
    assert(std::memcmp(packed.GetBuffer(), rawPacked, sizeof(rawPacked)) == 0);

    // Each plane of a planar image is upright too.
    std::uint8_t planes[12]{};
    for (std::size_t i = 0; i < sizeof(planes); ++i) planes[i] = static_cast<std::uint8_t>(i + 1U);
    CameraStereoPartView part;
    part.valid = true; part.data = planes; part.bytes = sizeof(planes); part.width = 2U; part.height = 2U;
    part.pixelType = Pylon::PixelType_RGB8planar;
    part.orientation = Pylon::ImageOrientation_BottomUp;
    GraphicsLocalFrameContextSource planarStorage;
    const auto planar = adapter.convertImageViewFrame(part, planarStorage, 1112U);
    assert(planar && planar->hasImage());
    const auto& planarView = imageById(*planar, "image");
    const auto green = readImageRole(*planar, planarView, GraphicsChannelRole::Green);
    assert(storedValue(green, 0, 0) == 7.0 && storedValue(green, 1, 0) == 8.0 && storedValue(green, 0, 1) == 5.0);

    // Pixel pairs that cross the rows of an odd width cannot be reversed. An image upside down would be wrong.
    const std::uint8_t pairs[9]{};
    part = {};
    part.valid = true; part.data = pairs; part.bytes = sizeof(pairs); part.width = 3U; part.height = 2U;
    part.pixelType = Pylon::PixelType_Mono12packed;
    part.orientation = Pylon::ImageOrientation_BottomUp;
    std::optional<PylonImageRejection> refused;
    const auto original = adapter.convertImageViewFrame(part, planarStorage, 1113U, &refused);
    assert(original && !original->hasImage() && original->sourceComponents().size() == 1U);
    assert(refused && refused->reason == PylonImageRejection::Reason::UnsupportedFormat);

    // A planar image without the bytes of its last plane keeps both received planes readable.
    part = {};
    part.valid = true; part.data = planes; part.bytes = 8U; part.width = 2U; part.height = 2U;
    part.pixelType = Pylon::PixelType_RGB8planar;
    refused.reset();
    const auto short2 = adapter.convertImageViewFrame(part, planarStorage, 1114U, &refused);
    assert(short2 && short2->hasImage());
    const auto& partialOriginal = short2->sourceComponents().front().payload;
    assert(partialOriginal.partBytes.size() == 3U && partialOriginal.partBytes[0].size() == 4U
        && partialOriginal.partBytes[1].size() == 4U && partialOriginal.partBytes[2].empty());
    const auto& partialImage = imageById(*short2, "image");
    assert(storedValue(short2->read(partialImage.payload.channels[0]), 1, 1) == 4.0);
    assert(storedValue(short2->read(partialImage.payload.channels[1]), 1, 1) == 8.0);
    assert(!short2->read(partialImage.payload.channels[2]).value(0, 0));
    assert(refused && refused->reason == PylonImageRejection::Reason::TruncatedBytes);
}


static void verifyScratchAndReserve(const PylonGraphicsFrameAdapter& adapter)
{
    const std::uint8_t samplesA[] = {1, 2, 0xab, 3, 4, 0xcd};
    const std::uint8_t samplesB[] = {8, 7, 6, 5};
    CameraStereoPartView first;
    first.valid = first.hasStride = first.paddingReported = true;
    first.data = samplesA; first.bytes = sizeof(samplesA); first.width = 2; first.height = 2;
    first.pixelType = Pylon::PixelType_Mono8; first.stride = 3U; first.padding = 1U;
    first.index = 7U; first.componentType = Pylon::ComponentType_Intensity;
    CameraStereoPartView second;
    second.valid = second.hasStride = true;
    second.data = samplesB; second.bytes = sizeof(samplesB); second.width = 4; second.height = 1;
    second.pixelType = Pylon::PixelType_Mono1packed; second.stride = 4U;
    CameraAdapterDetail::PylonSourceLayoutScratch scratch;
    scratch.with(first, [&](const auto& outer) {
        scratch.with(second, [&](const auto& inner) {
            assert(inner.format->code == static_cast<std::uint32_t>(second.pixelType));
            assert(!inner.source.componentType && !inner.parts[0].source.partId);
            assert(!inner.parts[0].source.reportedXPadding);
        });
        assert(outer.format->code == static_cast<std::uint32_t>(first.pixelType));
        assert(outer.parts[0].source.partId == 7U && outer.parts[0].source.reportedXPadding == 1U);
    });
    GraphicsLocalFrameContextSource storage;
    const auto held = adapter.convertImageViewFrame(first, storage, 1008U);
    assert(held && held->hasImage());
    const auto latest = adapter.convertImageViewFrame(second, storage, 1009U);
    assert(latest && latest->images().empty());
    const auto& a = sourceById(*held, "source-image");
    const auto& b = sourceById(*latest, "source-image");
    assert(a.payload.layout.format->code == static_cast<std::uint32_t>(first.pixelType));
    assert(a.payload.layout.source.componentType == first.componentType && a.payload.layout.parts[0].source.partId == 7U);
    assert(a.payload.layout.parts[0].source.reportedXPadding == 1U && !b.payload.layout.parts[0].source.reportedXPadding);
    assert(b.payload.layout.format->code == static_cast<std::uint32_t>(second.pixelType));
    assert(!b.payload.layout.source.componentType && !b.payload.layout.parts[0].source.partId);
    assert(std::memcmp(a.payload.partBytes[0].data(), samplesA, sizeof(samplesA)) == 0);
    assert(std::memcmp(b.payload.partBytes[0].data(), samplesB, sizeof(samplesB)) == 0);
    const auto& image = imageById(*held, "image");
    assert(storedValue(readImageRole(*held, image, GraphicsChannelRole::Mono), 1, 1) == 4.0);

    // Existing reserved frame memory is used in place, without a second copy.
    GraphicsLocalFrameContextSource owned;
    GraphicsFrameBuilder builder(owned);
    auto* const bytes = builder.reserve(4U);
    assert(bytes);
    const std::uint8_t raw[] = {1, 2, 3, 4};
    std::memcpy(bytes, raw, sizeof(raw));
    Pylon::CPylonImage attached;
    attached.AttachUserBuffer(bytes, sizeof(raw), Pylon::PixelType_Mono8, 2U, 2U, 0U);
    assert(adapter.convertGraphicsImageToBuilder(attached, builder, {}, 1002U));
    const auto published = publishValid(builder);
    const auto& source = sourceById(published, "source-image");
    assert(source.payload.partBytes[0].data() == bytes);
    const auto reader = readImageRole(published, imageById(published, "image"), GraphicsChannelRole::Mono);
    assert(storedValue(reader, 1, 1) == 4.0);
    assert(std::memcmp(bytes, raw, sizeof(raw)) == 0);
}

static void verify2DRejectionsAndStorage(const PylonGraphicsFrameAdapter& adapter)
{
    auto source = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
    std::size_t stride = 0U;
    assert(source.GetStride(stride));
    auto* const bytes = static_cast<std::uint8_t*>(source.GetBuffer());
    bytes[0] = 1U; bytes[1] = 2U; bytes[stride] = 3U; bytes[stride + 1U] = 4U;
    GraphicsLocalFrameContextSource localSource;

    {
        std::optional<PylonImageRejection> rejection;
        assert(!adapter.convertGraphicsImageFrame(Pylon::CPylonImage{}, {}, localSource, 71U, &rejection));
        assert(rejection && rejection->reason == PylonImageRejection::Reason::MissingBytes);
        assert(rejection->frameSequence == 71U);
    }
    // Storage is now obtained at publish; a refused allocation drops the frame there.
    {
        auto refusedContext = testContext([](std::size_t) { return std::shared_ptr<std::uint8_t>(); });
        GraphicsFrameBuilder refusedBuilder(refusedContext);
        assert(adapter.convertGraphicsImageToBuilder(source, refusedBuilder, {}, 44U));
        const auto published = refusedBuilder.publish();
        assert(!published && published.error() == GraphicsFrameError::Allocation);
        GraphicsFrameError error = GraphicsFrameError::NoError;
        auto refusedSource = TrackedContextSource(refusedContext);
        assert(!adapter.convertGraphicsImageFrame(source, {}, refusedSource, 45U, nullptr, &error));
        assert(error == GraphicsFrameError::Allocation);
    }

    // Basic values and frame metadata.
    {
        GraphicsLocalFrameContextSource storage;
        const auto frame = adapter.convertGraphicsImageFrame(source, {}, storage, 42U);
        assert(frame && frame->hasImage());
        const auto& image = imageById(*frame, "image");
        assert(image.payload.width == 2 && image.payload.height == 2);
        const auto reader = readImageRole(*frame, image, GraphicsChannelRole::Mono);
        assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 0) == 2.0);
        assert(storedValue(reader, 0, 1) == 3.0 && storedValue(reader, 1, 1) == 4.0);
        assert(frame->sourceComponents().front().payload.partBytes[0].data() != source.GetBuffer());
    }
    // Provided context receives the single source copy.
    {
        std::uint8_t providedBytes[16] = {};
        std::size_t providedSize = 0U;
        auto providedContext = testContext([&](const std::size_t requested) {
            providedSize = requested;
            assert(requested <= sizeof(providedBytes));
            return std::shared_ptr<std::uint8_t>(providedBytes, [](std::uint8_t*) {});
        });
        GraphicsFrameBuilder storedBuilder(providedContext);
        assert(adapter.convertGraphicsImageToBuilder(source, storedBuilder, {}, 43U));
        const auto storedPublished = storedBuilder.publish();
        assert(storedPublished);
        assert(providedSize == source.GetImageSize());
        assert(providedBytes[0] == 1U && providedBytes[1] == 2U);
        assert(providedBytes[stride] == 3U && providedBytes[stride + 1U] == 4U);
        const auto& storedImage = imageById(storedPublished.value(), "image");
        assert(storedValue(readImageRole(storedPublished.value(), storedImage, GraphicsChannelRole::Mono), 1, 1) == 4.0);
    }
}

static void verifyCancellationAndSteadyState(const PylonGraphicsFrameAdapter& adapter)
{
    auto source = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
    std::size_t stride = 0U;
    assert(source.GetStride(stride));
    auto* const bytes = static_cast<std::uint8_t*>(source.GetBuffer());
    bytes[0] = 1U; bytes[1] = 2U; bytes[stride] = 3U; bytes[stride + 1U] = 4U;

    {
        TrackedContextSource tracked(GraphicsFrameContext::local());
        GraphicsFrameError error = GraphicsFrameError::NoError;
        auto converted = adapter.convertGraphicsImageFrame(source, {}, tracked, 90U, nullptr, &error);
        assert(converted && converted->hasImage());
        assert(tracked.calls == 1U && tracked.requestedBytes == source.GetImageSize());
        assert(converted->sourceComponents().size() == 1U);
        tracked.error = GraphicsFrameError::NoReadyCredit;
        error = GraphicsFrameError::NoError;
        assert(!adapter.convertGraphicsImageFrame(source, {}, tracked, 91U, nullptr, &error));
        assert(error == GraphicsFrameError::NoReadyCredit && tracked.calls == 2U);
        tracked.error = GraphicsFrameError::Disconnected;
        error = GraphicsFrameError::NoError;
        assert(!adapter.convertGraphicsImageFrame(source, {}, tracked, 92U, nullptr, &error));
        assert(error == GraphicsFrameError::Disconnected && tracked.calls == 3U);
        std::atomic<bool> cancelled{true};
        error = GraphicsFrameError::NoError;
        assert(!adapter.convertGraphicsImageFrame(source, {}, tracked, 93U, nullptr, &error, &cancelled));
        assert(error == GraphicsFrameError::Disconnected && tracked.calls == 3U);
    }
    {
        std::atomic<bool> cancelled{false};
        std::weak_ptr<std::uint8_t> released;
        auto context = testContext([&](std::size_t size) {
            auto memory = std::shared_ptr<std::uint8_t>(new std::uint8_t[size], std::default_delete<std::uint8_t[]>());
            released = memory;
            cancelled.store(true, std::memory_order_release);
            return memory;
        });
        TrackedContextSource tracked(context);
        GraphicsFrameError error = GraphicsFrameError::NoError;
        auto frame = adapter.convertGraphicsImageFrame(source, {}, tracked, 94U, nullptr, &error, &cancelled);
        assert(!frame && error == GraphicsFrameError::Disconnected);
        assert(tracked.calls == 1U && released.expired());
    }
    {
        auto allocator = std::make_shared<UncountedLocalBacking>();
        auto pool = GraphicsFrameContentPool::create(8U);
        TrackedContextSource tracked(GraphicsFrameContext(allocator, pool));
        for (int i = 0; i < 10; ++i) {
            auto frame = adapter.convertGraphicsImageFrame(source, {}, tracked, i);
            assert(frame && frame->hasImage());
        }
        gNewCount.store(0U, std::memory_order_relaxed);
        gCountNew.store(true, std::memory_order_release);
        for (int i = 0; i < 100; ++i) {
            auto frame = adapter.convertGraphicsImageFrame(source, {}, tracked, i);
            assert(frame && frame->hasImage());
        }
        gCountNew.store(false, std::memory_order_release);
        std::printf("Camera 2D steady-state operator-new calls excluding backing allocator: %zu/100 frames\n",
            gNewCount.load(std::memory_order_acquire));
        assert(gNewCount.load(std::memory_order_acquire) == 0U);
    }
}

// ---------------------------------------------------------------------------
// Multipart Stereo tests

static CameraStereoPartView makeStereoPart(const void* data, const std::size_t bytes,
    const Pylon::EPixelType type, const std::size_t width, const std::size_t height,
    const std::size_t stride, const std::uint32_t ordinal, const std::uint64_t componentType)
{
    CameraStereoPartView value;
    value.valid = true;
    value.data = data;
    value.bytes = bytes;
    value.width = width;
    value.height = height;
    value.stride = stride;
    value.hasStride = true;
    value.paddingReported = true;
    value.index = ordinal;
    value.componentType = componentType;
    value.pixelType = type;
    return value;
}

static void verifyReportedStereoDiagnostics(const PylonGraphicsFrameAdapter& adapter)
{
    const std::uint8_t confidence[] = {0, 64, 0xee, 128, 255, 0xff};
    const std::uint8_t error[] = {0, 129, 255};
    const std::uint8_t unknown[] = {42, 43};
    const std::uint16_t disparity[] = {0, 16, 32, 64};
    const std::uint8_t intensity[] = {0, 1, 2, 3};
    auto confidencePart = makeStereoPart(confidence, sizeof(confidence), Pylon::PixelType_Confidence8, 2, 2, 3,
        0U, Pylon::ComponentType_Confidence);
    auto errorPart = makeStereoPart(error, sizeof(error), Pylon::PixelType_Error8, 3, 1, 3,
        1U, Pylon::ComponentType_Error_STA);
    auto unknownPart = makeStereoPart(unknown, sizeof(unknown), Pylon::PixelType_Undefined, 2, 1, 2,
        4U, Pylon::ComponentType_Error_STA);
    auto unreportedPart = makeStereoPart(unknown, sizeof(unknown), Pylon::PixelType_Error8, 2, 1, 2,
        5U, Pylon::ComponentType_Undefined);
    CameraStereoParts parts;
    parts.intensity = makeStereoPart(intensity, sizeof(intensity), Pylon::PixelType_Mono8, 2, 2, 2,
        2U, Pylon::ComponentType_Intensity);
    parts.disparity = makeStereoPart(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
        3U, Pylon::ComponentType_Disparity);
    parts.originals = {confidencePart, errorPart, parts.intensity, parts.disparity, unknownPart, unreportedPart};
    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
    GraphicsLocalFrameContextSource storage;
    const auto checkDiagnostics = [&](const GraphicsFrame& frame) {
        const auto& c = imageById(frame, "confidence");
        assert(c.descriptor.capture.content == GraphicsContentKind::Confidence);
        assert(c.payload.width == 2 && c.payload.height == 2);
        assert(c.payload.channels[0].componentId == "source-part-0");
        const auto reader = frame.read(c.payload.channels[0]);
        assert(reader.channel().type == GraphicsSampleType::Unsigned && reader.channel().bits == 8U);
        assert(storedValue(reader, 0, 0) == 0.0 && storedValue(reader, 1, 1) == 255.0);
        const auto& e = imageById(frame, "disparity-error");
        assert(e.descriptor.capture.content == GraphicsContentKind::DisparityError);
        assert(e.descriptor.registration == GraphicsImageRegistration::Unregistered);
        assert(e.payload.width == 3 && e.payload.height == 1);
        assert(e.payload.channels[0].componentId == "source-part-1");
        const auto er = frame.read(e.payload.channels[0]);
        assert(er.channel().type == GraphicsSampleType::Unsigned && er.channel().bits == 8U);
        assert(storedValue(er, 0, 0) == 0.0 && storedValue(er, 1, 0) == 129.0
            && storedValue(er, 2, 0) == 255.0);
        const auto& rawError = sourceById(frame, "source-part-1");
        assert(rawError.descriptor.capture.content == GraphicsContentKind::DisparityError);
        assert(rawError.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Error8));
        assert(rawError.payload.layout.format->vendorAuthority == "Basler.pylon.EPixelType");
        assert(rawError.payload.partBytes[0].size() == sizeof(error));
        assert(std::memcmp(rawError.payload.partBytes[0].data(), error, sizeof(error)) == 0);
        const auto& rawConfidence = sourceById(frame, "source-part-0");
        assert(rawConfidence.payload.partBytes[0].size() == sizeof(confidence));
        assert(std::memcmp(rawConfidence.payload.partBytes[0].data(), confidence, sizeof(confidence)) == 0);
    };
    const auto raw = adapter.convertStereoParts(parts, profile, storage, 1200U);
    assert(raw && raw->images().size() == 4U && !raw->hasRangeFrame() && raw->sourceComponents().size() == 6U);
    checkDiagnostics(*raw);
    assert(imageById(*raw, "image").descriptor.capture.content == GraphicsContentKind::Intensity);
    assert(imageById(*raw, "range-raw").descriptor.capture.content == GraphicsContentKind::Disparity);
    assert(sourceById(*raw, "source-part-4").descriptor.capture.content == GraphicsContentKind::DisparityError);
    assert(!sourceById(*raw, "source-part-4").payload.layout.standardLayoutFormat);
    assert(sourceById(*raw, "source-part-5").descriptor.capture.content == GraphicsContentKind::Unspecified);
    assert(!sourceById(*raw, "source-part-5").payload.layout.standardLayoutFormat);

    profile.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
    profile.coordinateScale = 0.5; profile.baseline = 0.1; profile.focalLength = 100.0;
    const auto calibrated = adapter.convertStereoParts(parts, profile, storage, 1201U);
    assert(calibrated && calibrated->hasRangeFrame() && calibrated->images().size() == 3U);
    checkDiagnostics(*calibrated);

    CameraStereoParts diagnosticsOnly;
    diagnosticsOnly.originals = {confidencePart, errorPart};
    std::optional<PylonRangeRejection> first;
    PylonFrameAnomalies anomalies;
    const auto only = adapter.convertStereoParts(diagnosticsOnly, profile, storage, 1202U,
        &first, nullptr, nullptr, &anomalies);
    assert(only && only->images().size() == 2U && !only->hasRangeFrame());
    assert(!first && anomalies.count == 0U);
    checkDiagnostics(*only);

    // A present-but-damaged primary part still merits a diagnostic. An
    // unreported independent primary part remains absent, not malformed.
    auto malformed = diagnosticsOnly;
    malformed.intensity = parts.intensity;
    malformed.intensity.bytes = 0U;
    anomalies = {}; first.reset();
    const auto damaged = adapter.convertStereoParts(malformed, profile, storage, 1208U,
        &first, nullptr, nullptr, &anomalies);
    assert(damaged && damaged->images().size() == 2U && !damaged->hasRangeFrame());
    assert(first && first->reason == PylonRangeRejection::Reason::MissingData
        && first->affectedPart == malformed.intensity.index && anomalies.count == 1U);
    malformed = diagnosticsOnly;
    malformed.disparity = parts.disparity;
    malformed.disparity.width = 0U;
    anomalies = {}; first.reset();
    const auto damagedRange = adapter.convertStereoParts(malformed, profile, storage, 1209U,
        &first, nullptr, nullptr, &anomalies);
    assert(damagedRange && damagedRange->images().size() == 2U && !damagedRange->hasRangeFrame());
    assert(first && first->reason == PylonRangeRejection::Reason::InvalidDimensions
        && first->affectedPart == malformed.disparity.index && anomalies.count == 1U);

    diagnosticsOnly.originals = {unknownPart};
    anomalies = {}; first.reset();
    const auto rawOnly = adapter.convertStereoParts(diagnosticsOnly, profile, storage, 1203U,
        &first, nullptr, nullptr, &anomalies);
    assert(rawOnly && rawOnly->images().empty() && rawOnly->sourceComponents().size() == 1U);
    assert(first && first->reason == PylonRangeRejection::Reason::UnsupportedFormat
        && first->affectedPart == unknownPart.index && anomalies.count == 1U);
    assert(sourceById(*rawOnly, "source-part-4").descriptor.capture.content == GraphicsContentKind::DisparityError);

    // A partial diagnostic keeps the declared extent and only the received bytes.
    auto shortConfidence = confidencePart;
    shortConfidence.bytes = 4U;
    diagnosticsOnly.originals = {shortConfidence};
    const auto partial = adapter.convertStereoParts(diagnosticsOnly, profile, storage, 1206U);
    assert(partial && partial->images().size() == 1U);
    const auto& partialImage = imageById(*partial, "confidence");
    const auto partialReader = partial->read(partialImage.payload.channels[0]);
    assert(partialImage.payload.width == 2 && partialImage.payload.height == 2);
    assert(storedValue(partialReader, 0, 0) == 0.0 && storedValue(partialReader, 0, 1) == 128.0);
    assert(!partialReader.value(1, 1));
    assert(sourceById(*partial, "source-part-0").payload.partBytes[0].size() == 4U);

    FixedTestSource fixed(128U);
    auto* const confidenceBase = fixed.data() + 16U;
    auto* const errorBase = fixed.data() + 64U;
    std::memcpy(confidenceBase, confidence, sizeof(confidence));
    std::memcpy(errorBase, error, sizeof(error));
    auto fixedConfidence = confidencePart; fixedConfidence.data = confidenceBase;
    auto fixedError = errorPart; fixedError.data = errorBase;
    diagnosticsOnly.originals = {fixedConfidence, fixedError};
    GraphicsFrameBuilder builder(fixed);
    anomalies = {}; first.reset();
    assert(adapter.convertStereoPartsToBuilder(diagnosticsOnly, profile, builder, {}, 1210U,
        &first, nullptr, &anomalies));
    assert(!first && anomalies.count == 0U);
    const auto fixedFrame = publishValid(builder);
    checkDiagnostics(fixedFrame);
    assert(sourceById(fixedFrame, "source-part-0").payload.partBytes[0].data() == confidenceBase);
    assert(sourceById(fixedFrame, "source-part-1").payload.partBytes[0].data() == errorBase);

    // No semantic guessing from PixelType or caller's resource labels.
    parts.intensity.componentType.reset();
    parts.originals = {parts.intensity, parts.disparity, unreportedPart};
    const auto absent = adapter.convertStereoParts(parts, profile, storage, 1204U);
    assert(absent && absent->images().size() == 1U);
    assert(imageById(*absent, "image").descriptor.capture.content == GraphicsContentKind::Unspecified);

    auto mini = profile;
    mini.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    parts.range = makeStereoPart(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
        3U, Pylon::ComponentType_Range);
    mini.coordinateScale = 0.0;
    parts.originals = {parts.intensity, parts.range};
    const auto rawRange = adapter.convertStereoParts(parts, mini, storage, 1205U);
    assert(rawRange && imageById(*rawRange, "range-raw").descriptor.capture.content == GraphicsContentKind::Range);
}

static void verifyReportedBlazeRoles()
{
    const std::uint16_t intensity[] = {0U, 12U, 128U, 65535U};
    const std::uint16_t confidence[] = {0U, 65535U};
    const std::uint16_t range[] = {0U, 1U, 2U, 3U};
    BlazeGraphicsFrameAdapter adapter;
    GraphicsLocalFrameContextSource storage;
    for (const auto confidenceType : {Pylon::PixelType_Confidence16, Pylon::PixelType_Mono16}) {
        for (const auto rangeType : {Pylon::PixelType_Coord3D_C16, Pylon::PixelType_Mono16}) {
            BlazeRangeSource source;
            source.width = source.height = 2;
            source.rangeAsImage = true;
            source.rangePixelType = rangeType;
            source.rawRange = {reinterpret_cast<const std::uint8_t*>(range), 4U, rangeType,
                sizeof(range), 2, 2, 0U};
            source.coordinates = reinterpret_cast<const std::uint8_t*>(range);
            source.coordinateStride = 4U; source.coordinateReadableBytes = sizeof(range);
            source.intensity = {reinterpret_cast<const std::uint8_t*>(intensity), 4U,
                Pylon::PixelType_Mono16, sizeof(intensity), 2, 2, 1U};
            source.confidence = {reinterpret_cast<const std::uint8_t*>(confidence), 4U,
                confidenceType, sizeof(confidence), 2, 1, 2U};
            source.hasIntensity = source.hasConfidence = true;
            source.originalParts = {
                makeStereoPart(range, sizeof(range), rangeType, 2, 2, 4, 0U, Pylon::ComponentType_Range),
                makeStereoPart(intensity, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4, 1U, Pylon::ComponentType_Intensity),
                makeStereoPart(confidence, sizeof(confidence), confidenceType, 2, 1, 4, 2U, Pylon::ComponentType_Confidence)
            };
            const auto check = [&](const GraphicsFrame& frame, const char* id, const char* part,
                                   const GraphicsContentKind role, const double last, const int y) {
                const auto& image = imageById(frame, id);
                assert(image.descriptor.capture.content == role);
                const auto& original = sourceById(frame, part);
                assert(original.descriptor.capture.content == role);
                assert(image.payload.channels[0].componentId == part);
                const auto reader = frame.read(image.payload.channels[0]);
                assert(reader.channel().type == GraphicsSampleType::Unsigned && reader.channel().bits == 16U);
                assert(storedValue(reader, 0, 0) == 0.0 && storedValue(reader, 1, y) == last);
            };
            const auto frame = adapter.convertSource(source, storage);
            assert(frame && !frame->hasRangeFrame() && frame->images().size() == 3U);
            check(*frame, "range-raw", "source-part-0", GraphicsContentKind::Range, 3.0, 1);
            check(*frame, "image", "source-part-1", GraphicsContentKind::Intensity, 65535.0, 1);
            check(*frame, "confidence", "source-part-2", GraphicsContentKind::Confidence, 65535.0, 0);
            source.originalParts[0].componentType = Pylon::ComponentType_Undefined;
            source.originalParts[1].componentType.reset();
            source.originalParts[2].componentType = Pylon::ComponentType_Undefined;
            const auto unreported = adapter.convertSource(source, storage);
            assert(unreported && unreported->images().size() == 3U);
            check(*unreported, "range-raw", "source-part-0", GraphicsContentKind::Unspecified, 3.0, 1);
            check(*unreported, "image", "source-part-1", GraphicsContentKind::Unspecified, 65535.0, 1);
            check(*unreported, "confidence", "source-part-2", GraphicsContentKind::Unspecified, 65535.0, 0);
        }
    }
}

static void verifyStereoMultipart(const PylonGraphicsFrameAdapter& adapter)
{
    const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    const std::uint16_t intensity[] = {100, 200, 300, 400};
    const std::uint16_t confidence[] = {7, 8, 9, 10};
    const std::uint16_t disparity[] = {16, 32, 64, 128};
    auto xyzPart = makeStereoPart(xyz, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 2, 2, 24,
        0U, Pylon::ComponentType_Range);
    auto intensityPart = makeStereoPart(intensity, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4,
        1U, Pylon::ComponentType_Intensity);
    auto confidencePart = makeStereoPart(confidence, sizeof(confidence), Pylon::PixelType_Confidence16, 2, 2, 4,
        2U, Pylon::ComponentType_Confidence);
    auto disparityPart = makeStereoPart(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
        3U, Pylon::ComponentType_Disparity);
    xyzPart.sourceId = 0x100000003ULL; xyzPart.offsetX = 0U; xyzPart.offsetY = 20U; xyzPart.paddingY = 0U;
    intensityPart.sourceId = 7U; intensityPart.offsetX = 15U; intensityPart.offsetY = 0U; intensityPart.paddingY = 0U;
    confidencePart.sourceId = 0U;

    const auto verifyOriginal = [](const GraphicsFrame& frame, const CameraStereoPartView& expected,
                                   const GraphicsContentKind content) {
        const auto id = "source-part-" + std::to_string(expected.index);
        const auto& original = sourceById(frame, id);
        assert(original.descriptor.displayName == "Original component");
        assert(original.payload.layout.source.componentType == expected.componentType);
        assert(original.descriptor.capture.content == content);
        assert(original.payload.layout.source.sourceId == expected.sourceId);
        assert(original.payload.layout.parts[0].source.reportedXOffset == expected.offsetX);
        assert(original.payload.layout.parts[0].source.reportedYOffset == expected.offsetY);
        assert(original.payload.layout.parts[0].source.reportedYPadding == expected.paddingY);
        assert(original.payload.layout.parts[0].source.partId == expected.index);
        assert(original.payload.layout.format->code == static_cast<std::uint32_t>(expected.pixelType));
        assert(original.payload.partBytes[0].size() == expected.bytes);
        assert(std::memcmp(original.payload.partBytes[0].data(), expected.data, expected.bytes) == 0);
        return original.payload.partBytes[0].data();
    };
    const auto hasBlazeCoordinateFacts = [](const GraphicsCaptureInfo& capture, const bool expected) {
        const auto* system = capture.attributes.find("Scan3dCoordinateSystem");
        const auto* unit = capture.attributes.find("Scan3dDistanceUnit");
        if (expected) {
            assert(system && system->type == GraphicsAttributeType::Text && system->text == "Cartesian");
            assert(unit && unit->type == GraphicsAttributeType::Text && unit->text == "Millimeter");
        } else {
            assert(!system && !unit);
        }
    };

    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    CameraStereoParts parts;
    parts.range = xyzPart;
    parts.intensity = intensityPart;
    parts.originals = {xyzPart, intensityPart, confidencePart};
    GraphicsLocalFrameContextSource storage;

    // Normal XYZ with direct intensity and confidence channels.
    {
        const auto frame = adapter.convertStereoParts(parts, profile, storage, 1101U);
        assert(frame && frame->sourceComponents().size() == 3U && frame->hasRangeFrame());
        verifyOriginal(*frame, xyzPart, GraphicsContentKind::Range);
        verifyOriginal(*frame, confidencePart, GraphicsContentKind::Confidence);
        const auto* const intensityBytes = verifyOriginal(*frame, intensityPart, GraphicsContentKind::Intensity);
        for (const auto& original : frame->sourceComponents())
            hasBlazeCoordinateFacts(original.descriptor.capture, false);
        const auto& image = imageById(*frame, "image");
        assert(image.descriptor.displayName == "Image" && image.descriptor.groupId == "primary");
        assert(image.descriptor.capture.content == GraphicsContentKind::Intensity);
        assert(image.descriptor.registration == GraphicsImageRegistration::Unregistered);
        assert(image.payload.width == 2 && image.payload.height == 2);
        assert(image.payload.channels[0].componentId == "source-part-1" && image.payload.channels[0].channel == 0U);
        assert(image.descriptor.derivedFromSources.empty());
        const auto intensityReader = frame->read(image.payload.channels[0]);
        assert(intensityReader.channel().type == GraphicsSampleType::Unsigned && intensityReader.channel().bits == 16U);
        assert(storedValue(intensityReader, 0, 0) == 100.0 && storedValue(intensityReader, 1, 1) == 400.0);
        (void)intensityBytes;

        const auto& range = firstRange(*frame);
        assert(range.descriptor.displayName == "Range" && range.descriptor.groupId == "primary");
        assert(range.payload.lengthUnit == GraphicsLengthUnit::Millimeter);
        assert(range.payload.xyCoordinateMode == RangeFrameXYCoordinateMode::ExplicitXY);
        assert(range.payload.x.samples.componentId == "source-part-0" && range.payload.x.samples.channel == 0U);
        assert(range.payload.y.samples.componentId == "source-part-0" && range.payload.y.samples.channel == 1U);
        assert(range.payload.z.samples.componentId == "source-part-0" && range.payload.z.samples.channel == 2U);
        assert(!range.payload.z.validity);
        assert(range.descriptor.derivedFromSources.empty());
        assert(physicalValue(*frame, range.payload.x, 1, 0) == 4.0);
        assert(physicalValue(*frame, range.payload.y, 1, 0) == 5.0);
        assert(physicalValue(*frame, range.payload.z, 1, 0) == 6.0);
        assert(physicalValue(*frame, range.payload.z, 0, 1) == 9.0);
        assert(range.payload.intensity.samples.componentId == "source-part-1");
        assert(range.payload.intensity.samples.channel == 0U);
        assert(range.payload.intensity.scale == 1.0 && range.payload.intensity.offset == 0.0);
        assert(physicalValue(*frame, range.payload.intensity, 1, 0) == 200.0);
        assert(!range.payload.color);
        assert(!range.payload.confidence);
        assert(range.payload.rangeField.id == "basler.xyz.z-coordinate");
        assert(range.payload.rangeField.displayName == "Z coordinate");
        assert(range.payload.rangeField.unitSymbol == "mm");
        assert(range.payload.rangeField.bitsPerSample == 32U);
        assert(range.payload.intensityField.id == "basler.intensity");
        assert(range.payload.intensityField.bitsPerSample == 16U);
        assert(range.payload.sensorType == "Basler Stereo mini");
        assert(range.initialView.has_value());
        assert(range.initialView->lookDirection == (std::array<double, 3>{0.0, 0.0, 1.0}));
        assert(range.initialView->viewUp == (std::array<double, 3>{0.0, -1.0, 0.0}));
        assert(range.initialView->distanceScale == 1.15 && !range.initialView->parallelProjection);
        assert(frame->pointClouds().empty());
    }
    // End-of-image padding stays raw; typed rows read only the reported grid.
    {
        const std::uint16_t paddedIntensity[] = {100U, 200U, 300U, 400U, 0xbeefU};
        auto padded = intensityPart;
        padded.data = paddedIntensity; padded.bytes = sizeof(paddedIntensity); padded.paddingY = 2U;
        auto input = parts;
        input.intensity = padded;
        input.originals = {xyzPart, padded, confidencePart};
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1113U);
        assert(frame && frame->hasImage() && frame->hasRangeFrame());
        const auto* const sourceBytes = verifyOriginal(*frame, padded, GraphicsContentKind::Intensity);
        assert(std::memcmp(sourceBytes, paddedIntensity, sizeof(paddedIntensity)) == 0);
        const auto& image = imageById(*frame, "image");
        assert(image.payload.width == 2 && image.payload.height == 2);
        const auto reader = frame->read(image.payload.channels[0]);
        assert(storedValue(reader, 0, 0) == 100.0 && storedValue(reader, 1, 1) == 400.0);
        assert(physicalValue(*frame, firstRange(*frame).payload.intensity, 1, 1) == 400.0);
    }
    // Unsupported intensity format keeps the original bytes only.
    {
        const std::uint8_t customBytes[] = {0x35U, 0xacU};
        auto custom = makeStereoPart(customBytes, sizeof(customBytes), Pylon::PixelType_Mono1packed, 8, 2, 1,
            1U, Pylon::ComponentType_Intensity);
        auto input = parts;
        input.intensity = custom;
        input.originals = {xyzPart, custom, confidencePart};
        PylonFrameAnomalies anomalies;
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1104U, nullptr, nullptr, nullptr, &anomalies);
        assert(frame && frame->hasRangeFrame() && frame->images().empty());
        assert(frame->sourceComponents().size() == 3U);
        assert(hasSourceAnomaly(anomalies, PylonRangeRejection::Reason::UnsupportedFormat, 1U));
        verifyOriginal(*frame, custom, GraphicsContentKind::Intensity);
        assert(!firstRange(*frame).payload.intensity);
    }
    // Calibrated Stereo mini depth: uint16 channel calibration plus computed X/Y.
    {
        const std::uint16_t depthValues[] = {0, 2, 4, 6};
        auto depthPart = makeStereoPart(depthValues, sizeof(depthValues), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
            0U, Pylon::ComponentType_Range);
        auto depthProfile = profile;
        depthProfile.coordinateScale = 0.5;
        depthProfile.coordinateOffset = 1.0;
        depthProfile.focalLength = 100.0;
        depthProfile.principalPointU = 1.0;
        depthProfile.principalPointV = 1.0;
        CameraStereoParts input;
        input.range = depthPart;
        input.intensity = intensityPart;
        input.originals = {depthPart, intensityPart};
        const auto frame = adapter.convertStereoParts(input, depthProfile, storage, 1110U);
        assert(frame && frame->hasImage() && frame->hasRangeFrame());
        const auto& range = firstRange(*frame);
        assert(range.payload.z.samples.componentId == "source-part-0" && range.payload.z.samples.channel == 0U);
        assert(range.payload.z.scale == 0.5 && range.payload.z.offset == 1.0);
        assert(range.payload.z.invalidValue && *range.payload.z.invalidValue == 0.0);
        assert(range.descriptor.derivedFromSources.size() == 1U
            && range.descriptor.derivedFromSources.front().sourceComponentId == "source-part-0");
        assert(range.payload.lengthUnit == GraphicsLengthUnit::Millimeter);
        assert(range.payload.xyCoordinateMode == RangeFrameXYCoordinateMode::ExplicitXY);
        const auto zReader = frame->read(range.payload.z);
        assert(zReader.samples().channel().bits == 16U);
        assert(*zReader.value(0, 0) == 0.0 && !zReader.physical(0, 0).has_value());
        assert(*zReader.value(1, 0) == 2.0 && *zReader.physical(1, 0) == 2.0);
        assert(*zReader.physical(0, 1) == 3.0);
        assert(!hasPhysical(*frame, range.payload.x, 0, 0));
        assert(!hasPhysical(*frame, range.payload.y, 0, 0));
        assert(std::abs(physicalValue(*frame, range.payload.x, 1, 0)) < 1e-7);
        assert(std::abs(physicalValue(*frame, range.payload.y, 1, 0) - (-0.02)) < 1e-6);
        assert(std::abs(physicalValue(*frame, range.payload.x, 0, 1) - (-0.03)) < 1e-6);
        assert(std::abs(physicalValue(*frame, range.payload.y, 0, 1)) < 1e-7);
        assert(range.payload.rangeField.id == "basler.depth" && range.payload.rangeField.bitsPerSample == 16U);
    }
    // A calibrated depth that is not above zero is no measurement.
    {
        const std::uint16_t depthValues[] = {0, 2, 4, 6};
        auto depthPart = makeStereoPart(depthValues, sizeof(depthValues), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
            0U, Pylon::ComponentType_Range);
        auto depthProfile = profile;
        depthProfile.coordinateScale = 0.5; depthProfile.coordinateOffset = -2.0; depthProfile.focalLength = 100.0;
        CameraStereoParts input;
        input.range = depthPart;
        input.originals = {depthPart};
        const auto frame = adapter.convertStereoParts(input, depthProfile, storage, 1114U);
        assert(frame && frame->hasRangeFrame());
        const auto& range = firstRange(*frame);
        assert(range.payload.z.validity && range.payload.z.samples.componentId == "source-part-0");
        assert(!hasPhysical(*frame, range.payload.z, 0, 0) && !hasPhysical(*frame, range.payload.z, 1, 0));
        assert(!hasPhysical(*frame, range.payload.z, 0, 1) && physicalValue(*frame, range.payload.z, 1, 1) == 1.0);
        assert(!hasPhysical(*frame, range.payload.x, 0, 1) && hasPhysical(*frame, range.payload.x, 1, 1));
    }
    // An intensity or color image of another size gives each range pixel its nearest original number.
    {
        const std::uint16_t large[] = {1000, 1001, 1002, 1003, 1010, 1011, 1012, 1013,
                                       1020, 1021, 1022, 1023, 1030, 1031, 1032, 60033};
        auto input = parts;
        input.intensity = makeStereoPart(large, sizeof(large), Pylon::PixelType_Mono16, 4, 4, 8,
            1U, Pylon::ComponentType_Intensity);
        input.originals = {xyzPart, input.intensity, confidencePart};
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1115U);
        assert(frame && frame->hasRangeFrame());
        const auto& range = firstRange(*frame);
        assert(range.payload.intensity.samples.componentId == "range.samples");
        assert(frame->read(range.payload.intensity).samples().channel().bits == 16U);
        assert(physicalValue(*frame, range.payload.intensity, 0, 0) == 1000.0);
        assert(physicalValue(*frame, range.payload.intensity, 1, 0) == 1002.0);
        assert(physicalValue(*frame, range.payload.intensity, 0, 1) == 1020.0);
        assert(physicalValue(*frame, range.payload.intensity, 1, 1) == 1022.0);
        assert(range.descriptor.derivedFromSources.size() == 1U
            && range.descriptor.derivedFromSources.front().sourceComponentId == "source-part-1");
        assert(imageById(*frame, "image").payload.width == 4);

        // Without all of its bytes there is no number for some pixels, so the range gets none.
        input.intensity.bytes = 8U;
        input.originals = {xyzPart, input.intensity, confidencePart};
        const auto incomplete = adapter.convertStereoParts(input, profile, storage, 1116U);
        assert(incomplete && incomplete->hasRangeFrame() && !firstRange(*incomplete).payload.intensity);

        const std::uint8_t pixels[] = {1, 2, 3, 4, 5, 6, 7, 8};
        input.intensity = makeStereoPart(pixels, sizeof(pixels), Pylon::PixelType_RGBA8packed, 2, 1, 8,
            1U, Pylon::ComponentType_Intensity);
        input.originals = {xyzPart, input.intensity, confidencePart};
        const auto colored = adapter.convertStereoParts(input, profile, storage, 1117U);
        assert(colored && colored->hasRangeFrame());
        const auto& color = firstRange(*colored).payload.color;
        assert(color);
        const auto red = colored->read(color.red);
        const auto blue = colored->read(color.blue);
        assert(storedValue(red, 0, 0) == 1.0 && storedValue(red, 1, 1) == 5.0);
        assert(storedValue(blue, 0, 1) == 3.0 && storedValue(blue, 1, 0) == 7.0);
    }
    // Stereo ace disparity: depth and derived X/Y stay computed.
    {
        auto aceProfile = profile;
        aceProfile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
        aceProfile.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
        aceProfile.coordinateScale = 0.5; aceProfile.coordinateOffset = 0.0;
        aceProfile.baseline = 0.1; aceProfile.focalLength = 100.0;
        aceProfile.principalPointU = 0.0; aceProfile.principalPointV = 0.0;
        CameraStereoParts input;
        input.intensity = intensityPart;
        input.disparity = disparityPart;
        input.originals = {intensityPart, confidencePart, disparityPart};
        const auto frame = adapter.convertStereoParts(input, aceProfile, storage, 1102U);
        assert(frame && frame->hasRangeFrame() && frame->sourceComponents().size() == 4U);
        assert(sourceById(*frame, "range.samples").payload.layout.channels.size() == 3U);
        verifyOriginal(*frame, disparityPart, GraphicsContentKind::Disparity);
        verifyOriginal(*frame, confidencePart, GraphicsContentKind::Confidence);
        const auto& range = firstRange(*frame);
        assert(range.descriptor.derivedFromSources.size() == 1U
            && range.descriptor.derivedFromSources.front().sourceComponentId == "source-part-3");
        assert(range.payload.rangeField.id == "basler.stereo-ace.depth");
        assert(range.payload.rangeField.bitsPerSample == 32U);
        assert(std::abs(physicalValue(*frame, range.payload.z, 0, 0) - 1250.0) < 0.01);
        assert(std::abs(physicalValue(*frame, range.payload.x, 0, 0) - 6.25) < 0.01);
        assert(std::abs(physicalValue(*frame, range.payload.y, 0, 0) - 6.25) < 0.01);
        assert(!range.initialView.has_value());
        assert(!range.payload.z.validity);
        assert(frame->images().front().descriptor.registration == GraphicsImageRegistration::Unregistered);
    }
    // Missing or invalid calibration publishes the original C16 bytes as a raw image.
    for (const bool missing : {false, true}) {
        const std::uint16_t depth[] = {5, 6, 7, 8};
        auto depthPart = makeStereoPart(depth, sizeof(depth), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
            0U, Pylon::ComponentType_Range);
        auto uncalibrated = profile;
        if (missing) {
            uncalibrated.coordinateScale = 0.0; uncalibrated.focalLength = 0.0; uncalibrated.baseline = 0.0;
        } else {
            uncalibrated.coordinateScale = 0.5; uncalibrated.focalLength = 0.0; uncalibrated.baseline = 0.0;
        }
        CameraStereoParts input;
        input.range = depthPart;
        input.intensity = intensityPart;
        input.originals = {depthPart, intensityPart};
        PylonFrameAnomalies anomalies;
        const auto frame = adapter.convertStereoParts(input, uncalibrated, storage, 1111U,
            nullptr, nullptr, nullptr, &anomalies);
        assert(frame && !frame->hasRangeFrame() && frame->images().size() == 2U);
        const auto expected = missing ? PylonRangeRejection::Reason::MissingCalibration
                                      : PylonRangeRejection::Reason::InvalidCalibration;
        assert(hasSourceAnomaly(anomalies, expected, 0U));
        const auto& raw = imageById(*frame, "range-raw");
        assert(raw.descriptor.displayName == "Range" && raw.payload.width == 2 && raw.payload.height == 2);
        assert(raw.payload.channels[0].componentId == "source-part-0");
        assert(raw.descriptor.derivedFromSources.empty());
        const auto reader = frame->read(raw.payload.channels[0]);
        assert(storedValue(reader, 0, 0) == 5.0 && storedValue(reader, 1, 0) == 6.0);
        assert(storedValue(reader, 0, 1) == 7.0 && storedValue(reader, 1, 1) == 8.0);
    }
    // Truncated and short-stride XYZ frames keep the stored bytes and report the damage.
    {
        auto input = parts;
        input.range.bytes = 36U;
        input.originals = {input.range, intensityPart, confidencePart};
        PylonFrameAnomalies anomalies;
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1200U,
            nullptr, nullptr, nullptr, &anomalies);
        assert(frame && frame->hasRangeFrame());
        assert(hasSourceAnomaly(anomalies, PylonRangeRejection::Reason::TruncatedData, 0U));
        const auto& range = firstRange(*frame);
        assert(physicalValue(*frame, range.payload.z, 0, 0) == 3.0);
        assert(physicalValue(*frame, range.payload.z, 0, 1) == 9.0);
        assert(!hasPhysical(*frame, range.payload.z, 1, 1));
        assert(sourceById(*frame, "source-part-0").payload.partBytes[0].size() == 36U);
    }
    {
        auto input = parts;
        input.range.stride = 2U;
        input.originals = {input.range, intensityPart, confidencePart};
        PylonFrameAnomalies anomalies;
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1201U,
            nullptr, nullptr, nullptr, &anomalies);
        assert(frame && frame->hasRangeFrame());
        assert(hasSourceAnomaly(anomalies, PylonRangeRejection::Reason::StrideBelowMinimum, 0U));
        const auto& range = firstRange(*frame);
        const auto reader = frame->read(range.payload.z);
        assert(!reader);
        assert(sourceById(*frame, "source-part-0").payload.partBytes[0].size() == sizeof(xyz));
    }
    // Padded rows keep the padding in the original and read only the grid.
    {
        const float paddedXyz[] = {1, 2, 3, 4, 5, 6, 0, 7, 8, 9, 10, 11, 12, 0};
        auto paddedPart = xyzPart;
        paddedPart.data = paddedXyz; paddedPart.bytes = sizeof(paddedXyz); paddedPart.stride = 28U;
        auto input = parts;
        input.range = paddedPart;
        input.originals = {paddedPart, intensityPart, confidencePart};
        PylonFrameAnomalies anomalies;
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1202U,
            nullptr, nullptr, nullptr, &anomalies);
        assert(frame && frame->hasRangeFrame() && anomalies.count == 0U);
        const auto& range = firstRange(*frame);
        assert(physicalValue(*frame, range.payload.x, 1, 0) == 4.0);
        assert(physicalValue(*frame, range.payload.z, 1, 1) == 12.0);
        assert(sourceById(*frame, "source-part-0").payload.partBytes[0].size() == sizeof(paddedXyz));
    }
    // Stereo XYZ z <= 0 adds a validity mask only when such a sample exists.
    {
        const float mixed[] = {1, 2, 3, 4, 5, 0, 7, 8, 9, 10, 11, 12};
        auto mixedPart = xyzPart;
        mixedPart.data = mixed;
        auto input = parts;
        input.range = mixedPart;
        input.originals = {mixedPart, intensityPart, confidencePart};
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1203U);
        assert(frame && frame->hasRangeFrame());
        const auto& range = firstRange(*frame);
        assert(range.payload.z.validity);
        assert(range.descriptor.derivedFromSources.size() == 1U);
        assert(hasPhysical(*frame, range.payload.z, 0, 0));
        assert(!hasPhysical(*frame, range.payload.z, 1, 0));
        assert(hasPhysical(*frame, range.payload.z, 0, 1));
        assert(hasPhysical(*frame, range.payload.z, 1, 1));
    }
    // An unsupported intensity pixel type that is still a standard image (Bayer) displays.
    {
        const std::uint8_t bayer[] = {1, 2, 3, 4};
        auto bayerPart = makeStereoPart(bayer, sizeof(bayer), Pylon::PixelType_BayerGR8, 2, 2, 2,
            1U, Pylon::ComponentType_Intensity);
        auto input = parts;
        input.intensity = bayerPart;
        input.originals = {xyzPart, bayerPart, confidencePart};
        const auto frame = adapter.convertStereoParts(input, profile, storage, 1204U);
        assert(frame && frame->hasRangeFrame() && frame->images().size() == 1U);
        const auto& image = imageById(*frame, "image");
        const auto reader = readImageRole(*frame, image, GraphicsChannelRole::Mosaic);
        assert(storedValue(reader, 1, 1) == 4.0);
        assert(!firstRange(*frame).payload.intensity);
    }
}

static void verifyStereoSelectionAdmission(const PylonGraphicsFrameAdapter& adapter)
{
    const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    const std::uint16_t disparity[] = {16, 32, 64, 128};
    const std::uint16_t confidence[] = {7, 8, 9, 10};
    const std::uint8_t mono[] = {11, 22, 33, 44};
    const std::uint8_t raw[] = {0x35U, 0xacU};
    const auto part = [](const void* data, std::size_t bytes, Pylon::EPixelType type,
                         std::size_t width, std::size_t stride, std::uint32_t index, std::uint64_t componentType) {
        CameraStereoPartView value;
        value.valid = true; value.data = data; value.bytes = bytes; value.pixelType = type;
        value.width = width; value.height = 2U; value.hasStride = true; value.stride = stride;
        value.index = index; value.componentType = componentType;
        return value;
    };
    const auto xyzPart = part(xyz, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 2U, 24U, 0U, Pylon::ComponentType_Range);
    const auto disparityPart = part(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 2U, 4U, 1U, Pylon::ComponentType_Disparity);
    const auto confidencePart = part(confidence, sizeof(confidence), Pylon::PixelType_Confidence16, 2U, 4U, 2U, Pylon::ComponentType_Confidence);
    const auto rawImage = part(raw, sizeof(raw), Pylon::PixelType_Mono1packed, 8U, 1U, 3U, Pylon::ComponentType_Intensity);
    const auto monoImage = part(mono, sizeof(mono), Pylon::PixelType_Mono8, 2U, 2U, 3U, Pylon::ComponentType_Intensity);
    PylonScene3DProfile profile;
    profile.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
    profile.coordinateScale = 1.0; profile.baseline = 1.0; profile.focalLength = 1.0;
    for (const auto family : {PylonScene3DProfile::DeviceFamily::StereoMini,
                              PylonScene3DProfile::DeviceFamily::StereoAce}) {
        profile.family = family;
        const bool ace = family == PylonScene3DProfile::DeviceFamily::StereoAce;
        const auto& alternate = ace ? xyzPart : disparityPart;
        for (const bool reportedInventory : {false, true}) {
            CameraStereoParts input;
            if (ace) input.range = alternate; else input.disparity = alternate;
            if (reportedInventory) input.originals = {alternate, confidencePart};
            BudgetSource noSamples;
            GraphicsFrameError error = GraphicsFrameError::NoError;
            PylonFrameAnomalies anomalies;
            std::optional<PylonRangeRejection> first;
            const auto none = adapter.convertStereoParts(input, profile, noSamples, 1114U, &first, &error, nullptr, &anomalies);
            const bool diagnosticOnly = ace && reportedInventory;
            if (diagnosticOnly) {
                assert(none && noSamples.calls == 1U && noSamples.allocator->reserves == 1U);
                assert(error == GraphicsFrameError::NoError && !none->hasRangeFrame() && none->images().size() == 1U);
                const auto& image = imageById(*none, "confidence");
                assert(image.descriptor.capture.content == GraphicsContentKind::Confidence);
                assert(storedValue(none->read(image.payload.channels[0]), 1, 1) == 10.0);
                assert(!first && anomalies.count == 0U);
            } else {
                assert(!none && noSamples.calls == 0U && noSamples.allocator->reserves == 0U);
                assert(error == GraphicsFrameError::InvalidInput);
                assert(first && first->reason == PylonRangeRejection::Reason::MissingRange);
                assert(anomalies.count >= 1U);
            }
            for (const auto* selected : {&rawImage, &monoImage}) {
                auto partial = input;
                partial.intensity = *selected;
                if (reportedInventory) partial.originals.push_back(*selected);
                BudgetSource admitted;
                error = GraphicsFrameError::NoError;
                const auto frame = adapter.convertStereoParts(partial, profile, admitted, 1115U, nullptr, &error);
                assert(frame && !frame->hasRangeFrame() && error == GraphicsFrameError::NoError);
                assert(admitted.calls == 1U && admitted.allocator->reserves == 1U);
                assert(frame->sourceComponents().size() == (reportedInventory ? 3U : 2U));
                const auto selectedId = "source-part-" + std::to_string(selected->index);
                const auto& original = sourceById(*frame, selectedId);
                assert(original.payload.partBytes[0].size() == selected->bytes);
                assert(std::memcmp(original.payload.partBytes[0].data(), selected->data, selected->bytes) == 0);
                if (selected == &rawImage) {
                    assert(frame->hasImage() == diagnosticOnly);
                    if (diagnosticOnly)
                        assert(imageById(*frame, "confidence").descriptor.capture.content == GraphicsContentKind::Confidence);
                    assert(original.payload.layout.format
                        && original.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono1packed));
                } else {
                    assert(frame->hasImage());
                    const auto& image = imageById(*frame, "image");
                    assert(image.payload.channels[0].componentId == selectedId);
                    assert(std::memcmp(original.payload.partBytes[0].data(), selected->data, selected->bytes) == 0);
                    const auto reader = frame->read(image.payload.channels[0]);
                    assert(storedValue(reader, 1, 1) == 44.0);
                }
            }
        }
    }
    // Padded disparity rows keep the grid values.
    {
        const std::uint16_t paddedDisparity[6] = {1, 2, 0, 3, 4, 0};
        auto selected = disparityPart;
        selected.data = paddedDisparity; selected.bytes = sizeof(paddedDisparity); selected.stride = 6U;
        CameraStereoParts input;
        input.disparity = selected;
        input.intensity = monoImage;
        input.originals = {selected, monoImage};
        auto aceProfile = profile;
        aceProfile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
        aceProfile.baseline = 1.0; aceProfile.focalLength = 1.0;
        PylonFrameAnomalies anomalies;
        GraphicsLocalFrameContextSource paddedStorage;
        const auto frame = adapter.convertStereoParts(input, aceProfile, paddedStorage,
            1205U, nullptr, nullptr, nullptr, &anomalies);
        assert(frame && frame->hasRangeFrame() && anomalies.count == 0U);
        const auto& range = firstRange(*frame);
        assert(std::abs(physicalValue(*frame, range.payload.z, 1, 0) - 500.0) < 0.01);
        assert(std::abs(physicalValue(*frame, range.payload.z, 0, 1) - 1000.0 / 3.0) < 0.01);
        assert(std::abs(physicalValue(*frame, range.payload.z, 1, 1) - 250.0) < 0.01);
    }
}

// ---------------------------------------------------------------------------
// Blaze tests

static void verifyBlazeFiniteMarker()
{
    const float points[] = {0.F,0.F,0.F, 0.F,0.F,1500.F};
    const auto makeSource = [&](const float* data) {
        BlazeRangeSource source;
        source.coordinates = reinterpret_cast<const std::uint8_t*>(data);
        source.coordinateStride = sizeof(points); source.coordinateReadableBytes = sizeof(points);
        source.width = 2; source.height = 1;
        return source;
    };
    GraphicsLocalFrameContextSource storage;
    auto source = makeSource(points);
    source.invalidTuple = std::array<double, 3>{0.,0.,0.};
    const auto result = BlazeGraphicsFrameAdapter{}.convertSource(source, storage);
    assert(result && result->hasRangeFrame());
    const auto& range = firstRange(*result);
    assert(physicalValue(*result, range.payload.z, 1, 0) == 1500.0);
    assert(physicalValue(*result, range.payload.x, 1, 0) == 0.0);
    assert(!hasPhysical(*result, range.payload.z, 0, 0));
    assert(!hasPhysical(*result, range.payload.x, 0, 0));
    assert(!hasPhysical(*result, range.payload.y, 0, 0));
    const auto& original = sourceById(*result, "source-part-0");
    assert(original.payload.partBytes[0].size() == sizeof(points));
    assert(std::memcmp(original.payload.partBytes[0].data(), points, sizeof(points)) == 0);
    assert(storedValue(result->read(range.payload.z.samples), 0, 0) == 0.0);
    const auto* marker = original.descriptor.capture.attributes.find("Scan3dInvalidDataValue[CoordinateC]");
    assert(marker && marker->type == GraphicsAttributeType::Real && marker->real == 0.0);
    assert(range.descriptor.capture.attributes.find("Scan3dInvalidDataFlag"));
    FixedTestSource fixed(1024U);
    auto* fixedData = fixed.data() + 64U;
    std::memcpy(fixedData, points, sizeof(points));
    auto fixedSource = makeSource(reinterpret_cast<const float*>(fixedData));
    fixedSource.invalidTuple = source.invalidTuple;
    GraphicsFrameBuilder fixedBuilder(fixed);
    assert(BlazeGraphicsFrameAdapter{}.convertSourceToBuilder(fixedSource, fixedBuilder));
    const auto fixedFrame = publishValid(fixedBuilder);
    assert(sourceById(fixedFrame, "source-part-0").payload.partBytes[0].data() == fixedData);
    assert(!hasPhysical(fixedFrame, firstRange(fixedFrame).payload.z, 0, 0));
    assert(physicalValue(fixedFrame, firstRange(fixedFrame).payload.z, 1, 0) == 1500.0);
    // No reported marker: do not assume zero is missing.
    source.invalidTuple.reset();
    const auto unreported = BlazeGraphicsFrameAdapter{}.convertSource(source, storage);
    assert(unreported && physicalValue(*unreported, firstRange(*unreported).payload.z, 0, 0) == 0.0);
    // Independent finite per-axis marker values and one non-matching valid coordinate.
    const float custom[] = {-10.F,-20.F,-30.F, -10.F,-20.F,100.F};
    source = makeSource(custom);
    source.invalidTuple = std::array<double, 3>{-10.,-20.,-30.};
    const auto customFrame = BlazeGraphicsFrameAdapter{}.convertSource(source, storage);
    assert(customFrame && !hasPhysical(*customFrame, firstRange(*customFrame).payload.z, 0, 0));
    assert(physicalValue(*customFrame, firstRange(*customFrame).payload.x, 1, 0) == -10.0);
    // All-NaN marker is already covered by the standard field reader.
    const auto nan = std::numeric_limits<float>::quiet_NaN();
    const float nonfinite[] = {nan,nan,nan, 0.F,0.F,1500.F};
    source = makeSource(nonfinite); source.invalidTuple = std::array<double, 3>{nan,nan,nan};
    const auto nanFrame = BlazeGraphicsFrameAdapter{}.convertSource(source, storage);
    assert(nanFrame && !hasPhysical(*nanFrame, firstRange(*nanFrame).payload.z, 0, 0));
    assert(!firstRange(*nanFrame).payload.z.validity);
}

static void verifyBlazeMarkerReadback()
{
    RegisterPort port;
    port.axisMarkers = std::array<double, 3>{-10.,-20.,-30.};
    // The normal GenApi public read path uses mutable selectors and a Boolean
    // flag; use literal nodes for the fixture, with a real register marker.
    std::string xml = captureSettingsXml;
    const auto at = xml.find("<Port Name=\"Device\"/>");
    assert(at != std::string::npos);
    xml.insert(at, R"(<Enumeration Name="ComponentSelector"><EnumEntry Name="Intensity"><Value>0</Value></EnumEntry><EnumEntry Name="Range"><Value>1</Value></EnumEntry><pValue>ComponentValue</pValue></Enumeration>
<Integer Name="ComponentValue"><Value>0</Value><Min>0</Min><Max>1</Max></Integer>
<Enumeration Name="Scan3dCoordinateSelector"><EnumEntry Name="CoordinateA"><Value>0</Value></EnumEntry><EnumEntry Name="CoordinateB"><Value>1</Value></EnumEntry><EnumEntry Name="CoordinateC"><Value>2</Value></EnumEntry><pValue>AxisValue</pValue></Enumeration>
<Integer Name="AxisValue"><Value>1</Value><Min>0</Min><Max>2</Max></Integer>
<Boolean Name="Scan3dInvalidDataFlag"><pValue>FlagValue</pValue><OnValue>1</OnValue><OffValue>0</OffValue></Boolean>
<Integer Name="FlagValue"><Value>1</Value><Min>0</Min><Max>1</Max></Integer>
<FloatReg Name="Scan3dInvalidDataValue"><Address>48</Address><pIndex Offset="8">AxisValue</pIndex><Length>8</Length><AccessMode>RO</AccessMode><pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess></FloatReg>)");
    GenApi::CNodeMapRef nodes("Device");
    nodes._LoadXMLFromString(xml.c_str());
    assert(nodes._Connect(&port, "Device"));
    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::Blaze;
    profile.geometry = PylonScene3DProfile::GeometryKind::DirectXyzRange;
    const auto read = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", profile);
    assert(read.profile.blazeInvalidTuple == *port.axisMarkers);
    assert(Pylon::CEnumParameter(*nodes._Ptr, "ComponentSelector").GetValue() == "Intensity");
    assert(Pylon::CEnumParameter(*nodes._Ptr, "Scan3dCoordinateSelector").GetValue() == "CoordinateB");
    Pylon::CBooleanParameter(*nodes._Ptr, "Scan3dInvalidDataFlag").SetValue(false);
    assert(!CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", read.profile).profile.blazeInvalidTuple);
    Pylon::CBooleanParameter(*nodes._Ptr, "Scan3dInvalidDataFlag").SetValue(true);
    port.refused = {RegisterPort::offset + 8};
    assert(!CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", read.profile).profile.blazeInvalidTuple);
}

static void verifyBlazeMultipart()
{
    const float coordinates[] = {
        1.0F, 2.0F, 3.0F,
        4.0F, 5.0F, 6.0F,
        7.0F, 8.0F, 9.0F,
        std::numeric_limits<float>::quiet_NaN(), 11.0F, 12.0F};
    const std::uint16_t intensitySamples[] = {100U, 200U, 300U, 400U};
    const std::uint16_t confidenceSamples[] = {7U, 8U, 9U, 10U};
    BlazeRangeSource source;
    source.coordinates = reinterpret_cast<const std::uint8_t*>(coordinates);
    source.coordinateStride = sizeof(float) * 3U * 2U;
    source.coordinateReadableBytes = sizeof(coordinates);
    source.width = 2; source.height = 2;
    source.intensity.data = reinterpret_cast<const std::uint8_t*>(intensitySamples);
    source.intensity.stride = sizeof(std::uint16_t) * 2U;
    source.intensity.pixelType = Pylon::PixelType_Mono16;
    source.hasIntensity = true;
    source.confidence.data = reinterpret_cast<const std::uint8_t*>(confidenceSamples);
    source.confidence.stride = sizeof(std::uint16_t) * 2U;
    source.confidence.pixelType = Pylon::PixelType_Confidence16;
    source.hasConfidence = true;
    source.intensity.readableBytes = sizeof(intensitySamples);
    source.confidence.readableBytes = sizeof(confidenceSamples);

    std::size_t storageCalls = 0U;
    std::shared_ptr<std::uint8_t> storageBlock;
    auto storage = testContext([&](const std::size_t bytes) {
        ++storageCalls;
        storageBlock = std::shared_ptr<std::uint8_t>(new std::uint8_t[bytes], std::default_delete<std::uint8_t[]>());
        return storageBlock;
    });
    BlazeGraphicsFrameAdapter blaze;
    TrackedContextSource frameSource(storage);
    const auto scene = blaze.convertSource(source, frameSource);
    assert(scene.has_value() && scene->hasRangeFrame() && scene->sourceComponents().size() == 3U);
    assert(scene->images().size() == 1U && scene->pointClouds().empty());
    assert(scene->ranges().size() == 1U);
    assert(frameSource.calls == 1U && storageCalls == 1U && storageBlock != nullptr);
    const auto& range = firstRange(*scene);
    assert(range.payload.lengthUnit == GraphicsLengthUnit::Millimeter);
    assert(range.payload.xyCoordinateMode == RangeFrameXYCoordinateMode::ExplicitXY);
    assert(range.payload.x.samples.componentId == "source-part-0" && range.payload.x.samples.channel == 0U);
    assert(range.payload.y.samples.componentId == "source-part-0" && range.payload.y.samples.channel == 1U);
    assert(range.payload.z.samples.componentId == "source-part-0" && range.payload.z.samples.channel == 2U);
    assert(!range.payload.z.validity);
    assert(range.descriptor.derivedFromSources.empty());
    assert(physicalValue(*scene, range.payload.x, 0, 0) == 1.0);
    assert(physicalValue(*scene, range.payload.y, 0, 0) == 2.0);
    assert(physicalValue(*scene, range.payload.z, 0, 0) == 3.0);
    assert(physicalValue(*scene, range.payload.x, 0, 1) == 7.0);
    // Row-major coordinates: index 3 is (1,1) with NaN X.
    assert(!hasPhysical(*scene, range.payload.x, 1, 1));
    assert(physicalValue(*scene, range.payload.y, 1, 1) == 11.0);
    assert(physicalValue(*scene, range.payload.z, 1, 1) == 12.0);
    assert(range.payload.rangeField.id == "basler.blaze.z-coordinate");
    assert(range.payload.rangeField.displayName == "Z coordinate");
    assert(range.payload.rangeField.unitSymbol == "mm");
    assert(range.payload.rangeField.bitsPerSample == 32U);
    assert(range.payload.rangeField.domain == MeasurementValueDomain::Calibrated);
    assert(range.payload.intensityField.id == "basler.blaze.intensity");
    assert(range.payload.intensityField.bitsPerSample == 16U);
    assert(range.payload.confidenceField.id == "basler.blaze.confidence");
    assert(range.payload.confidenceField.bitsPerSample == 16U);
    assert(range.payload.sensorType == "Basler blaze");
    assert(range.initialView.has_value());
    assert(range.initialView->lookDirection == (std::array<double, 3>{0.0, 0.0, 1.0}));
    assert(range.initialView->viewUp == (std::array<double, 3>{0.0, -1.0, 0.0}));
    assert(range.initialView->distanceScale == 1.0 && !range.initialView->parallelProjection);
    const auto intensityRef = range.payload.intensity.samples;
    const auto confidenceRef = range.payload.confidence.samples;
    assert(intensityRef.componentId == "src-intensity" && intensityRef.channel == 0U);
    assert(confidenceRef.componentId == "src-confidence" && confidenceRef.channel == 0U);
    assert(range.payload.color.red == intensityRef);
    assert(range.payload.color.green == intensityRef);
    assert(range.payload.color.blue == intensityRef);
    const auto intensityReader = scene->read(intensityRef);
    assert(intensityReader.channel().type == GraphicsSampleType::Unsigned && intensityReader.channel().bits == 16U);
    assert(storedValue(intensityReader, 0, 0) == 100.0 && storedValue(intensityReader, 1, 0) == 200.0);
    assert(storedValue(intensityReader, 0, 1) == 300.0 && storedValue(intensityReader, 1, 1) == 400.0);
    const auto confidenceReader = scene->read(confidenceRef);
    assert(confidenceReader.channel().type == GraphicsSampleType::Unsigned && confidenceReader.channel().bits == 16U);
    assert(storedValue(confidenceReader, 0, 0) == 7.0 && storedValue(confidenceReader, 1, 1) == 10.0);
    const auto colorReader = scene->read(range.payload.color.red);
    assert(storedValue(colorReader, 0, 0) == 100.0 && storedValue(colorReader, 1, 1) == 400.0);
    const auto& image = imageById(*scene, "image");
    assert(image.descriptor.displayName == "Intensity" && image.descriptor.groupId == "primary");
    assert(image.payload.width == 2 && image.payload.height == 2);
    assert(image.payload.channels[0].componentId == "src-intensity");
    assert(image.descriptor.registration == GraphicsImageRegistration::RegisteredToRange);
    assert(image.descriptor.registeredResourceId == "range");
    assert(scene->hasRangeFrame());
    // All original samples were copied once into the frame block.
    const auto* const blockBegin = storageBlock.get();
    const auto* const blockEnd = blockBegin + frameSource.requestedBytes;
    for (const auto& original : scene->sourceComponents()) {
        const auto* const p = original.payload.partBytes[0].data();
        assert(p >= blockBegin && p < blockEnd);
    }
    assert(frameSource.requestedBytes == sizeof(coordinates) + sizeof(intensitySamples) + sizeof(confidenceSamples));

    // Padded scalar rows: both the range field and the image skip the row padding.
    {
        const std::uint16_t padded[] = {1U, 2U, 0U, 4U, 5U, 0U};
        BlazeRangeSource paddedSource = source;
        paddedSource.intensity.data = reinterpret_cast<const std::uint8_t*>(padded);
        paddedSource.intensity.stride = 6U;
        paddedSource.intensity.readableBytes = sizeof(padded);
        paddedSource.intensity.width = 2;
        paddedSource.intensity.height = 2;
        paddedSource.hasConfidence = false;
        paddedSource.originalParts.clear();
        PylonFrameAnomalies paddedAnomalies;
        GraphicsLocalFrameContextSource local;
        const auto paddedFrame = blaze.convertSource(paddedSource, local, 81U, nullptr, &paddedAnomalies);
        assert(paddedFrame && paddedFrame->hasRangeFrame() && paddedAnomalies.count == 0U);
        const auto& paddedRange = firstRange(*paddedFrame);
        assert(physicalValue(*paddedFrame, paddedRange.payload.intensity, 0, 0) == 1.0);
        assert(physicalValue(*paddedFrame, paddedRange.payload.intensity, 1, 0) == 2.0);
        assert(physicalValue(*paddedFrame, paddedRange.payload.intensity, 0, 1) == 4.0);
        assert(physicalValue(*paddedFrame, paddedRange.payload.intensity, 1, 1) == 5.0);
        const auto reader = paddedFrame->read(imageById(*paddedFrame, "image").payload.channels[0]);
        assert(storedValue(reader, 0, 0) == 1.0 && storedValue(reader, 1, 1) == 5.0);
    }
    // Malformed rows, padding, wrapping and missing pieces.
    {
        std::optional<PylonRangeRejection> rejection;
        const auto retainedRange = blaze.convertSource(source, frameSource, 82U, &rejection);
        assert(retainedRange.has_value() && !rejection.has_value());
        BlazeRangeSource missing;
        missing.width = 2; missing.height = 2;
        rejection.reset();
        assert(!blaze.convertSource(missing, frameSource, 83U, &rejection).has_value());
        assert(rejection && rejection->reason == PylonRangeRejection::Reason::MissingData);
        assert(rejection->frameSequence == 83U && rejection->width == 2U && rejection->height == 2U);

        GraphicsLocalFrameContextSource local;
        auto shortStride = source;
        shortStride.coordinateStride = source.coordinateStride / 2U;
        shortStride.reportedCoordinateStride = shortStride.coordinateStride;
        rejection.reset();
        const auto fittedRange = blaze.convertSource(shortStride, local, 85U, &rejection);
        assert(fittedRange && fittedRange->hasRangeFrame());
        assert(rejection && rejection->reason == PylonRangeRejection::Reason::StrideBelowMinimum);
        assert(rejection->reportedStride == shortStride.reportedCoordinateStride);
        assert(rejection->effectiveStride == shortStride.coordinateStride);
        assert(rejection->minimumRowBytes == source.coordinateStride);
        assert(!fittedRange->read(firstRange(*fittedRange).payload.z));
        assert(sourceById(*fittedRange, "source-part-0").payload.partBytes[0].size() == sizeof(coordinates));

        auto shortData = source;
        shortData.coordinateReadableBytes = sizeof(float) * 4U;
        shortData.intensity.readableBytes = sizeof(std::uint16_t);
        rejection.reset();
        const auto fittedShort = blaze.convertSource(shortData, local, 86U, &rejection);
        assert(fittedShort && fittedShort->hasRangeFrame());
        assert(rejection && rejection->reason == PylonRangeRejection::Reason::TruncatedData);
        const auto& shortRange = firstRange(*fittedShort);
        assert(physicalValue(*fittedShort, shortRange.payload.z, 0, 0) == 3.0);
        assert(!hasPhysical(*fittedShort, shortRange.payload.z, 1, 0));
        assert(!hasPhysical(*fittedShort, shortRange.payload.z, 1, 1));
        assert(physicalValue(*fittedShort, shortRange.payload.intensity, 0, 0) == 100.0);
        assert(!hasPhysical(*fittedShort, shortRange.payload.intensity, 1, 0));

        auto different = source;
        different.intensity.width = 1; different.intensity.height = 2;
        different.intensity.stride = 2; different.intensity.readableBytes = 2;
        different.confidence.width = 3; different.confidence.height = 1;
        different.confidence.stride = 2; different.confidence.readableBytes = 2;
        PylonFrameAnomalies anomalies;
        rejection.reset();
        const auto independent = blaze.convertSource(different, local, 88U, &rejection, &anomalies);
        assert(independent && independent->hasRangeFrame() && independent->images().size() == 2U);
        assert(independent->images()[0].payload.width == 1 && independent->images()[0].payload.height == 2);
        assert(independent->images()[1].payload.width == 3 && independent->images()[1].payload.height == 1);
        assert(hasSourceAnomaly(anomalies, PylonRangeRejection::Reason::TruncatedData, 1U));
        assert(hasSourceAnomaly(anomalies, PylonRangeRejection::Reason::StrideBelowMinimum, 2U));
        const auto& independentRange = firstRange(*independent);
        assert(!independentRange.payload.intensity);
        assert(!independentRange.payload.confidence);
        assert(!independentRange.payload.color);
        assert(physicalValue(*independent, independentRange.payload.z, 0, 0) == 3.0);

        auto emptyIntensity = source;
        emptyIntensity.intensity.readableBytes = 0U;
        PylonFrameAnomalies emptyAnomalies;
        rejection.reset();
        const auto withoutIntensity = blaze.convertSource(emptyIntensity, local, 89U, &rejection, &emptyAnomalies);
        assert(withoutIntensity && withoutIntensity->hasRangeFrame());
        assert(!firstRange(*withoutIntensity).payload.intensity);
        assert(!firstRange(*withoutIntensity).payload.color);
        assert(firstRange(*withoutIntensity).payload.confidence.samples.componentId == "src-confidence");
        assert(emptyAnomalies.count == 1U && emptyAnomalies.entries[0].affectedPart == 1U
            && emptyAnomalies.entries[0].reason == PylonRangeRejection::Reason::MissingData);

        auto noRange = source;
        noRange.coordinates = nullptr; noRange.coordinateReadableBytes = 0U;
        rejection.reset();
        const auto auxOnly = blaze.convertSource(noRange, local, 87U, &rejection);
        assert(auxOnly && auxOnly->images().size() == 2U && !auxOnly->hasRangeFrame());
        assert(rejection && rejection->reason == PylonRangeRejection::Reason::MissingRange);
        assert(auxOnly->images().front().payload.channels[0].componentId == "src-intensity");

        auto oddRange = source;
        oddRange.rangeAsImage = true;
        std::uint8_t rawBytes[] = {1U, 2U, 3U};
        oddRange.rawRange = {rawBytes, 2U, Pylon::PixelType_BayerGR8, sizeof(rawBytes)};
        rejection.reset();
        const auto retainedRaw = blaze.convertSource(oddRange, local, 88U, &rejection);
        assert(retainedRaw && retainedRaw->images().size() == 2U && !retainedRaw->hasRangeFrame());
        assert(rejection.has_value());
        const auto& raw = sourceById(*retainedRaw, "source-part-0").payload;
        assert(raw.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_BayerGR8));
        assert(raw.partBytes[0].size() == sizeof(rawBytes));
        assert(std::memcmp(raw.partBytes[0].data(), rawBytes, sizeof(rawBytes)) == 0);
    }
    // A raw C16 range image refers to the coordinate channel.
    {
        const std::uint16_t rawRange[] = {16, 32, 64, 128};
        BlazeRangeSource rawBlaze;
        rawBlaze.width = rawBlaze.height = 2;
        rawBlaze.rangeAsImage = true;
        rawBlaze.rawRange = {reinterpret_cast<const std::uint8_t*>(rawRange), 4U,
            Pylon::PixelType_Coord3D_C16, sizeof(rawRange), 2, 2, 0U};
        GraphicsLocalFrameContextSource local;
        const auto rawFrame = blaze.convertSource(rawBlaze, local, 1105U);
        assert(rawFrame && !rawFrame->hasRangeFrame() && rawFrame->images().size() == 1U);
        assert(rawFrame->sourceComponents().size() == 1U);
        const auto& original = sourceById(*rawFrame, "source-part-0");
        assert(original.descriptor.capture.content == GraphicsContentKind::Unspecified);
        assert(original.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Coord3D_C16));
        assert(std::memcmp(original.payload.partBytes[0].data(), rawRange, sizeof(rawRange)) == 0);
        const auto& rawImage = imageById(*rawFrame, "range-raw");
        assert(rawImage.descriptor.displayName == "Range" && rawImage.descriptor.groupId == "primary");
        assert(rawImage.payload.channels[0].componentId == "source-part-0");
        assert(rawImage.descriptor.derivedFromSources.empty());
        const auto reader = rawFrame->read(rawImage.payload.channels[0]);
        assert(storedValue(reader, 0, 0) == 16.0 && storedValue(reader, 1, 1) == 128.0);
    }
    // Original parts from a real pylon container keep id, name, identity, offsets and capture facts.
    {
        const std::uint16_t intensity[] = {100, 200, 300, 400};
        const std::uint16_t confidence[] = {7, 8, 9, 10};
        auto xyzPart = makeStereoPart(coordinates, sizeof(coordinates), Pylon::PixelType_Coord3D_ABC32f, 2, 2, 24,
            0U, Pylon::ComponentType_Range);
        auto intensityPart = makeStereoPart(intensity, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4,
            1U, Pylon::ComponentType_Intensity);
        auto confidencePart = makeStereoPart(confidence, sizeof(confidence), Pylon::PixelType_Confidence16, 2, 2, 4,
            2U, Pylon::ComponentType_Confidence);
        xyzPart.sourceId = 0x100000003ULL; xyzPart.offsetX = 0U; xyzPart.offsetY = 20U; xyzPart.paddingY = 0U;
        intensityPart.sourceId = 7U; intensityPart.offsetX = 15U; intensityPart.offsetY = 0U; intensityPart.paddingY = 0U;
        confidencePart.sourceId = 0U;
        BlazeRangeSource canonical;
        canonical.coordinates = reinterpret_cast<const std::uint8_t*>(coordinates);
        canonical.coordinateStride = 24U; canonical.coordinateReadableBytes = sizeof(coordinates);
        canonical.width = 2; canonical.height = 2;
        canonical.intensity = {reinterpret_cast<const std::uint8_t*>(intensity), 4U, Pylon::PixelType_Mono16,
            sizeof(intensity), 2, 2, 1U};
        canonical.confidence = {reinterpret_cast<const std::uint8_t*>(confidence), 4U, Pylon::PixelType_Confidence16,
            sizeof(confidence), 2, 2, 2U};
        canonical.hasIntensity = canonical.hasConfidence = true;
        canonical.originalParts = {xyzPart, intensityPart, confidencePart};
        GraphicsLocalFrameContextSource local;
        const auto result = blaze.convertSource(canonical, local, 1103U);
        assert(result && result->hasRangeFrame() && result->sourceComponents().size() == 3U);
        for (const auto& original : result->sourceComponents()) {
            const auto* const system = original.descriptor.capture.attributes.find("Scan3dCoordinateSystem");
            const auto* const unit = original.descriptor.capture.attributes.find("Scan3dDistanceUnit");
            if (original.descriptor.id == "source-part-0") {
                assert(system && system->text == "Cartesian" && unit && unit->text == "Millimeter");
            } else {
                assert(!system && !unit);
            }
            assert(!original.descriptor.capture.attributes.find("Scan3dOutputMode"));
            assert(!original.descriptor.capture.attributes.find("Scan3dCoordinateSystemReference"));
            assert(!original.descriptor.capture.attributes.find("Scan3dCoordinateScale"));
            assert(!original.descriptor.capture.attributes.find("Scan3dCoordinateOffset"));
            assert(!original.descriptor.capture.attributes.find("Scan3dInvalidDataFlag"));
            assert(!original.descriptor.capture.attributes.find("Scan3dInvalidDataValue"));
        }
        const auto& range = firstRange(*result);
        assert(range.payload.z.samples.componentId == "source-part-0");
        assert(physicalValue(*result, range.payload.z, 1, 1) == 12.0);
        const auto intensityField = result->read(range.payload.intensity);
        assert(*intensityField.physical(1, 1) == 400.0);
        assert(*result->read(range.payload.confidence).physical(1, 1) == 10.0);
        assert(range.descriptor.derivedFromSources.empty());

        auto fallbackBlaze = canonical;
        fallbackBlaze.originalParts.clear();
        const auto fallbackResult = blaze.convertSource(fallbackBlaze, local, 1104U);
        assert(fallbackResult && fallbackResult->hasRangeFrame() && fallbackResult->sourceComponents().size() == 3U);
        for (const auto& original : fallbackResult->sourceComponents()) {
            const auto* const system = original.descriptor.capture.attributes.find("Scan3dCoordinateSystem");
            assert((original.descriptor.id == "source-part-0") == (system != nullptr));
        }
    }
}

// ---------------------------------------------------------------------------
// Capture facts, settings and allocation checks

static void verifyCaptureFacts(const PylonGraphicsFrameAdapter& adapter)
{
    auto source = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
    std::size_t stride = 0U;
    assert(source.GetStride(stride));
    auto* const bytes = static_cast<std::uint8_t*>(source.GetBuffer());
    bytes[0] = 1U; bytes[1] = 2U; bytes[stride] = 3U; bytes[stride + 1U] = 4U;
    GraphicsLocalFrameContextSource localSource;

    const auto absent = CameraCaptureFacts::fromChunkValues(std::nullopt, std::nullopt);
    assert(!absent.frameId && !absent.timestampTicks);
    const auto sentinels = CameraCaptureFacts::fromChunkValues(
        std::int64_t{-1}, std::numeric_limits<std::int64_t>::min());
    assert(!sentinels.frameId && !sentinels.timestampTicks);
    const auto zero = CameraCaptureFacts::fromChunkValues(std::int64_t{0}, std::int64_t{0});
    assert(zero.frameId && *zero.frameId == 0U);
    assert(zero.timestampTicks && *zero.timestampTicks == 0U);
    const auto native = CameraCaptureFacts::fromChunkValues(
        std::int64_t{281474976710655LL}, std::int64_t{9000000000LL});
    assert(native.frameId && *native.frameId == 281474976710655ULL);
    assert(native.timestampTicks && *native.timestampTicks == 9000000000ULL);

    {
        auto zeroFrame = adapter.convertGraphicsImageFrame(source, zero, localSource, 99U);
        assert(zeroFrame && zeroFrame->hasImage());
        assert(zeroFrame->metadata().frameId == "0" && zeroFrame->metadata().frameIndex == std::uint64_t{0});
        const auto& capture = imageById(*zeroFrame, "image").descriptor.capture;
        assert(capture.time.ticks == 0U && capture.time.clock == GraphicsClock::Device);
    }
    {
        auto emptyFrame = adapter.convertGraphicsImageFrame(source, {}, localSource, 100U);
        assert(emptyFrame && emptyFrame->hasImage());
        assert(emptyFrame->metadata().frameId.empty() && !emptyFrame->metadata().frameIndex);
        assert(imageById(*emptyFrame, "image").descriptor.capture.time.clock == GraphicsClock::NoClock);
    }
    {
        const auto maximum = CameraCaptureFacts::fromChunkValues(
            std::numeric_limits<std::int64_t>::max(), std::numeric_limits<std::int64_t>::max());
        auto maximumFrame = adapter.convertGraphicsImageFrame(source, maximum, localSource, 101U);
        assert(maximumFrame && maximumFrame->hasImage());
        assert(maximumFrame->metadata().frameId
            == std::to_string(static_cast<std::uint64_t>((std::numeric_limits<std::int64_t>::max)())));
        assert(imageById(*maximumFrame, "image").descriptor.capture.time.ticks
            == static_cast<std::uint64_t>((std::numeric_limits<std::int64_t>::max)()));
    }
    // Camera, tick frequency and exposure time reach every image and range of every conversion.
    {
        auto facts = CameraCaptureFacts::fromChunkValues(std::nullopt, std::int64_t{250}, 1500.5);
        facts.ticksPerSecond = 125000000U;
        facts.camera = {"Basler", "acA1300-60gm", "24012345"};
        const auto described = [](const GraphicsCaptureInfo& capture) {
            const auto* exposure = capture.attributes.find(GraphicsAttributeName::ExposureTime);
            assert(exposure && exposure->type == GraphicsAttributeType::Real);
            assert(exposure->real == 1500.5 && exposure->unit == "us");
            assert(capture.camera.vendor == "Basler" && capture.camera.model == "acA1300-60gm");
            assert(capture.camera.serialNumber == "24012345");
            assert(capture.time.ticks == 250U && capture.time.ticksPerSecond == 125000000U);
            assert(capture.time.nanoseconds() == std::uint64_t{2000});
        };
        const auto direct = adapter.convertGraphicsImageFrame(source, facts, localSource, 1U);
        assert(direct);
        described(imageById(*direct, "image").descriptor.capture);
        described(sourceById(*direct, "source-image").descriptor.capture);

        const auto packed = Pylon::CPylonImage::Create(Pylon::PixelType_Mono12p, 4U, 2U);
        const auto converted = adapter.convertGraphicsImageFrame(packed, facts, localSource, 2U);
        assert(converted);
        described(imageById(*converted, "image").descriptor.capture);

        const float points[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        BlazeRangeSource blaze;
        blaze.coordinates = reinterpret_cast<const std::uint8_t*>(points);
        blaze.width = blaze.height = 2;
        blaze.coordinateStride = sizeof(points) / 2;
        blaze.coordinateReadableBytes = sizeof(points);
        const auto ranged = BlazeGraphicsFrameAdapter{}.convertSource(blaze, localSource, 3U, nullptr, nullptr, &facts);
        assert(ranged && ranged->hasRangeFrame());
        described(firstRange(*ranged).descriptor.capture);

        CameraCaptureFacts unknown;
        unknown.camera = facts.camera;
        const auto bare = adapter.convertGraphicsImageFrame(source, unknown, localSource, 4U);
        assert(bare);
        const auto& capture = imageById(*bare, "image").descriptor.capture;
        assert(capture.camera.serialNumber == "24012345" && capture.attributes.empty());
        assert(capture.time.clock == GraphicsClock::NoClock);
    }
    // Settings that the camera refuses to tell stay unknown and never keep a capture from starting.
    {
        RegisterPort port;
        GenApi::CNodeMapRef nodes("Device");
        nodes._LoadXMLFromString(captureSettingsXml);
        assert(nodes._Connect(&port, "Device"));
        PylonScene3DProfile ace;
        ace.family = PylonScene3DProfile::DeviceFamily::StereoAce;
        ace.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;

        const auto known = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", ace);
        assert(known.ticksPerSecond == 125000000U);
        assert(known.profile.coordinateScale == 0.0625 && known.profile.focalLength == 1200.0);
        assert(known.profile.baseline == 0.08 && known.profile.hasDisparityCalibration());
        assert(known.profile.principalPointU == 0.0 && known.profile.principalPointV == 480.0);

        port.refused = {RegisterPort::frequency};
        auto settings = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", known.profile);
        assert(settings.ticksPerSecond == 0U && settings.profile.hasDisparityCalibration());

        port.refused = {RegisterPort::focalLength};
        settings = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", known.profile);
        assert(settings.ticksPerSecond == 125000000U);
        assert(settings.profile.family == ace.family && settings.profile.geometry == ace.geometry);
        assert(settings.profile.coordinateScale == 0.0 && settings.profile.baseline == 0.0);
        assert(settings.profile.focalLength == 0.0 && !settings.profile.hasDisparityCalibration());

        PylonScene3DProfile mini;
        mini.family = PylonScene3DProfile::DeviceFamily::StereoMini;
        mini.geometry = PylonScene3DProfile::GeometryKind::DirectXyzRange;
        const auto readWith = [&port](const std::string& from, const std::string& to,
                                      const PylonScene3DProfile& profile) {
            std::string xml = captureSettingsXml;
            const auto at = xml.find(from);
            assert(at != std::string::npos);
            xml.replace(at, from.size(), to);
            GenApi::CNodeMapRef changed("Device");
            changed._LoadXMLFromString(xml.c_str());
            assert(changed._Connect(&port, "Device"));
            return CameraCaptureSettings::read(*changed._Ptr, "BaslerGigE", profile).profile;
        };
        const auto unknown = [](const PylonScene3DProfile& profile) {
            return !profile.hasDisparityCalibration() && profile.coordinateScale == 0.0 && profile.focalLength == 0.0;
        };
        const auto address = [](const std::int64_t value) {
            return "<Address>" + std::to_string(value) + "</Address><Length>8</Length><AccessMode>";
        };
        port.refused.clear();
        for (const auto value : {RegisterPort::scale, RegisterPort::baseline, RegisterPort::focalLength,
                                 RegisterPort::principalPointU, RegisterPort::principalPointV})
            assert(unknown(readWith(address(value) + "RO", address(value) + "WO", ace)));
        for (const std::string value : {"Scan3dPrincipalPointU", "Scan3dPrincipalPointV"}) {
            assert(unknown(readWith("Name=\"" + value, "Name=\"Other", ace)));
            assert(unknown(readWith("Name=\"" + value, "Name=\"Other", mini)));
        }
        assert(readWith("Scan3dBaseline", "Other", mini).coordinateScale == 0.0625);
        assert(readWith("Scan3dCoordinateScale", "Other", mini).coordinateScale == 1.0);
        assert(unknown(readWith(address(RegisterPort::scale) + "RO", address(RegisterPort::scale) + "WO", mini)));
        const std::string offsetNode = "<FloatReg Name=\"Scan3dCoordinateOffset\">" + address(RegisterPort::offset)
            + "RO</AccessMode><pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess>"
              "</FloatReg><Port Name=\"Device\"/>";
        assert(readWith("<Port Name=\"Device\"/>", offsetNode, ace).hasDisparityCalibration());
        port.refused = {RegisterPort::offset};
        assert(unknown(readWith("<Port Name=\"Device\"/>", offsetNode, ace)));
    }
    for (const double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity()})
        assert(!CameraCaptureFacts::fromChunkValues(std::nullopt, std::nullopt, invalid).exposureTimeUs);
    assert(CameraCaptureFacts::timestampTickFrequency(125000000, Pylon::BaslerGigEDeviceClass) == 125000000U);
    assert(CameraCaptureFacts::timestampTickFrequency(std::nullopt, Pylon::BaslerUsbDeviceClass) == 1000000000U);
    assert(CameraCaptureFacts::timestampTickFrequency(std::nullopt, Pylon::BaslerGigEDeviceClass) == 0U);
    assert(CameraCaptureFacts::timestampTickFrequency(0, "BaslerCamEmu") == 0U);
}

template<typename MakeFrame>
static std::size_t reportWarmAllocations(const char* name, MakeFrame&& makeFrame)
{
    auto allocator = std::make_shared<UncountedLocalBacking>();
    auto pool = GraphicsFrameContentPool::create(8U);
    TrackedContextSource tracked(GraphicsFrameContext(allocator, pool));
    for (int i = 0; i < 10; ++i) {
        const auto frame = makeFrame(tracked, i);
        assert(frame && frame->hasSourceComponents());
    }
    gNewCount.store(0U, std::memory_order_relaxed);
    gCountNew.store(true, std::memory_order_release);
    for (int i = 0; i < 100; ++i) {
        const auto frame = makeFrame(tracked, i);
        assert(frame && frame->hasSourceComponents());
    }
    gCountNew.store(false, std::memory_order_release);
    const auto count = gNewCount.load(std::memory_order_acquire);
    std::printf("%s ordinary warm metadata operator-new calls excluding backing allocator: %zu/100 frames\n",
        name, count);
    std::fflush(stdout);
    return count;
}

static void verifyWarmAllocations(const PylonGraphicsFrameAdapter& adapter)
{
    auto mono = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
    const std::uint8_t codes[] = {1, 2, 3, 4};
    std::memcpy(mono.GetBuffer(), codes, sizeof(codes));
    assert(reportWarmAllocations("Camera 2D", [&](GraphicsFrameContextSource& storage, int index) {
        return adapter.convertGraphicsImageFrame(mono, {}, storage, index);
    }) == 0U);
    const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    const std::uint16_t intensity[] = {100, 200, 300, 400};
    CameraStereoParts stereo;
    auto stereoRange = CameraStereoPartView{};
    stereoRange.data = xyz; stereoRange.bytes = sizeof(xyz);
    stereoRange.width = 2U; stereoRange.height = 2U; stereoRange.stride = 24U;
    stereoRange.hasStride = true; stereoRange.valid = true; stereoRange.index = 0U;
    stereoRange.pixelType = Pylon::PixelType_Coord3D_ABC32f;
    stereo.range = stereoRange;
    auto stereoIntensity = CameraStereoPartView{};
    stereoIntensity.data = intensity; stereoIntensity.bytes = sizeof(intensity);
    stereoIntensity.width = 2U; stereoIntensity.height = 2U; stereoIntensity.stride = 4U;
    stereoIntensity.hasStride = true; stereoIntensity.valid = true; stereoIntensity.index = 1U;
    stereoIntensity.pixelType = Pylon::PixelType_Mono16;
    stereo.intensity = stereoIntensity;
    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    assert(reportWarmAllocations("Camera StereoMini", [&](GraphicsFrameContextSource& storage, int index) {
        return adapter.convertStereoParts(stereo, profile, storage, index);
    }) == 0U);
    auto malformedStereo = stereo;
    malformedStereo.range.bytes = 36U;
    assert(reportWarmAllocations("Camera StereoMini malformed", [&](GraphicsFrameContextSource& storage, int index) {
        return adapter.convertStereoParts(malformedStereo, profile, storage, index);
    }) == 0U);
}

static void verifyBlazeWarmAllocations()
{
    const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    const std::uint16_t intensity[] = {100, 200, 300, 400};
    const std::uint16_t confidence[] = {7, 8, 9, 10};
    BlazeRangeSource blaze;
    blaze.coordinates = reinterpret_cast<const std::uint8_t*>(xyz);
    blaze.coordinateStride = 24U; blaze.coordinateReadableBytes = sizeof(xyz);
    blaze.width = blaze.height = 2;
    blaze.intensity = {reinterpret_cast<const std::uint8_t*>(intensity), 4U, Pylon::PixelType_Mono16,
        sizeof(intensity), 2, 2, 1U};
    blaze.confidence = {reinterpret_cast<const std::uint8_t*>(confidence), 4U, Pylon::PixelType_Confidence16,
        sizeof(confidence), 2, 2, 2U};
    blaze.hasIntensity = blaze.hasConfidence = true;
    BlazeGraphicsFrameAdapter blazeAdapter;
    assert(reportWarmAllocations("Camera blaze", [&](GraphicsFrameContextSource& storage, int index) {
        return blazeAdapter.convertSource(blaze, storage, index);
    }) == 0U);
    auto fallback = blaze;
    fallback.intensity.partIndex = fallback.confidence.partIndex = (std::numeric_limits<std::uint32_t>::max)();
    fallback.intensity.width = fallback.intensity.height = 0;
    fallback.confidence.width = fallback.confidence.height = 0;
    assert(reportWarmAllocations("Camera blaze unreported part IDs",
        [&](GraphicsFrameContextSource& storage, int index) {
            const auto frame = blazeAdapter.convertSource(fallback, storage, index);
            assert(frame && frame->sourceComponents().size() == 3U && frame->images().size() == 1U
                && frame->ranges().size() == 1U);
            const auto originals = frame->sourceComponents();
            const auto& rangeSource = originals[0];
            const auto& intensitySource = originals[1];
            const auto& confidenceSource = originals[2];
            assert(rangeSource.descriptor.id == "source-part-0");
            assert(!intensitySource.descriptor.id.empty() && !confidenceSource.descriptor.id.empty()
                && intensitySource.descriptor.id != confidenceSource.descriptor.id);
            assert(rangeSource.payload.layout.parts[0].source.partId == 0U);
            assert(!intensitySource.payload.layout.parts[0].source.partId
                && !confidenceSource.payload.layout.parts[0].source.partId);
            assert(intensitySource.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono16));
            assert(confidenceSource.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Confidence16));
            const auto& image = frame->images().front();
            assert(image.payload.channels[0].componentId == intensitySource.descriptor.id);
            assert(frame->ranges().front().payload.x.samples.componentId == rangeSource.descriptor.id);
            assert(frame->ranges().front().payload.intensity.samples.componentId == intensitySource.descriptor.id);
            assert(frame->ranges().front().payload.confidence.samples.componentId == confidenceSource.descriptor.id);
            assert(frame->ranges().front().descriptor.derivedFromSources.empty());
            assert(std::memcmp(rangeSource.payload.partBytes[0].data(), xyz, sizeof(xyz)) == 0);
            assert(std::memcmp(intensitySource.payload.partBytes[0].data(), intensity, sizeof(intensity)) == 0);
            assert(std::memcmp(confidenceSource.payload.partBytes[0].data(), confidence, sizeof(confidence)) == 0);
            return frame;
        }) == 0U);
    auto malformed = blaze;
    malformed.coordinateStride = blaze.coordinateStride / 2U;
    malformed.coordinateReadableBytes = sizeof(float) * 4U;
    malformed.intensity.readableBytes = sizeof(std::uint16_t);
    malformed.confidence.stride = 1U;
    assert(reportWarmAllocations("Camera blaze malformed", [&](GraphicsFrameContextSource& storage, int index) {
        return blazeAdapter.convertSource(malformed, storage, index);
    }) == 0U);
}

// ---------------------------------------------------------------------------
// Fixed buffer and factory tests

static void verifyFixedBuffers(const PylonGraphicsFrameAdapter& adapter)
{
    FixedBufferFactory factory;
    std::array<std::uint8_t, 128> buf0{};
    std::array<std::uint8_t, 128> buf1{};
    factory.configure({buf0.data(), buf1.data()}, 128U);
    assert(factory.size() == 2U);
    bool threwOversize = false;
    try {
        void* ptr = nullptr;
        std::intptr_t ctx = -1;
        factory.AllocateBuffer(256U, &ptr, ctx);
    } catch (const std::bad_alloc&) {
        threwOversize = true;
    }
    assert(threwOversize);
    void* p0 = nullptr; std::intptr_t c0 = -1;
    void* p1 = nullptr; std::intptr_t c1 = -1;
    factory.AllocateBuffer(128U, &p0, c0);
    factory.AllocateBuffer(128U, &p1, c1);
    assert(factory.allocatedCount() == 2U);
    assert(p0 == factory.addressOf(static_cast<std::size_t>(c0)));
    assert(p1 == factory.addressOf(static_cast<std::size_t>(c1)));
    assert(c0 != c1);
    bool threwExhausted = false;
    try {
        void* ptr = nullptr;
        std::intptr_t ctx = -1;
        factory.AllocateBuffer(64U, &ptr, ctx);
    } catch (const std::bad_alloc&) {
        threwExhausted = true;
    }
    assert(threwExhausted);
    factory.FreeBuffer(p0, c0);
    factory.FreeBuffer(p1, c1);
    assert(factory.freedCount() == 2U);

    // Stereo multipart fixed buffer: every original part stays in place.
    {
        FixedTestSource fixed(512U);
        auto* const rangeBase = fixed.data() + 16U;
        auto* const intensityBase = fixed.data() + 128U;
        auto* const confidenceBase = fixed.data() + 192U;
        const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        const std::uint16_t intensity[] = {100, 200, 300, 400};
        const std::uint16_t confidence[] = {7, 8, 9, 10};
        std::memcpy(rangeBase, xyz, sizeof(xyz));
        std::memcpy(intensityBase, intensity, sizeof(intensity));
        std::memcpy(confidenceBase, confidence, sizeof(confidence));
        auto rangePart = makeStereoPart(rangeBase, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 2, 2, 24,
            0U, Pylon::ComponentType_Range);
        auto intensityPart = makeStereoPart(intensityBase, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4,
            1U, Pylon::ComponentType_Intensity);
        auto confidencePart = makeStereoPart(confidenceBase, sizeof(confidence), Pylon::PixelType_Confidence16, 2, 2, 4,
            2U, Pylon::ComponentType_Confidence);
        CameraStereoParts parts;
        parts.range = rangePart;
        parts.intensity = intensityPart;
        parts.originals = {rangePart, intensityPart, confidencePart};
        PylonScene3DProfile stereoProfile;
        stereoProfile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
        GraphicsFrameBuilder builder(fixed);
        require(adapter.convertStereoPartsToBuilder(parts, stereoProfile, builder, {}, 1U), "stereo fixed admitted");
        const auto frame = publishValid(builder);
        assert(sourceById(frame, "source-part-0").payload.partBytes[0].data() == rangeBase);
        assert(sourceById(frame, "source-part-1").payload.partBytes[0].data() == intensityBase);
        assert(sourceById(frame, "source-part-2").payload.partBytes[0].data() == confidenceBase);
        const auto& image = imageById(frame, "image");
        assert(storedValue(frame.read(image.payload.channels[0]), 1, 1) == 400.0);
        const auto& range = firstRange(frame);
        assert(physicalValue(frame, range.payload.x, 1, 0) == 4.0);
        assert(physicalValue(frame, range.payload.z, 1, 1) == 12.0);
    }
    // Stereo depth with computed X/Y keeps source parts in place too.
    {
        FixedTestSource fixed(1024U);
        auto* const depthBase = fixed.data() + 64U;
        auto* const intensityBase = fixed.data() + 256U;
        const std::uint16_t depth[] = {2, 4, 6, 8};
        const std::uint16_t intensity[] = {100, 200, 300, 400};
        std::memcpy(depthBase, depth, sizeof(depth));
        std::memcpy(intensityBase, intensity, sizeof(intensity));
        auto depthPart = makeStereoPart(depthBase, sizeof(depth), Pylon::PixelType_Coord3D_C16, 2, 2, 4,
            0U, Pylon::ComponentType_Range);
        auto intensityPart = makeStereoPart(intensityBase, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4,
            1U, Pylon::ComponentType_Intensity);
        CameraStereoParts parts;
        parts.range = depthPart;
        parts.intensity = intensityPart;
        parts.originals = {depthPart, intensityPart};
        PylonScene3DProfile stereoProfile;
        stereoProfile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
        stereoProfile.coordinateScale = 1.0;
        stereoProfile.focalLength = 10.0;
        GraphicsFrameBuilder builder(fixed);
        require(adapter.convertStereoPartsToBuilder(parts, stereoProfile, builder, {}, 2U), "stereo depth fixed admitted");
        const auto frame = publishValid(builder);
        assert(sourceById(frame, "source-part-0").payload.partBytes[0].data() == depthBase);
        assert(sourceById(frame, "source-part-1").payload.partBytes[0].data() == intensityBase);
        const auto& range = firstRange(frame);
        assert(*frame.read(range.payload.z).physical(1, 1) == 8.0);
        assert(std::abs(physicalValue(frame, range.payload.x, 1, 1) - 0.8) < 1e-6);
        assert(std::abs(physicalValue(frame, range.payload.y, 1, 1) - 0.8) < 1e-6);
    }
    // Blaze multipart fixed buffer: every original part stays in place.
    {
        FixedTestSource fixed(512U);
        const float xyz[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        const std::uint16_t intensity[] = {100, 200, 300, 400};
        const std::uint16_t confidence[] = {7, 8, 9, 10};
        auto* const rangeBase = fixed.data() + 32U;
        auto* const intensityBase = fixed.data() + 128U;
        auto* const confidenceBase = fixed.data() + 192U;
        std::memcpy(rangeBase, xyz, sizeof(xyz));
        std::memcpy(intensityBase, intensity, sizeof(intensity));
        std::memcpy(confidenceBase, confidence, sizeof(confidence));
        auto rangePart = makeStereoPart(rangeBase, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 2, 2, 24,
            0U, Pylon::ComponentType_Range);
        auto intensityPart = makeStereoPart(intensityBase, sizeof(intensity), Pylon::PixelType_Mono16, 2, 2, 4,
            1U, Pylon::ComponentType_Intensity);
        auto confidencePart = makeStereoPart(confidenceBase, sizeof(confidence), Pylon::PixelType_Confidence16, 2, 2, 4,
            2U, Pylon::ComponentType_Confidence);
        BlazeRangeSource source;
        source.coordinates = reinterpret_cast<const std::uint8_t*>(rangeBase);
        source.coordinateStride = 24U; source.coordinateReadableBytes = sizeof(xyz);
        source.width = 2; source.height = 2;
        source.intensity = {reinterpret_cast<const std::uint8_t*>(intensityBase), 4U, Pylon::PixelType_Mono16,
            sizeof(intensity), 2, 2, 1U};
        source.confidence = {reinterpret_cast<const std::uint8_t*>(confidenceBase), 4U, Pylon::PixelType_Confidence16,
            sizeof(confidence), 2, 2, 2U};
        source.hasIntensity = source.hasConfidence = true;
        source.originalParts = {rangePart, intensityPart, confidencePart};
        GraphicsFrameBuilder builder(fixed);
        require(BlazeGraphicsFrameAdapter{}.convertSourceToBuilder(source, builder, nullptr, 3U), "blaze fixed admitted");
        const auto frame = publishValid(builder);
        assert(sourceById(frame, "source-part-0").payload.partBytes[0].data() == rangeBase);
        assert(sourceById(frame, "source-part-1").payload.partBytes[0].data() == intensityBase);
        assert(sourceById(frame, "source-part-2").payload.partBytes[0].data() == confidenceBase);
        const auto& range = firstRange(frame);
        assert(physicalValue(frame, range.payload.x, 1, 1) == 10.0);
        assert(physicalValue(frame, range.payload.intensity, 1, 1) == 400.0);
        assert(frame.read(range.payload.color.red) && storedValue(frame.read(range.payload.color.red), 0, 0) == 100.0);
    }
    // Synthetic Stereo allocation counting and empty frames.
    {
        float xyz[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        std::uint16_t disparity[4] = {1, 2, 3, 4};
        std::uint8_t mono[4] = {1, 2, 3, 4};
        std::uint8_t rgb[12] = {};
        auto part = [](const void* data, std::size_t bytes, Pylon::EPixelType type, std::size_t stride) {
            CameraStereoPartView value;
            value.data = data; value.bytes = bytes; value.width = 2; value.height = 2;
            value.pixelType = type; value.stride = stride; value.hasStride = true; value.valid = true;
            return value;
        };
        CameraStereoParts parts;
        parts.range = part(xyz, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 24);
        parts.disparity = part(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 4);
        PylonScene3DProfile stereo;
        stereo.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
        stereo.coordinateScale = 1; stereo.baseline = 1; stereo.focalLength = 1;
        for (const auto family : {PylonScene3DProfile::DeviceFamily::StereoMini,
                                  PylonScene3DProfile::DeviceFamily::StereoAce}) {
            stereo.family = family;
            for (int mode = 0; mode < 2; ++mode) {
                parts.intensity = mode == 0 ? part(mono, sizeof(mono), Pylon::PixelType_Mono8, 2)
                                            : part(rgb, sizeof(rgb), Pylon::PixelType_RGB8packed, 6);
                BudgetSource budget;
                GraphicsFrameError error = GraphicsFrameError::NoError;
                auto frame = adapter.convertStereoParts(parts, stereo, budget, 100U, nullptr, &error);
                assert(frame && frame->hasImage() && frame->hasRangeFrame() && error == GraphicsFrameError::NoError);
                assert(budget.calls == 1U && budget.requested == budget.allocator->used);
                assert(budget.allocator->reserves == 1U);
                assert((frame->images().front().descriptor.registration == GraphicsImageRegistration::RegisteredToRange)
                    == (stereo.family == PylonScene3DProfile::DeviceFamily::StereoAce && mode == 1));
                if (stereo.family == PylonScene3DProfile::DeviceFamily::StereoAce) {
                    const auto& range = firstRange(*frame);
                    assert(range.payload.z.samples.componentId == "range.samples");
                    assert(physicalValue(*frame, range.payload.z, 1, 0) == 500.0);
                    assert(!range.initialView.has_value());
                } else {
                    const auto& range = firstRange(*frame);
                    assert(range.initialView.has_value() && range.initialView->distanceScale == 1.15);
                }
            }
            parts.intensity = part(mono, sizeof(mono), Pylon::PixelType_Mono8, 2);
            parts.intensity.index = 0U; parts.range.index = 1U; parts.disparity.index = 2U;
            const bool ace = family == PylonScene3DProfile::DeviceFamily::StereoAce;
            const std::uint32_t selectedIndex = ace ? 2U : 1U;
            struct Outcome {
                std::optional<GraphicsFrame> frame;
                PylonFrameAnomalies anomalies;
                std::optional<PylonRangeRejection> first;
                GraphicsFrameError error = GraphicsFrameError::NoError;
                std::size_t calls = 0U;
            };
            const auto run = [&](const CameraStereoParts& input, std::uint64_t sequence,
                                 const PylonScene3DProfile& profileUsed) {
                Outcome out;
                BudgetSource budget;
                out.frame = adapter.convertStereoParts(input, profileUsed, budget, sequence, &out.first,
                    &out.error, nullptr, &out.anomalies);
                out.calls = budget.calls;
                if (out.frame) assert(budget.calls == 1U && budget.requested == budget.allocator->used);
                return out;
            };
            const auto selectedPart = [&](CameraStereoParts& input) -> CameraStereoPartView& {
                return ace ? input.disparity : input.range;
            };
            {
                const auto out = run(parts, 200U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(out.anomalies.count == 0U && !out.first);
            }
            {
                auto input = parts;
                selectedPart(input).bytes = ace ? 6U : 36U;
                const auto out = run(input, 201U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::TruncatedData, selectedIndex));
                const auto& range = firstRange(*out.frame);
                assert(hasPhysical(*out.frame, range.payload.z, 0, 0));
                assert(hasPhysical(*out.frame, range.payload.z, 1, 0));
                assert(hasPhysical(*out.frame, range.payload.z, 0, 1));
                assert(!hasPhysical(*out.frame, range.payload.z, 1, 1));
            }
            {
                auto input = parts;
                selectedPart(input).stride = 2U;
                const auto out = run(input, 202U, stereo);
                assert(out.frame && out.frame->hasRangeFrame());
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::StrideBelowMinimum, selectedIndex));
            }
            {
                auto input = parts;
                selectedPart(input) = {};
                auto out = run(input, 205U, stereo);
                assert(out.frame && out.frame->hasImage() && !out.frame->hasRangeFrame());
                assert(out.first && out.first->reason == PylonRangeRejection::Reason::MissingRange);
                input = parts;
                input.intensity = {};
                out = run(input, 206U, stereo);
                assert(out.frame && out.frame->hasRangeFrame() && !out.frame->hasImage());
                assert(out.anomalies.count >= 1U);
            }
            {
                auto input = parts;
                input.intensity.stride = 1U;
                selectedPart(input).bytes = ace ? 6U : 36U;
                const auto out = run(input, 207U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::StrideBelowMinimum, 0U));
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::TruncatedData, selectedIndex));
            }
            {
                CameraStereoParts none;
                auto out = run(none, 208U, stereo);
                assert(!out.frame && out.calls == 0U && out.error == GraphicsFrameError::InvalidInput);
                assert(out.anomalies.count >= 1U);
                auto input = parts;
                input.intensity.bytes = 0U; selectedPart(input).data = nullptr;
                out = run(input, 209U, stereo);
                assert(!out.frame && out.calls == 0U && out.error == GraphicsFrameError::InvalidInput);
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::MissingData, 0U));
                assert(hasSourceAnomaly(out.anomalies, PylonRangeRejection::Reason::MissingData, selectedIndex));
            }
            {
                BudgetSource shortBudget;
                shortBudget.shortage = 1U;
                GraphicsFrameError error = GraphicsFrameError::NoError;
                auto frame = adapter.convertStereoParts(parts, stereo, shortBudget, 102U, nullptr, &error);
                assert(!frame && error == GraphicsFrameError::Capacity);
                assert(shortBudget.calls == 1U && shortBudget.allocator->used < shortBudget.requested);
            }
        }
        // Empty frames: Blaze and Stereo.
        Pylon::CPylonDataContainer emptyContainer;
        PylonScene3DProfile emptyProfile;
        TrackedContextSource emptySource(GraphicsFrameContext::local());
        GraphicsFrameError emptyError = GraphicsFrameError::NoError;
        std::optional<PylonRangeRejection> emptyRejection;
        emptyProfile.family = PylonScene3DProfile::DeviceFamily::Blaze;
        assert(!adapter.convertGraphicsFrame(emptyContainer, {}, emptyProfile, emptySource, 0U,
            &emptyRejection, &emptyError).has_value());
        for (const auto family : {PylonScene3DProfile::DeviceFamily::StereoMini,
                                  PylonScene3DProfile::DeviceFamily::StereoAce}) {
            emptyProfile.family = family;
            emptyError = GraphicsFrameError::NoError;
            emptyRejection.reset();
            assert(!adapter.convertGraphicsFrame(emptyContainer, {}, emptyProfile, emptySource, 0U,
                &emptyRejection, &emptyError).has_value());
            assert(emptySource.calls == 0U);
            assert(emptyError == GraphicsFrameError::InvalidInput);
            assert(emptyRejection && emptyRejection->reason == PylonRangeRejection::Reason::MissingRange);
        }
    }
}

int main(int argc, char** argv)
{
    (void)argc; (void)argv;
    Pylon::PylonAutoInitTerm autoInit;
    const PylonGraphicsFrameAdapter adapter;
    verifyBayer8FrameDelivery(adapter);
    verifyDirectFixedImageDelivery();
    verifyWordAlignedBayerFrameDelivery(adapter);
    verifyPackedFrameDelivery(adapter);
    verifyYuv422Delivery(adapter);
    verifyPlanarRgbDelivery(adapter);
    verifyPartialPlanarRgbDelivery(adapter);
    verifyMono8SignedAndCustomFormat(adapter);
    verify2DMalformedParts(adapter);
    verifyBottomUpSamples(adapter);
    verifyScratchAndReserve(adapter);
    verify2DRejectionsAndStorage(adapter);
    verifyCancellationAndSteadyState(adapter);
    verifyReportedStereoDiagnostics(adapter);
    verifyReportedBlazeRoles();
    verifyStereoMultipart(adapter);
    verifyStereoSelectionAdmission(adapter);
    verifyBlazeFiniteMarker();
    verifyBlazeMarkerReadback();
    verifyBlazeMultipart();
    verifyCaptureFacts(adapter);
    verifyWarmAllocations(adapter);
    verifyBlazeWarmAllocations();
    verifyFixedBuffers(adapter);
    std::puts("Camera original sample adapter tests: PASS");
    return 0;
}
