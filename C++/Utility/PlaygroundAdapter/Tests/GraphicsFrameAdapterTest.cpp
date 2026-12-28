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
using GraphicsRangeFrameLayout = graphics_frame_detail::GraphicsRangeFrameLayout;
using graphics_frame_detail::planGraphicsRangeWrite;

#include <pylon/PylonBase.h>
#include <pylon/PylonDataContainer.h>
#include <pylon/PylonImage.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <new>
#ifdef _WIN32
#include <malloc.h>
#endif
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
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

    GenApi::EAccessMode GetAccessMode() const override { return GenApi::RW; }

    void Read(void* buffer, std::int64_t address, std::int64_t length) override
    {
        if (std::find(refused.begin(), refused.end(), address) != refused.end())
            throw RUNTIME_EXCEPTION("The camera refused to tell the value.");
        assert(length == 8);
        const std::int64_t ticks = 125000000;
        const double value = address == scale ? 0.0625 : address == baseline ? 0.08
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

void* operator new[](const std::size_t size)
{
    return ::operator new(size);
}

void* operator new(const std::size_t size, const std::nothrow_t&) noexcept
{
    return allocUnaligned(size);
}

void* operator new[](const std::size_t size, const std::nothrow_t&) noexcept
{
    return allocUnaligned(size);
}

void* operator new(const std::size_t size, const std::align_val_t alignment)
{
    if (void* ptr = allocAligned(size, alignment)) return ptr;
    throw std::bad_alloc();
}

void* operator new[](const std::size_t size, const std::align_val_t alignment)
{
    return ::operator new(size, alignment);
}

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
        if (error != GraphicsFrameError::None) return error;
        return context;
    }
    std::shared_ptr<GraphicsFrameContentPool> contentPool() const noexcept override
    {
        return context.contentPool();
    }
    GraphicsFrameContext context;
    GraphicsFrameError error = GraphicsFrameError::None;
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

static_assert(std::is_const_v<std::remove_reference_t<decltype(*std::declval<GraphicsSpan<std::uint8_t>>().data())>>);
static_assert(std::is_const_v<std::remove_reference_t<decltype(std::declval<GraphicsFrame>().ranges().front())>>);

// Use the same CPylonImage -> DeviceFrame entry as the 2D grab callback.
static void verifyBayer8FrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    constexpr unsigned side = 6U;
    constexpr std::uint8_t red = 220U, green = 64U, blue = 8U;
    using Format = GraphicsImagePixelFormat;
    using Cfa = GraphicsImageCfaPattern;
    const struct {
        Pylon::EPixelType pylon;
        Format format;
        Cfa cfa;
        std::array<std::uint8_t, 4> tile;
    } cases[] = {
        {Pylon::PixelType_BayerGR8, Format::BayerGR8, Cfa::GR, {green,red,blue,green}},
        {Pylon::PixelType_BayerRG8, Format::BayerRG8, Cfa::RG, {red,green,green,blue}},
        {Pylon::PixelType_BayerGB8, Format::BayerGB8, Cfa::GB, {green,blue,red,green}},
        {Pylon::PixelType_BayerBG8, Format::BayerBG8, Cfa::BG, {blue,green,green,red}},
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
        GraphicsFrameError error = GraphicsFrameError::None;
        const auto delivered = adapter.convertGraphicsImageFrame(
            image, {}, storage, 101U, &diagnostic, &error);
        assert(delivered && delivered->hasImage() && error == GraphicsFrameError::None);
        const auto& out = delivered->images().front().payload;
        assert(out.pixelFormat == test.format);
        assert(!diagnostic);
        assert(graphicsImagePixelFormatInfo(out.pixelFormat).cfa == test.cfa);
        assert(out.sourceFormat == static_cast<int>(test.pylon) && out.frameSequence == 101U);
        assert(out.width == side && out.height == side && out.bitsPerPixel == 8 && out.stride == static_cast<int>(stride));
        assert(storage.calls == 1U && storage.requestedBytes == image.GetImageSize());
        const auto& original = delivered->sourceComponents().front().payload.partBytes[0];
        assert(out.pixels.size() == image.GetImageSize() && out.data() != bytes && out.data() == original.data());
        assert(std::memcmp(original.data(), bytes, original.size()) == 0);

        // Reusing the pylon buffer must not change the frame-owned CFA bytes.
        std::memset(bytes, 0, image.GetImageSize());
        for (unsigned y = 0; y < side; ++y)
            for (unsigned x = 0; x < side; ++x)
                assert(out.data()[y * stride + x] == test.tile[(y % 2U) * 2U + x % 2U]);
    }
}

// Exercise the same layout description and exact-view predicate as
// addDirectImageToBuilder, using the actual reported geometry of a normal
// in-memory pylon image (no camera or transport required).
static bool canAliasSourceImage(const Pylon::CPylonImage& image)
{
    CameraStereoPartView part;
    part.valid = true;
    part.data = image.GetBuffer();
    part.bytes = image.GetImageSize();
    part.width = image.GetWidth();
    part.height = image.GetHeight();
    part.pixelType = image.GetPixelType();
    part.padding = image.GetPaddingX();
    part.paddingReported = true;
    part.hasStride = image.GetStride(part.stride);
    bool exact = false;
    CameraAdapterDetail::PylonSourceLayoutScratch scratch;
    scratch.with(part, [&](const auto& layout) {
        exact = graphicsSourceCanAliasImage(layout, 0U, part.bytes);
    });
    return exact;
}

static void verifyDirectAliasLayouts()
{
    for (const auto type : {
             Pylon::PixelType_Mono8,
             Pylon::PixelType_Mono10,
             Pylon::PixelType_Mono12,
             Pylon::PixelType_Mono16,
             Pylon::PixelType_RGB8packed,
             Pylon::PixelType_BGR8packed,
             Pylon::PixelType_RGBA8packed,
             Pylon::PixelType_BGRA8packed,
             Pylon::PixelType_BayerRG8,
             Pylon::PixelType_BayerRG16,
             Pylon::PixelType_BayerRG10,
             Pylon::PixelType_BayerRG12,
         }) {
        for (const unsigned padding : {0U, 4U}) {
            const auto image = Pylon::CPylonImage::Create(type, 4U, 2U, padding);
            assert(canAliasSourceImage(image));
        }
    }
    // Separate color planes stay on the copy path.
    const auto planarImage = Pylon::CPylonImage::Create(Pylon::PixelType_RGB8planar, 4U, 2U);
    assert(!canAliasSourceImage(planarImage));
}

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
// The real direct builder entry takes the same ordinary view extracted from a
// successful 2D grab. Use the existing fixed storage stand-in, without a camera.
static void verifyYuv422DirectDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    using Format = GraphicsImagePixelFormat;
    for (const bool uyvy : {false, true}) {
        const auto type = uyvy ? Pylon::PixelType_YUV422packed : Pylon::PixelType_YUV422_YUYV_Packed;
        for (const auto padding : {0U, 4U}) {
            auto input = Pylon::CPylonImage::Create(type, 2U, 2U, padding);
            std::size_t stride = 0;
            assert(input.GetStride(stride) && stride == 4U + padding);
            assert(input.GetImageSize() == stride * 2U && !canAliasSourceImage(input));
            FixedTestSource fixed(input.GetImageSize());
            std::vector<std::uint8_t> expected(input.GetImageSize(), 0x55U);
            const std::array<std::uint8_t, 4> red = uyvy
                ? std::array<std::uint8_t, 4>{90, 82, 240, 82}
                : std::array<std::uint8_t, 4>{82, 90, 82, 240};
            const std::array<std::uint8_t, 4> blue = uyvy
                ? std::array<std::uint8_t, 4>{240, 41, 110, 41}
                : std::array<std::uint8_t, 4>{41, 240, 41, 110};
            std::copy(red.begin(), red.end(), expected.begin());
            std::copy(blue.begin(), blue.end(), expected.begin() + stride);
            std::copy(expected.begin(), expected.end(), fixed.data());
            CameraStereoPartView part;
            part.valid = true; part.data = fixed.data(); part.bytes = expected.size();
            part.width = input.GetWidth(); part.height = input.GetHeight(); part.pixelType = input.GetPixelType();
            part.hasStride = input.GetStride(part.stride); part.padding = input.GetPaddingX();
            part.paddingReported = true; part.orientation = input.GetOrientation();
            GraphicsFrameBuilder builder(fixed);
            assert(adapter.addDirectImageViewToBuilder(part, builder, {}, 106U));
            const auto published = builder.publish();
            assert(published && published.value().sourceComponents().size() == 1U
                && published.value().images().size() == 1U);
            const auto& original = published.value().sourceComponents().front();
            const auto& image = published.value().images().front();
            assert(original.payload.layout.format && original.payload.layout.format->code == static_cast<std::uint32_t>(type));
            assert(original.payload.layout.format->vendorAuthority == "Basler.pylon.EPixelType");
            assert(original.payload.layout.parts.front().rowStartBit(1U) == stride * 8U);
            assert(original.payload.partBytes.size() == 1U && original.payload.partBytes.front().size() == expected.size());
            assert(original.payload.partBytes.front().data() == fixed.data());
            assert(image.payload.data() == fixed.data() && image.payload.pixels.size() == expected.size());
            assert(image.payload.width == 2 && image.payload.height == 2 && image.payload.stride == static_cast<int>(stride));
            assert(image.payload.pixelFormat == (uyvy ? Format::YCbCr422_8_CbYCrY : Format::YCbCr422_8));
            assert(image.descriptor.sampleAliases.empty() && image.descriptor.derivedFromSources.size() == 1U);
            assert(image.descriptor.derivedFromSources.front().sourceComponentId == original.descriptor.id);
            assert(image.descriptor.derivedFromSources.front().partIndex == 0U);
            assert(std::equal(expected.begin(), expected.end(), original.payload.partBytes.front().data()));
            assert(std::equal(expected.begin(), expected.end(), image.payload.data()));
        }
    }
}

static void verifyYuv422FrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    using Format = GraphicsImagePixelFormat;
    for (const bool uyvy : {false, true}) {
        const auto type = uyvy ? Pylon::PixelType_YUV422packed : Pylon::PixelType_YUV422_YUYV_Packed;
        for (const unsigned width : {2U, 3U}) {
            auto image = Pylon::CPylonImage::Create(type, width, 2U, 4U);
            assert(!canAliasSourceImage(image));
            std::size_t stride = 0U;
            assert(image.GetStride(stride));
            auto* bytes = static_cast<std::uint8_t*>(image.GetBuffer());
            std::memset(bytes, 0x55, image.GetImageSize());
            const std::array<std::uint8_t, 4> red = uyvy
                ? std::array<std::uint8_t, 4>{90, 82, 240, 82}
                : std::array<std::uint8_t, 4>{82, 90, 82, 240};
            const std::array<std::uint8_t, 4> blue = uyvy
                ? std::array<std::uint8_t, 4>{240, 41, 110, 41}
                : std::array<std::uint8_t, 4>{41, 240, 41, 110};
            std::memcpy(bytes, red.data(), red.size());
            std::memcpy(bytes + stride, blue.data(), blue.size());
            if (width % 2U != 0U) {
                // A legitimate odd-width pylon image remains on the copied
                // fitting path; the new fixed view must not admit it.
                FixedTestSource fixed(image.GetImageSize());
                std::memcpy(fixed.data(), bytes, image.GetImageSize());
                CameraStereoPartView odd;
                odd.valid = true; odd.data = fixed.data(); odd.bytes = image.GetImageSize();
                odd.width = image.GetWidth(); odd.height = image.GetHeight(); odd.pixelType = type;
                odd.hasStride = image.GetStride(odd.stride); odd.padding = image.GetPaddingX();
                odd.paddingReported = true; odd.orientation = image.GetOrientation();
                GraphicsFrameBuilder fixedBuilder(fixed);
                assert(!adapter.addDirectImageViewToBuilder(odd, fixedBuilder));
            }
            TrackedContextSource storage(GraphicsFrameContext::local());
            std::optional<PylonImageRejection> diagnostic;
            GraphicsFrameError error = GraphicsFrameError::None;
            const auto frame = adapter.convertGraphicsImageFrame(
                image, {}, storage, 104U, &diagnostic, &error);
            assert(frame && frame->hasImage() && !diagnostic && error == GraphicsFrameError::None);
            const auto& out = frame->images().front().payload;
            assert(out.pixelFormat == (uyvy ? Format::YCbCr422_8_CbYCrY : Format::YCbCr422_8));
            assert(out.width == 2 && out.height == 2 && out.stride == 4 && out.bitsPerPixel == 16);
            assert(std::equal(red.begin(), red.end(), out.data()));
            assert(std::equal(blue.begin(), blue.end(), out.data() + out.stride));
        }
    }
}

static void verifyWordAlignedBayerFrameDelivery(const PylonGraphicsFrameAdapter& adapter)
{
    constexpr unsigned width = 6U, height = 4U, rowBytes = 2U * width;
    using Format = GraphicsImagePixelFormat;
    using Cfa = GraphicsImageCfaPattern;
    const struct { Pylon::EPixelType pylon; Format format; Cfa cfa; unsigned bits; } cases[] = {
        {Pylon::PixelType_BayerGR10, Format::BayerGR10, Cfa::GR, 10U},
        {Pylon::PixelType_BayerRG10, Format::BayerRG10, Cfa::RG, 10U},
        {Pylon::PixelType_BayerGB10, Format::BayerGB10, Cfa::GB, 10U},
        {Pylon::PixelType_BayerBG10, Format::BayerBG10, Cfa::BG, 10U},
        {Pylon::PixelType_BayerGR12, Format::BayerGR12, Cfa::GR, 12U},
        {Pylon::PixelType_BayerRG12, Format::BayerRG12, Cfa::RG, 12U},
        {Pylon::PixelType_BayerGB12, Format::BayerGB12, Cfa::GB, 12U},
        {Pylon::PixelType_BayerBG12, Format::BayerBG12, Cfa::BG, 12U},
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
        GraphicsFrameError error = GraphicsFrameError::None;
        const auto delivered = adapter.convertGraphicsImageFrame(
            image, {}, storage, 102U, &diagnostic, &error);
        assert(delivered && delivered->hasImage() && error == GraphicsFrameError::None);
        const auto& out = delivered->images().front().payload;
        assert(out.pixelFormat == test.format && !diagnostic);
        assert(graphicsImagePixelFormatInfo(out.pixelFormat).cfa == test.cfa);
        assert(graphicsImagePixelFormatInfo(out.pixelFormat).componentBits == test.bits);
        assert(out.packing == GraphicsImagePacking::LowBits);
        assert(out.sourceFormat == static_cast<int>(test.pylon) && out.frameSequence == 102U);
        assert(out.width == width && out.height == height && out.stride == static_cast<int>(stride) && out.bitsPerPixel == 16);
        assert(storage.calls == 1U && storage.requestedBytes == image.GetImageSize());
        const auto& original = delivered->sourceComponents().front().payload.partBytes[0];
        assert(out.pixels.size() == image.GetImageSize() && out.data() != bytes && out.data() == original.data());
        assert(std::memcmp(original.data(), bytes, original.size()) == 0);
        std::memset(bytes, 0, image.GetImageSize());
        for (unsigned y = 0; y < height; ++y)
            for (unsigned x = 0; x < width; ++x) {
                std::uint16_t word = 0U;
                std::memcpy(&word, out.data() + y * stride + 2U * x, sizeof(word));
                assert(word == wordAt(x, y));
            }
    }
}

/** Images whose samples share bytes keep these bytes, and every sample keeps its value. */
static void verifyPackedFrameDelivery(const PylonGraphicsFrameAdapter& adapter, const bool normalOnly = false)
{
    using Format = GraphicsImagePixelFormat;
    using Packing = GraphicsImagePacking;
    const struct { Pylon::EPixelType pylon; Format format; unsigned bits; bool gigEPacked; } cases[] = {
        {Pylon::PixelType_Mono10p, Format::Mono10, 10U, false},
        {Pylon::PixelType_Mono12p, Format::Mono12, 12U, false},
        {Pylon::PixelType_Mono10packed, Format::Mono10, 10U, true},
        {Pylon::PixelType_Mono12packed, Format::Mono12, 12U, true},
        {Pylon::PixelType_BayerGR10p, Format::BayerGR10, 10U, false},
        {Pylon::PixelType_BayerRG10p, Format::BayerRG10, 10U, false},
        {Pylon::PixelType_BayerGB10p, Format::BayerGB10, 10U, false},
        {Pylon::PixelType_BayerBG10p, Format::BayerBG10, 10U, false},
        {Pylon::PixelType_BayerGR12p, Format::BayerGR12, 12U, false},
        {Pylon::PixelType_BayerRG12p, Format::BayerRG12, 12U, false},
        {Pylon::PixelType_BayerGB12p, Format::BayerGB12, 12U, false},
        {Pylon::PixelType_BayerBG12p, Format::BayerBG12, 12U, false},
        {Pylon::PixelType_BayerGR12Packed, Format::BayerGR12, 12U, true},
        {Pylon::PixelType_BayerRG12Packed, Format::BayerRG12, 12U, true},
        {Pylon::PixelType_BayerGB12Packed, Format::BayerGB12, 12U, true},
        {Pylon::PixelType_BayerBG12Packed, Format::BayerBG12, 12U, true},
    };
    const auto put = [](std::uint8_t* const bytes, const unsigned index, const unsigned code, const auto& test) {
        if (test.gigEPacked) {
            // Two samples in three bytes: the high bits of each in the outer bytes.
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
        // With 7 pixels in a row, a row of pylon does not end at a byte and the next one starts inside it.
        for (const unsigned width : {8U, 7U, 1U}) {
            constexpr unsigned height = 4U;
            const unsigned rowBytes = (width * storedBits + 7U) / 8U;
            const auto codeAt = [&](unsigned index) { return ((1U << test.bits) - 1U) - 97U * index % 1000U; };
            auto image = Pylon::CPylonImage::Create(test.pylon, width, height);
            const bool exact = canAliasSourceImage(image);
            assert(exact == ((width * storedBits) % 8U == 0U));
            auto* const bytes = static_cast<std::uint8_t*>(image.GetBuffer());
            assert(image.GetImageSize() == (width * height * storedBits + 7U) / 8U);
            std::memset(bytes, 0, image.GetImageSize());
            std::vector<std::uint8_t> expected(std::size_t{rowBytes} * height, 0U);
            for (unsigned index = 0; index < width * height; ++index) {
                put(bytes, index, codeAt(index), test);
                put(expected.data() + index / width * rowBytes, index % width, codeAt(index), test);
            }

            TrackedContextSource storage(GraphicsFrameContext::local());
            std::optional<PylonImageRejection> diagnostic;
            const auto delivered = adapter.convertGraphicsImageFrame(image, {}, storage, 103U, &diagnostic);
            assert(delivered && delivered->hasImage() && !diagnostic);
            const auto& out = delivered->images().front().payload;
            assert(out.pixelFormat == test.format);
            assert(out.packing == (test.gigEPacked ? Packing::PackedPairs : Packing::Packed));
            assert(out.sourceFormat == static_cast<int>(test.pylon) && out.bitsPerPixel == static_cast<int>(storedBits));
            assert(out.width == static_cast<int>(width) && out.height == static_cast<int>(height));
            assert(out.stride == static_cast<int>(rowBytes));
            const auto& original = delivered->sourceComponents().front().payload.partBytes[0];
            assert(std::memcmp(original.data(), bytes, image.GetImageSize()) == 0);
            assert(storage.calls == 1U);
            assert(delivered->images().front().descriptor.sampleAliases.empty() == !exact);
            if (!exact) {
                assert(storage.requestedBytes >= original.size() + expected.size());
                assert(out.data() != original.data() && delivered->images().front().descriptor.derivedFromSources.size() == 1U);
            } else {
                assert(storage.requestedBytes == original.size() && out.data() == original.data());
            }
            assert(std::memcmp(out.data(), expected.data(), expected.size()) == 0);

            if (normalOnly) continue;
            // A missing byte is reported, and the rows before it stay as they are.
            CameraStereoPartView part;
            part.valid = true; part.data = bytes; part.bytes = image.GetImageSize() - 1U;
            part.width = width; part.height = height; part.pixelType = test.pylon;
            const auto shortened = adapter.convertImageViewFrame(part, storage, 104U, &diagnostic);
            assert(shortened && diagnostic && diagnostic->reason == PylonImageRejection::Reason::TruncatedBytes);
            const auto& kept = shortened->images().front().payload;
            assert(kept.width == static_cast<int>(width) && kept.height == static_cast<int>(height));
            assert(std::memcmp(kept.data(), expected.data(), std::size_t{rowBytes} * (height - 1U)) == 0);
        }
    }
}

// Exercise the published companion image, not the independently decoded range channels.
static void verifyCompanionRows(const PylonGraphicsFrameAdapter& pylon, const bool normalOnly = false)
{
    using Reason = PylonRangeRejection::Reason;
    const struct {
        std::size_t stride, readable;
        std::uint8_t expected[8];
        std::optional<Reason> reason;
    } cases[] = {
        {6, 12, {1,2,3,4,7,8,9,10}, std::nullopt},
        {3, 6,  {1,2,3,0,4,5,6,0}, Reason::StrideBelowMinimum},
        {4, 7,  {1,2,3,4,5,6,7,0}, Reason::TruncatedData},
        {4, 4,  {1,2,3,4,0,0,0,0}, Reason::TruncatedData}
    };
    const float xyz[] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
    for (const auto& row : cases) {
        if (normalOnly && row.reason) continue;
        for (bool stereo : {true, false}) {
            std::uint8_t sdk[] = {1,2,3,4,5,6,7,8,9,10,11,12};
            std::size_t reserves = 0;
            TrackedContextSource storage(testContext([&](std::size_t bytes) {
                ++reserves;
                std::shared_ptr<std::uint8_t> block(new std::uint8_t[bytes], std::default_delete<std::uint8_t[]>());
                std::memset(block.get(), 0xA5, bytes); // Missing bytes must not inherit old frame contents.
                return block;
            }));
            PylonFrameAnomalies anomalies;
            std::optional<GraphicsFrame> frame;
            if (stereo) {
                PylonScene3DProfile profile;
                profile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
                CameraStereoParts parts;
                parts.range = {xyz, sizeof(xyz), 2, 2, sizeof(xyz) / 2, 0, Pylon::PixelType_Coord3D_ABC32f, 0, true, true};
                parts.intensity = {sdk, row.readable, 2, 2, row.stride, 0, Pylon::PixelType_Mono16, 1, true, true};
                frame = pylon.convertStereoParts(parts, profile, storage, 301U, nullptr, nullptr, nullptr, &anomalies);
            } else {
                BlazeRangeSource source;
                source.coordinates = reinterpret_cast<const std::uint8_t*>(xyz);
                source.width = source.height = 2;
                source.coordinateStride = sizeof(xyz) / 2;
                source.coordinateReadableBytes = sizeof(xyz);
                source.hasIntensity = true;
                source.intensity = {sdk, row.stride, Pylon::PixelType_Mono16, row.readable, 2, 2, 1};
                frame = BlazeGraphicsFrameAdapter{}.convertSource(source, storage, 301U, nullptr, &anomalies);
            }
            std::memset(sdk, 0xEE, sizeof(sdk));
            assert(frame && frame->hasRangeFrame() && frame->images().size() == 1U);
            assert(storage.calls == 1U && reserves == 1U);
            const auto& image = frame->images().front();
            // Only the blaze intensity of these two shares the pixel grid of its range.
            if (stereo) {
                assert(image.descriptor.registration == GraphicsImageRegistration::Unregistered);
            } else {
                assert(image.descriptor.registration == GraphicsImageRegistration::RegisteredToRange);
                assert(image.descriptor.registeredResourceId == frame->ranges().front().descriptor.id);
            }
            assert(image.payload.width == 2 && image.payload.height == 2);
            assert(image.payload.pixelFormat == GraphicsImagePixelFormat::Mono16 && image.payload.frameSequence == 301U);
            assert(image.payload.data());
            if (!row.reason) {
                assert(image.payload.stride == static_cast<int>(row.stride));
                assert(image.payload.pixels.size() == row.readable);
                assert(image.descriptor.sampleAliases.size() == 1U);
                for (std::size_t y = 0U; y < 2U; ++y)
                    assert(std::memcmp(image.payload.data() + y * row.stride, row.expected + y * 4U, 4U) == 0);
            } else {
                assert(image.payload.stride == 4 && image.payload.pixels.size() == sizeof(row.expected));
                assert(std::memcmp(image.payload.data(), row.expected, sizeof(row.expected)) == 0);
            }
            assert(anomalies.count == (row.reason ? 1U : 0U));
            if (row.reason) assert(anomalies.entries[0].reason == *row.reason && anomalies.entries[0].affectedPart == 1U);
        }
    }
}

// Only ordinary valid SDK images. This path can run independently of the
// legacy anomaly/allocator diagnostic cases while the canonical cutover is staged.
static void verifyCanonicalImageSources(const PylonGraphicsFrameAdapter& adapter)
{
    auto mono = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 4U, 2U, 2U);
    const std::uint8_t raw[] = {1, 2, 3, 4, 0xab, 0xcd, 5, 6, 7, 8, 0xef, 0x12};
    assert(mono.GetImageSize() == sizeof(raw));
    std::memcpy(mono.GetBuffer(), raw, sizeof(raw));
    TrackedContextSource storage(GraphicsFrameContext::local());
    auto frame = adapter.convertGraphicsImageFrame(mono, {}, storage, 1001U);
    assert(frame && frame->sourceComponents().size() == 1U && frame->images().size() == 1U);
    const auto& source = frame->sourceComponents().front();
    const auto& image = frame->images().front();
    assert(source.payload.layout.format && source.payload.layout.format->authority == GraphicsFormatAuthority::Vendor);
    assert(source.payload.layout.format->vendorAuthority == "Basler.pylon.EPixelType");
    assert(source.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono8));
    assert(source.payload.layout.standardLayoutFormat
        && source.payload.layout.standardLayoutFormat->authority == GraphicsFormatAuthority::Pfnc
        && source.payload.layout.standardLayoutFormat->code == 0x01080001U);
    assert(source.payload.layout.parts[0].raster->rowStrideBits == 48U);
    assert(source.payload.partBytes[0].size() == sizeof(raw));
    assert(std::memcmp(source.payload.partBytes[0].data(), raw, sizeof(raw)) == 0);
    assert(image.payload.stride == 6 && image.payload.frameSequence == 1001U);
    assert(image.payload.pixels.data() == source.payload.partBytes[0].data());
    assert(image.descriptor.sampleAliases.size() == 1U);
    assert(storage.calls == 1U && storage.requestedBytes == sizeof(raw));
    std::memset(mono.GetBuffer(), 0, sizeof(raw));
    assert(std::memcmp(source.payload.partBytes[0].data(), raw, sizeof(raw)) == 0);

    // Actual existing reserved GE storage: the pylon image views it, never
    // owns a separate buffer, and the typed alias and original point to it.
    {
        GraphicsLocalFrameContextSource owned;
        GraphicsFrameBuilder builder(owned);
        auto* bytes = builder.reserve(sizeof(raw));
        assert(bytes);
        std::memcpy(bytes, raw, sizeof(raw));
        Pylon::CPylonImage attached;
        attached.AttachUserBuffer(bytes, sizeof(raw), Pylon::PixelType_Mono8, 4U, 2U, 2U);
        assert(adapter.convertGraphicsImageToBuilder(attached, builder, {}, 1002U));
        const auto published = builder.publish();
        assert(published && published.value().sourceComponents().size() == 1U);
        assert(published.value().sourceComponents().front().payload.partBytes[0].data() == bytes);
        assert(published.value().images().front().payload.pixels.data() == bytes);
        assert(std::memcmp(bytes, raw, sizeof(raw)) == 0);
    }

    // Dense PFNC packed rows stay in place; an image-continuous odd row
    // retains its original bits and has a separate line-padded presentation.
    for (const unsigned width : {4U, 3U}) {
        auto packed = Pylon::CPylonImage::Create(Pylon::PixelType_Mono12p, width, 2U);
        const std::size_t count = packed.GetImageSize();
        auto* bytes = static_cast<std::uint8_t*>(packed.GetBuffer());
        std::memset(bytes, 0, count);
        // Two normal 12-bit codes 0x123 and 0x456 at the first two pixels.
        bytes[0] = 0x23; bytes[1] = 0x61; bytes[2] = 0x45;
        const std::vector<std::uint8_t> original(bytes, bytes + count);
        const auto delivered = adapter.convertGraphicsImageFrame(packed, {}, storage, 1003U);
        assert(delivered && delivered->sourceComponents().size() == 1U && delivered->images().size() == 1U);
        const auto& originalResource = delivered->sourceComponents().front().payload;
        const auto& presentation = delivered->images().front();
        assert(originalResource.layout.standardLayoutFormat->code == 0x010c0047U);
        assert(originalResource.partBytes[0].size() == count);
        assert(std::memcmp(originalResource.partBytes[0].data(), original.data(), count) == 0);
        assert(presentation.payload.pixelFormat == GraphicsImagePixelFormat::Mono12);
        assert(presentation.payload.packing == GraphicsImagePacking::Packed);
        assert(std::memcmp(presentation.payload.data(), original.data(), 3U) == 0);
        if (width == 4U) {
            assert(presentation.payload.data() == originalResource.partBytes[0].data());
            assert(presentation.descriptor.sampleAliases.size() == 1U);
        } else {
            assert(originalResource.layout.parts[0].raster->boundary == GraphicsSampleRowBoundary::ImageContinuous);
            assert(presentation.payload.data() != originalResource.partBytes[0].data());
            assert(presentation.descriptor.derivedFromSources.size() == 1U);
        }
    }

    // Native unpacked word, Bayer, and documented GigE pair formats retain
    // the precise original code and actual source bytes instead of a Mono16 guess.
    const struct {
        Pylon::EPixelType pylon;
        GraphicsImagePixelFormat expected;
        GraphicsImagePacking packing;
        const char* domain;
        std::uint32_t standardCode;
    } exact[] = {
        {Pylon::PixelType_Mono12, GraphicsImagePixelFormat::Mono12,
            GraphicsImagePacking::LowBits, GraphicsFormatAuthority::Pfnc, 0x01100005U},
        {Pylon::PixelType_BayerRG12, GraphicsImagePixelFormat::BayerRG12,
            GraphicsImagePacking::LowBits, GraphicsFormatAuthority::Pfnc, 0x01100011U},
        {Pylon::PixelType_Mono12packed, GraphicsImagePixelFormat::Mono12,
            GraphicsImagePacking::PackedPairs, GraphicsFormatAuthority::GigEVision, 0x010c0006U},
    };
    for (const auto& test : exact) {
        auto input = Pylon::CPylonImage::Create(test.pylon, 4U, 2U);
        assert(canAliasSourceImage(input));
        auto* bytes = static_cast<std::uint8_t*>(input.GetBuffer());
        for (std::size_t n = 0; n < input.GetImageSize(); ++n)
            bytes[n] = static_cast<std::uint8_t>((n & 1U) ? 0x05U : 0x12U);
        const auto delivered = adapter.convertGraphicsImageFrame(input, {}, storage, 1005U);
        assert(delivered && delivered->sourceComponents().size() == 1U && delivered->images().size() == 1U);
        const auto& original = delivered->sourceComponents().front().payload;
        assert(original.layout.standardLayoutFormat->authority == test.domain);
        assert(original.layout.standardLayoutFormat->code == test.standardCode);
        const auto& view = delivered->images().front().payload;
        assert(view.pixelFormat == test.expected && view.packing == test.packing);
        assert(view.pixels.data() == original.partBytes[0].data());
        assert(std::memcmp(original.partBytes[0].data(), bytes, input.GetImageSize()) == 0);
    }

    // Existing YUV display projection remains available. Its documented
    // original YUV format is not falsely advertised as a YCbCr native alias.
    {
        auto yuv = Pylon::CPylonImage::Create(Pylon::PixelType_YUV422packed, 4U, 2U);
        const std::uint8_t bytes[] = {90,82,240,82,90,82,240,82,240,41,110,41,240,41,110,41};
        assert(yuv.GetImageSize() == sizeof(bytes));
        std::memcpy(yuv.GetBuffer(), bytes, sizeof(bytes));
        const auto delivered = adapter.convertGraphicsImageFrame(yuv, {}, storage, 1006U);
        assert(delivered && delivered->images().size() == 1U);
        const auto& original = delivered->sourceComponents().front().payload;
        const auto& display = delivered->images().front();
        assert(original.layout.standardLayoutFormat->code == 0x0210001fU);
        assert(std::memcmp(original.partBytes[0].data(), bytes, sizeof(bytes)) == 0);
        assert(display.payload.pixelFormat == GraphicsImagePixelFormat::YCbCr422_8_CbYCrY);
        assert(display.descriptor.sampleAliases.empty() && display.descriptor.derivedFromSources.size() == 1U);
        assert(std::memcmp(display.payload.data(), bytes, sizeof(bytes)) == 0);
    }

    // Signed Mono8 is an ordinary known PFNC encoding. GE has no verified
    // signed native image interpretation yet, so preserve raw codes instead
    // of displaying negative samples as fabricated unsigned values.
    {
        auto signedImage = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8signed, 2U, 2U);
        const std::uint8_t signedCodes[] = {0x80,0xff,0x00,0x7f};
        std::memcpy(signedImage.GetBuffer(), signedCodes, sizeof(signedCodes));
        const auto delivered = adapter.convertGraphicsImageFrame(signedImage, {}, storage, 1007U);
        assert(delivered && delivered->sourceComponents().size() == 1U && delivered->images().empty());
        const auto& original = delivered->sourceComponents().front().payload;
        assert(original.layout.standardLayoutFormat->code == 0x01080002U);
        assert(std::memcmp(original.partBytes[0].data(), signedCodes, sizeof(signedCodes)) == 0);
    }

    // Three actual pylon plane views, exact bytes, and the existing BGR
    // converter output, linked to but not mislabelled as the original.
    auto planar = Pylon::CPylonImage::Create(Pylon::PixelType_RGB8planar, 2U, 2U);
    const std::uint8_t rgb[] = {10,11,12,13,20,21,22,23,30,31,32,33};
    std::memcpy(planar.GetBuffer(), rgb, sizeof(rgb));
    const auto converted = adapter.convertGraphicsImageFrame(planar, {}, storage, 1004U);
    assert(converted && converted->sourceComponents().size() == 1U && converted->images().size() == 1U);
    const auto& planes = converted->sourceComponents().front().payload;
    assert(planes.layout.standardLayoutFormat->code == 0x02180021U && planes.partBytes.size() == 3U);
    for (std::size_t plane = 0U; plane < 3U; ++plane) {
        assert(planes.partBytes[plane].size() == 4U);
        assert(std::memcmp(planes.partBytes[plane].data(), rgb + 4U * plane, 4U) == 0);
    }
    const auto& bgr = converted->images().front();
    assert(bgr.payload.pixelFormat == GraphicsImagePixelFormat::BGR24);
    assert(bgr.payload.data()[0] == 30U && bgr.payload.data()[1] == 20U && bgr.payload.data()[2] == 10U);
    assert(bgr.descriptor.derivedFromSources.size() == 1U
        && !bgr.descriptor.derivedFromSources.front().partIndex);
    // The pylon SDK's custom Mono1 packed code is valid source data,
    // but the canonical standard identity is not established by that
    // vendor enum alone. Keep exact raw bytes and known bit-order fact.
    {
        auto custom = Pylon::CPylonImage::Create(Pylon::PixelType_Mono1packed, 8U, 2U);
        const std::uint8_t codes[] = {0x35U, 0xacU};
        assert(custom.GetImageSize() == sizeof(codes));
        std::memcpy(custom.GetBuffer(), codes, sizeof(codes));
        const auto raw = adapter.convertGraphicsImageFrame(custom, {}, storage, 1008U);
        assert(raw && raw->images().empty() && raw->sourceComponents().size() == 1U);
        const auto& original = raw->sourceComponents().front().payload;
        assert(original.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono1packed));
        assert(!original.layout.standardLayoutFormat);
        assert(original.layout.parts[0].bitOrder == GraphicsSampleBitOrder::LeastSignificantFirst);
        assert(std::memcmp(original.partBytes[0].data(), codes, sizeof(codes)) == 0);
    }

    // A retained published component must not refer to reusable descriptor
    // scratch. Alternate ordinary formats, widths, padding and source facts
    // while holding the first frame. Also exercise an ordinary nested
    // descriptor visit without overwriting the outer source description.
    {
        const std::uint8_t samplesA[] = {1,2,0xab,3,4,0xcd};
        const std::uint8_t samplesB[] = {8,7,6,5};
        CameraStereoPartView first;
        first.valid = first.hasStride = first.paddingReported = true;
        first.data = samplesA; first.bytes = sizeof(samplesA); first.width = 2; first.height = 2;
        first.pixelType = Pylon::PixelType_Mono8; first.stride = 3U; first.padding = 1U;
        first.index = 7U; first.componentType = Pylon::ComponentType_Intensity;
        CameraStereoPartView second;
        second.valid = second.hasStride = true;
        second.data = samplesB; second.bytes = sizeof(samplesB); second.width = 4; second.height = 1;
        second.pixelType = Pylon::PixelType_Mono8signed; second.stride = 4U;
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
        const auto held = adapter.convertImageViewFrame(first, storage, 1008U);
        assert(held && held->hasImage());
        const auto latest = adapter.convertImageViewFrame(second, storage, 1009U);
        assert(latest && latest->images().empty());
        const auto& a = held->sourceComponents().front().payload;
        const auto& b = latest->sourceComponents().front().payload;
        assert(a.layout.format->code == static_cast<std::uint32_t>(first.pixelType));
        assert(a.layout.source.componentType == first.componentType && a.layout.parts[0].source.partId == 7U);
        assert(a.layout.parts[0].source.reportedXPadding == 1U && !b.layout.parts[0].source.reportedXPadding);
        assert(b.layout.format->code == static_cast<std::uint32_t>(second.pixelType));
        assert(!b.layout.source.componentType && !b.layout.parts[0].source.partId);
        assert(std::memcmp(a.partBytes[0].data(), samplesA, sizeof(samplesA)) == 0);
        assert(std::memcmp(b.partBytes[0].data(), samplesB, sizeof(samplesB)) == 0);
        assert(held->images().front().payload.data() == a.partBytes[0].data());
    }

    std::puts("Camera canonical normal source cases: padding/reserve, PFNC dense/repacked, word/CFA/GigE, YUV derived, signed raw, RGB8 planar, retained descriptor/nested visit: PASS");
}

static void verifyBottomUpSourceRows(const PylonGraphicsFrameAdapter& adapter)
{
    GraphicsLocalFrameContextSource storage;
    // Raw memory starts at the last logical row for BottomUp. A top-down
    // source with the same logical values is still an exact source alias.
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
        const auto frame = adapter.convertGraphicsImageFrame(source, {}, storage, 1110U);
        assert(frame && frame->sourceComponents().size() == 1U && frame->images().size() == 1U);
        const auto& original = frame->sourceComponents().front();
        const auto& view = frame->images().front();
        assert(original.payload.partBytes[0].size() == sizeof(raw));
        assert(std::memcmp(original.payload.partBytes[0].data(), raw, sizeof(raw)) == 0);
        const auto* fact = original.descriptor.capture.attributes.find("Basler.pylon.ImageOrientation");
        assert(fact && fact->integer == static_cast<int>(orientation));
        assert(view.payload.width == 3 && view.payload.height == 2);
        assert(std::memcmp(view.payload.data(), top, 3U) == 0);
        assert(std::memcmp(view.payload.data() + view.payload.stride, bottom, 3U) == 0);
        if (reversed) {
            assert(view.payload.data() != original.payload.partBytes[0].data());
            assert(view.descriptor.sampleAliases.empty() && view.descriptor.derivedFromSources.size() == 1U);
        } else {
            assert(view.payload.data() == original.payload.partBytes[0].data());
            assert(view.descriptor.sampleAliases.size() == 1U);
        }
        assert(std::memcmp(source.GetBuffer(), raw, sizeof(raw)) == 0);
    }
    // The 3x2 twelve-bit source packs the second row across a byte boundary.
    // Repacking that memory to byte-strided rows must also normalize orientation.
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
    const auto packedFrame = adapter.convertGraphicsImageFrame(packed, {}, storage, 1111U);
    assert(packedFrame && packedFrame->hasImage() && packedFrame->sourceComponents().size() == 1U);
    const auto& packedOriginal = packedFrame->sourceComponents().front().payload;
    const auto& packedView = packedFrame->images().front();
    assert(packedOriginal.layout.parts[0].raster
        && packedOriginal.layout.parts[0].raster->boundary == GraphicsSampleRowBoundary::ImageContinuous);
    assert(packedOriginal.partBytes[0].size() == sizeof(rawPacked));
    assert(std::memcmp(packedOriginal.partBytes[0].data(), rawPacked, sizeof(rawPacked)) == 0);
    assert(packedView.payload.pixelFormat == GraphicsImagePixelFormat::Mono12
        && packedView.payload.packing == GraphicsImagePacking::Packed && packedView.payload.stride == 5);
    for (unsigned row = 0; row < 2U; ++row)
        for (unsigned x = 0; x < 3U; ++x) {
            const auto* input = packedView.payload.data() + row * packedView.payload.stride;
            unsigned value = 0U;
            for (unsigned bit = 0; bit < 12U; ++bit)
                if ((input[(x * 12U + bit) / 8U] & (1U << ((x * 12U + bit) % 8U))) != 0U)
                    value |= 1U << bit;
            assert(value == memoryCodes[(1U - row) * 3U + x]);
        }
    assert(packedView.descriptor.derivedFromSources.size() == 1U && packedView.descriptor.sampleAliases.empty());
    assert(std::memcmp(packed.GetBuffer(), rawPacked, sizeof(rawPacked)) == 0);
    // The existing real pylon planar-to-BGR converter owns its output
    // orientation; preserve all three exact source planes.
    auto planar = Pylon::CPylonImage::Create(Pylon::PixelType_RGB8planar, 2U, 2U, 0U, Pylon::ImageOrientation_BottomUp);
    const std::uint8_t rgb[] = {31,32,11,12, 51,52,21,22, 71,72,41,42};
    const std::uint8_t expected[] = {41,21,11, 42,22,12, 71,51,31, 72,52,32};
    assert(planar.GetImageSize() == sizeof(rgb));
    std::memcpy(planar.GetBuffer(), rgb, sizeof(rgb));
    const auto planarFrame = adapter.convertGraphicsImageFrame(planar, {}, storage, 1112U);
    assert(planarFrame && planarFrame->hasImage() && planarFrame->sourceComponents().size() == 1U);
    const auto& planarSource = planarFrame->sourceComponents().front().payload;
    const auto& planarView = planarFrame->images().front().payload;
    assert(planarSource.partBytes.size() == 3U);
    for (std::size_t plane = 0U; plane < 3U; ++plane)
        assert(planarSource.partBytes[plane].size() == 4U && std::memcmp(planarSource.partBytes[plane].data(), rgb + 4U * plane, 4U) == 0);
    assert(planarView.pixelFormat == GraphicsImagePixelFormat::BGR24 && planarView.stride == 6);
    assert(std::memcmp(planarView.data(), expected, sizeof(expected)) == 0);
    assert(std::memcmp(planar.GetBuffer(), rgb, sizeof(rgb)) == 0);
    std::puts("Camera ordinary top-down / bottom-up padded, continuous packed and planar rows: PASS");
}

static void verifyCanonicalMultipartSources(const PylonGraphicsFrameAdapter& adapter)
{
    const float xyz[] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
    const std::uint16_t intensity[] = {100,200,300,400};
    const std::uint16_t confidence[] = {7,8,9,10};
    const std::uint16_t disparity[] = {16,32,64,128};
    const auto part = [](const void* data, std::size_t size, Pylon::EPixelType type,
                         std::size_t stride, std::uint32_t ordinal, std::uint64_t componentType) {
        CameraStereoPartView value;
        value.data = data; value.bytes = size; value.pixelType = type;
        value.width = 2; value.height = 2; value.stride = stride;
        value.valid = true; value.hasStride = true; value.index = ordinal;
        value.componentType = componentType; value.paddingReported = true;
        return value;
    };
    auto xyzPart = part(xyz, sizeof(xyz), Pylon::PixelType_Coord3D_ABC32f, 24U, 0U, Pylon::ComponentType_Range);
    auto intensityPart = part(intensity, sizeof(intensity), Pylon::PixelType_Mono16, 4U, 1U, Pylon::ComponentType_Intensity);
    auto confidencePart = part(confidence, sizeof(confidence), Pylon::PixelType_Confidence16, 4U, 2U, Pylon::ComponentType_Confidence);
    const auto disparityPart = part(disparity, sizeof(disparity), Pylon::PixelType_Coord3D_C16, 4U, 3U, Pylon::ComponentType_Disparity);
    xyzPart.sourceId = 0x100000003ULL; xyzPart.offsetX = 0U; xyzPart.offsetY = 20U; xyzPart.paddingY = 0U;
    intensityPart.sourceId = 7U; intensityPart.offsetX = 15U; intensityPart.offsetY = 0U; intensityPart.paddingY = 0U;
    confidencePart.sourceId = 0U; // Availability is explicit in this normal synthetic report.
    // Disparity supplies none of these optional reports.
    GraphicsLocalFrameContextSource storage;
    const auto verifyOriginal = [](const GraphicsFrame& frame, const CameraStereoPartView& expected,
                                   GraphicsContentKind content) {
        const auto id = "source-part-" + std::to_string(expected.index);
        for (const auto& original : frame.sourceComponents()) {
            if (original.descriptor.id != id) continue;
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
        }
        assert(false && "every actual original component must be retained");
        return static_cast<const std::uint8_t*>(nullptr);
    };

    CameraStereoParts stereoParts;
    stereoParts.range = xyzPart; stereoParts.intensity = intensityPart;
    // Extra ordinary source component that the typed Stereo view does not use.
    stereoParts.originals = {xyzPart, intensityPart, confidencePart};
    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    const auto hasBlazeCoordinateFacts = [](const GraphicsCaptureInfo& capture, const bool expected) {
        const auto* system = capture.attributes.find("Scan3dCoordinateSystem");
        const auto* unit = capture.attributes.find("Scan3dDistanceUnit");
        if (expected) {
            assert(system && system->type == GraphicsAttributeType::Text && system->text == "Cartesian");
            assert(unit && unit->type == GraphicsAttributeType::Text && unit->text == "Millimeter");
        } else {
            assert(!system && !unit);
        }
        // The format documentation is not an observation of these capture-time settings.
        assert(!capture.attributes.find("Scan3dOutputMode"));
        assert(!capture.attributes.find("Scan3dCoordinateSystemReference"));
        assert(!capture.attributes.find("Scan3dCoordinateScale"));
        assert(!capture.attributes.find("Scan3dCoordinateOffset"));
        assert(!capture.attributes.find("Scan3dInvalidDataFlag"));
        assert(!capture.attributes.find("Scan3dInvalidDataValue"));
    };
    const auto stereo = adapter.convertStereoParts(stereoParts, profile, storage, 1101U);
    assert(stereo && stereo->sourceComponents().size() == 3U && stereo->hasRangeFrame());
    for (const auto& original : stereo->sourceComponents())
        hasBlazeCoordinateFacts(original.descriptor.capture, false);
    verifyOriginal(*stereo, xyzPart, GraphicsContentKind::Range);
    verifyOriginal(*stereo, confidencePart, GraphicsContentKind::Confidence);
    assert(stereo->images().front().payload.data() == verifyOriginal(*stereo, intensityPart, GraphicsContentKind::Intensity));
    const auto& range = stereo->ranges().front();
    assert(range.payload.lengthUnit == GraphicsLengthUnit::Millimeter);
    assert(range.payload.xValues[1] == 4.0F && range.payload.yValues[1] == 5.0F && range.payload.zValues[1] == 6.0F);
    {
        // End-of-image Y padding is retained only as raw source bytes.
        // The typed intensity remains two rows of actual measured values.
        const std::uint16_t paddedIntensity[] = {100U, 200U, 300U, 400U, 0xbeefU};
        auto padded = intensityPart;
        padded.data = paddedIntensity; padded.bytes = sizeof(paddedIntensity); padded.paddingY = 2U;
        auto input = stereoParts;
        input.intensity = padded;
        input.originals = {xyzPart, padded, confidencePart};
        const auto delivered = adapter.convertStereoParts(input, profile, storage, 1113U);
        assert(delivered && delivered->hasImage() && delivered->hasRangeFrame());
        const auto* source = verifyOriginal(*delivered, padded, GraphicsContentKind::Intensity);
        const auto& image = delivered->images().front();
        assert(image.payload.height == 2 && image.payload.stride == 4 && image.payload.pixels.size() == sizeof(intensity));
        assert(image.payload.data() != source && image.descriptor.derivedFromSources.size() == 1U);
        assert(std::memcmp(image.payload.data(), intensity, sizeof(intensity)) == 0);
        assert(delivered->firstRange()->payload.intensity[3] == 400.0F);
    }
    assert(range.payload.intensity[1] == 200.0F);
    assert(range.descriptor.derivedFromSources.size() == 2U);

    // A valid component with no exact standard presentation still belongs
    // to the original container; it does not fabricate a monochrome image
    // or an intensity channel on the calibrated Range.
    const std::uint8_t customBytes[]{0x35U, 0xacU};
    auto custom = part(customBytes, sizeof(customBytes), Pylon::PixelType_Mono1packed, 1U, 1U,
        Pylon::ComponentType_Intensity);
    custom.width = 8U;
    stereoParts.intensity = custom;
    stereoParts.originals = {xyzPart, custom, confidencePart};
    const auto rawOnly = adapter.convertStereoParts(stereoParts, profile, storage, 1104U);
    assert(rawOnly && rawOnly->hasRangeFrame() && rawOnly->images().empty()
        && rawOnly->sourceComponents().size() == 3U);
    verifyOriginal(*rawOnly, custom, GraphicsContentKind::Intensity);
    assert(rawOnly->ranges().front().payload.intensity.empty());
    stereoParts.intensity = intensityPart;

    // Normal calibrated disparity is transformed, not relabelled as Z.
    stereoParts.range = {}; stereoParts.disparity = disparityPart;
    stereoParts.originals = {intensityPart, confidencePart, disparityPart};
    profile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
    profile.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
    profile.coordinateScale = 0.5; profile.coordinateOffset = 0.0;
    profile.baseline = 0.1; profile.focalLength = 100.0;
    const auto ace = adapter.convertStereoParts(stereoParts, profile, storage, 1102U);
    assert(ace && ace->hasRangeFrame() && ace->sourceComponents().size() == 3U);
    verifyOriginal(*ace, disparityPart, GraphicsContentKind::Disparity);
    verifyOriginal(*ace, confidencePart, GraphicsContentKind::Confidence);
    const auto& aceRange = ace->ranges().front();
    assert(std::abs(aceRange.payload.zValues[0] - 1250.0F) < 0.001F);
    assert(aceRange.descriptor.derivedFromSources.size() == 2U);

    // blaze XYZ plus ordinary native intensity/confidence. Source XYZ is
    // interleaved; the derived Range keeps physically separate X/Y/Z.
    BlazeRangeSource blaze;
    blaze.coordinates = reinterpret_cast<const std::uint8_t*>(xyz);
    blaze.coordinateStride = 24U; blaze.coordinateReadableBytes = sizeof(xyz);
    blaze.width = 2; blaze.height = 2;
    blaze.intensity = {reinterpret_cast<const std::uint8_t*>(intensity), 4U, Pylon::PixelType_Mono16,
        sizeof(intensity), 2, 2, 1U};
    blaze.confidence = {reinterpret_cast<const std::uint8_t*>(confidence), 4U, Pylon::PixelType_Confidence16,
        sizeof(confidence), 2, 2, 2U};
    blaze.hasIntensity = true; blaze.hasConfidence = true;
    blaze.originalParts = {xyzPart, intensityPart, confidencePart};
    const auto result = BlazeGraphicsFrameAdapter{}.convertSource(blaze, storage, 1103U);
    assert(result && result->hasRangeFrame() && result->sourceComponents().size() == 3U);
    for (const auto& original : result->sourceComponents())
        hasBlazeCoordinateFacts(original.descriptor.capture, original.descriptor.id == "source-part-0");
    verifyOriginal(*result, xyzPart, GraphicsContentKind::Range);
    verifyOriginal(*result, confidencePart, GraphicsContentKind::Confidence);
    assert(result->images().front().payload.data() == verifyOriginal(*result, intensityPart, GraphicsContentKind::Intensity));
    const auto& blazeRange = result->ranges().front();
    assert(blazeRange.payload.xValues[3] == 10.0F && blazeRange.payload.yValues[3] == 11.0F
        && blazeRange.payload.zValues[3] == 12.0F);
    assert(blazeRange.payload.intensity[3] == 400.0F && blazeRange.payload.confidence[3] == 10.0F);
    assert(blazeRange.payload.lengthUnit == GraphicsLengthUnit::Millimeter);
    assert(blazeRange.descriptor.derivedFromSources.size() == 3U);

    // The neutral source seam also retains the selected original when there
    // is no separate SDK component list, without labeling its other sources.
    auto fallbackBlaze = blaze;
    fallbackBlaze.originalParts.clear();
    const auto fallbackResult = BlazeGraphicsFrameAdapter{}.convertSource(fallbackBlaze, storage, 1104U);
    assert(fallbackResult && fallbackResult->hasRangeFrame() && fallbackResult->sourceComponents().size() == 3U);
    for (const auto& original : fallbackResult->sourceComponents())
        hasBlazeCoordinateFacts(original.descriptor.capture, original.descriptor.id == "source-part-0");

    BlazeRangeSource rawBlaze;
    rawBlaze.width = rawBlaze.height = 2;
    rawBlaze.rangeAsImage = true;
    rawBlaze.rawRange = {reinterpret_cast<const std::uint8_t*>(disparity), 4U,
        Pylon::PixelType_Coord3D_C16, sizeof(disparity), 2, 2, 0U};
    const auto rawRange = BlazeGraphicsFrameAdapter{}.convertSource(rawBlaze, storage, 1105U);
    assert(rawRange && !rawRange->hasRangeFrame() && rawRange->images().size() == 1U);
    assert(rawRange->sourceComponents().size() == 1U);
    hasBlazeCoordinateFacts(rawRange->sourceComponents().front().descriptor.capture, false);
    assert(rawRange->sourceComponents().front().descriptor.capture.content == GraphicsContentKind::Unspecified);
    const auto& rawSource = rawRange->sourceComponents().front().payload;
    assert(rawSource.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Coord3D_C16));
    assert(std::memcmp(rawSource.partBytes[0].data(), disparity, sizeof(disparity)) == 0);
    assert(rawRange->images().front().descriptor.derivedFromSources.size() == 1U);
    assert(std::memcmp(rawRange->images().front().payload.data(), disparity, sizeof(disparity)) == 0);
    // Ordinary images with identical storage retain the actual report (or
    // absence) instead of choosing content from the pixel format or name.
    auto unclassified = intensityPart;
    for (const auto reported : {std::optional<std::uint64_t>{},
                                std::optional<std::uint64_t>{Pylon::ComponentType_Undefined}}) {
        unclassified.componentType = reported;
        const auto capture = adapter.convertImageViewFrame(unclassified, storage, 1106U);
        assert(capture && capture->hasImage() && capture->sourceComponents().size() == 1U);
        const auto& original = capture->sourceComponents().front();
        assert(original.payload.layout.source.componentType == reported);
        assert(original.descriptor.capture.content == GraphicsContentKind::Unspecified);
        assert(original.payload.partBytes[0].size() == sizeof(intensity));
        assert(std::memcmp(original.payload.partBytes[0].data(), intensity, sizeof(intensity)) == 0);
        assert(capture->images().front().payload.data() == original.payload.partBytes[0].data());
    }
    std::puts("Camera normal Stereo XYZ/disparity and blaze XYZ source-lineage fixtures: PASS");
}

static void verifyStereoSelectionAdmission(const PylonGraphicsFrameAdapter& adapter)
{
    const float xyz[] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
    const std::uint16_t disparity[] = {16,32,64,128};
    const std::uint16_t confidence[] = {7,8,9,10};
    const std::uint8_t mono[] = {11,22,33,44};
    const std::uint8_t raw[] = {0x35U, 0xacU}; // ordinary pylon-specific Mono1packed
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
            // The inactive geometry can be a genuine readable component;
            // it is not selected by this Stereo family. Both selected
            // components are simply absent, not malformed buffers.
            if (ace) input.range = alternate; else input.disparity = alternate;
            if (reportedInventory) input.originals = {alternate, confidencePart};
            BudgetSource noSamples;
            GraphicsFrameError error = GraphicsFrameError::None;
            PylonFrameAnomalies anomalies;
            std::optional<PylonRangeRejection> first;
            const auto none = adapter.convertStereoParts(input, profile, noSamples, 1114U, &first, &error, nullptr, &anomalies);
            assert(!none && noSamples.calls == 0U && noSamples.allocator->reserves == 0U
                && error == GraphicsFrameError::InvalidInput);
            assert(first && first->reason == PylonRangeRejection::Reason::MissingRange);
            assert(anomalies.count >= 1U);

            for (const auto* selected : {&rawImage, &monoImage}) {
                auto partial = input;
                partial.intensity = *selected;
                if (reportedInventory) partial.originals.push_back(*selected);
                BudgetSource admitted;
                error = GraphicsFrameError::None;
                const auto frame = adapter.convertStereoParts(partial, profile, admitted, 1115U, nullptr, &error);
                assert(frame && !frame->hasRangeFrame() && error == GraphicsFrameError::None);
                assert(admitted.calls == 1U && admitted.allocator->reserves == 1U);
                assert(frame->sourceComponents().size() == (reportedInventory ? 3U : 2U));
                const auto selectedId = "source-part-" + std::to_string(selected->index);
                const auto sources = frame->sourceComponents();
                const auto found = std::find_if(sources.begin(), sources.end(), [&](const auto& source) {
                    return source.descriptor.id == selectedId;
                });
                assert(found != sources.end());
                const auto& original = found->payload;
                assert(original.partBytes[0].size() == selected->bytes);
                assert(std::memcmp(original.partBytes[0].data(), selected->data, selected->bytes) == 0);
                if (selected == &rawImage) {
                    assert(!frame->hasImage() && original.layout.format
                        && original.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono1packed));
                } else {
                    assert(frame->hasImage() && frame->images().front().payload.data() == original.partBytes[0].data());
                    assert(frame->images().front().descriptor.sampleAliases.size() == 1U);
                }
            }
        }
    }
    std::puts("Camera ordinary Stereo selected-source admission and partial/raw-only frames: PASS");
}

template<typename MakeFrame>
static std::size_t reportCanonicalWarmAllocations(const char* name, MakeFrame&& makeFrame)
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

static void measureCanonicalWarmNormalAllocations(const PylonGraphicsFrameAdapter& adapter)
{
    auto mono = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
    const std::uint8_t codes[] = {1,2,3,4};
    std::memcpy(mono.GetBuffer(), codes, sizeof(codes));
    reportCanonicalWarmAllocations("Camera 2D", [&](GraphicsFrameContextSource& storage, int index) {
        return adapter.convertGraphicsImageFrame(mono, {}, storage, index);
    });
    const float xyz[] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
    const std::uint16_t intensity[] = {100,200,300,400};
    const std::uint16_t confidence[] = {7,8,9,10};
    CameraStereoParts stereo;
    stereo.range = {xyz, sizeof(xyz), 2U, 2U, 24U, 0U, Pylon::PixelType_Coord3D_ABC32f, 0U, true, true};
    stereo.intensity = {intensity, sizeof(intensity), 2U, 2U, 4U, 0U, Pylon::PixelType_Mono16, 1U, true, true};
    PylonScene3DProfile profile;
    profile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    reportCanonicalWarmAllocations("Camera StereoMini", [&](GraphicsFrameContextSource& storage, int index) {
        return adapter.convertStereoParts(stereo, profile, storage, index);
    });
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
    reportCanonicalWarmAllocations("Camera blaze", [&](GraphicsFrameContextSource& storage, int index) {
        return blazeAdapter.convertSource(blaze, storage, index);
    });
    // Ordinary legacy neutral callers may not report auxiliary ordinals or
    // extents. Their local role IDs must stay distinct without inventing an
    // ordinal, and the same retained bytes/typed lineage must stay warm.
    auto fallback = blaze;
    fallback.intensity.partIndex = fallback.confidence.partIndex = (std::numeric_limits<std::uint32_t>::max)();
    fallback.intensity.width = fallback.intensity.height = 0;
    fallback.confidence.width = fallback.confidence.height = 0;
    const auto fallbackCalls = reportCanonicalWarmAllocations("Camera blaze unreported part IDs",
        [&](TrackedContextSource& storage, int index) {
            const auto before = storage.calls;
            const auto frame = blazeAdapter.convertSource(fallback, storage, index);
            assert(frame && storage.calls == before + 1U);
            const auto originals = frame->sourceComponents();
            assert(originals.size() == 3U && frame->images().size() == 1U && frame->ranges().size() == 1U);
            const auto& rangeSource = originals[0];
            const auto& intensitySource = originals[1];
            const auto& confidenceSource = originals[2];
            assert(rangeSource.descriptor.id == "source-part-0");
            assert(!intensitySource.descriptor.id.empty() && !confidenceSource.descriptor.id.empty()
                && intensitySource.descriptor.id != confidenceSource.descriptor.id);
            assert(rangeSource.payload.layout.parts[0].source.partId == 0U);
            assert(!intensitySource.payload.layout.parts[0].source.partId && !confidenceSource.payload.layout.parts[0].source.partId);
            assert(intensitySource.payload.layout.format && confidenceSource.payload.layout.format);
            assert(intensitySource.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Mono16));
            assert(confidenceSource.payload.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_Confidence16));
            const auto& image = frame->images().front();
            assert(image.descriptor.sampleAliases.size() == 1U);
            assert(image.descriptor.sampleAliases[0].sourceComponentId == intensitySource.descriptor.id);
            assert(image.payload.data() == intensitySource.payload.partBytes[0].data());
            const auto& range = frame->ranges().front();
            const auto& sources = range.descriptor.derivedFromSources;
            assert(sources.size() == 3U && sources[0].sourceComponentId == rangeSource.descriptor.id
                && sources[1].sourceComponentId == intensitySource.descriptor.id
                && sources[2].sourceComponentId == confidenceSource.descriptor.id);
            assert(range.payload.intensity[0] == intensity[0] && range.payload.confidence[0] == confidence[0]);
            assert(rangeSource.payload.partBytes[0].size() == sizeof(xyz)
                && intensitySource.payload.partBytes[0].size() == sizeof(intensity)
                && confidenceSource.payload.partBytes[0].size() == sizeof(confidence));
            assert(rangeSource.payload.partBytes[0].allocation() == range.payload.zValues.allocation()
                && intensitySource.payload.partBytes[0].allocation() == range.payload.zValues.allocation()
                && confidenceSource.payload.partBytes[0].allocation() == range.payload.zValues.allocation());
            assert(std::memcmp(rangeSource.payload.partBytes[0].data(), xyz, sizeof(xyz)) == 0);
            assert(std::memcmp(intensitySource.payload.partBytes[0].data(), intensity, sizeof(intensity)) == 0);
            assert(std::memcmp(confidenceSource.payload.partBytes[0].data(), confidence, sizeof(confidence)) == 0);
            return frame;
        });
    assert(fallbackCalls == 0U);
}

int main(int argc, char** argv)
{
    Pylon::PylonAutoInitTerm autoInit;
    if (argc == 2 && std::strcmp(argv[1], "--direct-layout") == 0) {
        const PylonGraphicsFrameAdapter adapter;
        verifyDirectAliasLayouts();
        verifyCanonicalImageSources(adapter);
        verifyYuv422FrameDelivery(adapter);
        verifyYuv422DirectDelivery(adapter);
        verifyPackedFrameDelivery(adapter, true);
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--source-bottom-up") == 0) {
        verifyBottomUpSourceRows(PylonGraphicsFrameAdapter{});
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--source-layout") == 0) {
        verifyCanonicalImageSources(PylonGraphicsFrameAdapter{});
        verifyBottomUpSourceRows(PylonGraphicsFrameAdapter{});
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--source-selection") == 0) {
        verifyStereoSelectionAdmission(PylonGraphicsFrameAdapter{});
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--source-component-roles") == 0) {
        verifyCanonicalMultipartSources(PylonGraphicsFrameAdapter{});
        return 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--source-multipart") == 0) {
        verifyCanonicalMultipartSources(PylonGraphicsFrameAdapter{});
        verifyStereoSelectionAdmission(PylonGraphicsFrameAdapter{});
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--source-allocation-counts") == 0) {
        measureCanonicalWarmNormalAllocations(PylonGraphicsFrameAdapter{});
        return 0;
    }

    const bool normalOnly = argc == 2 && std::strcmp(argv[1], "--normal-source-contract") == 0;
    Pylon::CPylonImage source = Pylon::CPylonImage::Create(
        Pylon::PixelType_Mono8,
        2U,
        2U);
    std::size_t stride = 0U;
    assert(source.GetStride(stride));
    auto* const bytes = static_cast<std::uint8_t*>(source.GetBuffer());
    bytes[0] = 1U;
    bytes[1] = 2U;
    bytes[stride] = 3U;
    bytes[stride + 1U] = 4U;

    PylonGraphicsFrameAdapter adapter;
    verifyCanonicalImageSources(adapter);
    verifyBottomUpSourceRows(adapter);
    verifyCanonicalMultipartSources(adapter);
    verifyStereoSelectionAdmission(adapter);
    measureCanonicalWarmNormalAllocations(adapter);
    verifyBayer8FrameDelivery(adapter);
    verifyWordAlignedBayerFrameDelivery(adapter);
    verifyYuv422FrameDelivery(adapter);
    verifyYuv422DirectDelivery(adapter);
    verifyPackedFrameDelivery(adapter, normalOnly);
    verifyCompanionRows(adapter, normalOnly);
    GraphicsLocalFrameContextSource localSource;
    auto publishedFrame = adapter.convertGraphicsImageFrame(source, {}, localSource, 42U);
    assert(publishedFrame);
    const GraphicsImage& image = publishedFrame->images().front().payload;
    assert(image.pixels.allocation()->state() == GraphicsAllocationState::Published);
    assert(image.isValid());
    assert(image.width == 2);
    assert(image.height == 2);
    assert(image.pixelFormat == GraphicsImagePixelFormat::Mono8);
    assert(image.frameSequence == 42U);
    assert(image.pixels.size() == source.GetImageSize());
    assert(image.data() != source.GetBuffer());
    assert(image.data()[0] == 1U);
    assert(image.data()[1] == 2U);
    assert(image.data()[static_cast<std::size_t>(image.stride)] == 3U);
    assert(image.data()[static_cast<std::size_t>(image.stride) + 1U] == 4U);

    // Provided storage receives the direct-copy bytes without an adapter allocation.
    std::uint8_t providedBytes[16] = {};
    std::size_t providedSize = 0U;
    auto providedContext = testContext([&](const std::size_t requested) {
        providedSize = requested;
        assert(requested <= sizeof(providedBytes));
        return std::shared_ptr<std::uint8_t>(providedBytes, [](std::uint8_t*) {});
    });
    GraphicsFrameBuilder storedBuilder(providedContext);
    assert(adapter.convertGraphicsImageToBuilder(source, storedBuilder, {}, 43U));
    auto storedPublished = storedBuilder.publish();
    assert(storedPublished);
    const GraphicsImage& stored = storedPublished.value().images().front().payload;
    assert(stored.isValid());
    assert(stored.data() == providedBytes);
    assert(providedSize == source.GetImageSize());
    assert(providedBytes[0] == 1U);
    assert(providedBytes[1] == 2U);
    assert(providedBytes[stride] == 3U);
    assert(providedBytes[stride + 1U] == 4U);

    // An empty storage result drops the frame instead of falling back to a copy.
    auto refusedContext = testContext([](std::size_t) { return std::shared_ptr<std::uint8_t>(); });
    GraphicsFrameBuilder refusedBuilder(refusedContext);
    assert(!adapter.convertGraphicsImageToBuilder(source, refusedBuilder, {}, 44U));

    // 2D rejections carry the SDK input sequence and bounded layout values only.
    {
        std::optional<PylonImageRejection> rejection;
        if (!normalOnly) {
            assert(!adapter.convertGraphicsImageFrame(Pylon::CPylonImage{}, {}, localSource, 71U, &rejection));
            assert(rejection.has_value());
            assert(rejection->reason == PylonImageRejection::Reason::MissingBytes);
            assert(rejection->frameSequence == 71U);
            assert(rejection->conversion == PylonImageRejection::Conversion::None);

        }

        GraphicsFrameBuilder refusedRejectionBuilder(refusedContext);
        rejection.reset();
        assert(!adapter.convertGraphicsImageToBuilder(source, refusedRejectionBuilder, {}, 72U, &rejection));
        assert(rejection.has_value());
        assert(rejection->reason == PylonImageRejection::Reason::StorageRefused);
        assert(rejection->frameSequence == 72U);
        assert(rejection->width == 2U && rejection->height == 2U);
        assert(rejection->pixelFormat == static_cast<std::uint64_t>(Pylon::PixelType_Mono8));
        assert(rejection->minimumRowBytes == 2U);
        assert(rejection->readableBytes == source.GetImageSize());
        assert(rejection->requiredBytes == rejection->effectiveStride * 2U);

        rejection.reset();
        auto retained = adapter.convertGraphicsImageFrame(source, {}, localSource, 73U, &rejection);
        assert(retained && retained->hasImage() && !rejection.has_value());
    }

    // Standard Mono12 now retains its own low-bit word interpretation and original codes.
    Pylon::CPylonImage mono12 = Pylon::CPylonImage::Create(Pylon::PixelType_Mono12, 2U, 2U);
    std::size_t mono12Stride = 0U;
    assert(mono12.GetStride(mono12Stride));
    const std::uint16_t mono12Samples[4] = {1U, 0x456U, 0xABCU, 0xFFFU};
    auto* const mono12Bytes = static_cast<std::uint8_t*>(mono12.GetBuffer());
    std::memcpy(mono12Bytes, mono12Samples, 2U * sizeof(std::uint16_t));
    std::memcpy(mono12Bytes + mono12Stride, mono12Samples + 2, 2U * sizeof(std::uint16_t));
    auto shiftedFrame = adapter.convertGraphicsImageFrame(mono12, {}, localSource, 7U);
    assert(shiftedFrame);
    const GraphicsImage& shifted = shiftedFrame->images().front().payload;
    assert(shifted.isValid());
    assert(shifted.pixelFormat == GraphicsImagePixelFormat::Mono12 && shifted.packing == GraphicsImagePacking::LowBits);
    assert(shifted.declaredMonoSourceBits == 12U);
    assert(shifted.frameSequence == 7U);
    std::uint16_t topLeft = 0U;
    std::uint16_t bottomLeft = 0U;
    std::memcpy(&topLeft, shifted.data(), sizeof(topLeft));
    std::memcpy(&bottomLeft, shifted.data() + shifted.stride, sizeof(bottomLeft));
    assert(topLeft == 1U);
    assert(bottomLeft == 0xABCU);

    // The pylon converter copy path keeps its BGR byte order.
    Pylon::CPylonImage planar = Pylon::CPylonImage::Create(Pylon::PixelType_RGB8planar, 2U, 2U);
    const std::uint8_t planarBytes[12] = {
        10U, 11U, 12U, 13U,
        20U, 21U, 22U, 23U,
        30U, 31U, 32U, 33U};
    std::memcpy(planar.GetBuffer(), planarBytes, sizeof(planarBytes));
    auto bgrFrame = adapter.convertGraphicsImageFrame(planar, {}, localSource, 9U);
    assert(bgrFrame);
    const GraphicsImage& bgr = bgrFrame->images().front().payload;
    assert(bgr.isValid());
    assert(bgr.width == 2);
    assert(bgr.height == 2);
    assert(bgr.pixelFormat == GraphicsImagePixelFormat::BGR24);
    assert(bgr.frameSequence == 9U);
    assert(bgr.data()[0] == 30U);
    assert(bgr.data()[1] == 20U);
    assert(bgr.data()[2] == 10U);
    assert(bgr.data()[3] == 31U);
    assert(bgr.data()[4] == 21U);
    assert(bgr.data()[5] == 11U);
    assert(bgr.data()[static_cast<std::size_t>(bgr.stride)] == 32U);
    assert(bgr.data()[static_cast<std::size_t>(bgr.stride) + 1U] == 22U);
    assert(bgr.data()[static_cast<std::size_t>(bgr.stride) + 2U] == 12U);

    // Whole-frame admission happens once before the SDK conversion path.
    {
        TrackedContextSource tracked(GraphicsFrameContext::local());
        GraphicsFrameError error = GraphicsFrameError::None;
        auto converted = adapter.convertGraphicsImageFrame(planar, {}, tracked, 90U, nullptr, &error);
        assert(converted && converted->hasImage());
        assert(tracked.calls == 1U && tracked.requestedBytes == 24U);
        assert(converted->sourceComponents().front().payload.partBytes.size() == 3U);
        assert(converted->images().front().descriptor.derivedFromSources.size() == 1U);
        assert(converted->images().front().payload.data()[0] == 30U);
        tracked.error = GraphicsFrameError::NoReadyCredit;
        error = GraphicsFrameError::None;
        assert(!adapter.convertGraphicsImageFrame(planar, {}, tracked, 91U, nullptr, &error));
        assert(error == GraphicsFrameError::NoReadyCredit && tracked.calls == 2U);
        tracked.error = GraphicsFrameError::Disconnected;
        error = GraphicsFrameError::None;
        assert(!adapter.convertGraphicsImageFrame(planar, {}, tracked, 92U, nullptr, &error));
        assert(error == GraphicsFrameError::Disconnected && tracked.calls == 3U);
        std::atomic<bool> cancelled{true};
        error = GraphicsFrameError::None;
        assert(!adapter.convertGraphicsImageFrame(planar, {}, tracked, 93U, nullptr, &error, &cancelled));
        assert(error == GraphicsFrameError::Disconnected && tracked.calls == 3U);
    }

    // Cancellation during reserve abandons the open transaction and its backing.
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
        GraphicsFrameError error = GraphicsFrameError::None;
        auto frame = adapter.convertGraphicsImageFrame(source, {}, tracked, 94U, nullptr, &error, &cancelled);
        assert(!frame && error == GraphicsFrameError::Disconnected);
        assert(tracked.calls == 1U && released.expired());
    }

    // Count C++ allocations over warmed-up frames, including GE Local context work.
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

    // Malformed but readable 2D buffers retain their samples and receive diagnostics.
    if (!normalOnly) {
        std::uint8_t pixels[] = {1, 2, 3, 4, 5, 6};
        CameraStereoPartView part;
        part.valid = true; part.data = pixels; part.width = 2; part.height = 2;
        part.pixelType = Pylon::PixelType_Mono8; part.hasStride = true;
        TrackedContextSource tracked(GraphicsFrameContext::local());
        std::size_t diagnosticCount = 0U;
        auto verify = [&](std::size_t bytes, std::size_t stride, Pylon::EPixelType type,
                          const std::uint8_t (&expected)[4], std::optional<PylonImageRejection::Reason> reason) {
            part.bytes = bytes; part.stride = stride; part.pixelType = type;
            std::optional<PylonImageRejection> diagnostic;
            GraphicsFrameError error = GraphicsFrameError::None;
            auto frame = adapter.convertImageViewFrame(part, tracked, 100U, &diagnostic, &error);
            assert(frame && frame->hasImage() && error == GraphicsFrameError::None);
            const auto& out = frame->images().front().payload;
            assert(out.width == 2 && out.height == 2);
            if (!reason) {
                assert(out.stride == static_cast<int>(stride));
                assert(frame->images().front().descriptor.sampleAliases.size() == 1U);
                assert(std::memcmp(out.data(), expected, 2U) == 0);
                assert(std::memcmp(out.data() + out.stride, expected + 2U, 2U) == 0);
            } else {
                assert(out.stride == 2);
                assert(std::memcmp(out.data(), expected, 4U) == 0);
            }
            assert(diagnostic.has_value() == reason.has_value());
            if (reason) { assert(diagnostic->reason == *reason); ++diagnosticCount; }
        };
        const std::uint8_t shortExpected[] = {1,2,3,0};
        verify(3, 2, Pylon::PixelType_Mono8, shortExpected, PylonImageRejection::Reason::TruncatedBytes);
        const std::uint8_t narrowExpected[] = {1,0,2,0};
        verify(2, 1, Pylon::PixelType_Mono8, narrowExpected, PylonImageRejection::Reason::InvalidStride);
        const std::uint8_t paddedExpected[] = {1,2,4,5};
        verify(6, 3, Pylon::PixelType_Mono8, paddedExpected, std::nullopt);
        part.bytes = 4U; part.stride = 2U; part.pixelType = Pylon::PixelType_Coord3D_C8;
        std::optional<PylonImageRejection> unknown;
        const auto rawOnly = adapter.convertImageViewFrame(part, tracked, 100U, &unknown);
        assert(rawOnly && rawOnly->images().empty() && rawOnly->sourceComponents().size() == 1U);
        assert(std::memcmp(rawOnly->sourceComponents().front().payload.partBytes[0].data(), pixels, 4U) == 0);
        assert(unknown && unknown->reason == PylonImageRejection::Reason::UnsupportedFormat);
        ++diagnosticCount;
        part.bytes = 0;
        std::optional<PylonImageRejection> missing;
        assert(!adapter.convertImageViewFrame(part, tracked, 101U, &missing));
        assert(missing && missing->reason == PylonImageRejection::Reason::MissingBytes);
        ++diagnosticCount;
        assert(diagnosticCount == 4U);
        // Unusable declared extents publish the held bytes as one raw Mono8 row, with a diagnostic.
        part.width = 0; part.height = 0; part.bytes = 4; part.hasStride = false; part.stride = 0;
        part.pixelType = Pylon::PixelType_Mono8;
        std::optional<PylonImageRejection> degenerate;
        GraphicsFrameError degenerateError = GraphicsFrameError::None;
        auto raw = adapter.convertImageViewFrame(part, tracked, 102U, &degenerate, &degenerateError);
        assert(raw && raw->hasImage() && degenerateError == GraphicsFrameError::None);
        assert(raw->images().front().payload.width == 4 && raw->images().front().payload.height == 1);
        assert(raw->images().front().payload.data()[3] == 4U);
        assert(degenerate && degenerate->reason == PylonImageRejection::Reason::InvalidDimensions);
        // A zero SDK stride reads packed rows instead of dropping the part.
        part.width = 2; part.height = 2; part.hasStride = true; part.stride = 0; part.bytes = 4;
        auto zeroStride = adapter.convertImageViewFrame(part, tracked, 103U);
        assert(zeroStride && zeroStride->images().front().payload.data()[3] == 4U);
    }

    // Every published span lives in a region reserved from the frame context: overwriting the SDK
    // buffer after conversion leaves the published bytes intact, on the view and the image paths.
    {
        std::uint8_t sdk[4] = {1, 2, 3, 4};
        CameraStereoPartView view;
        view.valid = true; view.data = sdk; view.bytes = sizeof(sdk); view.pixelType = Pylon::PixelType_Mono8;
        if (normalOnly) {
            view.width = 2U; view.height = 2U; view.stride = 2U; view.hasStride = true;
        }
        TrackedContextSource owned(GraphicsFrameContext::local());
        auto fromView = adapter.convertImageViewFrame(view, owned, 120U);
        auto own = Pylon::CPylonImage::Create(Pylon::PixelType_Mono8, 2U, 2U);
        std::size_t ownStride = 0U;
        assert(own.GetStride(ownStride));
        auto* ownBytes = static_cast<std::uint8_t*>(own.GetBuffer());
        ownBytes[0] = 1U; ownBytes[1] = 2U; ownBytes[ownStride] = 3U; ownBytes[ownStride + 1U] = 4U;
        auto fromImage = adapter.convertGraphicsImageFrame(own, {}, owned, 121U);
        assert(fromView && fromImage);
        const auto* viewPixels = fromView->images().front().payload.data();
        const auto* imagePixels = fromImage->images().front().payload.data();
        assert(viewPixels != sdk && imagePixels != ownBytes);
        std::memset(sdk, 0xEE, sizeof(sdk));
        std::memset(ownBytes, 0xEE, own.GetImageSize());
        assert(viewPixels[0] == 1U && viewPixels[3] == 4U);
        assert(imagePixels[0] == 1U && imagePixels[static_cast<std::size_t>(fromImage->images().front().payload.stride) + 1U] == 4U);
    }

    if (!normalOnly) {
        const Pylon::CPylonImage empty;
        assert(!adapter.convertGraphicsImageFrame(empty, {}, localSource));

        Pylon::CPylonDataContainer emptyContainer;
        PylonScene3DProfile profile;
        TrackedContextSource emptySource(GraphicsFrameContext::local());
        GraphicsFrameError emptyError = GraphicsFrameError::None;
        std::optional<PylonRangeRejection> emptyRejection;
        profile.family = PylonScene3DProfile::DeviceFamily::Blaze;
        assert(!adapter.convertGraphicsFrame(emptyContainer, {}, profile, emptySource, 0U, nullptr,
            &emptyRejection, &emptyError).has_value());
        for (const auto family : {PylonScene3DProfile::DeviceFamily::StereoMini,
                                  PylonScene3DProfile::DeviceFamily::StereoAce}) {
            profile.family = family;
            emptyError = GraphicsFrameError::None;
            emptyRejection.reset();
            assert(!adapter.convertGraphicsFrame(emptyContainer, {}, profile, emptySource, 0U, nullptr,
                &emptyRejection, &emptyError).has_value());
            assert(emptySource.calls == 0U);
            assert(emptyError == GraphicsFrameError::InvalidInput);
            assert(emptyRejection && emptyRejection->reason == PylonRangeRejection::Reason::MissingRange);
        }

    }

    // Synthetic SDK views use exactly the same production Stereo transaction.
    {
        float xyz[12] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
        std::uint16_t disparity[4] = {1,2,3,4};
        std::uint8_t mono[4] = {1,2,3,4};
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
                parts.intensity = mode == 0
                    ? part(mono, sizeof(mono), Pylon::PixelType_Mono8, 2)
                    : part(rgb, sizeof(rgb), Pylon::PixelType_RGB8packed, 6);
                BudgetSource budget;
                GraphicsFrameError error = GraphicsFrameError::None;
                auto frame = adapter.convertStereoParts(parts, stereo, budget, 100U, nullptr, &error);
                assert(frame && frame->hasImage() && frame->hasRangeFrame());
                // Stereo ace computes its range on the pixel grid of its color image.
                assert((frame->images().front().descriptor.registration == GraphicsImageRegistration::RegisteredToRange)
                    == (stereo.family == PylonScene3DProfile::DeviceFamily::StereoAce && mode == 1));
                assert(error == GraphicsFrameError::None && budget.calls == 1U);
                assert(budget.requested == budget.allocator->used);
                assert(budget.allocator->reserves == 1U);
            }
            parts.intensity = part(mono, sizeof(mono), Pylon::PixelType_Mono8, 2);
            parts.intensity.index = 0U; parts.range.index = 1U; parts.disparity.index = 2U;
            const bool ace = family == PylonScene3DProfile::DeviceFamily::StereoAce;
            const std::uint32_t selectedIndex = ace ? 2U : 1U;
            struct Outcome {
                std::optional<GraphicsFrame> frame;
                PylonFrameAnomalies anomalies;
                std::optional<PylonRangeRejection> first;
                GraphicsFrameError error = GraphicsFrameError::None;
                std::size_t calls = 0U;
            };
            // Every case publishes with the exact planned reserve sum and a single frame admission.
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
            const auto has = [](const Outcome& out, PylonRangeRejection::Reason reason, std::uint32_t partIndex) {
                for (std::size_t i = 0; i < out.anomalies.count; ++i)
                    if (out.anomalies.entries[i].reason == reason && out.anomalies.entries[i].affectedPart == partIndex)
                        return true;
                return false;
            };
            const auto selectedPart = [&](CameraStereoParts& input) -> CameraStereoPartView& {
                return ace ? input.disparity : input.range;
            };
            {   // Clean parts report nothing.
                const auto out = run(parts, 200U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(out.anomalies.count == 0U && !out.first);
                const auto& rangeView = out.frame->ranges().front().initialView;
                if (ace) {
                    assert(!rangeView.has_value());
                    // Disparity 2 in column 1 of row 0, on the ray through the center of the pixel.
                    const auto& range = out.frame->ranges().front().payload;
                    assert(range.zValues[1] == 500.0F && range.xValues[1] == 750.0F && range.yValues[1] == 250.0F);
                } else {
                    assert(rangeView.has_value());
                    assert(rangeView->lookDirection == (std::array<double, 3>{0.0, 0.0, 1.0}));
                    assert(rangeView->viewUp == (std::array<double, 3>{0.0, -1.0, 0.0}));
                    assert(rangeView->distanceScale == 1.15 && !rangeView->parallelProjection);
                }
            }
            {   // Steady Stereo frames, clean and malformed, allocate nothing after warmup.
                auto backing = std::make_shared<UncountedLocalBacking>();
                auto pool = GraphicsFrameContentPool::create(8U);
                TrackedContextSource tracked(GraphicsFrameContext(backing, pool));
                auto malformed = parts;
                selectedPart(malformed).bytes = ace ? 6U : 36U;
                malformed.intensity.stride = 1U;
                for (const auto* input : {&parts, &malformed}) {
                    if (normalOnly && input == &malformed) continue;
                    PylonFrameAnomalies anomalies;
                    for (int i = 0; i < 10; ++i) {
                        anomalies = {};
                        auto frame = adapter.convertStereoParts(*input, stereo, tracked, i, nullptr, nullptr, nullptr, &anomalies);
                        assert(frame && frame->hasImage() && frame->hasRangeFrame());
                    }
                    gNewCount.store(0U, std::memory_order_relaxed);
                    gCountNew.store(true, std::memory_order_release);
                    for (int i = 0; i < 100; ++i) {
                        anomalies = {};
                        auto frame = adapter.convertStereoParts(*input, stereo, tracked, i, nullptr, nullptr, nullptr, &anomalies);
                        assert(frame && frame->hasRangeFrame());
                    }
                    gCountNew.store(false, std::memory_order_release);
                    std::printf("Camera Stereo %s steady-state operator-new calls excluding backing allocator: %zu/100 frames\n",
                                ace ? "ace" : "mini", gNewCount.load(std::memory_order_acquire));
                    assert(gNewCount.load(std::memory_order_acquire) == 0U);
                }
            }
            if (!normalOnly) {   // Short buffer: the held samples are copied, the rest is zero, and the part stays.
                auto input = parts;
                auto& sel = selectedPart(input);
                sel.bytes = ace ? 6U : 36U;
                const auto out = run(input, 201U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(has(out, PylonRangeRejection::Reason::TruncatedData, selectedIndex));
                const auto& range = out.frame->ranges().front().payload;
                assert(range.validMask[0] == 1U && range.validMask[2] == 1U && range.validMask[3] == 0U);
                if (ace) assert(std::isnan(range.zValues[3]) && range.zValues[2] > 0.0F);
                else assert(range.zValues[2] == 9.0F && range.zValues[3] == 0.0F);
            }
            if (!normalOnly) {   // Small stride: min(sdkStride, row) is copied per row and the part stays.
                auto input = parts;
                selectedPart(input).stride = 2U;
                const auto out = run(input, 202U, stereo);
                assert(out.frame && out.frame->hasRangeFrame());
                assert(has(out, PylonRangeRejection::Reason::StrideBelowMinimum, selectedIndex));
            }
            {   // Padded stride: padding is skipped and nothing is reported.
                auto input = parts;
                float paddedXyz[14] = {1,2,3, 4,5,6, 0, 7,8,9, 10,11,12, 0};
                std::uint16_t paddedDisparity[6] = {1,2,0, 3,4,0};
                auto& sel = selectedPart(input);
                sel.data = ace ? static_cast<const void*>(paddedDisparity) : static_cast<const void*>(paddedXyz);
                sel.bytes = ace ? sizeof(paddedDisparity) : sizeof(paddedXyz);
                sel.stride = ace ? 6U : 28U;
                const auto out = run(input, 203U, stereo);
                assert(out.frame && out.frame->hasRangeFrame() && out.anomalies.count == 0U);
                const auto& range = out.frame->ranges().front().payload;
                if (ace) assert(std::fabs(range.zValues[2] - 1000.0F / 3.0F) < 0.01F);
                else assert(range.zValues[2] == 9.0F && range.zValues[3] == 12.0F);
            }
            {   // A standard CFA stays a CFA; an unsigned raw range code keeps its own source lineage.
                auto input = parts;
                input.intensity.pixelType = Pylon::PixelType_BayerGR8;
                const std::uint16_t expectedRange[4] = {11, 12, 13, 14};
                std::uint16_t rawRange[4] = {11, 12, 13, 14};
                auto& sel = selectedPart(input);
                sel.data = rawRange; sel.bytes = sizeof(rawRange); sel.stride = 4U;
                sel.pixelType = Pylon::PixelType_Mono16;
                const auto out = run(input, 204U, stereo);
                std::memset(rawRange, 0xEE, sizeof(rawRange));   // the published bytes are a copy
                assert(out.frame && !out.frame->hasRangeFrame() && out.frame->images().size() == 2U);
                assert(!has(out, PylonRangeRejection::Reason::UnsupportedFormat, 0U));
                assert(has(out, PylonRangeRejection::Reason::UnsupportedFormat, selectedIndex));
                const auto& image = out.frame->images()[0].payload;
                assert(image.pixelFormat == GraphicsImagePixelFormat::BayerGR8 && image.data()[3] == 4U);
                assert(out.frame->images()[0].descriptor.sampleAliases.size() == 1U);
                const auto& raw = out.frame->images()[1].payload;
                assert(raw.pixelFormat == GraphicsImagePixelFormat::Mono16 && raw.width == 2 && raw.height == 2);
                assert(std::memcmp(raw.data(), expectedRange, sizeof(expectedRange)) == 0);
            }
            {   // A missing part is absent with a diagnostic and never removes another part.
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
            if (!normalOnly) {   // Anomalies in two parts are all counted and both parts are published.
                auto input = parts;
                input.intensity.stride = 1U;
                selectedPart(input).bytes = ace ? 6U : 36U;
                const auto out = run(input, 207U, stereo);
                assert(out.frame && out.frame->hasImage() && out.frame->hasRangeFrame());
                assert(has(out, PylonRangeRejection::Reason::StrideBelowMinimum, 0U));
                assert(has(out, PylonRangeRejection::Reason::TruncatedData, selectedIndex));
                assert(out.anomalies.count >= 2U);
            }
            if (!normalOnly) {   // Every selected part empty: nothing is published and no frame is admitted.
                CameraStereoParts none;
                auto out = run(none, 208U, stereo);
                assert(!out.frame && out.calls == 0U && out.error == GraphicsFrameError::InvalidInput);
                assert(out.anomalies.count >= 1U);
                auto input = parts;
                input.intensity.bytes = 0U; selectedPart(input).data = nullptr;
                out = run(input, 209U, stereo);
                assert(!out.frame && out.calls == 0U && out.error == GraphicsFrameError::InvalidInput);
                assert(has(out, PylonRangeRejection::Reason::MissingData, 0U));
                assert(has(out, PylonRangeRejection::Reason::MissingData, selectedIndex));
            }
            if (!normalOnly) {   // Missing or invalid calibration publishes the samples as a raw range image.
                auto uncalibrated = stereo;
                if (ace) uncalibrated.baseline = 0.0; else uncalibrated.focalLength = 0.0;
                auto input = parts;
                auto& sel = selectedPart(input);
                const std::uint16_t depth[4] = {5, 6, 7, 8};
                sel.data = depth; sel.bytes = sizeof(depth); sel.stride = 4U; sel.pixelType = Pylon::PixelType_Coord3D_C16;
                auto out = run(input, 210U, uncalibrated);
                assert(out.frame && !out.frame->hasRangeFrame() && out.frame->images().size() == 2U);
                assert(has(out, PylonRangeRejection::Reason::InvalidCalibration, selectedIndex));
                assert(std::memcmp(out.frame->images()[1].payload.data(), depth, sizeof(depth)) == 0);
                uncalibrated.coordinateScale = 0.0; uncalibrated.baseline = 0.0; uncalibrated.focalLength = 0.0;
                out = run(input, 211U, uncalibrated);
                assert(out.frame && has(out, PylonRangeRejection::Reason::MissingCalibration, selectedIndex));
            }
            if (!normalOnly) {
                BudgetSource shortBudget;
                shortBudget.shortage = 1U;
                GraphicsFrameError error = GraphicsFrameError::None;
                auto frame = adapter.convertStereoParts(parts, stereo, shortBudget, 102U, nullptr, &error);
                assert(!frame && error == GraphicsFrameError::Capacity);
                assert(shortBudget.calls == 1U && shortBudget.allocator->used < shortBudget.requested);
            }
        }
    }

    // Blaze conversion through the neutral source seam: the range keeps the
    // previous XYZ values, validity mask, auxiliary channels and cloud colours,
    // a provided storage function receives the range block, and no explicit
    // point cloud is produced for the same points.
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
        source.width = 2;
        source.height = 2;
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
            storageBlock = std::shared_ptr<std::uint8_t>(
                new std::uint8_t[bytes], std::default_delete<std::uint8_t[]>());
            return storageBlock;
        });

        BlazeGraphicsFrameAdapter blaze;
        TrackedContextSource frameSource(storage);
        const auto scene = blaze.convertSource(source, frameSource);
        assert(scene.has_value());
        GraphicsRangeFrameLayout expected;
        expected.width = 2; expected.height = 2;
        expected.channels.x = true; expected.channels.y = true; expected.channels.validMask = true;
        expected.channels.intensity = true; expected.channels.confidence = true; expected.channels.rgb = true;
        const auto expectedPlan = planGraphicsRangeWrite(expected);
        assert(expectedPlan && frameSource.calls == 1U);
        // The intensity is an image of its own and a channel of the range, in one block.
        assert(scene->images().size() == 1U);
        const std::size_t imageBytes = scene->images().front().payload.pixels.sizeBytes();
        assert(imageBytes == 2U * 2U * sizeof(std::uint16_t));
        assert(frameSource.requestedBytes >= expectedPlan.value().totalBytes + imageBytes);
        const GraphicsFrame sharedScene = *scene;
        assert(sharedScene.ranges().front().payload.zValues.data()
            == scene->ranges().front().payload.zValues.data());
        assert(storageCalls == 1U && storageBlock != nullptr);
        assert(scene->ranges().size() == 1U && scene->pointClouds().empty());
        const auto& blazeView = scene->ranges().front().initialView;
        assert(blazeView.has_value());
        assert(blazeView->lookDirection == (std::array<double, 3>{0.0, 0.0, 1.0}));
        assert(blazeView->viewUp == (std::array<double, 3>{0.0, -1.0, 0.0}));
        assert(blazeView->distanceScale == 1.0 && !blazeView->parallelProjection);

        const RangeFrame& range = scene->ranges().front().payload;
        assert(range.width == 2 && range.height == 2);
        assert(range.zValues.size() == 4U);
        const auto* const block = storageBlock.get();
        const auto inBlock = [&](const void* sample) {
            const auto* const byte = static_cast<const std::uint8_t*>(sample);
            return byte >= block && byte < block + frameSource.requestedBytes;
        };
        assert(inBlock(range.zValues.data()) && inBlock(scene->images().front().payload.data()));
        assert(range.xValues[0] == 1.0F && range.yValues[0] == 2.0F && range.zValues[0] == 3.0F);
        assert(range.xValues[1] == 4.0F && range.yValues[1] == 5.0F && range.zValues[1] == 6.0F);
        assert(range.xValues[2] == 7.0F && range.zValues[2] == 9.0F);
        assert(range.validMask.size() == 4U);
        assert(range.validMask[0] == 1U && range.validMask[1] == 1U
            && range.validMask[2] == 1U && range.validMask[3] == 0U);
        assert(range.intensity.size() == 4U && range.intensity[2] == 300.0F);
        assert(range.intensityBits == 16U);
        assert(range.confidence.size() == 4U && range.confidence[3] == 10.0F);
        assert(range.confidenceBits == 16U);
        assert(range.xyCoordinateMode == RangeFrameXYCoordinateMode::ExplicitXY);
        assert(range.zScale == 1.0);
        assert(range.canDerivePointCloud());
        // The range RGB channel keeps the explicit cloud's grayscale colours
        // and its row-major sample order.
        assert(range.rgb.size() == 12U);
        assert(range.rgb[0] == 0U && range.rgb[1] == 0U && range.rgb[2] == 0U);
        assert(range.rgb[3] == 0U && range.rgb[4] == 0U && range.rgb[5] == 0U);
        assert(range.rgb[6] == 1U && range.rgb[7] == 1U && range.rgb[8] == 1U);
        assert(range.rgb[9] == 1U && range.rgb[10] == 1U && range.rgb[11] == 1U);

        if (!normalOnly) {
            // Range evidence names the real failed rule, keeps the SDK sequence, and
            // stays empty when a valid range (and its intensity) is retained.
            std::optional<PylonRangeRejection> rejection;
            const auto retainedRange = blaze.convertSource(source, frameSource, 82U, &rejection);
            assert(retainedRange.has_value() && !rejection.has_value());

            BlazeRangeSource missing;
            missing.width = 2;
            missing.height = 2;
            rejection.reset();
            assert(!blaze.convertSource(missing, frameSource, 83U, &rejection).has_value());
            assert(rejection.has_value());
            assert(rejection->reason == PylonRangeRejection::Reason::MissingData);
            assert(rejection->frameSequence == 83U);
            assert(rejection->width == 2U && rejection->height == 2U);

            frameSource.context = testContext([](const std::size_t) { return std::shared_ptr<std::uint8_t>(); });
            rejection.reset();
            assert(!blaze.convertSource(source, frameSource, 84U, &rejection).has_value());
            assert(rejection.has_value());
            assert(rejection->reason == PylonRangeRejection::Reason::StorageRefused);
            assert(rejection->frameSequence == 84U);
            assert(rejection->requestedStorageBytes > 0U);
            assert(rejection->reportedStride == 0U && rejection->effectiveStride == source.coordinateStride);
            assert(rejection->readableBytes == sizeof(coordinates));
            assert(rejection->requiredBytes == sizeof(coordinates));

            frameSource.context = GraphicsFrameContext::local();
            auto shortStride = source;
            shortStride.coordinateStride = source.coordinateStride / 2U;
            shortStride.reportedCoordinateStride = shortStride.coordinateStride;
            rejection.reset();
            const auto fittedRange = blaze.convertSource(shortStride, frameSource, 85U, &rejection);
            assert(fittedRange && fittedRange->hasRangeFrame());
            assert(fittedRange->ranges().front().payload.zValues[1] == 0.0F);
            assert(rejection && rejection->reason == PylonRangeRejection::Reason::StrideBelowMinimum);
            assert(rejection->reportedStride == shortStride.reportedCoordinateStride);
            assert(rejection->effectiveStride == shortStride.coordinateStride);
            assert(rejection->minimumRowBytes == source.coordinateStride);

            auto shortData = source;
            shortData.coordinateReadableBytes = sizeof(float) * 4U;
            shortData.intensity.readableBytes = sizeof(std::uint16_t);
            rejection.reset();
            const auto fittedShort = blaze.convertSource(shortData, frameSource, 86U, &rejection);
            assert(fittedShort && fittedShort->hasRangeFrame());
            assert(rejection && rejection->reason == PylonRangeRejection::Reason::TruncatedData);
            assert(fittedShort->ranges().front().payload.zValues[3] == 0.0F);
            assert(fittedShort->ranges().front().payload.intensity[1] == 0.0F);

            auto different = source;
            different.intensity.width = 1; different.intensity.height = 2;
            different.intensity.stride = 2; different.intensity.readableBytes = 2;
            different.confidence.width = 3; different.confidence.height = 1;
            different.confidence.stride = 2; different.confidence.readableBytes = 2;
            PylonFrameAnomalies anomalies;
            rejection.reset();
            const auto independent = blaze.convertSource(different, frameSource, 88U, &rejection, &anomalies);
            assert(independent && independent->hasRangeFrame() && independent->images().size() == 2U);
            assert(independent->images()[0].payload.width == 1 && independent->images()[0].payload.height == 2);
            assert(independent->images()[1].payload.width == 3 && independent->images()[1].payload.height == 1);
            bool sawIntensity = false, sawConfidence = false;
            for (std::size_t i = 0; i < anomalies.count; ++i) {
                sawIntensity |= anomalies.entries[i].affectedPart == 1U;
                sawConfidence |= anomalies.entries[i].affectedPart == 2U;
            }
            assert(anomalies.count >= 2U && sawIntensity && sawConfidence);
            assert(independent->ranges().front().payload.zValues[0] == 3.0F);

            // A listed part without bytes is absent with a diagnostic and adds no zero-filled channel.
            auto emptyIntensity = source;
            emptyIntensity.intensity.readableBytes = 0U;
            PylonFrameAnomalies emptyAnomalies;
            rejection.reset();
            const auto withoutIntensity = blaze.convertSource(
                emptyIntensity, frameSource, 89U, &rejection, &emptyAnomalies);
            assert(withoutIntensity && withoutIntensity->hasRangeFrame());
            assert(withoutIntensity->ranges().front().payload.intensity.empty()
                && withoutIntensity->ranges().front().payload.rgb.empty());
            assert(withoutIntensity->ranges().front().payload.confidence.size() == 4U);
            assert(emptyAnomalies.count == 1U && emptyAnomalies.entries[0].affectedPart == 1U
                && emptyAnomalies.entries[0].reason == PylonRangeRejection::Reason::MissingData);

            auto noRange = source;
            noRange.coordinates = nullptr; noRange.coordinateReadableBytes = 0U;
            rejection.reset();
            const auto auxOnly = blaze.convertSource(noRange, frameSource, 87U, &rejection);
            assert(auxOnly && auxOnly->images().size() == 2U && !auxOnly->hasRangeFrame());
            assert(rejection && rejection->reason == PylonRangeRejection::Reason::MissingRange);
            assert(auxOnly->images().front().payload.data()[0] == 100U);

            auto oddRange = source;
            oddRange.rangeAsImage = true;
            std::uint8_t rawBytes[] = {1U, 2U, 3U};
            oddRange.rawRange = {rawBytes, 2U, Pylon::PixelType_BayerGR8, sizeof(rawBytes)};
            rejection.reset();
            const auto retainedRaw = blaze.convertSource(oddRange, frameSource, 88U, &rejection);
            std::memset(rawBytes, 0xEE, sizeof(rawBytes));   // the published bytes are a copy
            assert(retainedRaw && retainedRaw->images().size() == 2U && !retainedRaw->hasRangeFrame());
            assert(rejection);
            const auto& raw = retainedRaw->sourceComponents().front().payload;
            const std::uint8_t expectedRaw[] = {1U, 2U, 3U};
            assert(raw.layout.format->code == static_cast<std::uint32_t>(Pylon::PixelType_BayerGR8));
            assert(raw.partBytes[0].size() == sizeof(expectedRaw));
            assert(std::memcmp(raw.partBytes[0].data(), expectedRaw, sizeof(expectedRaw)) == 0);

        }

        // Steady blaze frames, clean and malformed, allocate nothing after warmup.
        {
            auto backing = std::make_shared<UncountedLocalBacking>();
            auto pool = GraphicsFrameContentPool::create(8U);
            TrackedContextSource steady(GraphicsFrameContext(backing, pool));
            auto malformed = source;
            malformed.coordinateStride = source.coordinateStride / 2U;
            malformed.reportedCoordinateStride = malformed.coordinateStride;
            malformed.coordinateReadableBytes = sizeof(float) * 4U;
            malformed.intensity.readableBytes = sizeof(std::uint16_t);
            malformed.confidence.stride = 1U;
            for (const auto* input : {&source, &malformed}) {
                if (normalOnly && input == &malformed) continue;
                PylonFrameAnomalies steadyAnomalies;
                for (int i = 0; i < 10; ++i) {
                    steadyAnomalies = {};
                    auto frame = blaze.convertSource(*input, steady, i, nullptr, &steadyAnomalies);
                    assert(frame && frame->hasRangeFrame());
                }
                gNewCount.store(0U, std::memory_order_relaxed);
                gCountNew.store(true, std::memory_order_release);
                for (int i = 0; i < 100; ++i) {
                    steadyAnomalies = {};
                    auto frame = blaze.convertSource(*input, steady, i, nullptr, &steadyAnomalies);
                    assert(frame && frame->hasRangeFrame());
                }
                gCountNew.store(false, std::memory_order_release);
                std::printf("Camera blaze %s steady-state operator-new calls excluding backing allocator: %zu/100 frames\n",
                            input == &source ? "clean" : "malformed", gNewCount.load(std::memory_order_acquire));
                assert(gNewCount.load(std::memory_order_acquire) == 0U);
            }
        }
    }
    // Same-grab chunk facts become GraphicsFrame capture information.
    {
        const auto absent = CameraCaptureFacts::fromChunkValues(std::nullopt, std::nullopt);
        assert(!absent.frameId && !absent.timestampTicks);
        const auto sentinels = CameraCaptureFacts::fromChunkValues(
            std::int64_t{-1}, std::numeric_limits<std::int64_t>::min());
        assert(!sentinels.frameId && !sentinels.timestampTicks);
        const auto zero = CameraCaptureFacts::fromChunkValues(
            std::int64_t{0}, std::int64_t{0});
        assert(zero.frameId && *zero.frameId == 0U);
        assert(zero.timestampTicks && *zero.timestampTicks == 0U);
        const auto native = CameraCaptureFacts::fromChunkValues(
            std::int64_t{281474976710655LL}, std::int64_t{9000000000LL});
        assert(native.frameId && *native.frameId == 281474976710655ULL);
        assert(native.timestampTicks && *native.timestampTicks == 9000000000ULL);

        auto zeroFrame = adapter.convertGraphicsImageFrame(source, zero, localSource, 99U);
        assert(zeroFrame && zeroFrame->hasImage());
        assert(zeroFrame->metadata().frameId == "0" && zeroFrame->metadata().frameIndex == std::uint64_t{0});
        assert(zeroFrame->images().front().payload.frameSequence == 99U);
        const auto& zeroCapture = zeroFrame->images().front().descriptor.capture;
        assert(zeroCapture.time.ticks == 0U && zeroCapture.time.clock == GraphicsClock::Device);

        auto emptyFrame = adapter.convertGraphicsImageFrame(source, {}, localSource, 100U);
        assert(emptyFrame && emptyFrame->hasImage());
        assert(emptyFrame->metadata().frameId.empty() && !emptyFrame->metadata().frameIndex);
        assert(emptyFrame->images().front().payload.frameSequence == 100U);
        assert(emptyFrame->images().front().descriptor.capture.time.clock == GraphicsClock::None);

        const auto maximum = CameraCaptureFacts::fromChunkValues(
            std::numeric_limits<std::int64_t>::max(), std::numeric_limits<std::int64_t>::max());
        auto maximumFrame = adapter.convertGraphicsImageFrame(source, maximum, localSource, 101U);
        assert(maximumFrame && maximumFrame->hasImage());
        assert(maximumFrame->metadata().frameId
            == std::to_string(static_cast<std::uint64_t>((std::numeric_limits<std::int64_t>::max)())));
        assert(maximumFrame->images().front().descriptor.capture.time.ticks
            == static_cast<std::uint64_t>((std::numeric_limits<std::int64_t>::max)()));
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
        // A measured zero is a value.
        assert(known.profile.principalPointU == 0.0 && known.profile.principalPointV == 480.0);

        // The profile of the capture before is known, and must not be used again.
        port.refused = {RegisterPort::frequency};
        auto settings = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", known.profile);
        assert(settings.ticksPerSecond == 0U && settings.profile.hasDisparityCalibration());

        // One missing value makes the whole calibration unknown, which shows the raw range.
        port.refused = {RegisterPort::focalLength};
        settings = CameraCaptureSettings::read(*nodes._Ptr, "BaslerGigE", known.profile);
        assert(settings.ticksPerSecond == 125000000U);
        assert(settings.profile.family == ace.family && settings.profile.geometry == ace.geometry);
        assert(settings.profile.coordinateScale == 0.0 && settings.profile.baseline == 0.0);
        assert(settings.profile.focalLength == 0.0 && !settings.profile.hasDisparityCalibration());

        // The same holds when the camera says beforehand that a value cannot be read, or lacks it.
        PylonScene3DProfile mini;
        mini.family = PylonScene3DProfile::DeviceFamily::StereoMini;
        mini.geometry = PylonScene3DProfile::GeometryKind::DirectXyzRange;
        const auto readWith = [&port](const std::string& from, const std::string& to, const PylonScene3DProfile& profile) {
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

        // Stereo mini delivers a depth: it needs no baseline, and without a scale the depth is as it is.
        assert(readWith("Scan3dBaseline", "Other", mini).coordinateScale == 0.0625);
        assert(readWith("Scan3dCoordinateScale", "Other", mini).coordinateScale == 1.0);
        assert(unknown(readWith(address(RegisterPort::scale) + "RO", address(RegisterPort::scale) + "WO", mini)));

        // A camera without an offset has none; one that has it and does not tell it leaves it open.
        const std::string offsetNode = "<FloatReg Name=\"Scan3dCoordinateOffset\">" + address(RegisterPort::offset)
            + "RO</AccessMode><pPort>Device</pPort><Cachable>NoCache</Cachable><Endianess>LittleEndian</Endianess>"
              "</FloatReg><Port Name=\"Device\"/>";
        assert(readWith("<Port Name=\"Device\"/>", offsetNode, ace).hasDisparityCalibration());
        port.refused = {RegisterPort::offset};
        assert(unknown(readWith("<Port Name=\"Device\"/>", offsetNode, ace)));
    }
    // An exposure time is a positive number or nothing.
    for (const double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity()}) {
        assert(!CameraCaptureFacts::fromChunkValues(std::nullopt, std::nullopt, invalid).exposureTimeUs);
    }
    // GigE cameras report their tick frequency; USB3 Vision cameras count nanoseconds.
    assert(CameraCaptureFacts::timestampTickFrequency(125000000, Pylon::BaslerGigEDeviceClass) == 125000000U);
    assert(CameraCaptureFacts::timestampTickFrequency(std::nullopt, Pylon::BaslerUsbDeviceClass) == 1000000000U);
    assert(CameraCaptureFacts::timestampTickFrequency(std::nullopt, Pylon::BaslerGigEDeviceClass) == 0U);
    assert(CameraCaptureFacts::timestampTickFrequency(0, "BaslerCamEmu") == 0U);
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
        described(direct->images().front().descriptor.capture);

        const auto packed = Pylon::CPylonImage::Create(Pylon::PixelType_Mono12p, 4U, 2U);
        const auto converted = adapter.convertGraphicsImageFrame(packed, facts, localSource, 2U);
        assert(converted);
        described(converted->images().front().descriptor.capture);

        const float points[] = {1,2,3, 4,5,6, 7,8,9, 10,11,12};
        BlazeRangeSource blaze;
        blaze.coordinates = reinterpret_cast<const std::uint8_t*>(points);
        blaze.width = blaze.height = 2;
        blaze.coordinateStride = sizeof(points) / 2;
        blaze.coordinateReadableBytes = sizeof(points);
        const auto ranged = BlazeGraphicsFrameAdapter{}.convertSource(blaze, localSource, 3U, nullptr, nullptr, &facts);
        assert(ranged && ranged->hasRangeFrame());
        described(ranged->ranges().front().descriptor.capture);

        // Without chunk data the camera is still named and no exposure time is claimed.
        CameraCaptureFacts unknown;
        unknown.camera = facts.camera;
        const auto bare = adapter.convertGraphicsImageFrame(source, unknown, localSource, 4U);
        assert(bare);
        const auto& capture = bare->images().front().descriptor.capture;
        assert(capture.camera.serialNumber == "24012345" && capture.attributes.empty());
        assert(capture.time.clock == GraphicsClock::None);
    }

    // Fixed-buffer direct layout selection and IBufferFactory invariants.
    verifyDirectAliasLayouts();
    {
        FixedBufferFactory factory;
        std::array<std::uint8_t, 128> buf0{};
        std::array<std::uint8_t, 128> buf1{};
        factory.configure({buf0.data(), buf1.data()}, 128U);
        assert(factory.size() == 2U);

        if (!normalOnly) {
            // Oversized request throws (never returns nullptr).
            bool threwOversize = false;
            try {
                void* ptr = nullptr;
                std::intptr_t ctx = -1;
                factory.AllocateBuffer(256U, &ptr, ctx);
            } catch (const std::bad_alloc&) {
                threwOversize = true;
            }
            assert(threwOversize);

        }

        void* p0 = nullptr; std::intptr_t c0 = -1;
        void* p1 = nullptr; std::intptr_t c1 = -1;
        factory.AllocateBuffer(128U, &p0, c0);
        factory.AllocateBuffer(128U, &p1, c1);
        assert(factory.allocatedCount() == 2U);
        assert(p0 == factory.addressOf(static_cast<std::size_t>(c0)));
        assert(p1 == factory.addressOf(static_cast<std::size_t>(c1)));
        assert(c0 != c1);

        if (!normalOnly) {
            // Exhaustion throws std::bad_alloc.
            bool threwExhausted = false;
            try {
                void* ptr = nullptr;
                std::intptr_t ctx = -1;
                factory.AllocateBuffer(64U, &ptr, ctx);
            } catch (const std::bad_alloc&) {
                threwExhausted = true;
            }
            assert(threwExhausted);

        }

        factory.FreeBuffer(p0, c0);
        factory.FreeBuffer(p1, c1);
        assert(factory.freedCount() == 2U);

        // A Stereo 3D intensity image part lying aligned inside a fixed buffer stays in place
        // while a non-direct 2D format (RGB8planar) on the same fixed-buffer builder falls back cleanly.
        FixedTestSource fixed3d(256U);
        for (std::size_t i = 0U; i < 16U; ++i) fixed3d.data()[i] = static_cast<std::uint8_t>(0x40U + i);
        CameraStereoParts parts;
        parts.intensity.valid = true;
        parts.intensity.data = fixed3d.data();
        parts.intensity.bytes = 16U;
        parts.intensity.width = 4U;
        parts.intensity.height = 4U;
        parts.intensity.pixelType = Pylon::PixelType_Mono8;
        parts.intensity.hasStride = true;
        parts.intensity.stride = 4U;
        PylonScene3DProfile stereoProfile;
        stereoProfile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
        GraphicsFrameBuilder fixed3dBuilder(fixed3d);
        const bool ok3d = adapter.convertStereoPartsToBuilder(parts, stereoProfile, fixed3dBuilder, {}, 1U);
        assert(ok3d);
        const auto published3d = fixed3dBuilder.publish();
        assert(published3d && published3d.value().firstImage() != nullptr);
        // Intensity image part inside the fixed buffer stayed zero-copy in place!
        assert(published3d.value().firstImage()->payload.pixels.data() == fixed3d.data());
        assert(published3d.value().firstImage()->payload.pixels[0] == 0x40U);
    }
    return 0;
}
