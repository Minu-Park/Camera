#pragma once

/**
 * @file FixedBufferFactory.h
 * @brief Pylon::IBufferFactory bridging pre-allocated fixed-address buffers into CInstantCamera.
 *
 * Each buffer keeps its virtual address for the entire capture. While downstream readers still
 * hold a delivered frame, its CGrabResultPtr stays retained in m_inFlight[index] so pylon never
 * overwrites that buffer; releaseBuffer(index) drops the handle outside m_mutex so pylon returns
 * the buffer to its input queue without lock inversion.
 */

#include <pylon/BufferFactory.h>
#include <pylon/GrabResultPtr.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <new>
#include <vector>

class FixedBufferFactory final : public Pylon::IBufferFactory
{
public:
    void configure(std::vector<void*> addresses, const std::size_t bytesPerBuffer)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_addresses = std::move(addresses);
        m_bytesPerBuffer = bytesPerBuffer;
        m_freeIndices.clear();
        m_freeIndices.reserve(m_addresses.size());
        for (std::size_t i = m_addresses.size(); i > 0U; --i) m_freeIndices.push_back(i - 1U);
        m_inFlight.assign(m_addresses.size(), Pylon::CGrabResultPtr{});
        m_allocated.store(0U, std::memory_order_relaxed);
        m_freed.store(0U, std::memory_order_relaxed);
    }

    /**
     * Throws on exhaustion or undersized buffers: returning nullptr lets CInstantCamera start
     * silently without buffers.
     */
    void AllocateBuffer(const std::size_t bufferSize, void** const pCreatedBuffer,
                        std::intptr_t& bufferContext) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_freeIndices.empty() || bufferSize > m_bytesPerBuffer) throw std::bad_alloc();
        const std::size_t index = m_freeIndices.back();
        if (!m_addresses[index]) throw std::bad_alloc();
        m_freeIndices.pop_back();
        *pCreatedBuffer = m_addresses[index];
        bufferContext = static_cast<std::intptr_t>(index);
        m_allocated.fetch_add(1U, std::memory_order_relaxed);
    }

    void FreeBuffer(void* /*pCreatedBuffer*/, const std::intptr_t bufferContext) noexcept override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto index = static_cast<std::size_t>(bufferContext);
        if (index < m_addresses.size()) m_freeIndices.push_back(index);
        m_freed.fetch_add(1U, std::memory_order_relaxed);
    }

    void DestroyBufferFactory() override {}

    [[nodiscard]] std::size_t size() const noexcept
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_addresses.size();
    }

    [[nodiscard]] void* addressOf(const std::size_t index) const noexcept
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return index < m_addresses.size() ? m_addresses[index] : nullptr;
    }

    /** Retains @p result for @p index BEFORE delivery so a synchronous reuse callback sees it. */
    void retainInFlight(const std::size_t index, const Pylon::CGrabResultPtr& result)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (index < m_inFlight.size()) m_inFlight[index] = result;
    }

    /**
     * Releases the retained CGrabResultPtr for @p index outside m_mutex so pylon's internal queue
     * or FreeBuffer() cannot deadlock on m_mutex.
     */
    void releaseBuffer(const std::size_t index) noexcept
    {
        Pylon::CGrabResultPtr dropped;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (index < m_inFlight.size())
            {
                dropped = m_inFlight[index];
                m_inFlight[index].Release();
            }
        }
        dropped.Release();
    }

    /** Releases every retained CGrabResultPtr outside m_mutex after StopGrabbing(). */
    void releaseAllInFlight() noexcept
    {
        std::vector<Pylon::CGrabResultPtr> dropped;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            dropped.swap(m_inFlight);
            m_inFlight.resize(m_addresses.size());
        }
        for (auto& handle : dropped) handle.Release();
    }

    [[nodiscard]] std::size_t allocatedCount() const noexcept { return m_allocated.load(std::memory_order_relaxed); }
    [[nodiscard]] std::size_t freedCount() const noexcept { return m_freed.load(std::memory_order_relaxed); }

private:
    mutable std::mutex m_mutex;
    std::vector<void*> m_addresses;
    std::size_t m_bytesPerBuffer = 0;
    std::vector<std::size_t> m_freeIndices;
    std::vector<Pylon::CGrabResultPtr> m_inFlight;
    std::atomic<std::size_t> m_allocated{0};
    std::atomic<std::size_t> m_freed{0};
};
