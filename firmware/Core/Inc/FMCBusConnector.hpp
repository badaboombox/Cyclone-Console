/* Cyclone Console - RasterIX bus connector for the FMC link.
 *
 * The RasterIX driver asks for a buffer, fills it with commands and hands it back with writeData(); this class sends
 * the bytes to the FPGA's command FIFO by MDMA. When the FIFO is full, the FPGA holds the bus. */
#ifndef FMC_BUS_CONNECTOR_HPP
#define FMC_BUS_CONNECTOR_HPP

#include "IBusConnector.hpp"
#include "RenderConfigs.hpp"
#include "srh_fmc.h"
#include "srh_fpga.h"
#include <cstdint>

namespace srh
{

/* Two display lists per strip of the screen, plus one small buffer for texture and vertex uploads. The driver asks for
 * exactly these indices, and a list buffer has to hold a whole display list. */
static constexpr uint32_t LIST_BUFFERS = 2U * rr::RenderConfig::getDisplayLines();
static constexpr uint32_t BUFFER_COUNT = LIST_BUFFERS + 1U;
static constexpr uint32_t LIST_BYTES   = RIX_CORE_THREADED_RASTERIZATION_DISPLAY_LIST_SIZE;
static constexpr uint32_t STORE_BYTES  = RIX_CORE_TEXTURE_PAGE_SIZE + 64U;   /* one page and its command header */
static constexpr uint32_t ARENA_BYTES  = LIST_BUFFERS * LIST_BYTES;

/* In AXI SRAM (.rixheap, zeroed at boot) */
inline uint8_t g_listBuf[LIST_BUFFERS][LIST_BYTES] __attribute__((section(".rixheap")));
inline uint8_t g_storeBuf[STORE_BYTES] __attribute__((section(".rixheap"), aligned(4)));

/* The driver may move the borders between the list buffers, so that a busy strip gets more room. Length 0 = the
 * default place. */
inline uint32_t g_listOff[LIST_BUFFERS];
inline uint32_t g_listLen[LIST_BUFFERS];

inline uint8_t* bufPtr(const uint8_t i)
{
    if (i >= LIST_BUFFERS) return &g_storeBuf[0];
    return (g_listLen[i] != 0U) ? (&g_listBuf[0][0] + g_listOff[i]) : &g_listBuf[i][0];
}

inline uint32_t bufBytes(const uint8_t i)
{
    if (i >= LIST_BUFFERS) return STORE_BYTES;
    return (g_listLen[i] != 0U) ? g_listLen[i] : LIST_BYTES;
}

class FMCBusConnector : public rr::IBusConnector
{
public:
    bool stalled() const { return m_stalled; }
    uint32_t badIndex() const { return m_badIndex; }

    void writeData(const uint8_t index, const uint32_t size, const uint32_t offset = 0) override
    {
        if (index >= BUFFER_COUNT) return;
        if ((offset + size) > bufBytes(index)) { m_badIndex++; return; }
        const uint8_t* p = bufPtr(index) + offset;
        uint32_t words = size / 4U;

        /* Returns at once; the transfer runs, or waits its turn, while the CPU builds the next list. */
        if (SrhMdma_Start(p, words * 4U)) return;

        /* The MDMA refused: push it by hand. GUARD_WORDS stay free in the FIFO, because overfilling it corrupts the
         * command stream. Bounded, so that a stuck FPGA cannot block the bus for good. */
        uint32_t stall = 0;
        while (words != 0U)
        {
            if (++stall > STALL_LIMIT) { m_stalled = true; return; }
            uint16_t free_w = *FPGA_STATUS_FREEWORDS_ADDR;
            if (free_w > FPGA_FIFO_WORDS) continue;    /* misread */
            uint32_t n = (free_w > GUARD_WORDS) ? (uint32_t)(free_w - GUARD_WORDS) : 0U;
            if (n == 0U) continue;
            stall = 0;
            if (n > words) n = words;
            for (uint32_t i = 0; i < n; i++)
            {
                uint32_t v;
                __builtin_memcpy(&v, p, sizeof(v));    /* the source may be unaligned */
                p += 4;
                *FPGA_STREAM_ADDR = (uint16_t)(v & 0xFFFFU);
                *FPGA_STREAM_ADDR = (uint16_t)(v >> 16);
            }
            words -= n;
        }
    }

    void readData(const uint8_t, const uint32_t) override {}

    /* The driver calls this before it reuses a buffer. */
    void blockUntilTransferIsComplete() override { SrhMdma_Wait(); }

    /* Never returns an empty span: the driver subtracts the header size from the length without a check. */
    tcb::span<uint8_t> requestWriteBuffer(const uint8_t index) override
    {
        const uint8_t i = (index < BUFFER_COUNT) ? index : (uint8_t)(BUFFER_COUNT - 1U);
        if (index >= BUFFER_COUNT) { m_badIndex++; }
        return { bufPtr(i), (std::size_t)bufBytes(i) };
    }

    tcb::span<uint8_t> requestReadBuffer(const uint8_t) override { return {}; }

    uint8_t getWriteBufferCount() const override { return BUFFER_COUNT; }
    uint8_t getReadBufferCount() const override { return 0U; }

    tcb::span<uint8_t> requestWriteArena() override
    {
        return { &g_listBuf[0][0], (std::size_t)ARENA_BYTES };
    }

    /* Only for a list buffer whose transfer has finished; whole 32-bit words inside the arena. */
    bool setWriteBufferExtent(const uint8_t index, const uint32_t offset, const uint32_t size) override
    {
        if ((index >= LIST_BUFFERS) || (size == 0U) || ((offset | size) & 3U) != 0U
            || (offset > ARENA_BYTES) || (size > (ARENA_BYTES - offset)))
        {
            m_badIndex++;
            return false;
        }
        g_listOff[index] = offset;
        g_listLen[index] = size;
        return true;
    }

private:
    static constexpr uint16_t GUARD_WORDS = 64U;
    static constexpr uint32_t STALL_LIMIT = 200000U;

    bool m_stalled { false };    /* a transfer was given up */
    uint32_t m_badIndex { 0 };   /* requests for a buffer that does not exist, or past its end */
};

} // namespace srh

#endif // FMC_BUS_CONNECTOR_HPP
