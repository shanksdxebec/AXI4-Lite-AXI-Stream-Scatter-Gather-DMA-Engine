#ifndef SIMPLE_DMA_H
#define SIMPLE_DMA_H

#include <stdint.h>
#include <stdbool.h>

// -----------------------------------------------------------------------------
// Register Offset Map (AXI4-Lite Slave, 32-bit aligned)
// -----------------------------------------------------------------------------
#define DMA_MM2S_CTRL_OFFSET    0x00U   //: START (W1P), [1]: IRQ_EN
#define DMA_MM2S_STAT_OFFSET    0x04U   //: BUSY, [1]: DONE
#define DMA_MM2S_SRC_OFFSET     0x08U   // [15:0]: Source Word Address
#define DMA_MM2S_LEN_OFFSET     0x0CU   // [15:0]: Transfer Length (Words)

#define DMA_S2MM_CTRL_OFFSET    0x10U   //: START (W1P), [1]: IRQ_EN
#define DMA_S2MM_STAT_OFFSET    0x14U   //: BUSY, [1]: DONE, [2]: FRAME_ERR
#define DMA_S2MM_DST_OFFSET     0x18U   // [15:0]: Destination Word Address
#define DMA_S2MM_LEN_OFFSET     0x1CU   // [15:0]: Transfer Length (Words)

#define DMA_SG_CTRL_OFFSET      0x20U   //: START (W1P), [1]: IRQ_EN
#define DMA_SG_STAT_OFFSET      0x24U   //: BUSY, [1]: DONE, [2]: DESC_ERR
#define DMA_SG_BASE_OFFSET      0x28U   // [15:0]: Descriptor Table Base Word Addr
#define DMA_SG_COUNT_OFFSET     0x2CU   // [15:0]: Number of Chained Descriptors

// Control & Status Bit Masks
#define DMA_CTRL_START_MASK     (1U << 0)
#define DMA_CTRL_IRQ_EN_MASK    (1U << 1)

#define DMA_STAT_BUSY_MASK      (1U << 0)
#define DMA_STAT_DONE_MASK      (1U << 1)
#define DMA_STAT_ERR_MASK       (1U << 2)

// -----------------------------------------------------------------------------
// Scatter-Gather 2-Word Hardware Descriptor (64-bit aligned in SRAM)
// -----------------------------------------------------------------------------
typedef struct __attribute__((packed, aligned(8))) {
    uint16_t src_addr;   // Word 0 [15:0]
    uint16_t dst_addr;   // Word 0 [31:16]
    uint16_t len;        // Word 1 [15:0] (Must be > 0)
    uint16_t reserved;   // Word 1 [31:16]
} dma_sg_desc_t;

// Low-Level MMIO Accessors
static inline void dma_write_reg(uintptr_t base, uint32_t offset, uint32_t val) {
    *(volatile uint32_t *)(base + offset) = val;
}

static inline uint32_t dma_read_reg(uintptr_t base, uint32_t offset) {
    return *(volatile uint32_t *)(base + offset);
}

// -----------------------------------------------------------------------------
// Direct-Mode Polling Transfer
// -----------------------------------------------------------------------------
static inline int dma_memcpy_direct(uintptr_t base, uint16_t src_word,
                                    uint16_t dst_word, uint16_t word_len) {
    if (word_len == 0U) return -1;

    // Arm S2MM first so it is ready to receive the stream
    dma_write_reg(base, DMA_S2MM_DST_OFFSET,  dst_word);
    dma_write_reg(base, DMA_S2MM_LEN_OFFSET,  word_len);
    dma_write_reg(base, DMA_S2MM_CTRL_OFFSET, DMA_CTRL_START_MASK);

    // Launch MM2S
    dma_write_reg(base, DMA_MM2S_SRC_OFFSET,  src_word);
    dma_write_reg(base, DMA_MM2S_LEN_OFFSET,  word_len);
    dma_write_reg(base, DMA_MM2S_CTRL_OFFSET, DMA_CTRL_START_MASK);

    uint32_t m_stat, s_stat;
    do {
        m_stat = dma_read_reg(base, DMA_MM2S_STAT_OFFSET);
        s_stat = dma_read_reg(base, DMA_S2MM_STAT_OFFSET);
    } while ((m_stat & DMA_STAT_BUSY_MASK) || !(m_stat & DMA_STAT_DONE_MASK) ||
             (s_stat & DMA_STAT_BUSY_MASK) || !(s_stat & DMA_STAT_DONE_MASK));

    return (s_stat & DMA_STAT_ERR_MASK) ? -2 : 0;
}

// -----------------------------------------------------------------------------
// Scatter-Gather Chained Descriptor Transfer
// -----------------------------------------------------------------------------
static inline int dma_submit_sg_chain(uintptr_t base, uint16_t desc_base_word,
                                      uint16_t desc_count) {
    if (desc_count == 0U) return -1;

    dma_write_reg(base, DMA_SG_BASE_OFFSET,  desc_base_word);
    dma_write_reg(base, DMA_SG_COUNT_OFFSET, desc_count);
    dma_write_reg(base, DMA_SG_CTRL_OFFSET,  DMA_CTRL_START_MASK);

    uint32_t sg_stat;
    do {
        sg_stat = dma_read_reg(base, DMA_SG_STAT_OFFSET);
    } while ((sg_stat & DMA_STAT_BUSY_MASK) || !(sg_stat & DMA_STAT_DONE_MASK));

    return (sg_stat & DMA_STAT_ERR_MASK) ? -3 : 0;
}

#endif // SIMPLE_DMA_H
