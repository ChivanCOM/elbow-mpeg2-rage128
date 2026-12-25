/* elbow-mpeg2-rage128: the ATI Rage 128's command processor (CCE) and its MPEG unit, through the
 * chip's registers, as the decoder uses them (rage128.c). */
#ifndef ELBOW_MPEG2_RAGE128_H
#define ELBOW_MPEG2_RAGE128_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

/* Command words. A type-0 packet writes n registers from reg on; a type-2 packet is a word that does
 * nothing (the PIO ports take words in pairs); a type-3 packet is an operation with n words of data.
 * Operation 0x31 (OP_MPEG) is the MPEG unit's, and only ATI's own microcode runs it. */
#define R128_PKT0(reg, n) ((uint32_t)(((n) - 1) << 16) | ((reg) >> 2))
#define R128_PKT2 0x80000000u
#define R128_PKT3(op, n) (0xc0000000u | (uint32_t)((n) - 1) << 16 | (uint32_t)(op) << 8)
#define R128_OP_MPEG 0x31

/* Registers the decoder's commands write (each command list sets them for its picture) */
#define R128_DST_OFFSET 0x1404
#define R128_DST_PITCH 0x1408
#define R128_CLR_CMP_CNTL 0x15c0
#define R128_AUX_SC_CNTL 0x1660
#define R128_DP_CNTL 0x16c0
#define R128_DP_DATATYPE 0x16c4
#define R128_DP_MIX 0x16c8
#define R128_DP_WRITE_MASK 0x16cc
#define R128_SC_TOP_LEFT 0x16ec
#define R128_SC_BOTTOM_RIGHT 0x16f0
#define R128_SRC_SC_BOTTOM_RIGHT 0x16f4
#define R128_TEX_CNTL 0x1800
#define R128_TEX_0_OFFSET 0x1840              /* TEX_n_OFFSET: 0x1840 + 4 n, 11 of them */
#define R128_SEC_TEX_0_OFFSET 0x1880          /* SEC_TEX_n_OFFSET: 0x1880 + 4 n, 7 of them */
#define R128_SECONDARY_SCALE_PITCH 0x1980
#define R128_SECONDARY_SCALE_X_INC 0x1984
#define R128_SECONDARY_SCALE_Y_INC 0x1988
#define R128_SCALE_PITCH 0x199c
#define R128_SCALE_X_INC 0x19a0
#define R128_SCALE_Y_INC 0x19a4
#define R128_MC_SRC2_CNTL 0x19d4
#define R128_MC_SRC1_CNTL 0x19d8
#define R128_MC_DST_CNTL 0x19dc
#define R128_MC_START_CNTL 0x19e0
#define R128_SCALE_3D_CNTL 0x1a00
#define R128_PRIMARY_TEXTURE_COMBINE_CNTL 0x1a08
#define R128_SCALE_3D_DATATYPE 0x1a20
#define R128_CONSTANT_COLOR 0x1a30
#define R128_SECONDARY_TEXTURE_COMBINE_CNTL 0x1a34
#define R128_SETUP_CNTL 0x1bc4
#define R128_WINDOW_XY_OFFSET 0x1bcc

/* The chip, mapped. A failing call leaves what went wrong in error. */
struct r128 {
    volatile uint32_t *mmio;                  /* the registers: 8 KB, little-endian */
    volatile uint8_t *vram;                   /* video memory through aperture 0 */
    uint32_t vram_len;
    int aswap;                                /* CONFIG_CNTL bits 1-0: how aperture 0 swaps bytes (1: in 16-bit pairs) */
    unsigned pio_n;                           /* words sent since the command processor started (even or odd port next) */
    unsigned pio_free;                        /* free entries of its FIFO known */
    uint32_t dp_datatype, dp_cntl, write_mask; /* the 2D engine's state before the decoder's turn */
    unsigned pll_woken;                       /* times PPLL_SLEEP was found set (the pixel clock stopped) and cleared */
    volatile sig_atomic_t busy;               /* from r128_begin until r128_end or r128_recover: the command
                                                 processor may run, and a launch may wait for data */
    char error[120];
};

/* Maps the registers and video memory of the frame buffer device fd (aty128fb: fix.accel is
 * FB_ACCEL_ATI_RAGE128). 0 when it is not a Rage 128 or cannot be mapped */
int r128_open(struct r128 *c, int fd);
void r128_close(struct r128 *c);

/* ATI's CCE microcode (2048 bytes: 256 entries, each 32 bits of DATAH then 32 of DATAL, big-endian)
 * into the command processor, read back and compared. The engine must be idle; the command
 * processor is left stopped. 0 when the read-back differs */
int r128_load_microcode(struct r128 *c, const uint8_t microcode[2048]);

/* The decoder's turn begins: the 2D engine idle, its state kept, then the chip made ready for a
 * picture (r128_next). 0 when the engine does not go idle or the MPEG unit does not unlock */
int r128_begin(struct r128 *c);
/* Between two pictures, or the two fields of one, within a turn: the last one's words done, its
 * pixels written out, then the engine reset, the MPEG unit unlocked and the command processor
 * started again. 0 when the chip did not finish (r128_recover then) */
int r128_next(struct r128 *c);
/* The turn ends: the words sent done and their pixels written out, the command processor stopped
 * and the 2D engine back in the state r128_begin found. 0 when the chip did not finish (r128_recover) */
int r128_end(struct r128 *c);
/* After a fault: the command processor stopped and the engine reset without waiting for it, then
 * the 2D state back. Video memory is not touched. Only register reads and writes: it may run in a
 * signal handler (guard.c) */
void r128_recover(struct r128 *c);
/* The command processor stopped and the engine reset, nothing else: the chip as another decoder
 * left it when it ended during its turn, before this one's turn begins */
void r128_reset(struct r128 *c);

/* Words to the command processor. 0 when its FIFO stops taking them (a fault: r128_recover) */
int r128_send(struct r128 *c, const uint32_t *w, size_t n);

/* A register's value, for diagnostics */
uint32_t r128_reg(struct r128 *c, unsigned off);

/* Video memory, only while the engine is idle (between r128_end and the next r128_begin, or
 * within a turn after r128_next or r128_end has returned 1): reading it while a launch waits for
 * data stalls the processor's bus for good. Offsets and lengths are multiples of 8 */
void r128_read(struct r128 *c, uint32_t off, uint8_t *to, uint32_t len);
void r128_fill(struct r128 *c, uint32_t off, uint32_t len, uint8_t value);

#endif
