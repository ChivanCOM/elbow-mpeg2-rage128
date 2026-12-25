/* elbow-mpeg2-rage128: the ATI Rage 128's command processor (CCE) and its MPEG unit.
 *
 * The registers are 8 KB of memory-mapped 32-bit words, little-endian; the frame buffer device
 * maps them at the first 4 KB page past the video memory. Register names and the PLL and reset
 * sequences: Linux include/video/aty128.h, XFree86's r128 driver (r128_reg.h, R128EngineReset)
 * and Linux's r128 DRM driver (r128_cce.c: microcode, PIO).
 *
 * The command processor runs ATI's microcode and takes command words through a FIFO of 192
 * entries. In PIO mode the processor writes the words itself, alternately to an even and an odd
 * port (so always in pairs: a lone last word is padded with a type-2 packet). While it runs, the
 * engine takes its register writes only through it: direct writes are ignored.
 *
 * The MPEG unit (motion compensation and IDCT) answers only after a handshake on IDCT_AUTH_CONTROL
 * (here M2IA_STATUS) and IDCT_AUTH (M2IA_DATA): the chip gives a challenge, the host answers with
 * H of it, gives a key of its own and checks the chip's H of that. H is 86Box's
 * (src/video/vid_ati_rage128_mpeg.c, GPL-2.0-or-later).
 *
 * What a picture leaves in the chip shifts the next picture's residual blocks by a varying
 * count, so before each picture (and each field of a field pair) the engine is reset and the
 * handshake done again (r128_next: 0.03 to 0.06 ms on the iMac G3). The last pixels a picture
 * wrote stay in the pixel cache until it is flushed, so the flush comes before that reset.
 *
 * The reset goes through the clock PLL (the engine's clocks forced on while it is reset). A PLL
 * write that is still pending when CLOCK_CNTL_INDEX changes lands in the newly indexed register:
 * aty128fb leaves the index at PPLL_CNTL with writing enabled, and a stray write there sets
 * PPLL_SLEEP, which stops the pixel clock (the screen goes dark). So every PLL write is read back
 * before the index moves, writing is never left enabled, and PPLL_SLEEP is checked after a reset.
 *
 * The MPEG unit sets bit 17 of DST_PITCH, and with it set the 2D engine's fills and copies do not
 * draw. The decoder's turn therefore ends with the 2D state written back (hand_back), DST_PITCH
 * whole from DEFAULT_PITCH. */
#include "rage128.h"

#include <fcntl.h>
#include <linux/fb.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define CLOCK_CNTL_INDEX 0x0008               /* bits 5-0 the PLL register, bit 7 PLL_WR_EN */
#define CLOCK_CNTL_DATA 0x000c
#define CONFIG_CNTL 0x00e0                    /* bits 1-0: aperture 0's byte swap */
#define GEN_RESET_CNTL 0x00f0                 /* bit 0 SOFT_RESET_GUI */
#define PC_NGUI_CTLSTAT 0x0184                /* bits 7-0 written with ones: flush the pixel cache; bit 31 busy */
#define PM4_BUFFER_CNTL 0x0704
#define PM4_STAT 0x07b8                       /* bits 11-0 free FIFO entries, bit 16 busy, bit 31 GUI active */
#define PM4_MICROCODE_ADDR 0x07d4
#define PM4_MICROCODE_RADDR 0x07d8
#define PM4_MICROCODE_DATAH 0x07dc
#define PM4_MICROCODE_DATAL 0x07e0
#define PM4_BUFFER_ADDR 0x07f0
#define PM4_MICRO_CNTL 0x07fc
#define PM4_FIFO_DATA_EVEN 0x1000
#define PM4_FIFO_DATA_ODD 0x1004
#define DEFAULT_OFFSET 0x16e0
#define DEFAULT_PITCH 0x16e4
#define GUI_STAT 0x1740                       /* bit 31 GUI_ACTIVE */
#define M2IA_STATUS 0x1f88                    /* IDCT_AUTH_CONTROL */
#define M2IA_DATA 0x1f8c                      /* IDCT_AUTH */

#define PLL_WR_EN 0x80u
#define PLL_PPLL_CNTL 0x02                    /* bit 1 PPLL_SLEEP */
#define PLL_MCLK_CNTL 0x0f                    /* bits 16, 17: FORCE_GCP, FORCE_PIPE3D_CP */
#define PM4_FIFO_SIZE 192
#define PM4_192PIO (1u << 28)                 /* PM4_BUFFER_CNTL: 192 entries, written by the processor */
#define PM4_NONPM4 0u                         /* ... no command processor: register writes go to the engine */
#define PM4_NOUPDATE (1u << 27)               /* ... no read pointer written back to memory */
#define PM4_MICRO_FREERUN (1u << 30)
#define HOST_KEY 0x5eed1234u                  /* the handshake's host key: any value but 0 */

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
#define LE32(v) __builtin_bswap32(v)
#else
#define LE32(v) (v)
#endif
#ifdef __powerpc__
#define EIEIO() __asm__ volatile("eieio" ::: "memory")
#else
#define EIEIO() __asm__ volatile("" ::: "memory")
#endif

static inline uint32_t rd(struct r128 *c, unsigned o) { return LE32(c->mmio[o / 4]); }
static inline void wr(struct r128 *c, unsigned o, uint32_t v) { c->mmio[o / 4] = LE32(v); EIEIO(); }

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

static void fail(struct r128 *c, const char *what)
{
    snprintf(c->error, sizeof c->error, "%s (PM4_STAT %08x, GUI_STAT %08x, M2IA_STATUS %08x)", what, (unsigned)rd(c, PM4_STAT),
             (unsigned)rd(c, GUI_STAT), (unsigned)rd(c, M2IA_STATUS));
}

/* ---- the PLL and the engine reset ---- */

static void index_byte(struct r128 *c, unsigned v)
{
    *((volatile uint8_t *)c->mmio + CLOCK_CNTL_INDEX) = (uint8_t)v;
    EIEIO();
}
static uint32_t pll_rd(struct r128 *c, unsigned i)
{
    index_byte(c, i & 0x3f);
    return rd(c, CLOCK_CNTL_DATA);
}
static void pll_wr(struct r128 *c, unsigned i, uint32_t v)
{
    index_byte(c, (i & 0x3f) | PLL_WR_EN);
    wr(c, CLOCK_CNTL_DATA, v);
    (void)rd(c, CLOCK_CNTL_DATA);             /* the write done before the index moves */
    index_byte(c, i & 0x3f);
}
/* The GUI soft reset with the engine's clocks forced on, as XFree86's R128EngineReset */
static void engine_reset(struct r128 *c)
{
    uint32_t idx = rd(c, CLOCK_CNTL_INDEX), mclk = pll_rd(c, PLL_MCLK_CNTL), gen = rd(c, GEN_RESET_CNTL);
    pll_wr(c, PLL_MCLK_CNTL, mclk | (1u << 16) | (1u << 17));
    wr(c, GEN_RESET_CNTL, gen | 1);
    (void)rd(c, GEN_RESET_CNTL);
    wr(c, GEN_RESET_CNTL, gen & ~1u);
    (void)rd(c, GEN_RESET_CNTL);
    pll_wr(c, PLL_MCLK_CNTL, mclk);
    wr(c, CLOCK_CNTL_INDEX, idx & ~PLL_WR_EN);
    wr(c, GEN_RESET_CNTL, gen);
}
/* PPLL_SLEEP set stops the pixel clock: cleared if it is (and counted, for the caller to report) */
static void pll_check(struct r128 *c)
{
    uint32_t pp = pll_rd(c, PLL_PPLL_CNTL);
    if (pp & 2) {
        pll_wr(c, PLL_PPLL_CNTL, pp & ~2u);
        c->pll_woken++;
    }
}
static void cache_flush(struct r128 *c)
{
    wr(c, PC_NGUI_CTLSTAT, rd(c, PC_NGUI_CTLSTAT) | 0xff);
    for (long i = 0; i < 1000000 && (rd(c, PC_NGUI_CTLSTAT) & 0x80000000u); i++) {}
}

/* ---- the command processor ---- */

static void cce_start(struct r128 *c)
{
    wr(c, PM4_BUFFER_CNTL, PM4_192PIO | PM4_NOUPDATE);
    (void)rd(c, PM4_BUFFER_ADDR);
    wr(c, PM4_MICRO_CNTL, PM4_MICRO_FREERUN);
    c->pio_n = 0;
    c->pio_free = 0;
}
static void cce_stop(struct r128 *c)
{
    wr(c, PM4_MICRO_CNTL, 0);
    wr(c, PM4_BUFFER_CNTL, PM4_NONPM4 | PM4_NOUPDATE);
}

/* Waits for at least 8 free FIFO entries, 0.1 s at most (the clock read once every 256 tries) */
static int room(struct r128 *c)
{
    double t0 = 0;
    for (unsigned i = 0;; i++) {
        unsigned f = rd(c, PM4_STAT) & 0xfff;
        if (f >= 8) { c->pio_free = f; return 1; }
        if ((i & 255) == 255) {
            if (t0 == 0) t0 = now();
            else if (now() - t0 > 0.1) { fail(c, "the command processor takes no more words"); return 0; }
        }
    }
}

int r128_send(struct r128 *c, const uint32_t *w, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (!c->pio_free && !room(c)) return 0;
        c->pio_free--;
        wr(c, (c->pio_n & 1) ? PM4_FIFO_DATA_ODD : PM4_FIFO_DATA_EVEN, w[i]);
        c->pio_n++;
    }
    return 1;
}
static int pad(struct r128 *c)
{
    uint32_t w = R128_PKT2;
    return !(c->pio_n & 1) || r128_send(c, &w, 1);
}
static int reg(struct r128 *c, unsigned r, uint32_t v)
{
    uint32_t w[2] = { R128_PKT0(r, 1), v };
    return r128_send(c, w, 2);
}

/* The FIFO empty and the engine idle, within s seconds */
static int idle(struct r128 *c, double s)
{
    double t0 = now();
    for (;;) {
        uint32_t st = rd(c, PM4_STAT);
        if ((st & 0xfff) >= PM4_FIFO_SIZE && !(st & ((1u << 16) | 0x80000000u))) break;
        if (now() - t0 > s) return 0;
    }
    c->pio_free = rd(c, PM4_STAT) & 0xfff;
    return 1;
}

/* ---- the MPEG unit's handshake (86Box's H) ---- */

static uint32_t h_p1(uint32_t c)
{
    uint32_t a = ((c >> 5) & 0x07000000u) | (c & 0x0000e000u), d;
    a = ((a >> 8) | (c & 0x00001f00u)) >> 2;
    a = ((a | (c & 0x000e0000u)) >> 1) | (c & 0x00000400u);
    d = ((c & 0x0000000fu) << 8) | (c & 0x000000f0u);
    d = ((d << 13) | (c & 0xfe01c000u)) << 1;
    d |= c & 0x00000100u;
    return (a >> 2) | (d << 2) | (c & 0x00000200u);
}
static uint32_t h_p2(uint32_t c)
{
    uint32_t n = ~c, a = ((c >> 4) & 0x00ff0000u) | (c & 0xf00000ffu), e;
    a = ((a >> 2) | (n & 0x003fc000u)) >> 2;
    a |= c & 0x00000ff0u;
    e = ((c & 0x0000000fu) << 9) | (n & 0xffffe000u);
    return (a >> 4) | (e << 11) | (n & 0x000f0000u);
}
static uint32_t h_round(uint32_t c)
{
    uint32_t a = (c & 0x40u) ^ (c >> 25);
    a = (a >> 1) ^ (c & 0x20u);
    a = (a >> 4) ^ (c & 0x02u);
    return (a >> 1) | (c << 1);
}
static uint32_t H(uint32_t v)
{
    uint32_t h = h_p2(h_p1(v));
    for (int i = 0; i < 31; i++) h = h_round(h);
    return h;
}

/* Through the command processor (direct writes are ignored while it runs): reset the port (4,
 * then 0); the chip offers a challenge (status 8); the answer H(challenge) (status bits 1-0 then
 * 1); the host key; the chip's H of it (status 9); unlocked (status 0x1a) */
static int unlock(struct r128 *c)
{
    if (!reg(c, M2IA_STATUS, 4) || !reg(c, M2IA_STATUS, 0) || !pad(c) || !idle(c, 0.2)) { fail(c, "the MPEG unit's port did not reset"); return 0; }
    uint32_t challenge = rd(c, M2IA_DATA);
    if (rd(c, M2IA_STATUS) != 8) { fail(c, "the MPEG unit offered no challenge"); return 0; }
    if (!reg(c, M2IA_DATA, H(challenge)) || !pad(c) || !idle(c, 0.2) || (rd(c, M2IA_STATUS) & 3) != 1) {
        fail(c, "the MPEG unit refused the answer");
        return 0;
    }
    if (!reg(c, M2IA_DATA, HOST_KEY) || !pad(c) || !idle(c, 0.2)) { fail(c, "the MPEG unit did not take the key"); return 0; }
    for (int i = 0; i < 10000 && (rd(c, M2IA_STATUS) & 0xf) != 9; i++) {}
    if (rd(c, M2IA_DATA) != H(HOST_KEY)) { fail(c, "the MPEG unit's answer is wrong"); return 0; }
    for (int i = 0; i < 10000 && rd(c, M2IA_STATUS) != 0x1a; i++) {}
    if (rd(c, M2IA_STATUS) != 0x1a) { fail(c, "the MPEG unit did not unlock"); return 0; }
    return 1;
}

/* ---- the decoder's turn ---- */

/* The engine reset, the MPEG unit unlocked, the command processor started again (a start right
 * after the handshake: without it two phantom blocks precede the first macroblock) */
static int start(struct r128 *c)
{
    cce_stop(c);
    cache_flush(c);
    engine_reset(c);
    pll_check(c);
    cce_start(c);
    if (!unlock(c)) return 0;
    if (!pad(c) || !idle(c, 0.2)) { fail(c, "the command processor did not finish the handshake"); return 0; }
    cce_start(c);
    return 1;
}

/* The 2D engine as the manager draws with it (graphics_chip_rage128.c in ElbowOS): the 3D and
 * scaling unit out of its operations, DST_OFFSET and DST_PITCH written whole from DEFAULT_*, the
 * data type, the direction and the write mask as r128_begin found them */
static void hand_back(struct r128 *c)
{
    wr(c, R128_SCALE_3D_CNTL, 0);
    wr(c, R128_DST_OFFSET, rd(c, DEFAULT_OFFSET));
    wr(c, R128_DST_PITCH, rd(c, DEFAULT_PITCH));
    wr(c, R128_DP_DATATYPE, c->dp_datatype);
    wr(c, R128_DP_CNTL, c->dp_cntl);
    wr(c, R128_DP_WRITE_MASK, c->write_mask);
}

int r128_begin(struct r128 *c)
{
    double t0 = now();
    while (rd(c, GUI_STAT) & 0x80000000u)
        if (now() - t0 > 0.1) { fail(c, "the 2D engine does not go idle"); return 0; }
    c->dp_datatype = rd(c, R128_DP_DATATYPE);
    c->dp_cntl = rd(c, R128_DP_CNTL);
    c->write_mask = rd(c, R128_DP_WRITE_MASK);
    c->busy = 1;
    if (start(c)) return 1;
    r128_recover(c);
    return 0;
}

int r128_next(struct r128 *c)
{
    if (!pad(c) || !idle(c, 0.1)) { fail(c, "the chip did not finish a picture"); return 0; }
    return start(c);
}

int r128_end(struct r128 *c)
{
    int ok = pad(c) && idle(c, 0.1);
    if (!ok) fail(c, "the chip did not finish a picture");
    else cache_flush(c);
    if (ok) cce_stop(c);
    else r128_reset(c);
    hand_back(c);
    c->busy = 0;
    return ok;
}

/* The reset sets the microcode running again (PM4_MICRO_CNTL bit 30, seen on the iMac G3): stopped
 * once more after it, so the chip is left with no command processor, as the manager draws */
void r128_reset(struct r128 *c)
{
    cce_stop(c);
    engine_reset(c);
    pll_check(c);
    cce_stop(c);
}

void r128_recover(struct r128 *c)
{
    r128_reset(c);
    hand_back(c);
    c->busy = 0;
}

int r128_load_microcode(struct r128 *c, const uint8_t m[2048])
{
    cce_stop(c);
    engine_reset(c);
    pll_check(c);
    wr(c, PM4_MICROCODE_ADDR, 0);
    for (int i = 0; i < 256; i++) {
        const uint8_t *p = m + 8 * i;
        wr(c, PM4_MICROCODE_DATAH, (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]);
        wr(c, PM4_MICROCODE_DATAL, (uint32_t)p[4] << 24 | (uint32_t)p[5] << 16 | (uint32_t)p[6] << 8 | p[7]);
    }
    wr(c, PM4_MICROCODE_RADDR, 0);
    int bad = 0;
    for (int i = 0; i < 256; i++) {
        const uint8_t *p = m + 8 * i;
        uint32_t h = rd(c, PM4_MICROCODE_DATAH), l = rd(c, PM4_MICROCODE_DATAL);
        bad += h != ((uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]) ||
               l != ((uint32_t)p[4] << 24 | (uint32_t)p[5] << 16 | (uint32_t)p[6] << 8 | p[7]);
    }
    if (bad) snprintf(c->error, sizeof c->error, "the microcode read back differs in %d of 256 entries", bad);
    return bad == 0;
}

uint32_t r128_reg(struct r128 *c, unsigned off) { return rd(c, off & 0x1ffc); }

/* ---- mapping, and video memory ---- */

int r128_open(struct r128 *c, int fd)
{
    struct fb_fix_screeninfo fix;
    memset(c, 0, sizeof *c);
    if (ioctl(fd, FBIOGET_FSCREENINFO, &fix) || fix.accel != FB_ACCEL_ATI_RAGE128 || fix.mmio_len < 0x2000) {
        snprintf(c->error, sizeof c->error, "the frame buffer is not a Rage 128's");
        return 0;
    }
    void *v = mmap(NULL, fix.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    void *m = mmap(NULL, 0x2000, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)((fix.smem_len + 4095) & ~4095UL));
    if (v == MAP_FAILED || m == MAP_FAILED) {
        if (v != MAP_FAILED) munmap(v, fix.smem_len);
        if (m != MAP_FAILED) munmap(m, 0x2000);
        snprintf(c->error, sizeof c->error, "the Rage 128's registers or video memory cannot be mapped");
        return 0;
    }
    c->vram = v;
    c->vram_len = fix.smem_len;
    c->mmio = m;
    c->aswap = (int)(rd(c, CONFIG_CNTL) & 3);
    return 1;
}

void r128_close(struct r128 *c)
{
    if (c->vram) munmap((void *)c->vram, c->vram_len);
    if (c->mmio) munmap((void *)c->mmio, 0x2000);
    c->vram = NULL;
    c->mmio = NULL;
}

/* The aperture swaps bytes for the processor (aswap 1: within 16-bit pairs, 2: within 32-bit
 * words). 64-bit accesses (floating point loads and stores on the PowerPC) keep 8 bytes in one bus
 * access, and the swap is undone here */
static inline uint64_t unswap(uint64_t v, int aswap)
{
    if (aswap == 1) return ((v & 0xff00ff00ff00ff00ull) >> 8) | ((v & 0x00ff00ff00ff00ffull) << 8);
    if (aswap == 2) {
        uint32_t a = (uint32_t)(v >> 32), b = (uint32_t)v;
        return (uint64_t)__builtin_bswap32(a) << 32 | __builtin_bswap32(b);
    }
    return v;
}

void r128_read(struct r128 *c, uint32_t off, uint8_t *to, uint32_t len)
{
    for (uint32_t i = 0; i + 8 <= len; i += 8) {
        uint64_t q;
#ifdef __powerpc__
        double d;
        __asm__ volatile("lfd %0,0(%1)" : "=f"(d) : "b"(c->vram + off + i));
        memcpy(&q, &d, 8);
#else
        memcpy(&q, (const uint8_t *)c->vram + off + i, 8);
#endif
        q = unswap(q, c->aswap);
        memcpy(to + i, &q, 8);
    }
}

void r128_fill(struct r128 *c, uint32_t off, uint32_t len, uint8_t value)
{
    uint64_t q = 0x0101010101010101ull * value;
    for (uint32_t i = 0; i + 8 <= len; i += 8) {
#ifdef __powerpc__
        double d;
        memcpy(&d, &q, 8);
        __asm__ volatile("stfd %0,0(%1)" ::"f"(d), "b"(c->vram + off + i) : "memory");
#else
        memcpy((uint8_t *)c->vram + off + i, &q, 8);
#endif
    }
}
