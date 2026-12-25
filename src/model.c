/* elbow-mpeg2-rage128: the model of the command processor and the MPEG unit (model.h).
 *
 * Type-0 packets write registers; a type-3 packet of operation 0x31 is one macroblock:
 *   word 0, the mode: bit 6 set, a mode word alone (no macroblock); bit 5 intra (the IDCT adds 128);
 *     bits 1-0 the order of the luma residual's 16 rows as the launches take them (0 as they are,
 *     1 even rows then odd, 2 the two 8-row halves interleaved), bit 2 the chroma rows' (even then
 *     odd);
 *   then records, each a code word and its data:
 *     0: the current block ends (the next of the six begins);
 *     1: four run-level pairs: a word of four runs (the first in the top byte), then the levels
 *        3 and 4, then 1 and 2, 16 bits each. A run counts positions in zigzag order, modulo 64;
 *     3: one launch: MC_START_CNTL;
 *     5: two launches, each MC_SRC2_CNTL, MC_SRC1_CNTL, MC_DST_CNTL, MC_START_CNTL;
 *     6: two launches, each MC_SRC1_CNTL, MC_DST_CNTL, MC_START_CNTL;
 *     7: one launch: MC_DST_CNTL, MC_START_CNTL.
 * A launch writes a block of pixels: MC_START_CNTL bits 31-29 its size (0 8x4, 1 8x8, 5 16x8, 6
 * 16x16), bits 3-0 the TEX_n_OFFSET slot of its prediction, bits 28-26 the SEC_TEX_n_OFFSET slot of
 * a second prediction, bit 25 ALPHA_EN (prediction plus residual; without it, the residual alone:
 * intra), bits 24-4 its destination's base. MC_SRC1_CNTL: bit 28 IDCT_EN (a residual), bit 29 the
 * second prediction, bits 31-30 PITCH_ADJ (2: every second row, a field), the prediction's place in
 * half pixels (y in bits 27-16, x in 15-0); MC_SRC2_CNTL the second one's the same way; MC_DST_CNTL
 * PITCH_ADJ, x in bits 27-16, y in 15-0. Each launch takes the next rows of the residual of its kind
 * (luma or chroma); two predictions are averaged, rounding up. Rows are SCALE_PITCH,
 * SECONDARY_SCALE_PITCH and DST_PITCH times 16 bytes apart, times PITCH_ADJ.
 * The chip computes its IDCT a little differently from libmpeg2 (within 1 of a double precision
 * IDCT); the model uses libmpeg2's, so its pictures are libmpeg2's exactly. */
#include "model.h"
#include "rage128.h"

#include <stdio.h>
#include <string.h>

/* libmpeg2's C IDCT (idct_row, idct_col), compiled here once more under other names for its public
 * symbols, so that the model computes exactly what libmpeg2 computes without a second copy of it */
#include "config.h"
#include "mpeg2.h"
#include "attributes.h"
#define mpeg2_idct_copy model_idct_copy
#define mpeg2_idct_add model_idct_add
#define mpeg2_idct_init model_idct_init
#define mpeg2_clip model_clip
#define mpeg2_scan_norm model_scan_norm
#define mpeg2_scan_alt model_scan_alt
#include "mpeg2_internal.h"
uint8_t model_scan_norm[64], model_scan_alt[64];
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "idct.c"
#pragma GCC diagnostic pop
#undef mpeg2_idct_copy
#undef mpeg2_idct_add
#undef mpeg2_idct_init
#undef mpeg2_clip
#undef mpeg2_scan_norm
#undef mpeg2_scan_alt

#define OP_MPEG 0x31
#define IDCT_EN (1u << 28)
#define SEC_EN (1u << 29)
#define ALPHA_EN (1u << 25)

static const uint8_t zigzag[64] = { 0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20, 13, 6,
                                    7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59, 52, 45, 38, 31,
                                    39, 46, 53, 60, 61, 54, 47, 55, 62, 63 };
/* libmpeg2's C IDCT takes the coefficients in this order (idct.c, mpeg2_idct_init) */
static inline int c_order(int j) { return ((j & 0x36) >> 1) | ((j & 0x09) << 2); }

static void error(struct model *m, const char *what)
{
    if (!m->errors++) snprintf(m->error, sizeof m->error, "%s", what);
}

/* The engine's state that decides whether and how the MPEG unit's pixels are written, as the model
 * computes them: each register's bits (mask) as they must be for a macroblock, and as the manager
 * may leave them (other: its fills set pattern copy, its own pitch and data type, and so on) */
static const struct { unsigned reg; uint32_t mask, value, other; const char *what; } pixel_path[] = {
    { R128_DP_MIX, 0x00ff0000u, 0x00cc0000u, 0x00f00200u, "the raster operation is not source copy" },
    { R128_CLR_CMP_CNTL, 0xffffffffu, 0, 0x01000004u, "the colour compare is on" },
    { R128_DP_WRITE_MASK, 0xffffffffu, 0xffffffffu, 0x0000ffffu, "the write mask leaves bits out" },
    { R128_DP_DATATYPE, 0x0000000fu, 8, 0x00030f04u, "the destination is not 8 bits a pixel" },
    { R128_AUX_SC_CNTL, 0xffffffffu, 0, 0x00000001u, "the auxiliary scissors are on" },
    { R128_SC_TOP_LEFT, 0xffffffffu, 0, 0x00100010u, "the scissors clip" },
    { R128_SC_BOTTOM_RIGHT, 0xffffffffu, 0x1fff1fffu, 0x01000100u, "the scissors clip" },
    { R128_DST_OFFSET, 0xffffffffu, 0, 0x00100000u, "the destination has an offset" },
    { R128_WINDOW_XY_OFFSET, 0xffffffffu, 0, 0x00100010u, "the 3D window has an offset" },
    { R128_SCALE_3D_CNTL, 0xffffffffu, 0x40u, 0, "the scaling unit is not set for motion compensation" },
    { R128_TEX_CNTL, 0xffffffffu, 0x00400200u, 0, "the texture unit is not as verified" },
};
/* registers the macroblocks use as they are (pitches, steps, combining): the manager's values */
static const struct { unsigned reg; uint32_t other; } manager_values[] = {
    { R128_DST_PITCH, 0x00020080u }, { R128_SCALE_PITCH, 0x400a002eu }, { R128_SECONDARY_SCALE_PITCH, 0x4000002eu },
    { R128_SCALE_X_INC, 0 }, { R128_SCALE_Y_INC, 0 }, { R128_SECONDARY_SCALE_X_INC, 0 }, { R128_SECONDARY_SCALE_Y_INC, 0 },
    { R128_PRIMARY_TEXTURE_COMBINE_CNTL, 0 }, { R128_SECONDARY_TEXTURE_COMBINE_CNTL, 0 }, { R128_CONSTANT_COLOR, 0 },
};

void model_turn(struct model *m)
{
    for (size_t i = 0; i < sizeof pixel_path / sizeof pixel_path[0]; i++) m->reg[pixel_path[i].reg / 4] = pixel_path[i].other;
    for (size_t i = 0; i < sizeof manager_values / sizeof manager_values[0]; i++) m->reg[manager_values[i].reg / 4] = manager_values[i].other;
}

void model_init(struct model *m, uint8_t *vram, uint32_t vram_len)
{
    memset(m, 0, sizeof *m);
    m->vram = vram;
    m->vram_len = vram_len;
}

/* A prediction pixel: at (x2, y2) in half pixels from base, plus (i, j) whole pixels, rows pitch
 * apart; the average of two or four pixels for half positions, rounded up. -1 outside video memory */
static int sample(struct model *m, uint32_t base, int pitch, int x2, int y2, int i, int j)
{
    uint32_t at = base + (uint32_t)((y2 >> 1) + j) * (uint32_t)pitch + (uint32_t)((x2 >> 1) + i);
    if (at + (uint32_t)pitch + 1 >= m->vram_len) return -1;
    const uint8_t *s = m->vram + at;
    int a = s[0], hx = x2 & 1, hy = y2 & 1;
    if (hx && hy) return (a + s[1] + s[pitch] + s[pitch + 1] + 2) >> 2;
    if (hx) return (a + s[1] + 1) >> 1;
    if (hy) return (a + s[pitch] + 1) >> 1;
    return a;
}

/* One macroblock packet: the six blocks through the IDCT, the residual's 32 rows put in the mode's
 * order, then each launch, taking the next rows of its kind */
static void macroblock(struct model *m, const uint32_t *pl, int n)
{
    uint32_t mode = pl[0];
    if (mode & 0x40) return;
    for (size_t i = 0; i < sizeof pixel_path / sizeof pixel_path[0]; i++)
        if ((m->reg[pixel_path[i].reg / 4] & pixel_path[i].mask) != pixel_path[i].value) { error(m, pixel_path[i].what); return; }
    int16_t blk[6][64];
    memset(blk, 0, sizeof blk);
    struct { uint32_t src1, src2, dst, start; } L[16];
    int nl = 0, b = 0, pos = 0;
    uint32_t src1 = m->reg[R128_MC_SRC1_CNTL / 4], src2 = m->reg[R128_MC_SRC2_CNTL / 4], dst = m->reg[R128_MC_DST_CNTL / 4];
    for (int p = 1; p < n;) {
        uint32_t code = pl[p++];
        if (code == 0) { if (b < 6) b++; pos = 0; continue; }
        if (code == 1) {
            if (p + 3 > n) { error(m, "a record cut short"); return; }
            uint32_t runs = pl[p], a = pl[p + 1], bb = pl[p + 2];
            int16_t lv[4] = { (int16_t)(bb >> 16), (int16_t)bb, (int16_t)(a >> 16), (int16_t)a };
            p += 3;
            for (int i = 0; i < 4; i++) {
                pos = (pos + (int)((runs >> (24 - 8 * i)) & 0xff)) & 63;
                if (b < 6) blk[b][c_order(zigzag[pos])] = (int16_t)(lv[i] * 16);
                pos = (pos + 1) & 63;
            }
            continue;
        }
        if (code != 3 && code != 5 && code != 6 && code != 7) { error(m, "an unknown record code"); return; }
        for (int reps = code == 5 || code == 6 ? 2 : 1; reps > 0; reps--) {
            int need = code == 5 ? 4 : code == 6 ? 3 : code == 7 ? 2 : 1;
            if (p + need > n) { error(m, "a launch cut short"); return; }
            if (code == 5) src2 = pl[p++];
            if (code == 5 || code == 6) src1 = pl[p++];
            if (code >= 5) dst = pl[p++];
            if (nl == 16) { error(m, "more than 16 launches in a macroblock"); return; }
            L[nl].src1 = src1; L[nl].src2 = src2; L[nl].dst = dst; L[nl].start = pl[p++];
            nl++;
        }
    }
    m->reg[R128_MC_SRC1_CNTL / 4] = src1;
    m->reg[R128_MC_SRC2_CNTL / 4] = src2;
    m->reg[R128_MC_DST_CNTL / 4] = dst;

    int intra = (mode >> 5) & 1;
    for (int k = 0; k < 6; k++) {
        if (intra) blk[k][0] = (int16_t)(blk[k][0] + 128 * 128);   /* libmpeg2's IDCT: the 128 in the DC, its scale */
        for (int i = 0; i < 8; i++) idct_row(blk[k] + 8 * i);
        for (int i = 0; i < 8; i++) idct_col(blk[k] + i);
    }
    int16_t luma[16][16], res[32][16];
    for (int r = 0; r < 8; r++)
        for (int c = 0; c < 8; c++) {
            luma[r][c] = blk[0][r * 8 + c];
            luma[r][c + 8] = blk[1][r * 8 + c];
            luma[r + 8][c] = blk[2][r * 8 + c];
            luma[r + 8][c + 8] = blk[3][r * 8 + c];
        }
    static const uint8_t rows[3][16] = { { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 },
                                         { 0, 2, 4, 6, 8, 10, 12, 14, 1, 3, 5, 7, 9, 11, 13, 15 },
                                         { 0, 8, 1, 9, 2, 10, 3, 11, 4, 12, 5, 13, 6, 14, 7, 15 } };
    static const uint8_t crows[2][8] = { { 0, 1, 2, 3, 4, 5, 6, 7 }, { 0, 2, 4, 6, 1, 3, 5, 7 } };
    int lo = (int)(mode & 3) < 3 ? (int)(mode & 3) : 0, co = (int)((mode >> 2) & 1);
    for (int r = 0; r < 16; r++) memcpy(res[r], luma[rows[lo][r]], sizeof res[r]);
    for (int r = 0; r < 8; r++) {
        memcpy(res[16 + r], &blk[4][crows[co][r] * 8], 8 * sizeof(int16_t));
        memcpy(res[24 + r], &blk[5][crows[co][r] * 8], 8 * sizeof(int16_t));
    }

    static const int widths[8] = { 8, 8, 0, 0, 0, 16, 16, 0 }, heights[8] = { 4, 8, 0, 0, 0, 8, 16, 0 };
    int lrow = 0, crow = 16;
    int tpitch = (int)(m->reg[R128_SCALE_PITCH / 4] & 0xffff) << 4;
    int spitch = (int)(m->reg[R128_SECONDARY_SCALE_PITCH / 4] & 0xffff) << 4;
    int dpitch = (int)(m->reg[R128_DST_PITCH / 4] & 0xffff) << 4;
    for (int l = 0; l < nl; l++) {
        uint32_t v = L[l].start, s1 = L[l].src1, s2 = L[l].src2, d = L[l].dst;
        int w = widths[v >> 29], h = heights[v >> 29];
        if (!w || (v & 15) >= 11 || ((v >> 26) & 7) >= 7) { error(m, "a launch the chip does not have"); continue; }
        int *row = w == 16 ? &lrow : &crow;
        if (*row + h > (w == 16 ? 16 : 32)) { error(m, "launches take more residual rows than six blocks have"); return; }
        uint32_t tbase = m->reg[(R128_TEX_0_OFFSET + 4 * (v & 15)) / 4], sbase = m->reg[(R128_SEC_TEX_0_OFFSET + 4 * ((v >> 26) & 7)) / 4];
        uint32_t dbase = v & 0x1fffff0u;
        int pt = (s1 >> 30) == 2 ? 2 * tpitch : tpitch, ps = (s1 >> 30) == 2 ? 2 * spitch : spitch;
        int pd = (d >> 30) == 2 ? 2 * dpitch : dpitch;
        int x2 = (int)(s1 & 0xffff), y2 = (int)((s1 >> 16) & 0xfff), u2 = (int)(s2 & 0xffff), v2 = (int)((s2 >> 16) & 0xfff);
        int dx = (int)((d >> 16) & 0xfff), dy = (int)(d & 0xffff);
        for (int j = 0; j < h; j++)
            for (int i = 0; i < w; i++) {
                int r = (s1 & IDCT_EN) ? res[*row + j][i] : 0, q;
                if (intra) q = r;
                else {
                    int pr = sample(m, tbase, pt, x2, y2, i, j);
                    if (s1 & SEC_EN) {
                        int p2 = sample(m, sbase, ps, u2, v2, i, j);
                        pr = pr < 0 || p2 < 0 ? -1 : (pr + p2 + 1) >> 1;
                    }
                    if (pr < 0) { error(m, "a prediction outside video memory"); return; }
                    q = (v & ALPHA_EN) ? pr + r : pr;
                }
                uint32_t at = dbase + (uint32_t)(dy + j) * (uint32_t)pd + (uint32_t)(dx + i);
                if (at >= m->vram_len) { error(m, "a launch writing outside video memory"); return; }
                m->vram[at] = (uint8_t)(q < 0 ? 0 : q > 255 ? 255 : q);
            }
        *row += h;
    }
}

void model_send(struct model *m, const uint32_t *w, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        uint32_t v = w[i];
        switch (m->state) {
        case 0:
            if ((v >> 30) == 0) {
                m->at = (v & 0x7fff) << 2;
                m->left = (int)((v >> 16) & 0x3fff) + 1;
                m->state = 1;
            } else if ((v >> 30) == 3) {
                m->op = (int)((v >> 8) & 0xff);
                m->left = (int)((v >> 16) & 0x3fff) + 1;
                m->npay = 0;
                m->state = 3;
            } else if ((v >> 30) != 2) error(m, "a type-1 packet");
            break;
        case 1:
            if (m->at < sizeof m->reg) m->reg[m->at / 4] = v;
            else error(m, "a register past the 8 KB");
            m->at += 4;
            if (--m->left == 0) m->state = 0;
            break;
        case 3:
            if (m->npay < (int)(sizeof m->pay / sizeof m->pay[0])) m->pay[m->npay++] = v;
            else if (m->npay++ == (int)(sizeof m->pay / sizeof m->pay[0])) error(m, "a packet longer than 1024 words");
            if (--m->left == 0) {
                if (m->op == OP_MPEG && m->npay <= (int)(sizeof m->pay / sizeof m->pay[0])) macroblock(m, m->pay, m->npay);
                m->state = 0;
            }
            break;
        }
    }
}
