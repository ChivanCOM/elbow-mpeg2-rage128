/* elbow-mpeg2-rage128: the decoder (decoder.h).
 *
 * libmpeg2's pictures are address ranges that are reserved but never accessible (PROT_NONE):
 * libmpeg2 computes pointers into them and hands them to its motion compensation (mpeg2_mc put and
 * avg) and IDCT (mpeg2_idct_copy and mpeg2_idct_add), which are caught here. A pointer's offset
 * gives the buffer, the plane and the pixel. For each macroblock the predictions and the coded
 * blocks (libmpeg2's dequantised coefficients, 16 times the standard scale) are collected, and when
 * the next macroblock begins they become one command packet (operation 0x31):
 *   the mode word: 0x20 intra (the chip adds 128, so an intra block's DC goes 1024 lower); bits 1-0
 *     the luma rows' order for the launches (1: frame DCT with field launches, even rows then odd;
 *     2: field DCT with frame launches, the fields' rows interleaved), bit 2 the chroma rows' order;
 *   the launches, in the order they take residual rows: luma, then Cb, then Cr, top field first
 *     (code 6: two launches with MC_SRC1_CNTL; code 5: the same with MC_SRC2_CNTL first; code 7: one
 *     launch with the source registers as they are, for Cr after Cb and for intra macroblocks);
 *   the six blocks: records of four run-level pairs in zigzag order, each block ended by a code 0;
 *     an uncoded block is the code 0 alone. The chip counts positions modulo 64 (and a run of 64
 *     acts as 0), so an unused pair is run 63 with the last level again: it lands on that last
 *     coefficient once more, where a level of 0 would clear the next position.
 * The IDCT gives a block the intra offset (128) of the mode word in force when the block leaves
 * it, and a macroblock's last blocks leave only once the next macroblock's follow: the mode must not
 * change within a picture. An intra macroblock of a P or B picture therefore goes as an inter one,
 * predicted from a flat area of 128 (struct dec_layout flat), its DC 1024 lower as for intra.
 *
 * The chip must never be left with a launch waiting for data while anything else touches video
 * memory (that stalls the processor's bus for good), so the decoder works in turns. A turn: the
 * lock shared with the manager, a real-time priority, r128_begin (the engine reset, the MPEG unit
 * unlocked), the engine set up for the picture, its macroblocks as libmpeg2 parses them, the end
 * word (0x60 after an I picture, 0x40 after a P or B), r128_end (the pixels written out, the 2D
 * state back), the lock given back. A turn begins with the first macroblock of a call of
 * mpeg2_parse and ends before that call's return: it never lasts while the decoder waits for the
 * stream. libmpeg2 decodes a slice once the start code after it has come, and returns at the first
 * start code after a picture's slices. The decoder keeps the stream data back and gives it to
 * libmpeg2 in stretches that each end with a start code that ends a picture (a picture start code,
 * a sequence header, a GOP or the sequence end code), so each picture, or each field of a field
 * picture, is decoded in one call: one turn. The second field of a field picture may predict from
 * the first, and the chip needs its reset between them as between pictures.
 *
 * PTS: a PES packet's PTS belongs to the first picture start code that begins in it (ISO/IEC
 * 13818-1), found while the data is held. A stretch that begins with a picture's start code holds
 * that picture's header, and before it is given, the picture's PTS (or TAG_NONE) is tagged twice:
 * libmpeg2 gives a picture its previous tag when the current one came after the picture's start
 * code (header.c, mpeg2_header_picture), and both are this one.
 *
 * Buffers: a buffer is free when libmpeg2 has given it up as a reference (discard_fbuf) and the
 * caller has given it back (dec_free_buffer). Skipped pictures (B pictures dropped, pictures
 * before the first I after a jump) get a buffer of the fake range that has no video memory. */
#include "decoder.h"
#include "model.h"
#include "rage128.h"
#include "share.h"

#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>

#include "config.h"
#include "mpeg2.h"
#include "attributes.h"
#include "mpeg2_internal.h"

extern mpeg2_mc_t mpeg2_mc;                    /* libmpeg2's function pointers (motion_comp.c, idct.c) */
extern void (*mpeg2_idct_copy)(int16_t *block, uint8_t *dest, int stride);
extern void (*mpeg2_idct_add)(int last, int16_t *block, uint8_t *dest, int stride);
extern uint8_t mpeg2_coef_at[64];             /* slice.c: the last block's stored coefficients */
extern int mpeg2_coef_n;                      /* how many it stored: more than 64 in a damaged block */

#define FSTEP 0x200000u                       /* a fake buffer */
#define FPS 10
#define FP (1 << FPS)                         /* libmpeg2's Y row in it (mpeg2_stride), so a pointer gives its row by a shift */
#define FU 0x100000u                          /* the U plane, rows of FP / 2 */
#define FV 0x180000u                          /* the V plane */

#define IDCT_EN (1u << 28)                    /* MC_SRC1_CNTL: a residual */
#define SEC_EN (1u << 29)                     /* ... a second prediction (MC_SRC2_CNTL) */
#define ALPHA_EN (1u << 25)                   /* MC_START_CNTL: prediction plus residual */
#define NTEX 11                               /* TEX_n_OFFSET slots */
#define NSEC 7                                /* SEC_TEX_n_OFFSET slots */
#define MODE_INTRA 0x20u
#define END_I 0x60u                           /* the end word after an I picture, */
#define END_PB 0x40u                          /* after a P or B picture */
#define LANE 0x400u                           /* after the setup of a P or B picture, as ATI's driver */
#define DATATYPE_Y8 0x00030f08u               /* DP_DATATYPE: destination 8-bit Y, no brush, source of the destination's kind */
#define MIX_SRCCOPY 0x00cc0200u               /* DP_MIX: raster operation source copy, the source a rectangle in memory */
#define TEX_CNTL 0x00400200u                  /* the texture unit's control, as the decoder is verified with */
#define SC_WHOLE 0x1fff1fffu                  /* a scissor's bottom right that clips nothing */
#define S3D 0x40u                             /* SCALE_3D_CNTL for motion compensation */
#define PRIORITY 8                            /* a turn's real-time priority: below the manager's sound (10) and
                                                 overlay (9) threads, above everything that draws */

/* A prediction: plane pl's h rows at x, y (in the picture's rows; a field's rows when field)
 * from buffer sb (-1 the flat area) at sx2, sy2 in half pixels, field sp of it; two: a second
 * prediction, averaged, from tb at tx2, ty2, field tp */
struct op { int pl, x, y, h, field, sb, sx2, sy2, sp, two, tb, tx2, ty2, tp; };

#define IN_CAP (2u << 20)                     /* stream data held: many times the largest picture (MP@ML's VBV
                                                 buffer, 224 KB) */
#define IN_BOUNDS 1024                        /* the ends of stretches held */
#define TAG_NONE 0xffffffffu                  /* tag2 of a picture without a PTS (a PTS has 33 bits: tag2 is 0 or 1) */

struct decoder {
    struct dec_layout L;
    struct dec_target T;
    mpeg2dec_t *m;
    const mpeg2_info_t *info;
    uint8_t *fake;
    size_t fake_len;
    uint8_t zzi[64];                          /* libmpeg2's coefficient index -> zigzag position */
    int at63;                                 /* libmpeg2's index of zigzag position 63 */
    unsigned gen;                             /* counts dec_flush: libmpeg2 still names buffers from before one */
    struct { int ref, shown, incomplete; } buf[DEC_MAXBUF];
    int pending;                              /* STATE_PICTURE came, no buffer given yet */
    int skipping;                             /* the current picture's slices are skipped */

    /* the picture being made */
    int making;                               /* a picture is made (not skipped) in buffer dst */
    int dst;
    int field_pic, intra_pic, ref_pic;        /* intra_pic: of the field being made */
    long mbs;                                 /* its macroblocks so far (both fields') */
    int turn;                                 /* a turn on the chip (or the model) is open */
    int fault;                                /* the chip failed in this call of mpeg2_parse (d->error) */
    double turn_t0;
    char dropped_why[100];                    /* the first macroblock left out: why */
    uint32_t tex[NTEX], sec[NSEC];            /* the base each texture slot holds now */
    long tex_used[NTEX], sec_used[NSEC], clock;
    struct {                                  /* the macroblock being collected */
        int on, b, mbx, mby, par, intra, fdct, nops;
        int bad;                              /* it cannot go to the chip as it is: it is left out */
        struct op ops[16];
        uint32_t rec[6][4 * 16];              /* each block's records */
        int nrec[6];
    } M;

    /* the stream data held (dec_data): libmpeg2 has been given it up to fed; the stretches after
     * that end at bound[] (each the end of a start code that ends a picture) */
    struct {
        uint8_t *b;
        size_t n, fed, scan;
        int in_use;                           /* libmpeg2 may still read what it has been given */
        struct { size_t pos; int64_t pts; int picture; } bound[IN_BOUNDS], at_fed;
        int nbound;
        size_t pts_at;                        /* a PES packet's PTS not yet given to a picture start code (pts_at: where */
        int64_t pts;                          /* the packet's data begins), DEC_NO_PTS none */
    } in;

    /* the stream */
    struct dec_sequence seq;
    int need_key;                             /* after a jump: pictures skipped until an I picture */
    int refs;                                 /* reference pictures made since then */
    int closed_gop;
    int skip_b;
    int stopped;                              /* after DEC_FAULT or DEC_UNSUPPORTED: nothing until dec_flush */
    enum dec_event stop_event;                /* which of them, returned again until then */
    int ending, ended;
    int64_t last_pts;
    int last_fields;
    struct dec_picture out;
    int out_ready;

    int microcode_in, flat_in;                /* the chip: microcode loaded, flat area filled */
    int no_priority;                          /* the real-time priority was refused */
    long fault_every;                         /* ELBOW_MPEG2_FAULTS: a fault made up after every this many pictures given */
    long given;                               /* ... pictures given so far */
    int fault_due;
    unsigned pll_woken;                       /* the chip's pll_woken reported so far */
    struct dec_stats st;
    char error[200];
};

static struct decoder *active;                /* the decoder whose dec_run is running: libmpeg2's calls go to it */
static mpeg2_mc_t lib_mc;                     /* libmpeg2's own functions, for everything else */
static void (*lib_copy)(int16_t *, uint8_t *, int);
static void (*lib_add)(int, int16_t *, uint8_t *, int);

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

static int turn_begin(struct decoder *d);
static void turn_give(struct decoder *d);

/* Words to the chip (or the model), in the open turn */
static void out(struct decoder *d, const uint32_t *w, size_t n)
{
    if (d->fault || !d->turn) return;
    d->st.words += (long)n;
    if (d->T.model) {
        model_send(d->T.model, w, n);
        return;
    }
    if (!r128_send(d->T.chip, w, n)) {
        snprintf(d->error, sizeof d->error, "the chip failed: %s", d->T.chip->error);
        r128_recover(d->T.chip);
        turn_give(d);
        d->fault = 1;
    }
}
static void reg(struct decoder *d, unsigned r, uint32_t v)
{
    uint32_t w[2] = { R128_PKT0(r, 1), v };
    out(d, w, 2);
}

/* A macroblock the chip cannot make as it is (libmpeg2 reads a damaged or cut stream on as best it
 * can): it is left out, so its picture comes out marked DEC_INCOMPLETE. The chip is never sent a
 * macroblock whose launches do not take exactly its six blocks' residual rows: what it would do
 * with one is not known, and rows left over in the IDCT shift every later macroblock's */
static void mb_bad(struct decoder *d, const char *why)
{
    if (d->M.bad) return;
    d->M.bad = 1;
    d->st.dropped++;
    if (!d->dropped_why[0]) snprintf(d->dropped_why, sizeof d->dropped_why, "%s", why);
}

/* ---- video memory ---- */

/* buffer b's plane pl: Y, then U and V side by side, all with rows of pitch bytes */
static uint32_t plane_base(const struct decoder *d, int b, int pl)
{
    uint32_t o = d->L.base + (uint32_t)b * d->L.size;
    if (pl) o += (uint32_t)(d->L.pitch * d->L.rows) + (pl == 2 ? (uint32_t)d->L.pitch / 2 : 0);
    return o;
}

/* a pointer into the fake pictures: the buffer, the plane and the pixel. 0 outside them */
static int where(const struct decoder *d, const uint8_t *p, int *b, int *pl, int *x, int *y)
{
    if (p < d->fake || p >= d->fake + (size_t)d->L.nbuf * FSTEP) return 0;
    uint32_t o = (uint32_t)(p - d->fake);
    *b = (int)(o / FSTEP);
    o %= FSTEP;
    if (o < FU) { *pl = 0; *y = (int)(o >> FPS); *x = (int)(o & (FP - 1)); }
    else {
        *pl = o < FV ? 1 : 2;
        o -= *pl == 1 ? FU : FV;
        *y = (int)(o >> (FPS - 1));
        *x = (int)(o & (FP / 2 - 1));
    }
    return 1;
}

/* ---- the engine's setup and the texture slots ---- */

/* The engine set up for a turn. The MPEG unit writes its pixels through the 2D engine's pixel path,
 * so everything that decides whether and how that path writes is set too, to the values the decoder
 * is verified with, not left as the manager or the console had it: the raster operation (DP_MIX
 * shares its ROP3 with DP_GUI_MASTER_CNTL, and after a fill of the manager's it is pattern copy, so
 * every pixel would come out in the brush's colour; ATI's driver writes it before each picture),
 * the scissors, the colour compare, the destination's and the 3D window's offsets and the texture
 * unit that reads the predictions */
static void setup(struct decoder *d)
{
    uint32_t pitch = (uint32_t)d->L.pitch >> 4;
    reg(d, R128_DP_MIX, MIX_SRCCOPY);
    reg(d, R128_CLR_CMP_CNTL, 0);
    reg(d, R128_AUX_SC_CNTL, 0);
    reg(d, R128_SC_TOP_LEFT, 0);
    reg(d, R128_SC_BOTTOM_RIGHT, SC_WHOLE);
    reg(d, R128_SRC_SC_BOTTOM_RIGHT, SC_WHOLE);
    reg(d, R128_DST_OFFSET, 0);
    reg(d, R128_WINDOW_XY_OFFSET, 0);
    reg(d, R128_SETUP_CNTL, 0);
    reg(d, R128_TEX_CNTL, TEX_CNTL);
    reg(d, R128_DP_DATATYPE, DATATYPE_Y8);
    reg(d, R128_SCALE_3D_DATATYPE, 0x00080008u);       /* both textures 8-bit Y */
    reg(d, R128_DP_WRITE_MASK, 0xffffffffu);
    reg(d, R128_DP_CNTL, 3);                           /* left to right, top to bottom */
    reg(d, R128_SCALE_PITCH, pitch);
    reg(d, R128_SECONDARY_SCALE_PITCH, pitch);
    reg(d, R128_DST_PITCH, pitch);
    reg(d, R128_SCALE_X_INC, 0x10000);                 /* no scaling */
    reg(d, R128_SCALE_Y_INC, 0x10000);
    reg(d, R128_SECONDARY_SCALE_X_INC, 0x10000);
    reg(d, R128_SECONDARY_SCALE_Y_INC, 0x10000);
    reg(d, R128_PRIMARY_TEXTURE_COMBINE_CNTL, 0x02184840u);    /* ATI's driver's values */
    reg(d, R128_SECONDARY_TEXTURE_COMBINE_CNTL, 0x0218204au);
    reg(d, R128_CONSTANT_COLOR, 0x7fffffffu);          /* alpha 0x7f: the average of two rounds up, as MPEG's */
    reg(d, R128_SCALE_3D_CNTL, S3D);
    for (int i = 0; i < NTEX; i++) { d->tex[i] = 0xffffffffu; d->tex_used[i] = 0; }
    for (int i = 0; i < NSEC; i++) { d->sec[i] = 0xffffffffu; d->sec_used[i] = 0; }
}

/* the slot that holds base, written into the least recently used one when none does */
static int slot(struct decoder *d, uint32_t *t, long *used, int n, unsigned regbase, uint32_t base)
{
    int v = 0;
    for (int i = 0; i < n; i++) {
        if (t[i] == base) { used[i] = ++d->clock; return i; }
        if (used[i] < used[v]) v = i;
    }
    t[v] = base;
    used[v] = ++d->clock;
    reg(d, regbase + 4u * (unsigned)v, base);
    return v;
}

/* a launch's words: MC_SRC1_CNTL, MC_SRC2_CNTL, MC_DST_CNTL, MC_START_CNTL */
static void launch_words(struct decoder *d, const struct op *o, int alpha, uint32_t w[4])
{
    int luma = o->pl == 0, adj = o->field ? 2 : 1;
    uint32_t size = luma ? (o->h == 16 ? 6u : 5u) : (o->h == 8 ? 1u : 0u);
    int ts = 0, ss = 0;
    uint32_t src1 = IDCT_EN | (uint32_t)adj << 30, src2 = 0;
    if (alpha) {
        uint32_t sbase = o->sb < 0 ? d->L.flat : plane_base(d, o->sb, o->pl) + (o->field ? (uint32_t)(o->sp * d->L.pitch) : 0);
        ts = slot(d, d->tex, d->tex_used, NTEX, R128_TEX_0_OFFSET, sbase);
        src1 |= (uint32_t)o->sy2 << 16 | (uint32_t)o->sx2;
        if (o->two) {
            uint32_t tbase = plane_base(d, o->tb, o->pl) + (o->field ? (uint32_t)(o->tp * d->L.pitch) : 0);
            ss = slot(d, d->sec, d->sec_used, NSEC, R128_SEC_TEX_0_OFFSET, tbase);
            src1 |= SEC_EN;
            src2 = (uint32_t)o->ty2 << 16 | (uint32_t)o->tx2 | (uint32_t)adj << 30;
        }
    }
    int yrow = o->field ? o->y >> 1 : o->y;
    uint32_t dbase = plane_base(d, d->dst, o->pl) + (o->field ? (uint32_t)((o->y & 1) * d->L.pitch) : 0);
    w[0] = src1;
    w[1] = src2;
    w[2] = (uint32_t)o->x << 16 | (uint32_t)yrow | (uint32_t)adj << 30;
    w[3] = size << 29 | (uint32_t)ss << 26 | (alpha ? ALPHA_EN : 0) | (dbase & 0x1fffff0u) | (uint32_t)ts;
}

/* ---- macroblocks ---- */

/* The macroblock collected becomes its packet (and the register packets of the texture slots and,
 * for an intra one, MC_SRC1_CNTL, before it) */
static void flush_mb(struct decoder *d)
{
    if (!d->M.on) return;
    d->M.on = 0;
    if (d->M.bad || d->fault || (!d->turn && !turn_begin(d))) goto drop;
    struct op *ord[16], io[3];
    int no = 0;
    int as_flat = d->M.intra && !d->intra_pic;
    if (d->M.intra) {
        int sb = as_flat ? -1 : 0, f = d->field_pic;
        io[0] = (struct op){ 0, 16 * d->M.mbx, f ? 32 * d->M.mby + d->M.par : 16 * d->M.mby, 16, f, sb, 0, 0, 0, 0, 0, 0, 0, 0 };
        io[1] = (struct op){ 1, 8 * d->M.mbx, f ? 16 * d->M.mby + d->M.par : 8 * d->M.mby, 8, f, sb, 0, 0, 0, 0, 0, 0, 0, 0 };
        io[2] = io[1];
        io[2].pl = 2;
        ord[0] = &io[0]; ord[1] = &io[1]; ord[2] = &io[2];
        no = 3;
    } else {
        for (int pl = 0; pl < 3; pl++)
            for (int par = 0; par < 2; par++)
                for (int i = 0; i < d->M.nops; i++) {
                    struct op *o = &d->M.ops[i];
                    if (o->pl == pl && (o->field && !d->field_pic ? (o->y & 1) == par : par == 0)) ord[no++] = o;
                }
    }
    int rows[3] = { 0, 0, 0 }, fieldpred = 0;
    for (int i = 0; i < no; i++) {
        rows[ord[i]->pl] += ord[i]->h;
        if (ord[i]->pl ? ord[i]->h != 8 && ord[i]->h != 4 : ord[i]->h != 16 && ord[i]->h != 8) { mb_bad(d, "a prediction of a size the chip does not have"); goto drop; }
        if (ord[i]->field && !d->field_pic) fieldpred = 1;
    }
    if (rows[0] != 16 || rows[1] != 8 || rows[2] != 8) { mb_bad(d, "predictions that do not cover the macroblock once"); goto drop; }
    uint32_t mode = d->M.intra && !as_flat ? MODE_INTRA : 0;
    if (!d->field_pic) {
        if (d->M.fdct && !fieldpred) mode |= 2;
        else if (!d->M.fdct && fieldpred) mode |= 1;
        if (fieldpred) mode |= 4;
    }
    uint32_t lw[16][4];
    for (int i = 0; i < no; i++) launch_words(d, ord[i], !d->M.intra || as_flat, lw[i]);
    uint32_t pkt[512];
    int n = 0;
    pkt[n++] = mode;
    if (d->M.intra && !as_flat) {
        reg(d, R128_MC_SRC1_CNTL, lw[0][0]);
        for (int i = 0; i < no; i++) { pkt[n++] = 7; pkt[n++] = lw[i][2]; pkt[n++] = lw[i][3]; }
        no = 0;
    }
    int any2 = 0;
    for (int i = 0; i < no; i++) if (ord[i]->two) any2 = 1;
    for (int i = 0; i + 1 < no; i += 2) {
        pkt[n++] = any2 ? 5 : 6;
        for (int k = 0; k < 2; k++) {
            if (any2) pkt[n++] = lw[i + k][1];
            pkt[n++] = lw[i + k][0];
            pkt[n++] = lw[i + k][2];
            pkt[n++] = lw[i + k][3];
        }
    }
    if (no & 1) {
        /* the last launch (Cr) keeps the sources of the one before it (Cb) */
        int i = no - 1;
        if (no < 2 || lw[i][0] != lw[i - 1][0] || (any2 && lw[i][1] != lw[i - 1][1])) { mb_bad(d, "a launch with sources of its own at an odd place"); goto drop; }
        pkt[n++] = 7;
        pkt[n++] = lw[i][2];
        pkt[n++] = lw[i][3];
    }
    for (int k = 0; k < 6; k++) {
        memcpy(pkt + n, d->M.rec[k], (size_t)d->M.nrec[k] * 4);
        n += d->M.nrec[k];
        pkt[n++] = 0;
        d->M.nrec[k] = 0;
    }
    uint32_t head = R128_PKT3(R128_OP_MPEG, n);
    out(d, &head, 1);
    out(d, pkt, (size_t)n);
    d->mbs++;
    d->st.macroblocks++;
drop:
    for (int k = 0; k < 6; k++) d->M.nrec[k] = 0;
    d->M.nops = 0;
    d->M.intra = 0;
    d->M.fdct = 0;
    d->M.bad = 0;
}

/* the macroblock that pixel x, y of buffer b's plane pl belongs to: the one collected, or a new one */
static void mb_at(struct decoder *d, int b, int pl, int x, int y)
{
    int mbx, mby, par = 0;
    if (pl == 0) { mbx = x >> 4; if (d->field_pic) { mby = y >> 5; par = y & 1; } else mby = y >> 4; }
    else { mbx = x >> 3; if (d->field_pic) { mby = y >> 4; par = y & 1; } else mby = y >> 3; }
    if (d->M.on && d->M.b == b && d->M.mbx == mbx && d->M.mby == mby && d->M.par == par) return;
    flush_mb(d);
    d->M.on = 1;
    d->M.b = b; d->M.mbx = mbx; d->M.mby = mby; d->M.par = par;
    if (b != d->dst) mb_bad(d, "a macroblock outside the picture being made");
}

/* libmpeg2's motion compensation: idx bits 0 and 1 the half pixel across and down; avg: the second
 * prediction of the same block (B pictures, dual prime) */
static void prediction(struct decoder *d, int idx, int avg, uint8_t *dp, const uint8_t *rp, int s, int h)
{
    int db, pl, x, y, rb, rpl, rx, ry;
    if (!where(d, dp, &db, &pl, &x, &y)) { if (d->M.on) mb_bad(d, "a prediction into no picture"); return; }
    mb_at(d, db, pl, x, y);
    if (!where(d, rp, &rb, &rpl, &rx, &ry) || rpl != pl) { mb_bad(d, "a prediction from no picture made"); return; }
    int fp = pl ? FP / 2 : FP, field = s == 2 * fp;
    int sx2 = 2 * rx + (idx & 1), sy2 = 2 * (field ? ry >> 1 : ry) + ((idx >> 1) & 1), sp = field ? ry & 1 : 0;
    if (avg) {
        for (int i = 0; i < d->M.nops; i++) {
            struct op *o = &d->M.ops[i];
            if (o->pl == pl && o->x == x && o->y == y && o->h == h && o->field == field) {
                o->two = 1; o->tb = rb; o->tx2 = sx2; o->ty2 = sy2; o->tp = sp;
                return;
            }
        }
        mb_bad(d, "a second prediction without a first");
        return;
    }
    if (d->M.nops == 16) { mb_bad(d, "more than 16 predictions in a macroblock"); return; }
    d->M.ops[d->M.nops++] = (struct op){ pl, x, y, h, field, rb, sx2, sy2, sp, 0, 0, 0, 0, 0 };
}

/* A coded block: which of the macroblock's six it is, and its coefficients as run-level records
 * (libmpeg2's values divided by 16, the standard scale); the block left zeroed, as libmpeg2's own
 * IDCT leaves it. The coefficients are the ones slice.c listed, then the one its mismatch control
 * may have changed at position 63; an intra block's DC first, 1024 lower */
static void block(struct decoder *d, int16_t *blk, uint8_t *dp, int s, int intra)
{
    int b, pl, x, y;
    if (!where(d, dp, &b, &pl, &x, &y)) {
        if (d->M.on) mb_bad(d, "a block into no picture");
        memset(blk, 0, 64 * sizeof *blk);
        return;
    }
    mb_at(d, b, pl, x, y);
    int k;
    if (pl) k = 3 + pl;
    else {
        int step = s >> FPS, ly = d->field_pic ? (y - 32 * d->M.mby - d->M.par) >> 1 : y - 16 * d->M.mby;
        if (!d->field_pic && step == 2) { d->M.fdct = 1; k = (x & 8 ? 1 : 0) + (ly & 1 ? 2 : 0); }
        else k = (x & 8 ? 1 : 0) + (ly >= 8 ? 2 : 0);
    }
    if (intra) d->M.intra = 1;
    int16_t zv[64];
    uint32_t m[2] = { 0, 0 };                          /* nonzero coefficients by zigzag position: bit 31 - position % 32 */
    if (intra) {
        int v = (blk[0] >> 4) - 1024;
        blk[0] = 0;
        if (v) { zv[0] = (int16_t)v; m[0] = 0x80000000u; }
    }
    int listed = mpeg2_coef_n <= 64, nc = listed ? mpeg2_coef_n : 64;   /* a damaged block that went back over its positions: all of them */
    for (int c = 0; c < nc; c++) {
        int ci = listed ? mpeg2_coef_at[c] : c, v = blk[ci] >> 4;
        blk[ci] = 0;
        if (!v) continue;
        int z = d->zzi[ci];
        zv[z] = (int16_t)v;
        m[z >> 5] |= 0x80000000u >> (z & 31);
    }
    if (blk[d->at63]) {
        int v = blk[d->at63] >> 4;
        blk[d->at63] = 0;
        if (v) { zv[63] = (int16_t)v; m[1] |= 1u; }
    }
    uint32_t *r = d->M.rec[k];
    int n = 0, slots = 0, prev = -1;
    uint8_t runs[4];
    int16_t lv[4];
    for (int half = 0; half < 2; half++)
        while (m[half]) {
            int i = 32 * half + __builtin_clz(m[half]);
            m[half] &= ~(0x80000000u >> (i & 31));
            runs[slots] = (uint8_t)(i - prev - 1);
            lv[slots++] = zv[i];
            prev = i;
            if (slots == 4) {
                r[n++] = 1;
                r[n++] = (uint32_t)runs[0] << 24 | (uint32_t)runs[1] << 16 | (uint32_t)runs[2] << 8 | runs[3];
                r[n++] = (uint32_t)(uint16_t)lv[2] << 16 | (uint16_t)lv[3];
                r[n++] = (uint32_t)(uint16_t)lv[0] << 16 | (uint16_t)lv[1];
                slots = 0;
            }
        }
    if (slots) {
        for (int i = slots; i < 4; i++) { runs[i] = 63; lv[i] = lv[slots - 1]; }
        r[n++] = 1;
        r[n++] = (uint32_t)runs[0] << 24 | (uint32_t)runs[1] << 16 | (uint32_t)runs[2] << 8 | runs[3];
        r[n++] = (uint32_t)(uint16_t)lv[2] << 16 | (uint16_t)lv[3];
        r[n++] = (uint32_t)(uint16_t)lv[0] << 16 | (uint16_t)lv[1];
    }
    d->M.nrec[k] = n;
}

/* ---- libmpeg2's calls ---- */

#define MC(kind, avg, i) \
    static void kind##i(uint8_t *dp, const uint8_t *rp, int s, int h) \
    { \
        if (active) prediction(active, (i) & 3, avg, dp, rp, s, h); \
        else lib_mc.kind[i](dp, rp, s, h); \
    }
MC(put, 0, 0) MC(put, 0, 1) MC(put, 0, 2) MC(put, 0, 3) MC(put, 0, 4) MC(put, 0, 5) MC(put, 0, 6) MC(put, 0, 7)
MC(avg, 1, 0) MC(avg, 1, 1) MC(avg, 1, 2) MC(avg, 1, 3) MC(avg, 1, 4) MC(avg, 1, 5) MC(avg, 1, 6) MC(avg, 1, 7)

static void idct_copy(int16_t *blk, uint8_t *dp, int s)
{
    if (active) block(active, blk, dp, s, 1);
    else lib_copy(blk, dp, s);
}
static void idct_add(int last, int16_t *blk, uint8_t *dp, int s)
{
    if (active) block(active, blk, dp, s, 0);
    else lib_add(last, blk, dp, s);
}

/* libmpeg2's function pointers replaced once (they are set by its first mpeg2_init) */
static void catch_calls(void)
{
    static int done;
    if (done) return;
    done = 1;
    lib_mc = mpeg2_mc;
    lib_copy = mpeg2_idct_copy;
    lib_add = mpeg2_idct_add;
    void (*p[8])(uint8_t *, const uint8_t *, int, int) = { put0, put1, put2, put3, put4, put5, put6, put7 };
    void (*a[8])(uint8_t *, const uint8_t *, int, int) = { avg0, avg1, avg2, avg3, avg4, avg5, avg6, avg7 };
    memcpy(mpeg2_mc.put, p, sizeof p);
    memcpy(mpeg2_mc.avg, a, sizeof a);
    mpeg2_idct_copy = idct_copy;
    mpeg2_idct_add = idct_add;
}

/* ---- turns on the chip ---- */

static void priority(struct decoder *d, int on)
{
    if (d->no_priority) return;
    struct sched_param sp = { .sched_priority = on ? PRIORITY : 0 };
    if (sched_setscheduler(0, on ? SCHED_FIFO : SCHED_OTHER, &sp) && on) {
        d->no_priority = 1;
        fprintf(stderr, "elbow-mpeg2-rage128: no real-time priority for the chip's turns: they may take longer\n");
    }
}

/* The chip given back (its 2D state already is): the priority and the lock */
static void turn_give(struct decoder *d)
{
    if (d->T.chip) {
        if (d->T.chip->pll_woken != d->pll_woken) {
            d->pll_woken = d->T.chip->pll_woken;
            fprintf(stderr, "elbow-mpeg2-rage128: the pixel clock was found stopped (PPLL_SLEEP) and started again\n");
        }
        priority(d, 0);
        if (d->T.share) share_give(d->T.share);
    }
    d->turn = 0;
    d->st.turns++;
    d->st.turn += now() - d->turn_t0;
}

/* A turn begins, at the first macroblock of a call of mpeg2_parse: the chip taken, made ready (the
 * microcode loaded and the flat area filled the first time, while the engine is idle and no launch
 * waits), and set up for the field being made. The real-time priority comes first, so that the
 * turn begins the moment the manager gives the lock back. When a decoder ended during its turn
 * before, the chip is reset first. 0 when the chip failed or no turn may be taken (d->fault) */
static int turn_begin(struct decoder *d)
{
    d->turn_t0 = now();
    if (d->T.chip) {
        struct r128 *c = d->T.chip;
        priority(d, 1);
        const char *why = NULL;
        int taken = d->T.share ? share_take(d->T.share, &why) : 1;
        if (!taken) {
            priority(d, 0);
            snprintf(d->error, sizeof d->error, "%s", why);
            d->fault = 1;
            return 0;
        }
        if (taken == 2) r128_reset(c);
        if (!d->microcode_in && getenv("ELBOW_MPEG2_TRACE")) {
            /* the engine's state as the decoder finds it, before its first turn */
            static const unsigned regs[] = { 0x00e0, 0x0704, 0x07b8, 0x07fc, 0x1404, 0x1408, 0x142c, 0x146c, 0x147c, 0x15ac, 0x15b0, 0x15c0,
                                             0x1640, 0x1644, 0x1648, 0x164c, 0x1654, 0x165c, 0x1660, 0x16c0, 0x16c4, 0x16c8, 0x16cc, 0x16e0,
                                             0x16e4, 0x16e8, 0x16ec, 0x16f0, 0x1740, 0x1800, 0x1808, 0x1840, 0x1880, 0x1980, 0x1994, 0x199c,
                                             0x19d4, 0x19d8, 0x19dc, 0x19e0, 0x1a00, 0x1a08, 0x1a20, 0x1a30, 0x1a34, 0x1bc4, 0x1bcc, 0x1f88 };
            fprintf(stderr, "elbow-mpeg2-rage128: registers before the first turn:");
            for (size_t i = 0; i < sizeof regs / sizeof regs[0]; i++) fprintf(stderr, "%s %04x=%08x", i % 8 ? "" : "\n ", regs[i], (unsigned)r128_reg(c, regs[i]));
            fprintf(stderr, "\n");
        }
        int ok = 1;
        if (!d->microcode_in) ok = d->microcode_in = r128_load_microcode(c, d->T.microcode);
        if (ok && !d->flat_in) {
            r128_fill(c, d->L.flat, (uint32_t)(DEC_FLAT_ROWS * d->L.pitch), 128);
            d->flat_in = 1;
        }
        /* the MPEG unit not unlocked: once more with the microcode loaded again */
        if (ok && !r128_begin(c)) ok = r128_load_microcode(c, d->T.microcode) && r128_begin(c);
        if (!ok) {
            snprintf(d->error, sizeof d->error, "the chip failed: %s", c->error);
            d->turn = 1;
            turn_give(d);
            d->fault = 1;
            return 0;
        }
    } else {
        model_turn(d->T.model);
        if (!d->flat_in) {
            memset(d->T.model->vram + d->L.flat, 128, (size_t)DEC_FLAT_ROWS * (size_t)d->L.pitch);
            d->flat_in = 1;
        }
    }
    d->turn = 1;
    setup(d);
    if (!d->intra_pic) {
        uint32_t w[2] = { R128_PKT3(R128_OP_MPEG, 1), LANE };
        out(d, w, 2);
    }
    return !d->fault;
}

/* The turn ends, before mpeg2_parse's return: the last macroblock, the end word, the pixels
 * written out and the chip given back */
static void turn_end(struct decoder *d)
{
    flush_mb(d);
    if (!d->turn) return;
    uint32_t w[2] = { R128_PKT3(R128_OP_MPEG, 1), d->intra_pic ? END_I : END_PB };
    out(d, w, 2);
    if (!d->turn) return;                              /* the chip failed: out() has given it back */
    if (d->T.chip && !r128_end(d->T.chip)) {
        snprintf(d->error, sizeof d->error, "the chip failed: %s", d->T.chip->error);
        d->fault = 1;
    }
    if (d->T.model && d->T.model->errors) {
        snprintf(d->error, sizeof d->error, "the model: %s", d->T.model->error);
        d->fault = 1;
    }
    turn_give(d);
}

/* ---- buffers ---- */

static int give_buffer(struct decoder *d)
{
    int b;
    if (d->skipping) b = d->L.nbuf;                    /* the fake buffer with no video memory */
    else {
        for (b = 0; b < d->L.nbuf && (d->buf[b].ref || d->buf[b].shown); b++) {}
        if (b == d->L.nbuf) return 0;
        d->buf[b].ref = 1;
    }
    uint8_t *f = d->fake + (size_t)b * FSTEP, *planes[3] = { f, f + FU, f + FV };
    mpeg2_set_buf(d->m, planes, (void *)(uintptr_t)(d->gen << 8 | (unsigned)(b + 1)));
    d->pending = 0;
    const mpeg2_picture_t *p = d->info->current_picture;
    d->dst = b;
    d->mbs = 0;
    d->field_pic = p->nb_fields == 1;
    int type = (int)(p->flags & PIC_MASK_CODING_TYPE);
    d->ref_pic = type != PIC_FLAG_CODING_TYPE_B;
    d->intra_pic = type == PIC_FLAG_CODING_TYPE_I;
    d->making = !d->skipping;
    return 1;
}

/* The buffer libmpeg2 names: -1 for none, and for one given before the last dec_flush (libmpeg2
 * keeps its two references through mpeg2_reset, and later gives them up or shows them by those
 * names, when the buffers may be in use again) */
static int buffer_of(const struct decoder *d, const mpeg2_fbuf_t *f)
{
    if (!f) return -1;
    uintptr_t id = (uintptr_t)f->id;
    return (id >> 8) == (d->gen & ((uintptr_t)-1 >> 8)) ? (int)(id & 0xff) - 1 : -1;
}

/* ---- the stream ---- */

static enum dec_event stop(struct decoder *d, enum dec_event e)
{
    d->stopped = 1;
    d->stop_event = e;
    d->making = 0;
    for (int b = 0; b < d->L.nbuf; b++) d->buf[b].ref = 0;   /* libmpeg2 starts afresh at dec_flush */
    if (e == DEC_FAULT) d->st.faults++;
    active = NULL;
    return e;
}

static enum dec_event sequence(struct decoder *d)
{
    const mpeg2_sequence_t *q = d->info->sequence;
    d->seq.width = (int)q->width;
    d->seq.height = (int)q->height;
    d->seq.picture_width = (int)q->picture_width;
    d->seq.picture_height = (int)q->picture_height;
    d->seq.pixel_width = (int)q->pixel_width;
    d->seq.pixel_height = (int)q->pixel_height;
    d->seq.frame_period = q->frame_period;
    d->seq.mpeg1 = !(q->flags & SEQ_FLAG_MPEG2);
    if (q->chroma_width != q->width / 2 || q->chroma_height != q->height / 2) {
        snprintf(d->error, sizeof d->error, "the chip path makes only 4:2:0 pictures");
        return stop(d, DEC_UNSUPPORTED);
    }
    if ((int)q->width > d->L.pitch || (int)q->height > d->L.rows || q->width > FP || q->height > FU / FP || !q->frame_period) {
        snprintf(d->error, sizeof d->error, "%ux%u pictures do not fit the buffers (rows of %d bytes, %d rows)", q->width, q->height,
                 d->L.pitch, d->L.rows);
        return stop(d, DEC_UNSUPPORTED);
    }
    mpeg2_custom_fbuf(d->m, 1);
    if (mpeg2_stride(d->m, FP) != FP) {
        snprintf(d->error, sizeof d->error, "libmpeg2 refused the row length");
        return stop(d, DEC_UNSUPPORTED);
    }
    return DEC_SEQUENCE;
}

/* STATE_PICTURE: whether the picture is made or skipped */
static void picture(struct decoder *d)
{
    int type = (int)(d->info->current_picture->flags & PIC_MASK_CODING_TYPE), skip = 0;
    if (d->need_key) {
        if (type == PIC_FLAG_CODING_TYPE_I) { d->need_key = 0; d->refs = 0; }
        else skip = 1;
    }
    if (type == PIC_FLAG_CODING_TYPE_B && !skip && (d->skip_b || (d->refs < 2 && !d->closed_gop))) skip = 1;
    mpeg2_skip(d->m, skip);
    d->skipping = skip;
}

/* STATE_SLICE, STATE_END: the picture made is complete; the one to show comes out; the one given up
 * is freed */
static void picture_done(struct decoder *d)
{
    if (d->making) {
        d->making = 0;
        d->st.pictures++;
        if (d->ref_pic) d->refs++;
        d->buf[d->dst].incomplete = d->mbs != (long)(d->seq.width / 16) * (d->seq.height / 16);
    }
    const mpeg2_picture_t *p = d->info->display_picture, *p2 = d->info->display_picture_2nd;
    int shown = buffer_of(d, d->info->display_fbuf);
    if (shown >= 0 && shown < d->L.nbuf && p && !(p->flags & PIC_FLAG_SKIP)) {
        struct dec_picture *o = &d->out;
        o->buf = shown;
        o->fields = (int)p->nb_fields + (p2 ? (int)p2->nb_fields : 0);
        o->flags = (p->flags & PIC_FLAG_TOP_FIELD_FIRST ? DEC_TOP_FIRST : 0) | (p->flags & PIC_FLAG_PROGRESSIVE_FRAME ? DEC_PROGRESSIVE : 0) |
                   ((p->flags & PIC_MASK_CODING_TYPE) == PIC_FLAG_CODING_TYPE_I ? DEC_KEY : 0) | (d->buf[shown].incomplete ? DEC_INCOMPLETE : 0);
        if ((p->flags & PIC_FLAG_TAGS) && p->tag2 != TAG_NONE) o->pts = (int64_t)((uint64_t)p->tag2 << 32 | p->tag);
        else {
            o->flags |= DEC_PTS_GUESSED;
            o->pts = d->last_pts == DEC_NO_PTS ? 0 : d->last_pts + (int64_t)d->last_fields * d->seq.frame_period / 600;
        }
        d->last_pts = o->pts;
        d->last_fields = o->fields;
        d->buf[shown].shown = 1;
        d->out_ready = 1;
    }
    int gone = buffer_of(d, d->info->discard_fbuf);
    if (gone >= 0 && gone < d->L.nbuf) d->buf[gone].ref = 0;
}

/* ---- the stream data held ---- */

/* libmpeg2 given the next stretch held, after the PTS tags for the picture header it begins with.
 * 0 when no stretch is complete */
static int feed(struct decoder *d)
{
    if (!d->in.nbound) return 0;
    if (d->in.at_fed.picture) {
        int64_t pts = d->in.at_fed.pts;
        uint32_t tag = pts == DEC_NO_PTS ? TAG_NONE : (uint32_t)pts, tag2 = pts == DEC_NO_PTS ? TAG_NONE : (uint32_t)((uint64_t)pts >> 32);
        mpeg2_tag_picture(d->m, tag, tag2);
        mpeg2_tag_picture(d->m, tag, tag2);
    }
    size_t end = d->in.bound[0].pos;
    mpeg2_buffer(d->m, d->in.b + d->in.fed, d->in.b + end);
    d->in.fed = end;
    d->in.at_fed = d->in.bound[0];
    memmove(d->in.bound, d->in.bound + 1, (size_t)--d->in.nbound * sizeof d->in.bound[0]);
    d->in.in_use = 1;
    return 1;
}

/* Data appended, and the start codes in it that end a stretch found (a PES packet's PTS given to
 * the first picture start code that begins at or after the packet's data) */
static void hold(struct decoder *d, const uint8_t *p, size_t n)
{
    memcpy(d->in.b + d->in.n, p, n);
    d->in.n += n;
    const uint8_t *b = d->in.b;
    size_t i = d->in.scan;
    while (i + 3 < d->in.n) {
        if (b[i + 2] > 1) { i += 3; continue; }       /* no start code begins at i, i + 1 or i + 2 */
        if (b[i + 2] == 1 && !b[i + 1] && !b[i]) {
            uint8_t code = b[i + 3];
            if ((code == 0x00 || code == 0xb3 || code == 0xb7 || code == 0xb8) && d->in.nbound < IN_BOUNDS) {
                int64_t pts = DEC_NO_PTS;
                if (!code && d->in.pts != DEC_NO_PTS && d->in.pts_at <= i) {
                    pts = d->in.pts;
                    d->in.pts = DEC_NO_PTS;
                }
                d->in.bound[d->in.nbound].pos = i + 4;
                d->in.bound[d->in.nbound].pts = pts;
                d->in.bound[d->in.nbound++].picture = !code;
            }
            i += 4;
            continue;
        }
        i++;
    }
    d->in.scan = i;
}

enum dec_event dec_run(struct decoder *d, struct dec_picture *pic)
{
    if (d->stopped) return d->stop_event;
    if (d->fault_due) {
        d->fault_due = 0;
        snprintf(d->error, sizeof d->error, "a fault made up for a test (ELBOW_MPEG2_FAULTS)");
        return stop(d, DEC_FAULT);
    }
    active = d;
    for (;;) {
        if (d->out_ready) {
            *pic = d->out;
            d->out_ready = 0;
            active = NULL;
            if (d->fault_every > 0 && ++d->given % d->fault_every == 0) d->fault_due = 1;
            return DEC_PICTURE;
        }
        if (d->pending && !give_buffer(d)) { active = NULL; return DEC_NEED_BUFFER; }
        if (d->ended) { active = NULL; return DEC_NEED_DATA; }
        double t0 = now();
        mpeg2_state_t s = mpeg2_parse(d->m);
        if (s == STATE_PICTURE) d->pending = 1;
        turn_end(d);
        d->st.decode += now() - t0;
        if (d->fault) {
            d->fault = 0;
            return stop(d, DEC_FAULT);
        }
        enum dec_event e;
        switch (s) {
        case STATE_BUFFER:
            d->in.in_use = 0;
            if (feed(d)) break;
            active = NULL;
            if (d->ending) {
                d->ended = 1;
                return DEC_ENDED;
            }
            return DEC_NEED_DATA;
        case STATE_SEQUENCE:
        case STATE_SEQUENCE_MODIFIED:
            e = sequence(d);
            active = NULL;
            return e;
        case STATE_GOP:
            d->closed_gop = d->info->gop && (d->info->gop->flags & GOP_FLAG_CLOSED_GOP);
            break;
        case STATE_PICTURE:
            picture(d);
            break;
        case STATE_PICTURE_2ND:
            d->intra_pic = (d->info->current_picture_2nd->flags & PIC_MASK_CODING_TYPE) == PIC_FLAG_CODING_TYPE_I;
            break;
        case STATE_SLICE:
        case STATE_END:
        case STATE_INVALID_END:
            picture_done(d);
            break;
        default:
            break;
        }
    }
}

void dec_data(struct decoder *d, const uint8_t *p, size_t n, int64_t pts)
{
    if (d->stopped || d->ending || !n) return;
    if (!d->in.in_use && d->in.fed) {
        /* what libmpeg2 has read goes */
        size_t k = d->in.fed;
        memmove(d->in.b, d->in.b + k, d->in.n - k);
        d->in.n -= k;
        d->in.fed = 0;
        d->in.scan = d->in.scan > k ? d->in.scan - k : 0;
        d->in.pts_at = d->in.pts_at > k ? d->in.pts_at - k : 0;
        for (int i = 0; i < d->in.nbound; i++) d->in.bound[i].pos -= k;
    }
    if (n > IN_CAP - 4 - d->in.n) {
        /* no picture ends in the data held: not a stream libmpeg2 can make anything of. It is dropped
         * (all but what libmpeg2 still reads), and decoding begins again at an I picture */
        d->in.n = d->in.scan = d->in.in_use ? d->in.fed : 0;
        d->in.nbound = 0;
        d->in.pts = DEC_NO_PTS;
        d->need_key = 1;
        if (n > IN_CAP - 4 - d->in.n) return;
    }
    if (pts != DEC_NO_PTS) {
        d->in.pts = pts;
        d->in.pts_at = d->in.n;
    }
    hold(d, p, n);
}

void dec_free_buffer(struct decoder *d, int b)
{
    if (b >= 0 && b < d->L.nbuf) d->buf[b].shown = 0;
}

void dec_flush(struct decoder *d, uint32_t held)
{
    for (int b = 0; b < d->L.nbuf; b++) d->buf[b].shown |= (int)(held >> b & 1);
    if (d->pending) {
        /* a picture waits for its buffer. It gets the one with no video memory: mpeg2_reset keeps
         * the pointers to libmpeg2's three buffers, and the pointer of a picture without one is
         * NULL, which the next picture would read as its reference */
        d->skipping = 1;
        give_buffer(d);
    }
    /* the sequence kept: a jump need not land on a sequence header. One the chip path cannot make is
     * not kept: decoding begins again at the next sequence header */
    mpeg2_reset(d->m, d->stopped && d->stop_event == DEC_UNSUPPORTED);
    d->gen++;
    for (int b = 0; b < d->L.nbuf; b++) d->buf[b].ref = 0;
    d->pending = d->making = d->skipping = 0;
    d->need_key = 1;
    d->refs = 0;
    d->closed_gop = 0;
    d->stopped = 0;
    d->ending = d->ended = 0;
    d->out_ready = 0;
    d->last_pts = DEC_NO_PTS;
    d->in.n = d->in.fed = d->in.scan = 0;
    d->in.in_use = 0;
    d->in.nbound = 0;
    d->in.at_fed.picture = 0;
    d->in.pts = DEC_NO_PTS;
}

void dec_end(struct decoder *d)
{
    static const uint8_t end_code[4] = { 0, 0, 1, 0xb7 };
    if (d->stopped || d->ending) return;
    hold(d, end_code, 4);                              /* room for it is always kept */
    if (!d->in.nbound || d->in.bound[d->in.nbound - 1].pos != d->in.n) {
        d->in.nbound -= d->in.nbound == IN_BOUNDS;
        d->in.bound[d->in.nbound].pos = d->in.n;       /* everything held is given */
        d->in.bound[d->in.nbound].pts = DEC_NO_PTS;
        d->in.bound[d->in.nbound++].picture = 0;
    }
    d->ending = 1;
}

void dec_skip_b(struct decoder *d, int skip) { d->skip_b = skip; }
const struct dec_sequence *dec_sequence_info(const struct decoder *d) { return &d->seq; }
const char *dec_error(const struct decoder *d) { return d->error; }
const struct dec_stats *dec_stats(struct decoder *d)
{
    d->st.dropped_why = d->dropped_why[0] ? d->dropped_why : NULL;
    return &d->st;
}

struct decoder *dec_new(const struct dec_layout *L, const struct dec_target *t)
{
    if (L->nbuf < 3 || L->nbuf > DEC_MAXBUF || L->pitch % 32 || L->pitch > FP || L->rows > (int)(FU / FP) || L->rows % 32 ||
        L->size < (uint32_t)(L->pitch * L->rows * 3 / 2) || (L->base | L->flat) % 16)
        return NULL;
    uint32_t mem = t->model ? t->model->vram_len : t->chip ? t->chip->vram_len : 0;
    uint64_t end = (uint64_t)L->base + (uint64_t)L->nbuf * L->size, flat_end = (uint64_t)L->flat + (uint64_t)DEC_FLAT_ROWS * (uint64_t)L->pitch;
    if (end > mem || flat_end > mem || (L->flat < end && flat_end > L->base) || (!t->model && !t->microcode)) return NULL;
    struct decoder *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    d->in.b = malloc(IN_CAP);
    if (!d->in.b) {
        free(d);
        return NULL;
    }
    d->L = *L;
    d->T = *t;
    const char *fe = getenv("ELBOW_MPEG2_FAULTS");
    d->fault_every = fe ? atol(fe) : 0;
    for (int b = 0; b < L->nbuf; b++) d->buf[b].shown = (int)(L->held >> b & 1);   /* the caller's until freed */
    d->fake_len = (size_t)(L->nbuf + 1) * FSTEP;       /* and one for skipped pictures */
    d->fake = mmap(NULL, d->fake_len, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
    d->m = d->fake != MAP_FAILED ? mpeg2_init() : NULL;
    if (!d->m) {
        if (d->fake != MAP_FAILED) munmap(d->fake, d->fake_len);
        free(d->in.b);
        free(d);
        return NULL;
    }
    d->info = mpeg2_info(d->m);
    catch_calls();
    for (int i = 0; i < 64; i++) d->zzi[mpeg2_scan_norm[i]] = (uint8_t)i;
    d->at63 = mpeg2_scan_norm[63];
    d->need_key = 1;
    d->last_pts = DEC_NO_PTS;
    d->in.pts = DEC_NO_PTS;
    return d;
}

void dec_delete(struct decoder *d)
{
    if (!d) return;
    mpeg2_close(d->m);
    munmap(d->fake, d->fake_len);
    free(d->in.b);
    free(d);
}
