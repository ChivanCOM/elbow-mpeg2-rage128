/* elbow-mpeg2-rage128: the test modes (check.h).
 *
 * --check decodes a stream twice: with the decoder (on the chip, or on the model) and with
 * libmpeg2 alone, and compares every picture shown. libmpeg2 alone skips the same pictures as the
 * decoder (those before the first I picture, and B pictures until two reference pictures have been
 * made, unless the GOP is closed), so the two give the same pictures in the same order. The model
 * computes as libmpeg2 does: its pictures must be identical. The chip's IDCT rounds a little
 * differently, and P and B pictures carry the differences on within a GOP: its pictures pass when
 * no pixel is more than TOLERANCE away and no picture's PSNR is below MIN_PSNR (a fault shows as
 * differences of tens or hundreds and a PSNR far below that).
 *
 * Video memory is read only after the decoder has given a picture, when its turn on the chip has
 * ended: the engine is idle and no launch waits for data. Without the manager, the text console is
 * kept from drawing meanwhile (guard.h).
 *
 * --protocol: the decoder is this program in serve mode, in a process of its own, and this one
 * plays ElbowOS's player (client.h); it then also plays the manager, and holds the lock while it
 * reads video memory. --jump: every so many pictures both decoders are flushed and part of the
 * stream is left out, as when the player jumps; the pictures either had not shown yet are
 * dropped. --held: buffers the player holds and never frees, given with START, or with --jump
 * with the first FLUSH (pictures the processor made after a fault): the decoder must make no
 * picture in them. --full: once a jump is due no picture is freed, and the jump is made when the
 * decoder waits for a buffer, as with a player that has pictures in hand (the player's side of the
 * protocol does not show that wait, so this is for the decoder in this process).
 *
 * --damage: bytes of the stream are changed, as on a scratched disc. libmpeg2 alone and the decoder
 * then need not skip the same pictures, so nothing is compared: the decoder must read all of the
 * stream without a fault. Built with -fsanitize=address,undefined the test also finds what it reads
 * or writes outside its memory. */
#define _GNU_SOURCE                           /* memfd_create */
#include "check.h"
#include "client.h"
#include "decoder.h"
#include "guard.h"
#include "model.h"
#include "rage128.h"
#include "share.h"
#include "stream.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "mpeg2.h"

#define TOLERANCE 16
#define MIN_PSNR 45.0
#define CURSOR_ROOM 0x10000u                  /* the end of video memory: the hardware cursor */
#define MAXQ 32
#define JUMP_PACKETS 40                       /* stream pieces left out at a jump */
#define DAMAGE_EVERY 16                       /* one stream piece in this many is damaged, on average */

struct pic {                                  /* a picture waiting for its counterpart */
    uint8_t *p[3];
    int buf;                                  /* the decoder's buffer, -1 for libmpeg2's copy */
    int64_t pts;
    int incomplete;                           /* the decoder's picture has macroblocks missing */
};

struct run {
    const struct check_options *o;
    struct decoder *dec;
    struct client *cl;                        /* --protocol: the decoder in a process of its own */
    struct share *lock;                       /* ... the lock, taken around reading video memory */
    struct dec_layout L;
    uint32_t held;                            /* the buffers the player holds for good now (--held) */
    int keep, waits;                          /* --full: pictures are not freed; the decoder waits for a buffer */
    uint32_t kept;                            /* ... the buffers of those pictures */
    uint32_t random;                          /* --damage: the state of the random numbers */
    struct r128 chip;
    int have_chip;
    struct model model;
    uint8_t *model_mem;
    int w, h;                                 /* coded size of the first sequence */

    mpeg2dec_t *ref;
    const mpeg2_info_t *ri;
    int ref_need_key, ref_refs, ref_closed;
    int ref_jumped;                           /* a jump, and no picture decoded since: what libmpeg2 still shows is from
                                                 before it (mpeg2_reset keeps its last reference picture, and shows it at a
                                                 sequence end code) */

    struct pic dq[MAXQ], rq[MAXQ];
    int ndq, nrq;

    long compared, identical, maxd, shown_bad, incomplete, with_pts, pts_differ, dumped;
    double psnr_min, psnr_sum;
};

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

/* The coded size in the stream's first sequence header (and extension: an interlaced sequence's
 * pictures are coded in rows of 32) */
static int probe(const char *path, int *w, int *h)
{
    struct stream *s = stream_open(path);
    if (!s) return 0;
    const uint8_t *p;
    size_t n;
    int64_t pts;
    uint8_t win[256];
    size_t got = 0;
    int found = 0;
    while (!found && stream_next(s, &p, &n, &pts)) {
        for (size_t i = 0; i < n; i++) {
            if (got) {
                if (got < sizeof win) win[got++] = p[i];
                if (got == sizeof win) { found = 1; break; }
                continue;
            }
            if (i + 3 < n && !p[i] && !p[i + 1] && p[i + 2] == 1 && p[i + 3] == 0xb3) {
                memcpy(win, p + i, 4);
                got = 4;
                i += 3;
            }
        }
    }
    if (got >= 8) found = 1;
    stream_close(s);
    if (!found) return 0;
    int width = win[4] << 4 | win[5] >> 4, height = (win[5] & 15) << 8 | win[6], progressive = 1;
    for (size_t i = 8; i + 6 < got; i++)                       /* the sequence extension: progressive_sequence */
        if (!win[i] && !win[i + 1] && win[i + 2] == 1 && win[i + 3] == 0xb5 && (win[i + 4] >> 4) == 1) {
            progressive = (win[i + 5] >> 3) & 1;
            break;
        }
    *w = (width + 15) & ~15;
    *h = progressive ? (height + 15) & ~15 : (height + 31) & ~31;
    return *w > 0 && *h > 0;
}

/* Whether a process called elbowd runs (one that has ended and not been waited for does not):
 * the manager, which draws with the chip */
static int manager_runs(void)
{
    DIR *d = opendir("/proc");
    if (!d) return 0;
    struct dirent *e;
    int found = 0;
    while (!found && (e = readdir(d))) {
        if (e->d_name[0] < '1' || e->d_name[0] > '9') continue;
        char path[300], line[256] = "";
        snprintf(path, sizeof path, "/proc/%s/stat", e->d_name);
        FILE *f = fopen(path, "r");
        if (!f) continue;
        const char *close;
        if (fgets(line, sizeof line, f) && !strncmp(strchr(line, '(') ? strchr(line, '(') : "", "(elbowd) ", 9) && (close = strstr(line, ") ")) &&
            close[2] != 'Z' && close[2] != 'X')
            found = 1;
        fclose(f);
    }
    closedir(d);
    return found;
}

/* ---- libmpeg2 alone ---- */

static void ref_parse(struct run *r)
{
    for (;;) {
        mpeg2_state_t s = mpeg2_parse(r->ref);
        switch (s) {
        case STATE_BUFFER:
            return;
        case STATE_GOP:
            r->ref_closed = r->ri->gop && (r->ri->gop->flags & GOP_FLAG_CLOSED_GOP);
            break;
        case STATE_PICTURE: {
            int type = (int)(r->ri->current_picture->flags & PIC_MASK_CODING_TYPE), skip = 0;
            if (r->ref_need_key) {
                if (type == PIC_FLAG_CODING_TYPE_I) { r->ref_need_key = 0; r->ref_refs = 0; }
                else skip = 1;
            }
            if (type == PIC_FLAG_CODING_TYPE_B && !skip && r->ref_refs < 2 && !r->ref_closed) skip = 1;
            mpeg2_skip(r->ref, skip);
            if (!skip) r->ref_jumped = 0;
            if (!skip && type != PIC_FLAG_CODING_TYPE_B) r->ref_refs++;
            break;
        }
        case STATE_SLICE:
        case STATE_END:
        case STATE_INVALID_END: {
            const mpeg2_picture_t *p = r->ri->display_picture;
            const mpeg2_fbuf_t *f = r->ri->display_fbuf;
            if (!f || !p || (p->flags & PIC_FLAG_SKIP) || r->ref_jumped) break;
            if (r->nrq == MAXQ) { printf("libmpeg2 is more than %d pictures ahead\n", MAXQ); exit(2); }
            const mpeg2_sequence_t *q = r->ri->sequence;
            struct pic *c = &r->rq[r->nrq++];
            c->buf = -1;
            c->pts = (p->flags & PIC_FLAG_TAGS) ? (int64_t)((uint64_t)p->tag2 << 32 | p->tag) : DEC_NO_PTS;
            for (int pl = 0; pl < 3; pl++) {
                size_t len = pl ? (size_t)q->chroma_width * q->chroma_height : (size_t)q->width * q->height;
                c->p[pl] = malloc(len);
                if (!c->p[pl]) { printf("no memory\n"); exit(2); }
                memcpy(c->p[pl], f->buf[pl], len);
            }
            break;
        }
        default:
            break;
        }
    }
}

/* ---- the decoder, in this process or through the protocol ---- */

static void d_data(struct run *r, const uint8_t *p, size_t n, int64_t pts)
{
    if (r->cl) client_data(r->cl, p, n, pts);
    else dec_data(r->dec, p, n, pts);
}
static enum dec_event d_run(struct run *r, struct dec_picture *pic) { return r->cl ? client_run(r->cl, pic) : dec_run(r->dec, pic); }
static void d_free(struct run *r, int b)
{
    if (r->cl) client_free_buffer(r->cl, b);
    else dec_free_buffer(r->dec, b);
}
static void d_flush(struct run *r, uint32_t held)
{
    if (r->cl) client_flush(r->cl, held);
    else dec_flush(r->dec, held);
}
static void d_end(struct run *r)
{
    if (r->cl) client_end(r->cl);
    else dec_end(r->dec);
}
static const struct dec_sequence *d_seq(const struct run *r) { return r->cl ? client_sequence_info(r->cl) : dec_sequence_info(r->dec); }
static const char *d_error(const struct run *r) { return r->cl ? client_error(r->cl) : dec_error(r->dec); }

/* ---- the decoder's pictures ---- */

static uint32_t plane_base(const struct run *r, int b, int pl)
{
    return r->L.base + (uint32_t)b * r->L.size + (pl ? (uint32_t)(r->L.pitch * r->L.rows) + (pl == 2 ? (uint32_t)r->L.pitch / 2 : 0) : 0);
}

/* A picture of the decoder, read out of video memory into a copy */
static void take(struct run *r, const struct dec_picture *dp)
{
    const struct dec_sequence *q = d_seq(r);
    if (r->ndq == MAXQ) { printf("the decoder is more than %d pictures ahead\n", MAXQ); exit(2); }
    if (r->lock && !share_lock(r->lock)) {
        /* the decoder ended during a turn: the chip reset, as the manager does */
        r128_recover(&r->chip);
        share_unlock(r->lock);
        printf("the decoder ended during a turn on the chip\n");
        exit(2);
    }
    if (r->held >> dp->buf & 1) {
        printf("a picture was made in buffer %d, which the player holds\n", dp->buf);
        exit(1);
    }
    struct pic *c = &r->dq[r->ndq++];
    c->buf = dp->buf;
    c->incomplete = (dp->flags & DEC_INCOMPLETE) != 0;
    c->pts = (dp->flags & DEC_PTS_GUESSED) ? DEC_NO_PTS : dp->pts;
    for (int pl = 0; pl < 3; pl++) {
        int w = pl ? q->width / 2 : q->width, h = pl ? q->height / 2 : q->height;
        c->p[pl] = malloc((size_t)w * (size_t)h);
        if (!c->p[pl]) { printf("no memory\n"); exit(2); }
        for (int y = 0; y < h; y++) {
            uint32_t at = plane_base(r, dp->buf, pl) + (uint32_t)(y * r->L.pitch);
            if (r->o->model) memcpy(c->p[pl] + (size_t)y * (size_t)w, r->model.vram + at, (size_t)w);
            else r128_read(&r->chip, at, c->p[pl] + (size_t)y * (size_t)w, (uint32_t)w);
        }
    }
    if (r->lock) share_unlock(r->lock);
    if (r->keep) r->kept |= 1u << dp->buf;
    else d_free(r, dp->buf);
}

/* Those pictures freed, but for the buffers the player holds for good */
static void free_kept(struct run *r)
{
    for (int b = 0; b < r->L.nbuf; b++)
        if ((r->kept & ~r->held) >> b & 1) d_free(r, b);
    r->kept = 0;
    r->keep = r->waits = 0;
}

/* A picture as a PGM: Y, then U and V side by side below it */
static void dump(const struct run *r, const struct pic *c, long n, const char *who)
{
    const struct dec_sequence *q = d_seq(r);
    char path[4096];
    snprintf(path, sizeof path, "%s/%04ld-%s.pgm", r->o->dump, n, who);
    FILE *f = fopen(path, "wb");
    if (!f) { printf("%s: %s\n", path, strerror(errno)); return; }
    int w = q->width, h = q->height;
    fprintf(f, "P5\n%d %d\n255\n", w, h + h / 2);
    fwrite(c->p[0], 1, (size_t)w * (size_t)h, f);
    for (int y = 0; y < h / 2; y++) {
        fwrite(c->p[1] + (size_t)y * (size_t)(w / 2), 1, (size_t)(w / 2), f);
        fwrite(c->p[2] + (size_t)y * (size_t)(w / 2), 1, (size_t)(w / 2), f);
    }
    fclose(f);
}

static void drop(struct pic *c)
{
    for (int pl = 0; pl < 3; pl++) free(c->p[pl]);
}

/* The pictures both have given, compared in order */
static void compare(struct run *r)
{
    const struct dec_sequence *q = d_seq(r);
    while (r->ndq && r->nrq) {
        struct pic *a = &r->dq[0], *b = &r->rq[0];
        if (a->incomplete) {
            /* where macroblocks are missing, each buffer has what its last picture left: not compared */
            r->incomplete++;
            drop(a);
            drop(b);
            memmove(r->dq, r->dq + 1, (size_t)--r->ndq * sizeof *r->dq);
            memmove(r->rq, r->rq + 1, (size_t)--r->nrq * sizeof *r->rq);
            continue;
        }
        long diff = 0, cnt = 0;
        int maxd = 0;
        double se = 0;
        for (int pl = 0; pl < 3; pl++) {
            size_t len = pl ? (size_t)(q->width / 2) * (size_t)(q->height / 2) : (size_t)q->width * (size_t)q->height;
            for (size_t i = 0; i < len; i++) {
                int d = a->p[pl][i] - b->p[pl][i];
                if (d) {
                    diff++;
                    se += (double)d * d;
                    if (abs(d) > maxd) maxd = abs(d);
                }
                cnt++;
            }
        }
        double psnr = se ? 10 * log10(255.0 * 255.0 * (double)cnt / se) : 99;
        if (!diff) r->identical++;
        if (maxd > r->maxd) r->maxd = maxd;
        if (psnr < r->psnr_min) r->psnr_min = psnr;
        r->psnr_sum += psnr;
        if (a->pts != DEC_NO_PTS) r->with_pts++;
        if (a->pts != b->pts && r->pts_differ++ < 5)
            printf("picture %ld: PTS %lld, libmpeg2's %lld\n", r->compared, (long long)a->pts, (long long)b->pts);
        if (diff && (r->o->verbose || (r->shown_bad < 10 && (r->o->model || maxd > TOLERANCE)))) {
            printf("picture %ld: %ld pixels differ, largest %d, PSNR %.1f dB\n", r->compared, diff, maxd, psnr);
            r->shown_bad++;
        }
        if (r->o->dump && (r->o->model ? diff : maxd > TOLERANCE) && r->dumped < 4) {
            dump(r, a, r->compared, "decoder");
            dump(r, b, r->compared, "libmpeg2");
            r->dumped++;
        }
        r->compared++;
        drop(a);
        drop(b);
        memmove(r->dq, r->dq + 1, (size_t)--r->ndq * sizeof *r->dq);
        memmove(r->rq, r->rq + 1, (size_t)--r->nrq * sizeof *r->rq);
    }
}

/* The decoder until it needs data. 0 when it stopped (a fault, or a stream it cannot make) */
static int run_decoder(struct run *r, long *pictures)
{
    for (;;) {
        struct dec_picture dp;
        enum dec_event e = d_run(r, &dp);
        switch (e) {
        case DEC_NEED_DATA:
        case DEC_ENDED:
            return 1;
        case DEC_NEED_BUFFER:
            if (r->keep) { r->waits = 1; return 1; }
            if (!r->ref || !r->ndq) { printf("no buffer free, and none held\n"); return 0; }
            ref_parse(r);
            compare(r);
            if (r->ndq) { printf("no buffer free: libmpeg2 gives no pictures\n"); return 0; }
            break;
        case DEC_SEQUENCE: {
            const struct dec_sequence *q = d_seq(r);
            printf("sequence %dx%d (coded %dx%d), %.3f pictures a second%s\n", q->picture_width, q->picture_height, q->width, q->height,
                   q->frame_period ? 27e6 / q->frame_period : 0.0, q->mpeg1 ? ", MPEG-1" : "");
            break;
        }
        case DEC_PICTURE:
            ++*pictures;
            if (!r->ref && !r->keep) d_free(r, dp.buf);
            else if (!r->ref) r->kept |= 1u << dp.buf;
            else take(r, &dp);
            break;
        case DEC_UNSUPPORTED:
            if (r->o->damage) {
                /* a damaged sequence header: the player goes on as after a jump */
                d_flush(r, r->held);
                return 1;
            }
            /* fall through */
        case DEC_FAULT:
            printf("%s: %s\n", e == DEC_FAULT ? "fault" : "unsupported", d_error(r));
            return 0;
        }
    }
}

/* --damage: up to four bytes of the piece changed, in one piece of DAMAGE_EVERY. The piece is the
 * stream's own copy */
static uint32_t random_next(struct run *r)
{
    r->random ^= r->random << 13;
    r->random ^= r->random >> 17;
    r->random ^= r->random << 5;
    return r->random;
}
static const uint8_t *damaged(struct run *r, const uint8_t *p, size_t n, uint8_t *copy, size_t cap)
{
    if (random_next(r) % DAMAGE_EVERY || !n || n > cap) return p;
    memcpy(copy, p, n);
    for (uint32_t k = random_next(r) % 4 + 1; k; k--) {
        size_t at = random_next(r) % n;
        copy[at] = (uint8_t)(random_next(r) >> 8);
    }
    return copy;
}

int check_run(const struct check_options *o)
{
    static struct run R;
    struct run *r = &R;
    r->o = o;
    r->psnr_min = 1e9;
    if (!probe(o->path, &r->w, &r->h)) { printf("%s: no MPEG video sequence found\n", o->path); return 2; }
    if (r->w > 1024 || r->h > 1024) { printf("%s: %dx%d pictures, larger than the chip path makes (1024x1024)\n", o->path, r->w, r->h); return 2; }

    /* the buffers: after the screen, as many as fit (up to 8) before the flat area and the cursor */
    uint32_t mem, base;
    struct share *share = NULL;
    int plays_manager = 0, model_fd = -1;
    size_t model_len = 0;
    if (o->model) {
        base = 0x200000;
        mem = base + 8u * (uint32_t)(((r->w + 31) & ~31) * r->h * 3 / 2 + 4096) + 0x10000 + CURSOR_ROOM;
        model_len = mem;
        if (o->protocol) {
            /* the model's memory shared with the decoder's process */
            model_fd = memfd_create("elbow-mpeg2-model", MFD_CLOEXEC);
            void *m = model_fd >= 0 && !ftruncate(model_fd, (off_t)mem) ? mmap(NULL, mem, PROT_READ | PROT_WRITE, MAP_SHARED, model_fd, 0) : MAP_FAILED;
            r->model_mem = m == MAP_FAILED ? NULL : m;
        } else r->model_mem = calloc(1, mem);
        if (!r->model_mem) { printf("no memory for the model\n"); return 2; }
        model_init(&r->model, r->model_mem, mem);
    } else {
        int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
        struct fb_var_screeninfo var;
        struct fb_fix_screeninfo fix;
        if (fd < 0 || ioctl(fd, FBIOGET_VSCREENINFO, &var) || ioctl(fd, FBIOGET_FSCREENINFO, &fix)) { printf("/dev/fb0: %s\n", strerror(errno)); return 2; }
        if (!r128_open(&r->chip, fd)) { printf("%s\n", r->chip.error); return 2; }
        r->have_chip = 1;
        guard_chip(&r->chip);
        const char *why;
        int manager = manager_runs();
        /* without the manager this program plays the manager's part: the lock file made or used,
         * state IDLE, and GONE at the end. In one process the decoder needs no lock (the check
         * reads video memory between its turns), so a lock file that cannot be had is no fault */
        int ended = 0;
        share = manager ? share_open(&why) : share_make(&ended, &why);
        if (!share && (manager || o->protocol)) { printf("%s%s\n", manager ? "the manager runs, and " : "", why); return 2; }
        if (ended) {
            printf("a decoder ended during its turn on the chip: the chip reset\n");
            r128_reset(&r->chip);
        }
        plays_manager = !manager && share;
        guard_share(share);
        if (!manager && !guard_console()) { printf("the text console cannot be kept from drawing into video memory: %s\n", strerror(errno)); return 2; }
        if (o->protocol) r->lock = share;
        mem = r->chip.vram_len;
        base = ((uint32_t)fix.line_length * var.yres_virtual + 0xfffffu) & ~0xfffffu;
    }
    r->L.pitch = (r->w + 31) & ~31;
    r->L.rows = (r->h + 31) & ~31;
    r->L.size = ((uint32_t)(r->L.pitch * r->L.rows * 3 / 2) + 4095) & ~4095u;
    r->L.base = base;
    r->L.nbuf = 8;
    while (r->L.nbuf > 3 && base + (uint32_t)r->L.nbuf * r->L.size + 0x10000 > mem - CURSOR_ROOM) r->L.nbuf--;
    r->L.flat = base + (uint32_t)r->L.nbuf * r->L.size;
    r->L.held = o->jump ? 0 : o->held & ((1u << r->L.nbuf) - 1);
    r->held = r->L.held;
    if (r->L.flat + 0x10000 > mem - CURSOR_ROOM) { printf("%dx%d pictures do not fit in video memory\n", r->w, r->h); return 2; }
    printf("%s: %dx%d coded, %d buffers of %u KB (rows of %d) at %u KB in %u KB of %s%s\n", o->path, r->w, r->h, r->L.nbuf, r->L.size / 1024,
           r->L.pitch, r->L.base / 1024, mem / 1024, o->model ? "the model's memory" : "video memory", o->protocol ? ", through the protocol" : "");

    if (o->protocol) {
        const char *why;
        r->cl = client_new(&r->L, model_fd, &why);
        if (!r->cl) { printf("the decoder cannot start: %s\n", why); return 2; }
    } else {
        struct dec_target target = { o->model ? NULL : &r->chip, share, o->model ? &r->model : NULL, o->microcode };
        r->dec = dec_new(&r->L, &target);
        if (!r->dec) { printf("the decoder cannot start\n"); return 2; }
    }
    r->random = o->damage;
    if (!o->speed && !o->damage) {
        r->ref = mpeg2_init();
        r->ri = mpeg2_info(r->ref);
        r->ref_need_key = 1;
    }

    struct stream *s = stream_open(o->path);
    if (!s) { printf("%s: %s\n", o->path, strerror(errno)); return 2; }
    const uint8_t *p;
    size_t n;
    int64_t pts;
    long pictures = 0, next_jump = o->jump, jumps = 0, left_at_jumps = 0;
    int ok = 1;
    double t0 = now();
    while (ok && (!o->pictures || pictures < o->pictures) && stream_next(s, &p, &n, &pts)) {
        static uint8_t copy[0x10000];
        if (o->damage) p = damaged(r, p, n, copy, sizeof copy);
        if (o->full && pictures >= next_jump) r->keep = 1;
        d_data(r, p, n, pts);
        if (r->ref) {
            if (pts != DEC_NO_PTS) mpeg2_tag_picture(r->ref, (uint32_t)pts, (uint32_t)((uint64_t)pts >> 32));
            mpeg2_buffer(r->ref, (uint8_t *)p, (uint8_t *)p + n);
        }
        ok = run_decoder(r, &pictures);
        if (r->ref) {
            ref_parse(r);
            compare(r);
        }
        if (ok && o->jump && pictures >= next_jump && (!o->full || r->waits)) {
            /* the pictures either had not shown yet are dropped, both decoders flushed, part of the stream left out */
            next_jump = pictures + o->jump;
            jumps++;
            left_at_jumps += r->ndq + r->nrq;
            for (int i = 0; i < r->ndq; i++) drop(&r->dq[i]);
            for (int i = 0; i < r->nrq; i++) drop(&r->rq[i]);
            r->ndq = r->nrq = 0;
            r->held = o->held & ((1u << r->L.nbuf) - 1);
            d_flush(r, r->held);
            free_kept(r);
            if (r->ref) {
                mpeg2_reset(r->ref, 0);
                r->ref_jumped = 1;
                r->ref_need_key = 1;
                r->ref_refs = r->ref_closed = 0;
            }
            for (int k = 0; k < JUMP_PACKETS && stream_next(s, &p, &n, &pts); k++) {}
        }
    }
    if (ok && (!o->pictures || pictures < o->pictures)) {
        static uint8_t end_code[4] = { 0, 0, 1, 0xb7 };
        free_kept(r);
        d_end(r);
        ok = run_decoder(r, &pictures);
        if (r->ref) {
            mpeg2_buffer(r->ref, end_code, end_code + 4);
            ref_parse(r);
            compare(r);
        }
    }
    double t = now() - t0;
    stream_close(s);

    printf("%ld pictures in %.2f s (%.2f ms a picture)", pictures, t, pictures ? 1e3 * t / (double)pictures : 0.0);
    const struct dec_stats *st = r->dec ? dec_stats(r->dec) : NULL;
    if (st && st->pictures)
        printf("; a picture: %.0f words, decoding %.2f ms, of which with the chip held %.2f ms; %ld turns", (double)st->words / (double)st->pictures,
               1e3 * st->decode / (double)st->pictures, 1e3 * st->turn / (double)st->pictures, st->turns);
    printf("\n");
    if (st && st->dropped) printf("macroblocks left out: %ld, the first because of %s\n", st->dropped, st->dropped_why);
    if (jumps) printf("jumps: %ld, pictures dropped at them: %ld\n", jumps, left_at_jumps);
    int result = ok ? 0 : 1;
    if (o->damage) {
        if (!pictures) result = 1;
        printf("%s\n", result ? "FAILED" : "passed");
    }
    if (r->ref) {
        if (r->ndq || r->nrq) {
            printf("pictures left over: the decoder %d, libmpeg2 %d (PTS:", r->ndq, r->nrq);
            for (int i = 0; i < r->ndq; i++) printf(" %lld", (long long)r->dq[i].pts);
            printf(" /");
            for (int i = 0; i < r->nrq; i++) printf(" %lld", (long long)r->rq[i].pts);
            printf(")\n");
            result = 1;
        }
        if (r->compared) printf("PTS: %ld of the pictures have one, %ld differ from libmpeg2's\n", r->with_pts, r->pts_differ);
        if (r->pts_differ) result = 1;
        if (r->compared)
            printf("compared %ld: %ld identical, PSNR lowest %.1f dB, mean %.1f dB, largest difference %ld%s\n", r->compared, r->identical, r->psnr_min,
                   r->psnr_sum / (double)r->compared, r->maxd, r->incomplete ? "; not compared: pictures with macroblocks missing" : "");
        else result = 1;
        if (o->model ? r->identical != r->compared : (r->maxd > TOLERANCE || r->psnr_min < MIN_PSNR)) result = 1;
        printf("%s\n", result ? "FAILED" : "passed");
        mpeg2_close(r->ref);
    }
    if (r->dec) dec_delete(r->dec);
    client_delete(r->cl);                      /* the decoder's process has ended when it returns */
    if (r->have_chip) r128_close(&r->chip);
    guard_console_back();
    if (plays_manager) share_end(share);
    share_close(share);
    if (model_fd >= 0) {
        munmap(r->model_mem, model_len);
        close(model_fd);
    } else free(r->model_mem);
    return result;
}
