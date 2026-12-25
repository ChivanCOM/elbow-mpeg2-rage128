/* elbow-mpeg2-rage128: the decoder for a player, over a socket (serve.h).
 *
 * One loop. The decoder runs while it can (pictures out, the data it has used); between its calls
 * the player's messages that have come are read without waiting. When the decoder can do nothing
 * more until the player answers (it has used all its data, every buffer is held, it has stopped
 * after a fault, or the stream has ended), the loop waits for the next message. The decoder's
 * turns on the chip lie within its calls (decoder.c), so no turn is open while the loop waits,
 * and a player that has gone away is noticed with the chip idle.
 *
 * Data: the decoder asks for one demuxer packet at a time (WANT, or FLUSHED after a jump), once
 * it has used everything it was given and the last packet given is complete (its piece with
 * ELBOW_R128DEC_LAST has come), so at most one packet is on its way. */
#include "serve.h"
#include "decoder.h"
#include "elbow/rage128_decoder.h"
#include "elbow/rage128_share.h"
#include "guard.h"
#include "model.h"
#include "rage128.h"
#include "share.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

struct server {
    int fd;
    int model_fd;
    const uint8_t *microcode;
    struct decoder *dec;
    struct r128 chip;
    int have_chip;
    struct share *share;
    struct model model;
    uint8_t *model_mem;
    size_t model_len;

    uint32_t serial;                          /* the last FLUSH's (START's: 0) */
    int asked;                                /* a WANT or FLUSHED not answered yet: a packet is on its way */
    int complete;                             /* the last packet's last piece has come */
    int waiting;                              /* the decoder can do nothing until a message comes */
    int stopped;                              /* FAULT or UNSUPPORTED sent: nothing until a FLUSH */
    int ending;                               /* END has come */
    int gone;                                 /* the socket failed */
    union {
        struct elbow_r128dec_msg m;
        uint8_t b[sizeof(struct elbow_r128dec_msg) + ELBOW_R128DEC_DATA_MAX];
    } in;
};

/* A message to the player, with text after it (NULL none) */
static void say(struct server *s, uint32_t type, const uint32_t *v, int nv, int64_t pts, const char *text)
{
    union {
        struct elbow_r128dec_msg m;
        uint8_t b[sizeof(struct elbow_r128dec_msg) + 256];
    } out;
    memset(&out.m, 0, sizeof out.m);
    out.m.type = type;
    out.m.serial = s->serial;
    out.m.pts = pts;
    for (int i = 0; i < nv && i < 8; i++) out.m.v[i] = v[i];
    size_t n = sizeof out.m, tn = text ? strlen(text) : 0;
    if (tn > sizeof out.b - n) tn = sizeof out.b - n;
    memcpy(out.b + n, text ? text : "", tn);
    while (send(s->fd, out.b, n + tn, MSG_NOSIGNAL) < 0)
        if (errno != EINTR) {
            s->gone = 1;
            return;
        }
}

/* START: the chip (or the model) opened and the decoder made for the layout. 0, after FAILED, when
 * it cannot be */
static int start(struct server *s, const struct elbow_r128dec_msg *m)
{
    struct dec_layout L = { m->v[0], m->v[1], (int)m->v[2], (int)m->v[3], (int)m->v[4], m->v[5], m->v[6] };
    struct dec_target t = { NULL, NULL, NULL, s->microcode };
    const char *why = NULL;
    char text[200];
    if (s->model_fd >= 0) {
        struct stat st;
        void *p = fstat(s->model_fd, &st) || st.st_size <= 0 ? MAP_FAILED
                                                             : mmap(NULL, (size_t)st.st_size, PROT_READ | PROT_WRITE, MAP_SHARED, s->model_fd, 0);
        if (p == MAP_FAILED) why = "the model's memory cannot be mapped";
        else {
            s->model_mem = p;
            s->model_len = (size_t)st.st_size;
            model_init(&s->model, s->model_mem, (uint32_t)s->model_len);
            t.model = &s->model;
        }
    } else {
        int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
        if (fd < 0) {
            snprintf(text, sizeof text, "/dev/fb0: %s", strerror(errno));
            why = text;
        } else if (!r128_open(&s->chip, fd)) {
            snprintf(text, sizeof text, "%s", s->chip.error);
            why = text;
        } else {
            s->have_chip = 1;
            guard_chip(&s->chip);
            s->share = share_open(&why);
            guard_share(s->share);
            t.chip = &s->chip;
            t.share = s->share;
        }
        if (fd >= 0) close(fd);                /* the mappings stay */
    }
    if (!why) {
        s->dec = dec_new(&L, &t);
        if (!s->dec) why = "the buffers do not fit video memory or are not laid out as the decoder needs";
    }
    if (why) {
        say(s, ELBOW_R128DEC_FAILED, NULL, 0, ELBOW_R128DEC_NO_PTS, why);
        return 0;
    }
    say(s, ELBOW_R128DEC_READY, NULL, 0, ELBOW_R128DEC_NO_PTS, NULL);
    s->complete = 1;
    return 1;
}

/* A message from the player, n bytes. 0 when the conversation ends (START refused) */
static int heard(struct server *s, size_t n)
{
    const struct elbow_r128dec_msg *m = &s->in.m;
    if (n < sizeof *m) return 1;
    s->waiting = 0;
    if (!s->dec) return m->type == ELBOW_R128DEC_START ? start(s, m) : 1;
    switch (m->type) {
    case ELBOW_R128DEC_DATA:
        dec_data(s->dec, s->in.b + sizeof *m, n - sizeof *m, m->pts == ELBOW_R128DEC_NO_PTS ? DEC_NO_PTS : m->pts);
        s->complete = (m->v[0] & ELBOW_R128DEC_LAST) != 0;
        if (s->complete) s->asked = 0;
        break;
    case ELBOW_R128DEC_FREE:
        dec_free_buffer(s->dec, (int)m->v[0]);
        break;
    case ELBOW_R128DEC_SKIP_B:
        dec_skip_b(s->dec, m->v[0] != 0);
        break;
    case ELBOW_R128DEC_FLUSH:
        dec_flush(s->dec, m->v[0]);
        s->serial = m->serial;
        s->stopped = s->ending = 0;
        s->complete = 1;
        s->asked = 1;
        say(s, ELBOW_R128DEC_FLUSHED, NULL, 0, ELBOW_R128DEC_NO_PTS, NULL);
        break;
    case ELBOW_R128DEC_END:
        dec_end(s->dec);
        s->ending = 1;
        break;
    }
    return 1;
}

/* The decoder once: what it gives goes to the player */
static void decode(struct server *s)
{
    struct dec_picture pic;
    enum dec_event e = dec_run(s->dec, &pic);
    switch (e) {
    case DEC_NEED_DATA:
        s->waiting = 1;
        if (!s->asked && s->complete && !s->ending) {
            say(s, ELBOW_R128DEC_WANT, NULL, 0, ELBOW_R128DEC_NO_PTS, NULL);
            s->asked = 1;
        }
        break;
    case DEC_NEED_BUFFER:
        s->waiting = 1;
        break;
    case DEC_SEQUENCE: {
        const struct dec_sequence *q = dec_sequence_info(s->dec);
        uint32_t v[8] = { (uint32_t)q->picture_width, (uint32_t)q->picture_height, (uint32_t)q->width, (uint32_t)q->height,
                          (uint32_t)q->pixel_width, (uint32_t)q->pixel_height, q->frame_period, q->mpeg1 ? 1u : 2u };
        say(s, ELBOW_R128DEC_SEQUENCE, v, 8, ELBOW_R128DEC_NO_PTS, NULL);
        break;
    }
    case DEC_PICTURE: {
        uint32_t f = (pic.flags & DEC_TOP_FIRST ? ELBOW_R128DEC_TOP_FIRST : 0) | (pic.flags & DEC_PROGRESSIVE ? ELBOW_R128DEC_PROGRESSIVE : 0) |
                     (pic.flags & DEC_KEY ? ELBOW_R128DEC_KEY : 0) | (pic.flags & DEC_PTS_GUESSED ? ELBOW_R128DEC_PTS_GUESSED : 0) |
                     (pic.flags & DEC_INCOMPLETE ? ELBOW_R128DEC_INCOMPLETE : 0);
        uint32_t v[3] = { (uint32_t)pic.buf, f, (uint32_t)pic.fields };
        say(s, ELBOW_R128DEC_PICTURE, v, 3, pic.pts, NULL);
        break;
    }
    case DEC_UNSUPPORTED:
    case DEC_FAULT:
        say(s, e == DEC_FAULT ? ELBOW_R128DEC_FAULT : ELBOW_R128DEC_UNSUPPORTED, NULL, 0, ELBOW_R128DEC_NO_PTS, dec_error(s->dec));
        s->stopped = 1;
        s->waiting = 1;
        break;
    case DEC_ENDED:
        say(s, ELBOW_R128DEC_ENDED, NULL, 0, ELBOW_R128DEC_NO_PTS, NULL);
        s->waiting = 1;
        break;
    }
}

int serve_run(int fd, int model_fd, const uint8_t *microcode)
{
    static struct server S;
    struct server *s = &S;
    s->fd = fd;
    s->model_fd = model_fd;
    s->microcode = microcode;
    signal(SIGPIPE, SIG_IGN);
    int result = 0;
    while (!s->gone) {
        /* what has come, without waiting; then wait when the decoder cannot go on */
        int wait = !s->dec || s->waiting || s->stopped;
        ssize_t n = recv(fd, s->in.b, sizeof s->in.b, wait ? 0 : MSG_DONTWAIT);
        if (n > 0) {
            if (!heard(s, (size_t)n)) break;
            continue;
        }
        if (n == 0) break;                     /* the player has closed its end */
        if (errno == EINTR) continue;
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            result = 1;
            break;
        }
        decode(s);
    }
    if (s->gone) result = 1;
    if (s->dec) dec_delete(s->dec);
    if (s->have_chip) r128_close(&s->chip);
    share_close(s->share);
    if (s->model_mem) munmap(s->model_mem, s->model_len);
    return result;
}
