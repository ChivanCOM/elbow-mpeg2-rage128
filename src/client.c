/* elbow-mpeg2-rage128: the player's side of the protocol, for the tests (client.h). */
#include "client.h"
#include "elbow/rage128_decoder.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#define SOCK_BUF (256 * 1024)                 /* each socket's buffer: a DATA message whole, and many small ones */

struct client {
    int fd;
    pid_t pid;
    uint32_t serial;                          /* the last FLUSH's */
    int credit;                               /* WANT or FLUSHED of the current serial not answered */
    int ending;                               /* client_end sent */
    struct dec_sequence seq;
    char error[200];
    union {
        struct elbow_r128dec_msg m;
        uint8_t b[sizeof(struct elbow_r128dec_msg) + 256];
    } in;
};

static int sendm(struct client *c, struct elbow_r128dec_msg *m, const uint8_t *data, size_t n)
{
    uint8_t buf[sizeof *m + ELBOW_R128DEC_DATA_MAX];
    memcpy(buf, m, sizeof *m);
    if (n) memcpy(buf + sizeof *m, data, n);
    while (send(c->fd, buf, sizeof *m + n, MSG_NOSIGNAL) < 0)
        if (errno != EINTR) return 0;
    return 1;
}

static void simple(struct client *c, uint32_t type, uint32_t v0)
{
    struct elbow_r128dec_msg m;
    memset(&m, 0, sizeof m);
    m.type = type;
    m.serial = c->serial;
    m.pts = ELBOW_R128DEC_NO_PTS;
    m.v[0] = v0;
    sendm(c, &m, NULL, 0);
}

/* The next message, waited for: its length, 0 when the socket has closed */
static size_t hear(struct client *c)
{
    for (;;) {
        ssize_t n = recv(c->fd, c->in.b, sizeof c->in.b - 1, 0);
        if (n >= (ssize_t)sizeof c->in.m) {
            c->in.b[n] = 0;
            return (size_t)n;
        }
        if (n == 0 || (n < 0 && errno != EINTR)) return 0;
    }
}

static void reason(struct client *c, size_t n, const char *what)
{
    snprintf(c->error, sizeof c->error, "%s%s", what, n > sizeof c->in.m ? (const char *)c->in.b + sizeof c->in.m : "");
}

struct client *client_new(const struct dec_layout *L, int model_fd, const char **why)
{
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sv)) { *why = "no socket"; return NULL; }
    int size = SOCK_BUF;
    setsockopt(sv[0], SOL_SOCKET, SO_SNDBUF, &size, sizeof size);
    setsockopt(sv[1], SOL_SOCKET, SO_SNDBUF, &size, sizeof size);
    pid_t pid = fork();
    if (pid == 0) {
        /* the decoder: its end as fd 3, the model's memory as fd 4 (both moved out of the way first:
         * either may be 3 or 4 already) */
        int sock = fcntl(sv[1], F_DUPFD_CLOEXEC, 10), mfd = model_fd >= 0 ? fcntl(model_fd, F_DUPFD_CLOEXEC, 10) : -1;
        if (sock < 0 || dup2(sock, 3) < 0 || (mfd >= 0 && dup2(mfd, 4) < 0)) _exit(127);
        char *argv[] = { "elbow-mpeg2-rage128", "--serve", "3", model_fd >= 0 ? "--model-memory" : NULL, "4", NULL };
        execv("/proc/self/exe", argv);
        _exit(127);
    }
    close(sv[1]);
    if (pid < 0) {
        close(sv[0]);
        *why = "no process for the decoder";
        return NULL;
    }
    struct client *c = calloc(1, sizeof *c);
    if (!c) {
        close(sv[0]);
        kill(pid, SIGTERM);
        waitpid(pid, NULL, 0);
        *why = "no memory";
        return NULL;
    }
    c->fd = sv[0];
    c->pid = pid;
    struct elbow_r128dec_msg m;
    memset(&m, 0, sizeof m);
    m.type = ELBOW_R128DEC_START;
    m.pts = ELBOW_R128DEC_NO_PTS;
    m.v[0] = L->base; m.v[1] = L->size; m.v[2] = (uint32_t)L->nbuf; m.v[3] = (uint32_t)L->pitch; m.v[4] = (uint32_t)L->rows; m.v[5] = L->flat;
    m.v[6] = L->held;
    size_t n = sendm(c, &m, NULL, 0) ? hear(c) : 0;
    if (n && c->in.m.type == ELBOW_R128DEC_READY) return c;
    if (n && c->in.m.type == ELBOW_R128DEC_FAILED) reason(c, n, "");
    else snprintf(c->error, sizeof c->error, "the decoder did not answer");
    static char saved[200];
    snprintf(saved, sizeof saved, "%s", c->error);
    *why = saved;
    client_delete(c);
    return NULL;
}

void client_delete(struct client *c)
{
    if (!c) return;
    close(c->fd);
    int st;
    while (waitpid(c->pid, &st, 0) < 0 && errno == EINTR) {}
    free(c);
}

void client_data(struct client *c, const uint8_t *p, size_t n, int64_t pts)
{
    while (!c->credit) {
        struct dec_picture pic;
        enum dec_event e = client_run(c, &pic);
        if (e == DEC_NEED_DATA) break;
        if (e == DEC_PICTURE) client_free_buffer(c, pic.buf);   /* not before the question (client.h): not shown */
        if (e == DEC_FAULT || e == DEC_UNSUPPORTED || e == DEC_ENDED) return;
    }
    c->credit--;
    struct elbow_r128dec_msg m;
    memset(&m, 0, sizeof m);
    m.type = ELBOW_R128DEC_DATA;
    m.serial = c->serial;
    m.pts = pts == DEC_NO_PTS ? ELBOW_R128DEC_NO_PTS : pts;
    do {
        size_t k = n > ELBOW_R128DEC_DATA_MAX ? ELBOW_R128DEC_DATA_MAX : n;
        m.v[0] = k == n ? ELBOW_R128DEC_LAST : 0;
        if (!sendm(c, &m, p, k)) return;
        m.pts = ELBOW_R128DEC_NO_PTS;
        p += k;
        n -= k;
    } while (n);
}

enum dec_event client_run(struct client *c, struct dec_picture *pic)
{
    if (c->credit && !c->ending) return DEC_NEED_DATA;
    for (;;) {
        size_t n = hear(c);
        if (!n) {
            snprintf(c->error, sizeof c->error, "the decoder has gone");
            return DEC_FAULT;
        }
        const struct elbow_r128dec_msg *m = &c->in.m;
        int current = m->serial == c->serial;
        switch (m->type) {
        case ELBOW_R128DEC_WANT:
        case ELBOW_R128DEC_FLUSHED:
            if (!current) break;
            c->credit++;
            if (!c->ending) return DEC_NEED_DATA;
            break;
        case ELBOW_R128DEC_SEQUENCE:
            c->seq.picture_width = (int)m->v[0];
            c->seq.picture_height = (int)m->v[1];
            c->seq.width = (int)m->v[2];
            c->seq.height = (int)m->v[3];
            c->seq.pixel_width = (int)m->v[4];
            c->seq.pixel_height = (int)m->v[5];
            c->seq.frame_period = m->v[6];
            c->seq.mpeg1 = m->v[7] == 1;
            if (current) return DEC_SEQUENCE;
            break;
        case ELBOW_R128DEC_PICTURE:
            if (!current) {
                client_free_buffer(c, (int)m->v[0]);   /* from before the jump: never shown */
                break;
            }
            pic->buf = (int)m->v[0];
            pic->pts = m->pts == ELBOW_R128DEC_NO_PTS ? DEC_NO_PTS : m->pts;
            pic->fields = (int)m->v[2];
            pic->flags = (m->v[1] & ELBOW_R128DEC_TOP_FIRST ? DEC_TOP_FIRST : 0) | (m->v[1] & ELBOW_R128DEC_PROGRESSIVE ? DEC_PROGRESSIVE : 0) |
                         (m->v[1] & ELBOW_R128DEC_KEY ? DEC_KEY : 0) | (m->v[1] & ELBOW_R128DEC_PTS_GUESSED ? DEC_PTS_GUESSED : 0) |
                         (m->v[1] & ELBOW_R128DEC_INCOMPLETE ? DEC_INCOMPLETE : 0);
            return DEC_PICTURE;
        case ELBOW_R128DEC_FAULT:
        case ELBOW_R128DEC_UNSUPPORTED:
            if (!current) break;
            reason(c, n, "");
            return m->type == ELBOW_R128DEC_FAULT ? DEC_FAULT : DEC_UNSUPPORTED;
        case ELBOW_R128DEC_ENDED:
            if (current) return DEC_ENDED;
            break;
        }
    }
}

void client_free_buffer(struct client *c, int buf) { simple(c, ELBOW_R128DEC_FREE, (uint32_t)buf); }

void client_flush(struct client *c, uint32_t held)
{
    c->serial++;
    c->credit = 0;
    c->ending = 0;
    simple(c, ELBOW_R128DEC_FLUSH, held);
}

void client_end(struct client *c)
{
    c->ending = 1;
    simple(c, ELBOW_R128DEC_END, 0);
}

const struct dec_sequence *client_sequence_info(const struct client *c) { return &c->seq; }
const char *client_error(const struct client *c) { return c->error; }
