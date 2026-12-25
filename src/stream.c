/* elbow-mpeg2-rage128: the video of an MPEG program stream (stream.h).
 *
 * A program stream is packs (start code 0xba: 14 bytes and stuffing in MPEG-2, 12 bytes in MPEG-1)
 * of packets (start code, stream id, 16-bit length). The first video stream (ids 0xe0 to 0xef) is
 * taken; its packets' headers give the PTS. A file that begins with a sequence header (0xb3) is
 * video alone and goes as it is, without PTS. */
#include "stream.h"
#include "decoder.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BUF (256 * 1024)                      /* at least two of the largest packet (6 + 65535 bytes) */

struct stream {
    FILE *f;
    uint8_t *b;
    size_t at, end;
    int eof, raw, video_id;
};

/* At least n bytes from at on, as far as the file has them */
static size_t have(struct stream *s, size_t n)
{
    if (s->end - s->at >= n || s->eof) return s->end - s->at;
    memmove(s->b, s->b + s->at, s->end - s->at);
    s->end -= s->at;
    s->at = 0;
    while (s->end < n && !s->eof) {
        size_t r = fread(s->b + s->end, 1, BUF - s->end, s->f);
        if (!r) s->eof = 1;
        s->end += r;
    }
    return s->end;
}

struct stream *stream_open(const char *path)
{
    struct stream *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->b = malloc(BUF);
    s->f = fopen(path, "rb");
    if (!s->b || !s->f) {
        stream_close(s);
        return NULL;
    }
    if (have(s, 4) >= 4 && !s->b[0] && !s->b[1] && s->b[2] == 1 && s->b[3] == 0xb3) s->raw = 1;
    return s;
}

void stream_close(struct stream *s)
{
    if (!s) return;
    if (s->f) fclose(s->f);
    free(s->b);
    free(s);
}

static int64_t pts_at(const uint8_t *p)
{
    return (int64_t)((p[0] >> 1) & 7) << 30 | (int64_t)p[1] << 22 | (int64_t)(p[2] >> 1) << 15 | (int64_t)p[3] << 7 | p[4] >> 1;
}

int stream_next(struct stream *s, const uint8_t **p, size_t *n, int64_t *pts)
{
    if (s->raw) {
        if (s->at == s->end && !have(s, BUF / 2)) return 0;
        *p = s->b + s->at;
        *n = s->end - s->at;
        *pts = DEC_NO_PTS;
        s->at = s->end;
        return 1;
    }
    for (;;) {
        if (have(s, 6) < 6) return 0;
        const uint8_t *b = s->b + s->at;
        if (b[0] || b[1] || b[2] != 1) { s->at++; continue; }   /* not a start code: look further */
        unsigned id = b[3];
        if (id == 0xba) {
            if (have(s, 14) < 14) return 0;
            b = s->b + s->at;
            s->at += (b[4] & 0xc0) == 0x40 ? 14u + (b[13] & 7) : 12u;
            continue;
        }
        if (id < 0xbb) { s->at += 4; continue; }               /* the end code, or video start codes outside packets */
        size_t len = (size_t)b[4] << 8 | b[5];
        if (have(s, 6 + len) < 6 + len) return 0;
        b = s->b + s->at;
        s->at += 6 + len;
        if (id < 0xe0 || id > 0xef || (s->video_id && id != (unsigned)s->video_id)) continue;
        s->video_id = (int)id;
        const uint8_t *q = b + 6, *e = q + len;
        *pts = DEC_NO_PTS;
        if (len >= 3 && (q[0] & 0xc0) == 0x80) {               /* an MPEG-2 packet header */
            if ((q[1] & 0x80) && q[2] >= 5 && len >= 8) *pts = pts_at(q + 3);
            q += 3 + q[2];
        } else {                                               /* MPEG-1: stuffing, the buffer size, the time stamps */
            while (q < e && *q == 0xff) q++;
            if (q < e && (*q & 0xc0) == 0x40) q += 2;
            if (q + 5 <= e && (*q & 0xe0) == 0x20) {
                *pts = pts_at(q);
                q += (*q & 0x10) ? 10 : 5;
            } else q++;
        }
        if (q >= e) continue;
        *p = q;
        *n = (size_t)(e - q);
        return 1;
    }
}
