/* elbow-mpeg2-rage128: the video of an MPEG program stream (a .mpg or a DVD's .VOB) or of a file of
 * video alone (.m2v), for the test modes (stream.c). */
#ifndef ELBOW_MPEG2_STREAM_H
#define ELBOW_MPEG2_STREAM_H

#include <stddef.h>
#include <stdint.h>

struct stream;

/* NULL when the file cannot be read (errno set) */
struct stream *stream_open(const char *path);
void stream_close(struct stream *s);
/* The next piece of video and its PTS (90 kHz, DEC_NO_PTS none), valid until the next call. 0 at
 * the end of the file */
int stream_next(struct stream *s, const uint8_t **p, size_t *n, int64_t *pts);

#endif
