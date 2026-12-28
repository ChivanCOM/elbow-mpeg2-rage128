/* elbow-mpeg2-rage128: the test modes (check.c) */
#ifndef ELBOW_MPEG2_CHECK_H
#define ELBOW_MPEG2_CHECK_H

#include <stdint.h>

struct check_options {
    const char *path;                         /* a program stream or a file of video alone */
    int model;                                /* the model in place of the chip */
    int speed;                                /* only the decoder, timed: no comparison with libmpeg2 */
    long pictures;                            /* at most this many (0: all) */
    int verbose;                              /* every picture that differs */
    const char *dump;                         /* a folder: the first pictures that differ written to it (PGM) */
    const uint8_t *microcode;                 /* 2048 bytes, for the chip */
    int protocol;                             /* through this program in serve mode, as ElbowOS's player decodes (client.h) */
    long jump;                                /* every this many pictures, a jump: both decoders flushed and some of the
                                                 stream left out (0: none) */
    uint32_t held;                            /* buffers the player holds and never frees (bit b: buffer b): from the start
                                                 (START), or with jump from the first jump on (FLUSH) */
    int full;                                 /* with jump, in this process only: from then on no picture is freed, and the jump
                                                 is made while the decoder waits for a buffer */
    uint32_t damage;                          /* bytes of the stream changed, at places this number decides (0: none). No
                                                 comparison: the decoder must go on to the end without a fault */
};

/* 0: every picture as libmpeg2's (the model: identical; the chip: within its IDCT's rounding);
 * 1: not (or a fault); 2: the test could not run. What it found goes to standard output */
int check_run(const struct check_options *o);

#endif
