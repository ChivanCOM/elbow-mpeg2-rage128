/* elbow-mpeg2-rage128: MPEG-1 and MPEG-2 video decoded with libmpeg2 on the processor and the Rage
 * 128's MPEG unit (decoder.c).
 *
 * libmpeg2 reads the stream: headers, variable-length codes, dequantisation, motion vectors. Its
 * motion compensation and IDCT calls are caught, and each macroblock becomes one command packet
 * for the chip, which predicts, transforms and writes the pixels in video memory. The pictures
 * are made in buffers in video memory that the caller hands over (struct dec_layout), where the
 * graphics chip's overlay can show them as they are. */
#ifndef ELBOW_MPEG2_DECODER_H
#define ELBOW_MPEG2_DECODER_H

#include <stddef.h>
#include <stdint.h>

struct r128;
struct model;
struct share;

#define DEC_MAXBUF 16
#define DEC_FLAT_ROWS 40                      /* rows of the flat area (struct dec_layout flat) */
#define DEC_NO_PTS INT64_MIN

/* The video memory the pictures are made in: nbuf buffers of size bytes from base on. In each, the
 * Y plane (rows of pitch bytes), then from pitch * rows on the U and V planes side by side, both
 * with rows of pitch bytes: U from the row's start, V from pitch / 2 (the MPEG unit uses one row
 * length for all three planes). flat: DEC_FLAT_ROWS rows of pitch bytes the decoder fills with 128,
 * the prediction of an intra macroblock in a P or B picture. held: the buffers the caller holds
 * from before (bit b: buffer b), which the decoder leaves until dec_free_buffer. pitch is a multiple of 32, at most 1024;
 * a picture fits when its coded width is at most pitch and its coded height at most rows (1024 at
 * most). libmpeg2's motion compensation and IDCT are caught only while dec_run runs, so another
 * libmpeg2 decoder in the same program (--check) decodes as usual. */
struct dec_layout {
    uint32_t base, size;
    int nbuf;
    int pitch, rows;
    uint32_t flat;
    uint32_t held;
};

/* What makes the pictures: the chip (with the lock shared with the manager, or NULL when nothing
 * else uses the chip), or the model on a copy of video memory */
struct dec_target {
    struct r128 *chip;
    struct share *share;
    struct model *model;
    const uint8_t *microcode;                 /* 2048 bytes (chip only) */
};

struct dec_sequence {
    int width, height;                        /* coded, multiples of 16 */
    int picture_width, picture_height;        /* shown */
    int pixel_width, pixel_height;            /* the pixels' aspect ratio */
    unsigned frame_period;                    /* 27 MHz ticks a frame */
    int mpeg1;
};

#define DEC_TOP_FIRST 1u                      /* the top field is shown first */
#define DEC_PROGRESSIVE 2u                    /* a progressive frame */
#define DEC_KEY 4u                            /* an I picture */
#define DEC_PTS_GUESSED 8u                    /* no PTS in the stream: the last one plus a picture's time */
#define DEC_INCOMPLETE 16u                    /* macroblocks are missing (the stream broke off or is damaged): there the
                                                 buffer has what an earlier picture left */

struct dec_picture {
    int buf;                                  /* the buffer it is in: held until dec_free_buffer */
    int64_t pts;                              /* 90 kHz */
    int fields;                               /* how long it is shown: 2 fields, 3 with repeat_first_field (or 4, 6) */
    uint32_t flags;                           /* DEC_* */
};

enum dec_event {
    DEC_NEED_DATA,                            /* all the data given has been used */
    DEC_NEED_BUFFER,                          /* no buffer free for the next picture: call again after dec_free_buffer */
    DEC_SEQUENCE,                             /* a sequence begins (dec_sequence_info); pictures fit the buffers */
    DEC_PICTURE,                              /* a picture to show, in display order */
    DEC_UNSUPPORTED,                          /* a stream the chip path cannot make (dec_error says why): nothing more until dec_flush */
    DEC_FAULT,                                /* the chip failed (dec_error); it has been reset. Nothing more until dec_flush */
    DEC_ENDED,                                /* after dec_end: every picture has come out */
};

struct decoder *dec_new(const struct dec_layout *L, const struct dec_target *t);
void dec_delete(struct decoder *d);

/* Stream data, copied (at any time but during dec_run: it is added after what libmpeg2 may still
 * be reading). pts (90 kHz, DEC_NO_PTS none) belongs to the first picture that starts in it.
 * Pictures are decoded once the start code after them has come */
void dec_data(struct decoder *d, const uint8_t *p, size_t n, int64_t pts);
/* Decodes until something happens (enum dec_event); *pic is filled for DEC_PICTURE */
enum dec_event dec_run(struct decoder *d, struct dec_picture *pic);
/* The caller shows buffer buf no more: once the decoder no longer predicts from it either, it is free */
void dec_free_buffer(struct decoder *d, int buf);
/* A jump: the data and the pictures not yet out are dropped, and decoding begins again at the
 * next I picture (B pictures that need the picture before it are dropped too). Buffers held by
 * the caller stay held, and so do those of held (bit b: buffer b), as dec_layout's: pictures the
 * caller made itself meanwhile. Also the way on after DEC_FAULT and DEC_UNSUPPORTED */
void dec_flush(struct decoder *d, uint32_t held);
/* No more data: the pictures still inside come out, then DEC_ENDED */
void dec_end(struct decoder *d);
/* 1: B pictures are not decoded (when the caller falls behind); 0: all of them again */
void dec_skip_b(struct decoder *d, int skip);

const struct dec_sequence *dec_sequence_info(const struct decoder *d);
const char *dec_error(const struct decoder *d);

/* Counts since dec_new, and the processor's time spent in each part (seconds) */
struct dec_stats {
    long pictures, macroblocks, words, turns, faults;
    long dropped;                             /* macroblocks left out (a damaged stream: DEC_INCOMPLETE) */
    const char *dropped_why;                  /* the first of them: why (NULL: none) */
    double decode;                            /* in libmpeg2, building and sending the commands (turns included) */
    double turn;                              /* with the chip held (waiting for the lock included) */
};
const struct dec_stats *dec_stats(struct decoder *d);

#endif
