/* Copied unchanged from ElbowOS (lib/elbow/platform/rage128_decoder.h, MIT licence): ElbowOS's
 * player and this program speak this protocol. Change it there first. */
/* Elbow toolkit: the protocol between a player and elbow-mpeg2-rage128, the program that decodes
 * MPEG-1 and MPEG-2 video with the iMac G3's Rage 128 (its MPEG unit makes the pictures straight
 * into buffers in video memory, where the overlay shows them as they are). The program is a
 * separate project under the GPL and carries a copy of this file; it shares the chip with the
 * manager through rage128_share.h.
 *
 * The player starts it with one end of socketpair(AF_UNIX, SOCK_SEQPACKET) as file descriptor FD:
 *     elbow-mpeg2-rage128 --serve FD
 * Every message is one packet: struct elbow_r128dec_msg, and after it, for ELBOW_R128DEC_DATA, the
 * stream data, and for ELBOW_R128DEC_FAILED, ELBOW_R128DEC_FAULT and ELBOW_R128DEC_UNSUPPORTED, the
 * reason as text (no 0 at its end). The program ends when the player closes its end.
 *
 * The buffers are the manager's (the video opened with the decoder's layout): nbuf of them in video
 * memory from base on, size bytes apart. In each, a picture of rows rows: the Y plane, rows of pitch
 * bytes; from pitch * rows on, the U and V planes side by side, rows of pitch bytes again (U from a
 * row's start, V from pitch / 2), rows / 2 of them. flat: ELBOW_R128DEC_FLAT_ROWS rows of pitch
 * bytes that the decoder fills with 128 (it predicts the intra macroblocks of P and B pictures from
 * them), outside the buffers. pitch and rows are multiples of 32, at most 1024; base, size and flat
 * multiples of 16.
 *
 * The conversation:
 *   START (the player)        the layout, and the buffers the player already holds (a decoder
 *                             started again: pictures the processor made, up or waiting to go up):
 *                             the decoder leaves those until they are freed. It answers READY and
 *                             asks for data (WANT), or FAILED with the reason and ends
 *   WANT (the decoder)        it has used all the data it was given and can go on: the player sends
 *                             one demuxer packet of the video stream, as one or more DATA messages
 *                             (ELBOW_R128DEC_DATA_MAX bytes at most each; the PTS with the first,
 *                             ELBOW_R128DEC_LAST on the last), as soon as it has one. At most one
 *                             packet is ever on its way, so neither side's sending blocks.
 *   SEQUENCE (the decoder)    a sequence header: the size, the pixels' shape, the frame period
 *   PICTURE (the decoder)     a picture made, in the order the pictures are shown: buffer v[0] is
 *                             the player's until it sends FREE for it (it has been shown and
 *                             another is up, or it is not shown)
 *   FREE (the player)         a buffer back
 *   SKIP_B (the player)       v[0] 1: B pictures are not decoded (the player is behind); 0: they are
 *   FLUSH (the player)        a jump: the data and the pictures not yet given are dropped, and
 *                             decoding begins again at the next I picture. Its serial is one more
 *                             than the last one's (START's is 0): the decoder answers FLUSHED, and
 *                             every message of the decoder carries the serial in force when it was
 *                             sent, so the player tells the pictures from before the jump (it frees
 *                             them) from those after. FLUSHED also asks for data, as WANT. With it,
 *                             as with START, the buffers the player holds that the decoder did not
 *                             give it (pictures the processor made after a FAULT): the decoder
 *                             leaves those too until they are freed
 *   END (the player)          no more data: the last pictures come, then ENDED
 *   FAULT (the decoder)       the chip failed (it has been reset, the reason follows); the decoder
 *                             makes nothing more until a FLUSH, and holds no buffer but those it
 *                             gave the player. The player decodes on the processor meanwhile, into
 *                             the buffers it holds and the decoder's, and gives the decoder the
 *                             stream again from a key picture (FLUSH with the buffers it holds,
 *                             then that packet)
 *   UNSUPPORTED (the decoder) a stream the chip does not make (larger than the buffers, not 4:2:0):
 *                             as FAULT, but it will not change
 * Buffers stay the player's across a FLUSH, a FAULT and an END until it frees them. */
#ifndef ELBOW_PLATFORM_RAGE128_DECODER_H
#define ELBOW_PLATFORM_RAGE128_DECODER_H
#include <stdint.h>

#define ELBOW_R128DEC_PROGRAM "elbow-mpeg2-rage128"
#define ELBOW_R128DEC_FLAT_ROWS 40
#define ELBOW_R128DEC_MAXBUF 16
#define ELBOW_R128DEC_DATA_MAX 61440           /* stream bytes in one DATA message at most */
#define ELBOW_R128DEC_NO_PTS INT64_MIN

enum {
    /* the player's */
    ELBOW_R128DEC_START = 1,                   /* v[0] base, v[1] size, v[2] nbuf, v[3] pitch, v[4] rows, v[5] flat,
                                                  v[6] the buffers the player holds (bit b: buffer b) */
    ELBOW_R128DEC_DATA,                        /* pts: the PTS of the first picture that begins in it (90 kHz); v[0] ELBOW_R128DEC_LAST */
    ELBOW_R128DEC_FREE,                        /* v[0] the buffer */
    ELBOW_R128DEC_SKIP_B,                      /* v[0] 1 or 0 */
    ELBOW_R128DEC_FLUSH,                       /* serial: the new one; v[0] the buffers the player holds that the decoder did
                                                  not give it (bit b: buffer b) */
    ELBOW_R128DEC_END,
    /* the decoder's */
    ELBOW_R128DEC_READY = 64,
    ELBOW_R128DEC_FAILED,                      /* START refused: the reason follows; the decoder ends */
    ELBOW_R128DEC_WANT,
    ELBOW_R128DEC_FLUSHED,
    ELBOW_R128DEC_SEQUENCE,                    /* v[0], v[1] the picture's size shown; v[2], v[3] the coded size (whole
                                                  macroblocks); v[4], v[5] the pixels' aspect ratio (width, height);
                                                  v[6] the frame period (27 MHz ticks); v[7] 1 MPEG-1, 2 MPEG-2 */
    ELBOW_R128DEC_PICTURE,                     /* v[0] the buffer; pts (90 kHz); v[1] ELBOW_R128DEC_TOP_FIRST and the rest;
                                                  v[2] how long it is shown, in fields (2; 3 with repeat_first_field; 4 or 6 in a
                                                  progressive sequence) */
    ELBOW_R128DEC_FAULT,                       /* the reason follows */
    ELBOW_R128DEC_UNSUPPORTED,                 /* the reason follows */
    ELBOW_R128DEC_ENDED,
};

#define ELBOW_R128DEC_LAST 1u                  /* DATA: the demuxer packet's last piece */

#define ELBOW_R128DEC_TOP_FIRST 1u             /* PICTURE: the top field is shown first */
#define ELBOW_R128DEC_PROGRESSIVE 2u           /* a progressive frame */
#define ELBOW_R128DEC_KEY 4u                   /* an I picture */
#define ELBOW_R128DEC_PTS_GUESSED 8u           /* the stream gave it no PTS: the one before plus that picture's time */
#define ELBOW_R128DEC_INCOMPLETE 16u           /* macroblocks are missing (a damaged stream): there the buffer has what an
                                                  earlier picture left */

struct elbow_r128dec_msg {
    uint32_t type;                             /* ELBOW_R128DEC_* */
    uint32_t serial;                           /* FLUSH: the new count; the decoder's messages: the count in force */
    int64_t pts;                               /* DATA, PICTURE; ELBOW_R128DEC_NO_PTS none */
    uint32_t v[8];                             /* by type, above */
};

#endif
