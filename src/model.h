/* elbow-mpeg2-rage128: a model of the Rage 128's command processor and MPEG unit, as measured on
 * the iMac G3 (model.c). It runs the same command words as the chip on a copy of video memory in
 * ordinary memory, with libmpeg2's own IDCT, so the pictures it makes must be identical to
 * libmpeg2's: `make check` and `--model` check the decoder's commands with it, without the chip. */
#ifndef ELBOW_MPEG2_MODEL_H
#define ELBOW_MPEG2_MODEL_H

#include <stddef.h>
#include <stdint.h>

struct model {
    uint8_t *vram;                            /* the model's video memory */
    uint32_t vram_len;
    uint32_t reg[0x2000 / 4];                 /* the registers the commands have written */
    int state, left, op;                      /* packet parsing: 0 a header next, 1 type-0 data, 3 type-3 data */
    unsigned at;                              /* type-0: the next register's offset */
    uint32_t pay[1024];                       /* type-3: the packet's data so far */
    int npay;
    long errors;                              /* commands the chip could not run as they are (reported, then ignored) */
    char error[120];                          /* the first of them */
};

void model_init(struct model *m, uint8_t *vram, uint32_t vram_len);
void model_send(struct model *m, const uint32_t *w, size_t n);
/* A turn begins: the registers the manager and the console use get values of theirs, as the chip
 * may have them between two turns, so a turn that does not set what its macroblocks need fails */
void model_turn(struct model *m);

#endif
