/* elbow-mpeg2-rage128: the decoder for a player, over a socket (serve.c; the protocol:
 * elbow/rage128_decoder.h). */
#ifndef ELBOW_MPEG2_SERVE_H
#define ELBOW_MPEG2_SERVE_H

#include <stdint.h>

/* Serves the player at the other end of socket fd until it closes it: 0, or 1 when the socket
 * failed. model_fd >= 0: the pictures are made by the model, in the shared memory model_fd (its
 * whole length is the model's video memory), instead of the chip (tests) */
int serve_run(int fd, int model_fd, const uint8_t *microcode);

#endif
