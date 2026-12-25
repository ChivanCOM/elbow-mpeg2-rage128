/* elbow-mpeg2-rage128: the player's side of the protocol (elbow/rage128_decoder.h), for the tests
 * (client.c): --check --protocol decodes through a copy of this program started in serve mode, as
 * ElbowOS's player does, and compares its pictures as with the decoder in the same process. The
 * calls mirror decoder.h's. */
#ifndef ELBOW_MPEG2_CLIENT_H
#define ELBOW_MPEG2_CLIENT_H

#include "decoder.h"

struct client;

/* This program started in serve mode for layout L, on the chip, or on the model in the shared
 * memory model_fd (>= 0). NULL when it cannot start or refused the layout (*why) */
struct client *client_new(const struct dec_layout *L, int model_fd, const char **why);
/* The socket closed and the decoder waited for */
void client_delete(struct client *c);

/* One demuxer packet, once the decoder asks for one: after client_run has returned DEC_NEED_DATA,
 * or first, or after client_flush (then it waits for the decoder's question; no picture can come
 * before it) */
void client_data(struct client *c, const uint8_t *p, size_t n, int64_t pts);
/* The decoder's next message, waited for: DEC_NEED_DATA (it asks for data), DEC_SEQUENCE,
 * DEC_PICTURE, DEC_FAULT, DEC_UNSUPPORTED (client_error), DEC_ENDED. Never DEC_NEED_BUFFER: the
 * decoder waits for a buffer without a word, so the caller frees each picture once it has read it */
enum dec_event client_run(struct client *c, struct dec_picture *pic);
void client_free_buffer(struct client *c, int buf);
/* A jump; held: the buffers the caller holds that the decoder did not give it (FLUSH v[0]) */
void client_flush(struct client *c, uint32_t held);
void client_end(struct client *c);
const struct dec_sequence *client_sequence_info(const struct client *c);
const char *client_error(const struct client *c);

#endif
