/* elbow-mpeg2-rage128: turns on the chip with ElbowOS's manager (elbow/rage128_share.h; share.c) */
#ifndef ELBOW_MPEG2_SHARE_H
#define ELBOW_MPEG2_SHARE_H

struct share;

/* The manager's lock file, mapped. NULL when there is none (no manager running) or it is not the
 * manager's; *why says which */
struct share *share_open(const char **why);
void share_close(struct share *s);
/* The decoder's turn: waits for the lock, then marks the state BUSY. 0 when no turn may be taken
 * (*why says why: the manager has ended, or the lock cannot be taken); 2 when a decoder ended
 * during its turn before (the caller resets the chip first); else 1 */
int share_take(struct share *s, const char **why);
/* The turn ends (the 2D state already written back): turns counted, state IDLE, the lock given back */
void share_give(struct share *s);
/* A turn ended by a signal with the chip already reset (guard.c): turns counted and state IDLE,
 * the lock left to go with the process. Only stores to the mapped page: safe in a signal handler */
void share_turn_reset(struct share *s);

/* The manager's side, for the tests that run without the manager (--check): the file made when
 * there is none and state IDLE (also after GONE: a manager ended before; *ended 1 after BUSY: a
 * decoder ended during its turn, and the caller resets the chip); the lock taken around reading
 * video memory while the decoder runs in another process; at the end state GONE, as the manager
 * leaves it. The file is never removed: a manager that starts meanwhile uses it too.
 * share_lock returns 0 when the decoder ended during a turn (state BUSY with the lock free) */
struct share *share_make(int *ended, const char **why);
int share_lock(struct share *s);
void share_unlock(struct share *s);
void share_end(struct share *s);

#endif
