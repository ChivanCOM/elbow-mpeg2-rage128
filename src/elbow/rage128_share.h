/* Copied unchanged from ElbowOS (lib/elbow/platform/rage128_share.h, MIT licence): the manager
 * defines this protocol. Change it there first. */
/* Elbow toolkit: the iMac G3's Rage 128 shared between the manager and a hardware video decoder
 * (elbow-mpeg2-rage128, a separate program under the GPL that drives the chip's command processor
 * and MPEG unit; it carries a copy of this file).
 *
 * While the decoder uses the chip, nothing else may touch the chip's video memory or its 2D
 * engine, and no mode may be set (the kernel resets the engine when it sets one). The MPEG unit
 * holds a launch until the decoder has sent the data the launch waits for, and a processor access
 * to video memory meanwhile stalls the bus for good: the whole machine stops. So the two take
 * turns on a lock, flock() on the file ELBOW_R128_SHARE, and keep a page of state in it (struct
 * elbow_r128_share, the file's first bytes, mapped by both).
 *
 * The decoder's turn: the lock taken (LOCK_EX); with state GONE the lock is given back at once and
 * the decoder stops using the chip; with state BUSY (another decoder ended during its turn) the
 * command processor is stopped and the engine reset first. Then state BUSY and its pid; the chip
 * used; the 2D engine's state written back as the manager draws with it (DST_PITCH and DST_OFFSET
 * whole from DEFAULT_PITCH and DEFAULT_OFFSET, SCALE_3D_CNTL 0, DP_DATATYPE, DP_CNTL and
 * DP_WRITE_MASK as found); turns counted up; state IDLE; the lock given back. A turn lasts one
 * picture or one field: a few milliseconds, at a real-time priority so that it is not held up.
 *
 * The manager holds the lock while it uses video memory or the engine: from its first access for
 * a frame until the frame is on the screen, during a bus-master copy, and for as long as another
 * console has the screen (the console draws into video memory, and a console switch sets a mode).
 * It waits for the lock, and gives it back with the engine idle. Finding state BUSY (the decoder
 * ended during a turn), it stops the command processor and resets the engine before anything
 * else. When turns has changed since its last look, it sets its engine state up again. A decoder
 * that keeps the lock for more than ELBOW_R128_TURN_MAX seconds has hung: the manager ends it
 * (SIGTERM, a second later SIGKILL) and takes the chip back.
 *
 * The manager makes the file when it finds a Rage 128, or uses the one that is there (a decoder
 * may hold the lock on it); it never replaces or removes it, so that every program locks the same
 * file. At its end it leaves state GONE: the console has the screen again, and no decoder takes a
 * turn until a manager runs. */
#ifndef ELBOW_PLATFORM_RAGE128_SHARE_H
#define ELBOW_PLATFORM_RAGE128_SHARE_H
#include <stdint.h>

#define ELBOW_R128_SHARE "/run/elbow/rage128"
#define ELBOW_R128_MAGIC 0x52313238u   /* "R128" */
#define ELBOW_R128_IDLE 0u             /* the chip as the manager left it: the 2D engine set up, no command processor */
#define ELBOW_R128_BUSY 1u             /* a decoder's turn (with the lock free: it ended during the turn) */
#define ELBOW_R128_GONE 2u             /* no manager: the console has the screen, no turns */
#define ELBOW_R128_TURN_MAX 2          /* seconds a turn may keep the lock at most */

struct elbow_r128_share {
    uint32_t magic;                    /* ELBOW_R128_MAGIC, written by the manager */
    uint32_t state;                    /* ELBOW_R128_IDLE, BUSY or GONE; read and written with the lock held */
    uint32_t pid;                      /* the decoder whose turn it is or was */
    uint32_t turns;                    /* decoder turns so far */
};

#endif
