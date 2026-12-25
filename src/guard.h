/* elbow-mpeg2-rage128: the machine kept safe around the program's use of the chip (guard.c).
 *
 * A launch of the MPEG unit that waits for data stalls the processor's bus for good as soon as
 * anything touches video memory, so the program must not end in the middle of a turn without
 * stopping the command processor: a signal that ends it (an interrupt, a termination, a crash)
 * resets the chip first when a turn is open (struct r128 busy), and leaves the lock's state IDLE
 * (guard_share), so that nobody waits for a reset that is done. The manager resets the chip for a
 * decoder that ended in a way no handler sees (SIGKILL): it finds the shared state BUSY with the
 * lock free.
 *
 * Without the manager the text console is shown, and the kernel draws it with the processor
 * straight into video memory (aty128fb's drawing is the generic one: writes for text, reads and
 * writes for scrolling), at any moment a kernel message comes, and a mode set resets the engine and
 * switches the command processor off. While the program uses the chip without the manager, the
 * console is therefore kept in graphics mode (KD_GRAPHICS: the kernel draws nothing), and put back
 * in text mode when the program ends, however it ends. With the manager running, the console is the
 * manager's and is not touched. */
#ifndef ELBOW_MPEG2_GUARD_H
#define ELBOW_MPEG2_GUARD_H

struct r128;
struct share;

/* The handlers for the signals that end the program, for chip c */
void guard_chip(struct r128 *c);
/* The manager's lock whose state the handlers leave IDLE after a reset (NULL: none) */
void guard_share(struct share *s);
/* The console in graphics mode until guard_console_back (or the program's end); nothing when it
 * already is in it or there are no virtual terminals. 0 when the console cannot be set */
int guard_console(void);
void guard_console_back(void);

#endif
