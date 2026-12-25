/* elbow-mpeg2-rage128: the machine kept safe around the program's use of the chip (guard.h). */
#include "guard.h"
#include "rage128.h"
#include "share.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/kd.h>
#include <signal.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

static struct r128 *chip;
static struct share *share;
static volatile sig_atomic_t console_fd = -1;  /* the console put in graphics mode, -1 none */

static void ended(int sig)
{
    if (chip && chip->busy) {
        r128_recover(chip);
        if (share) share_turn_reset(share);
    }
    if (console_fd >= 0) {
        ioctl(console_fd, KDSETMODE, KD_TEXT);
        console_fd = -1;
    }
    /* the signal's own action, once this handler returns (the signal is blocked until then; a
     * fault happens again at the same instruction) */
    signal(sig, SIG_DFL);
    raise(sig);
}

void guard_chip(struct r128 *c)
{
    static const int sigs[] = { SIGHUP, SIGINT, SIGQUIT, SIGILL, SIGTRAP, SIGABRT, SIGBUS, SIGFPE,
                                SIGSEGV, SIGPIPE, SIGTERM, SIGXCPU, SIGXFSZ, SIGSYS };
    chip = c;
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = ended;
    sigfillset(&sa.sa_mask);
    for (size_t i = 0; i < sizeof sigs / sizeof sigs[0]; i++) sigaction(sigs[i], &sa, NULL);
}

void guard_share(struct share *s) { share = s; }

int guard_console(void)
{
    if (console_fd >= 0) return 1;
    int fd = open("/dev/tty0", O_RDWR | O_CLOEXEC);
    if (fd < 0) return errno == ENOENT || errno == ENXIO;    /* no virtual terminals: no console drawing */
    int mode;
    if (ioctl(fd, KDGETMODE, &mode)) {
        close(fd);
        return 0;
    }
    if (mode != KD_TEXT) {
        close(fd);
        return 1;
    }
    if (ioctl(fd, KDSETMODE, KD_GRAPHICS)) {
        close(fd);
        return 0;
    }
    console_fd = fd;
    return 1;
}

void guard_console_back(void)
{
    int fd = console_fd;
    if (fd < 0) return;
    console_fd = -1;
    ioctl(fd, KDSETMODE, KD_TEXT);
    close(fd);
}
