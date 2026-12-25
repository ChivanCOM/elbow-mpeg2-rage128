/* elbow-mpeg2-rage128: turns on the chip with ElbowOS's manager (share.h). The protocol is the
 * manager's (elbow/rage128_share.h): flock() on its file, and a page of state in the file. */
#include "share.h"
#include "elbow/rage128_share.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

struct share {
    int fd;
    volatile struct elbow_r128_share *s;
};

struct share *share_open(const char **why)
{
    int fd = open(ELBOW_R128_SHARE, O_RDWR | O_CLOEXEC);
    if (fd < 0) { *why = "no lock file from the manager (" ELBOW_R128_SHARE ")"; return NULL; }
    struct stat st;
    void *p = fstat(fd, &st) || st.st_size < (off_t)sizeof(struct elbow_r128_share)
                  ? MAP_FAILED
                  : mmap(NULL, sizeof(struct elbow_r128_share), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    struct share *sh = p != MAP_FAILED ? malloc(sizeof *sh) : NULL;
    if (!sh || ((volatile struct elbow_r128_share *)p)->magic != ELBOW_R128_MAGIC) {
        *why = "the lock file is not the manager's";
        if (p != MAP_FAILED) munmap(p, sizeof(struct elbow_r128_share));
        free(sh);
        close(fd);
        return NULL;
    }
    sh->fd = fd;
    sh->s = p;
    return sh;
}

void share_close(struct share *sh)
{
    if (!sh) return;
    munmap((void *)sh->s, sizeof(struct elbow_r128_share));
    close(sh->fd);
    free(sh);
}

int share_take(struct share *sh, const char **why)
{
    while (flock(sh->fd, LOCK_EX))
        if (errno != EINTR) { *why = "the manager's lock cannot be taken"; return 0; }
    if (sh->s->state == ELBOW_R128_GONE) {
        flock(sh->fd, LOCK_UN);
        *why = "the manager has ended: the console has the screen";
        return 0;
    }
    int ended = sh->s->state == ELBOW_R128_BUSY;
    sh->s->pid = (uint32_t)getpid();
    sh->s->state = ELBOW_R128_BUSY;
    return ended ? 2 : 1;
}

void share_give(struct share *sh)
{
    sh->s->turns++;
    sh->s->state = ELBOW_R128_IDLE;
    flock(sh->fd, LOCK_UN);
}

void share_turn_reset(struct share *sh)
{
    sh->s->turns++;
    sh->s->state = ELBOW_R128_IDLE;
}

struct share *share_make(int *ended, const char **why)
{
    *ended = 0;
    mkdir("/run/elbow", 0755);
    int fd = open(ELBOW_R128_SHARE, O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd >= 0) {
        struct elbow_r128_share z = { ELBOW_R128_MAGIC, ELBOW_R128_IDLE, 0, 0 };
        int ok = write(fd, &z, sizeof z) == (ssize_t)sizeof z;
        close(fd);
        if (!ok) {
            unlink(ELBOW_R128_SHARE);
            *why = "the lock file cannot be written";
            return NULL;
        }
    }
    struct share *sh = share_open(why);
    if (sh) {
        *ended = !share_lock(sh);
        sh->s->state = ELBOW_R128_IDLE;
        share_unlock(sh);
    }
    return sh;
}

int share_lock(struct share *sh)
{
    while (flock(sh->fd, LOCK_EX))
        if (errno != EINTR) return 0;
    return sh->s->state != ELBOW_R128_BUSY;
}

void share_unlock(struct share *sh) { flock(sh->fd, LOCK_UN); }

void share_end(struct share *sh)
{
    while (flock(sh->fd, LOCK_EX) && errno == EINTR) {}
    sh->s->state = ELBOW_R128_GONE;
    flock(sh->fd, LOCK_UN);
}
