/* elbow-mpeg2-rage128: MPEG-1 and MPEG-2 video decoded with the ATI Rage 128's MPEG unit.
 *
 *   elbow-mpeg2-rage128 --serve FD
 *       decodes for a player at the other end of socket FD (elbow/rage128_decoder.h, serve.c)
 *   elbow-mpeg2-rage128 --check FILE [--model] [--protocol] [--jump N [--full]] [--held MASK]
 *                       [--damage N] [--pictures N] [--verbose] [--dump DIR] [--microcode FILE]
 *       decodes FILE with the chip (or the model) and with libmpeg2 alone, and compares the pictures
 *       (--protocol: through a copy of this program in serve mode, as the player decodes; --jump:
 *       a jump every N pictures; --full: each jump made while the decoder waits for a buffer, not
 *       with --protocol; --held: the buffers of MASK held by the player and never freed, as
 *       pictures the processor made, from the start, or with --jump from the first jump on;
 *       --damage: bytes of the stream changed, at places N decides, and nothing compared: the
 *       decoder must only go on; --dump: the first pictures that differ written to DIR as PGM files)
 *   elbow-mpeg2-rage128 --speed FILE [--model] [--pictures N] [--microcode FILE]
 *       decodes FILE with the chip alone, timed
 *   elbow-mpeg2-rage128 --probe
 *       exit status 0 when /dev/fb0 is a Rage 128 this program can decode with
 *
 * ATI's microcode is built in (firmware/README.md); --microcode loads another copy of it, for
 * tests. For tests too, in the environment: ELBOW_MPEG2_FAULTS=N makes up a fault after every N
 * pictures given (the decoder stops as after a real one, so a player's recovery can be tried),
 * ELBOW_MPEG2_TRACE=1 writes the engine's registers before the first turn on the chip. */
#include "check.h"
#include "rage128.h"
#include "serve.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern const uint8_t elbow_r128_microcode[2048];

static int usage(void)
{
    fprintf(stderr, "usage: elbow-mpeg2-rage128 --serve FD\n"
                    "       elbow-mpeg2-rage128 --check FILE [--model] [--protocol] [--jump N [--full]] [--held MASK] [--damage N]\n"
                    "                           [--pictures N] [--verbose] [--dump DIR] [--microcode FILE]\n"
                    "       elbow-mpeg2-rage128 --speed FILE [--model] [--pictures N] [--microcode FILE]\n"
                    "       elbow-mpeg2-rage128 --probe\n");
    return 2;
}

static int probe(void)
{
    int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
    if (fd < 0) { printf("/dev/fb0: %s\n", strerror(errno)); return 1; }
    struct r128 c;
    int ok = r128_open(&c, fd);
    printf("%s\n", ok ? "a Rage 128" : c.error);
    if (ok) r128_close(&c);
    close(fd);
    return !ok;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    struct check_options o = { .microcode = elbow_r128_microcode };
    static uint8_t other[2048];
    int mode = 0, serve_fd = -1, model_fd = -1;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "--serve") && i + 1 < argc) {
            mode = 'S';
            serve_fd = atoi(argv[++i]);
            continue;
        }
        if (!strcmp(a, "--model-memory") && i + 1 < argc) {   /* serve mode on the model, for --check --protocol */
            model_fd = atoi(argv[++i]);
            continue;
        }
        if ((!strcmp(a, "--check") || !strcmp(a, "--speed")) && i + 1 < argc) {
            mode = a[2];
            o.speed = mode == 's';
            o.path = argv[++i];
        } else if (!strcmp(a, "--probe")) mode = 'p';
        else if (!strcmp(a, "--model")) o.model = 1;
        else if (!strcmp(a, "--verbose")) o.verbose = 1;
        else if (!strcmp(a, "--protocol")) o.protocol = 1;
        else if (!strcmp(a, "--jump") && i + 1 < argc) o.jump = atol(argv[++i]);
        else if (!strcmp(a, "--full")) o.full = 1;
        else if (!strcmp(a, "--damage") && i + 1 < argc) o.damage = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (!strcmp(a, "--held") && i + 1 < argc) o.held = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (!strcmp(a, "--dump") && i + 1 < argc) o.dump = argv[++i];
        else if (!strcmp(a, "--pictures") && i + 1 < argc) o.pictures = atol(argv[++i]);
        else if (!strcmp(a, "--microcode") && i + 1 < argc) {
            FILE *f = fopen(argv[++i], "rb");
            if (!f || fread(other, 1, sizeof other, f) != sizeof other) {
                fprintf(stderr, "%s: not 2048 bytes of microcode\n", argv[i]);
                return 2;
            }
            fclose(f);
            o.microcode = other;
        } else return usage();
    }
    if (mode == 'p') return probe();
    if (mode == 'S') return serve_run(serve_fd, model_fd, o.microcode);
    if (!mode || (o.full && (o.protocol || !o.jump))) return usage();
    return check_run(&o);
}
