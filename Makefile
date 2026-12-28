# elbow-mpeg2-rage128
#
#   make                  the program into build/ (O=DIR for another folder)
#   make check            the decoder's commands checked on the model against libmpeg2, in this
#                         process and through the player's protocol, with and without jumps, and
#                         that it goes on in damaged streams (clips made with ffmpeg;
#                         CHECK_CLIPS="a.vob b.mpg" adds others)
#   make check O=build-asan CFLAGS="-O1 -g -fsanitize=address,undefined -fno-sanitize=shift"
#                         the same, and nothing read or written outside its memory (libmpeg2
#                         shifts negative numbers, which every compiler it is built with allows)
#   make install DESTDIR=...
#
# A cross build: make CC=powerpc-linux-gnu-gcc (HOSTCC builds tools/extract-microcode for the
# build machine).

O ?= build
CC ?= cc
HOSTCC ?= cc
CFLAGS ?= -O2
LDFLAGS ?=
PREFIX ?= /usr
BINDIR ?= $(PREFIX)/bin
FFMPEG ?= ffmpeg

WARN := -Wall -Wextra
CPPFLAGS_ALL := -Ilibmpeg2/include -Isrc
CFLAGS_ALL := -std=gnu11 $(CFLAGS)

LIBMPEG2 := alloc cpu_accel cpu_state decode header idct motion_comp slice
OURS := main check client decoder guard model rage128 serve share stream

LIBMPEG2_O := $(LIBMPEG2:%=$(O)/libmpeg2/%.o)
OURS_O := $(OURS:%=$(O)/%.o)
PROGRAM := $(O)/elbow-mpeg2-rage128

all: $(PROGRAM)

$(PROGRAM): $(OURS_O) $(LIBMPEG2_O) $(O)/microcode.o
	$(CC) $(CFLAGS_ALL) $(LDFLAGS) -o $@ $^ -lm

# libmpeg2 as it is upstream: its own code, built without the extra warnings ours is held to
$(O)/libmpeg2/%.o: libmpeg2/src/%.c libmpeg2/include/*.h libmpeg2/src/*.h | $(O)/libmpeg2
	$(CC) $(CFLAGS_ALL) $(CPPFLAGS_ALL) -Wall -Wno-unused-parameter -Wno-sign-compare -c -o $@ $<

$(O)/%.o: src/%.c src/*.h src/elbow/*.h libmpeg2/include/*.h | $(O)
	$(CC) $(CFLAGS_ALL) $(CPPFLAGS_ALL) $(WARN) -Ilibmpeg2/src -c -o $@ $<

$(O)/microcode.c: firmware/ati2i9aa.dll $(O)/extract-microcode
	$(O)/extract-microcode $< $@

$(O)/microcode.o: $(O)/microcode.c
	$(CC) $(CFLAGS_ALL) $(WARN) -c -o $@ $<

$(O)/extract-microcode: tools/extract-microcode.c | $(O)
	$(HOSTCC) -std=gnu11 -O2 $(WARN) -o $@ $<

$(O) $(O)/libmpeg2 $(O)/clips:
	mkdir -p $@

# Test clips: MPEG-2 in a program stream, as DVDs have it: interlaced and progressive pictures, B
# pictures, open GOPs, field and frame DCT and prediction (the encoder chooses them), 4:2:0
CLIPS := $(O)/clips/interlaced.mpg $(O)/clips/progressive.mpg $(O)/clips/mpeg1.mpg
$(O)/clips/interlaced.mpg: | $(O)/clips
	$(FFMPEG) -loglevel error -y -f lavfi -i testsrc2=size=720x576:rate=50 -f lavfi -i mandelbrot=size=720x576:rate=50 \
	  -filter_complex "[0][1]blend=all_mode=average,interlace" -t 4 -c:v mpeg2video -b:v 6M -g 12 -bf 2 -flags +ilme+ildct \
	  -alternate_scan 1 -top 1 -f vob $@
$(O)/clips/progressive.mpg: | $(O)/clips
	$(FFMPEG) -loglevel error -y -f lavfi -i testsrc=size=720x480:rate=30000/1001 -f lavfi -i life=size=720x480:rate=30000/1001:mold=10 \
	  -filter_complex "[0][1]blend=all_mode=difference" -t 4 -c:v mpeg2video -b:v 4M -g 15 -bf 2 -f vob $@
$(O)/clips/mpeg1.mpg: | $(O)/clips
	$(FFMPEG) -loglevel error -y -f lavfi -i testsrc2=size=352x288:rate=25 -t 4 -c:v mpeg1video -b:v 1M -g 12 -bf 2 -f mpeg $@

# Each clip in this process; through the protocol as the player decodes (serve mode in a process of
# its own); through it with a jump every 7 pictures; with jumps made while the decoder waits for a
# buffer (how many it has decides which kind of picture waits: in each clip a reference picture does
# with 0x3 or 0xf held); and with damaged data
check: $(PROGRAM) $(CLIPS)
	@set -e; for c in $(CLIPS) $(CHECK_CLIPS); do \
	  for how in "" "--protocol" "--protocol --jump 7" "--protocol --held 0x5" "--protocol --jump 7 --held 0x5" \
	    "--jump 1 --full" "--jump 1 --full --held 0x3" "--jump 1 --full --held 0xf" "--damage 1" "--damage 2 --protocol" "--damage 3 --jump 7" "--damage 4 --jump 1 --full --held 0x3"; do \
	    echo "== $$c $$how"; $(PROGRAM) --check $$c --model $$how; \
	  done; \
	done

install: $(PROGRAM)
	install -D -m 0755 $(PROGRAM) $(DESTDIR)$(BINDIR)/elbow-mpeg2-rage128

clean:
	rm -rf $(O)

.PHONY: all check install clean
