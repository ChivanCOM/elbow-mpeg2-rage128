# elbow-mpeg2-rage128

MPEG-1 and MPEG-2 video decoded with the MPEG unit of ATI's Rage 128, on Linux. It is written for
the iMac G3 in ElbowOS, whose media player uses it to play
DVDs: the processor alone (a PowerPC 750 at 500 MHz) cannot decode DVD video at full rate.

libmpeg2 reads the stream on the processor: headers, variable-length codes, dequantisation and
motion vectors. Its motion compensation and IDCT calls are caught, and each macroblock becomes one
command packet for the chip. The chip predicts, transforms and writes the pixels into buffers in
video memory, where its overlay shows them as they are, so the processor never touches a pixel.

On the iMac G3 (500 MHz, 8 MB of video memory) a PAL DVD picture takes 12 to 19 ms, of the 40 ms
there are for it. The pictures are within the chip's IDCT rounding of libmpeg2's: 60 dB PSNR or
more, no pixel more than 5 away.

## How it works

- **The command processor.** The MPEG unit is driven through the chip's command processor (CCE),
  which runs ATI's microcode. Only ATI's own microcode has the MPEG operation; the build takes it
  out of ATI's Windows 98/Me driver (`firmware/README.md`).
- **The handshake.** The MPEG unit answers only after a challenge and response on two registers.
  The response function is the one in 86Box (`src/video/vid_ati_rage128_mpeg.c`).
- **A reset for each picture.** What one picture leaves in the chip shifts the next one's blocks,
  so before each picture, and each field of a field picture, the engine is reset and the handshake
  done again (0.03 to 0.06 ms).
- **Turns.** While a launch of the MPEG unit waits for data, any processor access to video memory
  stalls the bus for good: the whole machine stops. So the decoder works in turns, one picture or
  one field long, with a lock shared with ElbowOS's manager (`src/elbow/rage128_share.h`). Between
  turns the engine is the manager's again, set up as it draws with it.
- **The engine's state.** The MPEG unit writes its pixels through the 2D engine's pixel path, so
  each turn sets everything that decides how that path writes (the raster operation, the scissors,
  the colour compare, the offsets), not only the MPEG unit's own registers.
- **Faults.** When the chip does not finish, it is reset and the player is told, so it can decode
  on the processor and give the stream back to the chip at the next key picture.

`src/decoder.c` describes the command packets and the turns in detail, `src/rage128.c` the chip's
registers, and `src/model.c` the model of the chip that the tests run the commands on.

## Using it

    elbow-mpeg2-rage128 --serve FD

decodes for a player at the other end of the socket FD. ElbowOS's media player starts it so; the
protocol is `src/elbow/rage128_decoder.h`. It needs ElbowOS's manager running, whose lock it
takes. When the manager has ended, it takes no more turns and reports a fault: the console has
the screen again.

    elbow-mpeg2-rage128 --check FILE [--model] [--protocol] [--jump N] [--held MASK] [--pictures N]
                        [--dump DIR]

decodes a program stream (`.mpg`, a DVD's `.VOB`) or a file of video alone, with the chip and with
libmpeg2 alone, and compares every picture. `--model` runs the commands on the model instead of
the chip, and then the pictures must be identical to libmpeg2's. `--protocol` decodes through a
second copy of the program in serve mode, as the player does. `--jump N` flushes both decoders
every N pictures and leaves part of the stream out, as a player's jump does. `--held MASK` has the
player hold the buffers of MASK and never free them, as after a fault the processor's pictures
are still up in them: the check fails when the decoder makes a picture in one. `--speed FILE`
times the decoder alone, and `--probe` says whether `/dev/fb0` is a Rage 128 it can use.

For tests of a player's recovery, `ELBOW_MPEG2_FAULTS=N` in the environment makes up a fault after
every N pictures given: the decoder stops as after a real one, and waits for a flush.
`ELBOW_MPEG2_TRACE=1` writes the engine's registers before the first turn on the chip.

On the chip, `--check` and `--speed` run without ElbowOS's manager or with it: without it, they
play the manager's part in the lock (and leave it as the manager does at its end), and keep the
text console from drawing while they run (`src/guard.h`).

## Building

    make                  # build/elbow-mpeg2-rage128
    make check            # the model against libmpeg2, on test clips made with ffmpeg
    make O=build-ppc CC=powerpc-linux-gnu-gcc LDFLAGS=-static   # for the iMac G3

The build needs `firmware/ati2i9aa.dll`, which is here. ElbowOS builds the program with Buildroot;
the package's option there says that the microcode in it is ATI's.

## Licences

- This program: GNU General Public License, version 2 or (at your option) any later version
  (`COPYING`).
- `libmpeg2/`: libmpeg2 0.5.1, GPL version 2 or later (`libmpeg2/COPYING`). One change, marked in
  `libmpeg2/src/slice.c`: the positions of each block's coefficients are kept for the decoder.
- The handshake's response function: from 86Box, GPL version 2 or later.
- `src/elbow/`: copies of ElbowOS's protocol headers, MIT (`src/elbow/LICENSE`).
- `firmware/ati2i9aa.dll`: ATI's (`firmware/README.md`), not covered by the GPL.
