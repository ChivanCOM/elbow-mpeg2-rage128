# ATI's CCE microcode

The Rage 128's command processor (CCE) runs microcode that the driver loads into it. Only ATI's own
microcode runs the MPEG unit's operation (type-3 packet 0x31). The MIT-licensed microcode that
Linux's r128 driver loads (linux-firmware's `r128/r128_cce.bin`) is a different one, without it.
This program therefore needs ATI's microcode, and the file here is where it comes from.

## The file

`ati2i9aa.dll` is ATI's Windows 98/Me display driver for the Rage 128, unchanged, from ATI's driver
package `98me-654-010509b.exe` (driver 6.54; the DLL's file version is 4.13.7110). One public copy
of the package:

    https://theretroweb.com/uploads/drivers/98me-654-010509b-662c3e358e429828321525.exe

| | |
|---|---|
| size | 449424 bytes |
| SHA-256 | `319d061266f054e8dcd6cdce594097bfe5cc009210cab61c5ae4504ff970790b` |

The file is ATI's (now AMD's) and is not covered by this project's licence (COPYING). It is kept
here as published so that the build can take the microcode out of it.

## The microcode in it

The microcode is 2048 bytes at offset `0x60f60`: 256 entries of 8 bytes. Each entry holds the
little-endian DATAL word, then the little-endian DATAH word. The command processor takes DATAH,
then DATAL (`PM4_MICROCODE_DATAH`, `PM4_MICROCODE_DATAL`), so the build reverses each entry's 8
bytes and keeps DATAH then DATAL, both big-endian (`src/rage128.h`, `r128_load_microcode`).

| | |
|---|---|
| SHA-256 of the 2048 bytes | `8a5151bf87ca0fd620232db20d143d4abb24907636a5195d54d8441d53a3abc2` |

`tools/extract-microcode` does this at build time and writes `build/microcode.c`. It checks the
DLL's size and SHA-256 first, and the result's SHA-256 after, so a different file gives no
microcode at all rather than a wrong one. The program loads the microcode into the command
processor before its first picture and reads it back to compare.

`--microcode FILE` loads another copy of the 2048 bytes at run time, for tests.
