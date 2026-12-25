/* libmpeg2's build settings for elbow-mpeg2-rage128, in place of the one its configure script
 * writes. Only libmpeg2's portable C code is built (no ARCH_* or ACCEL_DETECT): the decoder catches
 * libmpeg2's C motion compensation and IDCT calls, and its coefficient order is the C IDCT's. */
#define HAVE_BUILTIN_EXPECT 1
#define HAVE_INTTYPES_H 1
#define HAVE_STDINT_H 1
#define HAVE_STRING_H 1
#define ATTRIBUTE_ALIGNED_MAX 64
#define restrict __restrict__
