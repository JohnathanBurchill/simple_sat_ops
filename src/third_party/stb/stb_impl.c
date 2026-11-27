/*

    Simple Satellite Operations  stb_impl.c

    The implementations of the two stb single-file libraries used here:
    stb_truetype v1.26 (TrueType glyphs) and stb_image_write v1.16 (PNG),
    both by Sean Barrett, public domain or MIT at the user's choice (see
    the end of each header). Copied unchanged from raylib's src/external.
    Compiled on their own, with warnings off, as they are not our code.

*/

#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"
