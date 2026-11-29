// stb_truetype for plan_summary.c in the web build. raylib's rtextures.c
// already exports stb_image_write, but raylib keeps its own stb_truetype
// static, so this one copy (the project's, src/third_party/stb) is built
// here in place of src/third_party/stb/stb_impl.c.
#define STB_TRUETYPE_IMPLEMENTATION
#include "stb_truetype.h"
