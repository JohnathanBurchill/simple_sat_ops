#ifndef BRIDGE_H
#define BRIDGE_H

// The page's JavaScript side (bridge.js). Files pass through Emscripten's
// in-memory file system by path; results come back through the
// web_* functions main.c exports.

// Save a file from the in-memory file system to the viewer's downloads
void js_download(const char *fs_path, const char *name, const char *mime);
// Put a text file on the clipboard
void js_copy_file(const char *fs_path);
// The browser's file chooser; the file arrives at web_file_opened
void js_pick_file(void);
// Fetch a URL's text into the file system; web_tle_loaded is told
void js_fetch_tle(const char *url);
void js_set_cursor(int kind);
// Text pasted since the last call (Cmd/Ctrl+V). Returns its length.
int js_take_paste(char *out, int n);
// Control keys pressed since the last call, oldest first: KEYQ_* codes,
// or KEYQ_CHAR plus a character, plus KEYQ_SHIFT when shift was held.
// Returns how many.
int js_take_keys(int *out, int max);
// The page's size and pixel ratio, the pointer, its button and the wheel
// since the last call, all in CSS pixels: out[0..15] = width, height,
// ratio, x, y, down, wheel dx, wheel dy, ctrl held during the wheel,
// presses and releases since the last call, where the last press was,
// right clicks since the last call, and where the last one was
// (INPUT_SLOTS of them)
void js_frame_input(float *out);

#endif // BRIDGE_H
