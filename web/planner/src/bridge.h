#ifndef BRIDGE_H
#define BRIDGE_H

// The page's JavaScript side (bridge.js). Files pass through Emscripten's
// in-memory file system by path; results come back through the
// web_* functions main.c exports.

// Save a file from the in-memory file system to the viewer's downloads
void js_download(const char *fs_path, const char *name, const char *mime);
// Put a text file on the clipboard
void js_copy_file(const char *fs_path);
// Put an HTML file on the clipboard with a text file as its plain form,
// and a PNG file as an image; web_copy_failed is told when the browser
// refuses
void js_copy_rich(const char *html_path, const char *text_path);
void js_copy_png(const char *fs_path);
// Where copy button `slot` was drawn this frame (w 0: nowhere clickable),
// in CSS pixels. Safari writes to the clipboard only inside the click's
// own event, so the page starts the write when one is pressed and the
// js_copy_* call a frame later fills it; js_copy_cancel drops it when
// there is nothing to copy. Slots: COPY_SLOT_*.
void js_set_copy_hot(int slot, float x, float y, float w, float h);
void js_copy_cancel(void);
// The browser's file chooser; the file arrives at web_file_opened
void js_pick_file(void);
// Fetch a URL's text into the file system; web_tle_loaded is told
void js_fetch_tle(const char *url);
// Fetch a URL's text into path; web_text_loaded(kind, path) is told only
// when it differs from the copy fetched before, and never when it is missing
void js_fetch_text(const char *url, const char *path, int kind);
void js_set_cursor(int kind);
// Which view this browser last showed: 1 simple (also when it has shown
// none), 0 advanced; and remembering it
int js_load_simple(void);
void js_save_simple(int simple);
// Text pasted since the last call (Cmd/Ctrl+V). Returns its length.
int js_take_paste(char *out, int n);
// Control keys pressed since the last call, oldest first: KEYQ_* codes,
// or KEYQ_CHAR plus a character, plus KEYQ_SHIFT when shift was held.
// Returns how many.
int js_take_keys(int *out, int max);
// The page's size and pixel ratio, the pointer, its button and the wheel
// since the last call, all in CSS pixels: out[0..16] = width, height,
// ratio, x, y, down, wheel dx, wheel dy, ctrl held during the wheel,
// presses and releases since the last call, where the last press was,
// right clicks since the last call, where the last one was, and whether
// shift was held at the last pointer event
// (INPUT_SLOTS of them)
void js_frame_input(float *out);

#endif // BRIDGE_H
