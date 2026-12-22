#ifndef DEFINES_H
#define DEFINES_H

// FrontierSat (CTS-SAT-1) in the NORAD catalog
#define NORAD_ID 69015
#define SAT_NAME "FrontierSat"

// Where the page finds the latest elements, relative to index.html
#define TLE_URL "tle/latest.tle"
// The operations record and old element sets (record.sh), which only the
// local server has; looked for again every RECORD_FETCH_S
#define RECORD_URL "record.txt"
#define TLES_URL "tles.txt"
#define RECORD_FETCH_S 60.0

// What the orbit lanes cover: from a little before now to a week ahead,
// worked out a slice per frame so the page never stalls
#define ORBIT_BEFORE_MS (2LL * 3600 * 1000)
#define ORBIT_AHEAD_MS (7LL * 86400 * 1000)
// The week of an old agenda: half before it, half after
#define ORBIT_NEAR_MS (7LL * 86400 * 1000)
#define ORBIT_SLICE_MS (6LL * 3600 * 1000)
#define ORBIT_STEP_S 10.0

// Passes shallower than this are not offered for the uplink
#define MIN_UPLINK_EL 5.0
// A new plan's uplink: the first pass at least this high, starting at
// least this long from now
#define DEFAULT_UPLINK_EL 10.0
#define DEFAULT_UPLINK_LEAD_MS (10LL * 60 * 1000)

// A snapped run whose crossing has moved more than this under the current
// TLE is flagged (as in mission_planner)
#define SNAP_DRIFT_MS 30000

#define MAX_PASSES 256
#define MAX_XING 4096
#define MAX_SHADOW 2048
#define MAX_CANDIDATES 8
#define MAX_TOASTS 4

// Text the layout builds each frame lives here until it is drawn
#define UI_ARENA_BYTES (512 * 1024)
#define CLAY_MAX_ELEMENTS 16384

// Fonts: one atlas per family and size, rasterised at the device's pixel
// ratio so text stays sharp on high-DPI screens
#define FONT_FAMILIES 4
#define FONT_SIZES_MAX 24
#define FONT_PATH_SANS "assets/fonts/Barlow-Regular.ttf"
#define FONT_PATH_SANS_SEMI "assets/fonts/Barlow-SemiBold.ttf"
#define FONT_PATH_SANS_BOLD "assets/fonts/Barlow-Bold.ttf"
#define FONT_PATH_MONO "assets/fonts/IBMPlexMono-Regular.ttf"

// Where the page writes what it hands to JavaScript (downloads, the
// clipboard) in Emscripten's in-memory file system
#define OUT_DIR "/out"

// Layout, in CSS pixels
// The least page the planner lays out in: a smaller one (zoomed in, or a
// small window) gets the planner drawn smaller to fit (main.c, layout_zoom)
#define MIN_LAYOUT_W 1200.0f
#define MIN_LAYOUT_H 640.0f
#define TOPBAR_H 56
#define LEFT_W 268
#define RIGHT_W 344
#define BOTTOM_H 238
// The simple view's timeline: the orbit's lanes and one for the plan
#define SIMPLE_TIMELINE_H 236
#define GAP 10
#define RADIUS 10
#define LANE_LABEL_W 104
#define AXIS_H 40
#define OVERVIEW_H 26
#define DRAG_THRESHOLD_PX 4.0f
// Numbers the page hands over each frame (bridge.h, js_frame_input)
#define INPUT_SLOTS 17
// The right-click menu of activities: its width and each row's height
#define ADD_MENU_W 300
#define ADD_MENU_ROW_H 42
// The 3D orbit view. The globe's map (NASA's Blue Marble, as the desktop
// viewers' globe), in the page's preloaded files
#define EARTH_MAP_PATH "assets/earth.png"
// The track is sampled at no finer than this, in at most O3_MAX_PTS
// points; it covers the timeline's window, widened to at least an orbit
#define O3_MAX_PTS 4600
#define O3_MIN_STEP_MS 20000LL
// The camera: its vertical field of view (degrees), and how far it may
// come in to or back off from the Earth's centre (Earth radii)
#define O3_FOV_DEG 30.0
#define O3_DIST_MIN 1.25
#define O3_DIST_MAX 10.0
#define O3_DIST_START 4.6
// How near the pointer must come to the track or a marker, CSS pixels
#define O3_PICK_PX 12.0f
#define O3_MARKER_PICK_PX 9.0f
// A command's dot on the globe, picked this near, CSS px
#define O3_CMD_PICK_PX 6.0f
// Lines in a tooltip
#define TIP_LINES 12
// The most orbits the slider shows at once: about a day
#define O3_MAX_ORBITS 15
// A slider's track stops this far in from its ends, CSS pixels
#define SLIDER_PAD 8.0f
// The departures board, CSS px: a row, the gap the line for now opens,
// the header and the column titles; a split-flap tile and its gap
#define BOARD_ROW_H 30.0f
#define BOARD_NOW_GAP 22.0f
#define BOARD_HEAD_H 50.0f
#define BOARD_COLS_H 22.0f
// How long the board must be still before a row's tooltip shows again
#define BOARD_TIP_REST_S 0.25
// Two commands went up in the same pass when their uplink AOS agree
// within this (two agendas of one pass can differ by a few seconds);
// passes are never this close together
#define SAME_PASS_MS (20LL * 60 * 1000)
#define FLAP_W 11.0f
#define FLAP_H 20.0f
#define FLAP_GAP 1.5f
// Times along the track come no closer than this, CSS pixels
#define O3_TICK_PX 64.0
// Earth's equatorial radius, km (sgp4sdp4's xkmper)
#define EARTH_KM 6378.135

// A field's help shows as a tooltip once the pointer has rested on its
// name this long
#define HELP_TIP_DELAY_S 2.0

// Clay sizing shorthands
#define SZ_GROW CLAY_SIZING_GROW(0)
#define SZ_FIT CLAY_SIZING_FIT(0)
#define SZ_FIXED(v) CLAY_SIZING_FIXED(v)

// The agenda and plan views
#define TEXT_LINE_H 17
#define TEXT_GUTTER_W 44

// Keys from the page's queue (bridge.js)
#define KEYQ_ESCAPE 1
#define KEYQ_ENTER 2
#define KEYQ_TAB 3
#define KEYQ_BACKSPACE 4
#define KEYQ_DELETE 5
#define KEYQ_LEFT 6
#define KEYQ_RIGHT 7
#define KEYQ_HOME 8
#define KEYQ_END 9
#define KEYQ_CHAR 1000
#define KEYQ_SHIFT 100000

// A wheel notch is about this many CSS pixels of scroll
#define WHEEL_NOTCH_PX 100.0f
// A wheel gesture ends when the wheel rests this long; it picks panning
// or zooming once it has moved this many notches (a mouse wheel's first
// notch decides at once; a trackpad's first few small events add up)
#define WHEEL_GESTURE_GAP_S 0.3
#define WHEEL_DECIDE_NOTCH 0.06f

// Text sizes, CSS pixels
#define FS_TINY 11
#define FS_SMALL 12
#define FS_BODY 14
#define FS_LABEL 13
#define FS_TITLE 17
#define FS_BIG 20

// The look: a night-sky ground-station palette
#define COL_BG0 ((Clay_Color) { 7, 11, 22, 255 })
#define COL_BG1 ((Clay_Color) { 12, 19, 36, 255 })
#define COL_PANEL ((Clay_Color) { 14, 22, 40, 235 })
#define COL_PANEL_HI ((Clay_Color) { 20, 31, 56, 255 })
#define COL_CARD ((Clay_Color) { 18, 28, 50, 255 })
#define COL_CARD_HI ((Clay_Color) { 27, 41, 72, 255 })
#define COL_BORDER ((Clay_Color) { 32, 46, 78, 255 })
#define COL_BORDER_HI ((Clay_Color) { 56, 80, 128, 255 })
#define COL_TEXT ((Clay_Color) { 226, 234, 248, 255 })
#define COL_MUTED ((Clay_Color) { 138, 154, 186, 255 })
#define COL_FAINT ((Clay_Color) { 88, 104, 138, 255 })
#define COL_ACCENT ((Clay_Color) { 56, 189, 248, 255 })
#define COL_ACCENT_DIM ((Clay_Color) { 56, 189, 248, 40 })
#define COL_ACCENT_INK ((Clay_Color) { 4, 20, 34, 255 })
#define COL_OK ((Clay_Color) { 52, 211, 153, 255 })
#define COL_WARN ((Clay_Color) { 251, 191, 36, 255 })
#define COL_ERROR ((Clay_Color) { 248, 113, 113, 255 })
#define COL_DANGER ((Clay_Color) { 244, 63, 94, 255 })
#define COL_INFO ((Clay_Color) { 125, 160, 220, 255 })
#define COL_NONE ((Clay_Color) { 0, 0, 0, 0 })

// Each activity kind's colour (in PLAN_KINDS order: preamble, beacon,
// adcs, mpi_run, gnss, camera, downlink, raw)
#define COL_K_PREAMBLE ((Clay_Color) { 148, 163, 184, 255 })
#define COL_K_BEACON ((Clay_Color) { 96, 165, 250, 255 })
#define COL_K_ADCS ((Clay_Color) { 251, 191, 36, 255 })
#define COL_K_MPI ((Clay_Color) { 167, 139, 250, 255 })
#define COL_K_GNSS ((Clay_Color) { 52, 211, 153, 255 })
#define COL_K_CAMERA ((Clay_Color) { 244, 114, 182, 255 })
#define COL_K_DOWNLINK ((Clay_Color) { 251, 146, 60, 255 })
#define COL_K_RAW ((Clay_Color) { 203, 213, 225, 255 })

// Orbit lanes
#define COL_PASS ((Clay_Color) { 56, 189, 248, 255 })
#define COL_UPLINK ((Clay_Color) { 250, 204, 21, 255 })
#define COL_SUNLIT ((Clay_Color) { 253, 224, 71, 255 })
#define COL_PENUMBRA ((Clay_Color) { 76, 70, 130, 255 })
#define COL_UMBRA ((Clay_Color) { 30, 27, 75, 255 })
#define COL_CUSP ((Clay_Color) { 232, 121, 249, 255 })
#define COL_AURORA ((Clay_Color) { 74, 222, 128, 255 })
#define COL_STEVE ((Clay_Color) { 192, 132, 252, 255 })
#define COL_NOW ((Clay_Color) { 244, 63, 94, 255 })
// The departures board: its face, the striped rows, a split-flap tile
// and the amber on it
#define COL_BOARD ((Clay_Color) { 6, 9, 16, 255 })
// Rows of one agenda share a faint tint, the next agenda's the other
#define COL_BOARD_A ((Clay_Color) { 11, 17, 30, 255 })
#define COL_BOARD_B ((Clay_Color) { 20, 15, 30, 255 })
#define COL_FLAP ((Clay_Color) { 24, 26, 33, 255 })
#define COL_FLAP_INK ((Clay_Color) { 255, 196, 64, 255 })

// The 3D orbit's track: in sunlight, in the penumbra, in the umbra
#define COL_TRACK_SUN ((Clay_Color) { 253, 230, 138, 235 })
#define COL_TRACK_PENUMBRA ((Clay_Color) { 150, 140, 220, 235 })
#define COL_TRACK_UMBRA ((Clay_Color) { 110, 100, 230, 235 })

#endif // DEFINES_H
