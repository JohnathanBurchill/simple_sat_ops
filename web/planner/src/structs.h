#ifndef STRUCTS_H
#define STRUCTS_H

#include "defines.h"
#include "enums.h"

#include "raylib.h"
#include "clay.h"

#include "plan.h"
#include "plan_check.h"
#include "plan_export.h"
#include "plan_sim.h"
#include "regions.h"

typedef struct
{
    // The page's size in the planner's own pixels, and device pixels per
    // one of them. They are CSS pixels unless the page is too small for
    // the planner (MIN_LAYOUT_W, MIN_LAYOUT_H): then zoom, CSS pixels per
    // planner pixel, is below 1 and the planner is drawn smaller to fit.
    float css_w, css_h;
    float dpr;
    float zoom;
    int fb_w, fb_h;
    // Nested clip rectangles, CSS pixels, applied as their intersection
    float clip[16][4];
    int clip_n;
} Screen;

typedef struct
{
    // Pointer in CSS pixels
    float x, y;
    int down, pressed, released;
    // A right click this frame, and where
    int right_pressed;
    float right_x, right_y;
    float wheel_x, wheel_y;
    int shift, ctrl;
    // A widget took this frame's press; nothing else acts on it
    int taken;
    double time_s;
    // A click that began and ended between two frames: pressed in one,
    // released in the next
    int pending_release;
    // Raw wheel since the last frame, CSS pixels as the page reports them
    float wheel_px_x, wheel_px_y;
} Input;

typedef struct
{
    // The TTF files, read once
    unsigned char *ttf[FONT_FAMILIES];
    int ttf_len[FONT_FAMILIES];
    // Atlases loaded so far: CSS size and the font rasterised at that
    // size times the pixel ratio
    int css_size[FONT_FAMILIES][FONT_SIZES_MAX];
    Font font[FONT_FAMILIES][FONT_SIZES_MAX];
    int n[FONT_FAMILIES];
    float dpr;
} Fonts;

typedef struct
{
    long long aos_ms, los_ms, peak_ms;
    double max_el;
} Pass;

typedef struct
{
    // 0 nothing yet, 1 loaded, -1 failed
    int loaded;
    char err[200];
    char l1[80], l2[80];
    // The preamble's ADCS orbit parameters from them (orbit_sgp4_params)
    char sgp4[160];
    long long epoch_ms;
    orbit_ctx_t ctx;
    mag_region_t regions[MAG_REGION_COUNT];
    long long t0_ms, t1_ms;
    // How far the region and shadow scan has got
    long long scanned_ms;
    int passes_ready, scan_done;
    // 1 for this week from the newest element set; 0 for an old week, from
    // the set closest to it (orbit_load_near)
    int home;
    Pass passes[MAX_PASSES];
    int n_passes;
    region_crossing_t xing[MAX_XING];
    int n_xing;
    shadow_span_t shadow[MAX_SHADOW];
    int n_shadow;
} Orbit;

// An MPI run's target window, as mission_planner's snap offers it
typedef struct
{
    // MAG_REGION_* or -1 for umbra
    int region;
    int hemi;
    long long t0, t1;
    double umbra_s, mlt;
} Candidate;

// One command as it runs on board. The agenda's entries that share an
// @tssent are copies of one command, which the firmware runs once; an
// @tssent of 0 always runs, so each such entry is a command of its own.
// The operations record's lines gather the same way, by their whole text,
// across every agenda that sent them.
typedef struct
{
    // Its first entry in the plan's agenda (or -1), how many copies carry
    // it, and how many of those are scattered at random
    int entry, copies, randoms;
    // Its first line in the record (or -1), and how many agendas sent it
    // and which of the board's two tints its agenda's run of rows takes
    int rec, agendas, band;
    // 1 when it is the first, in the order they run, to have gone up in its
    // pass (model.c, mark_pass_firsts)
    int pass_first;
    // When it runs: its @tsexec, or the uplink AOS when it runs on arrival
    long long t;
    // The activity that built it, or -1
    int act;
} Cmd;

// One command line of the operations record, and the agenda it was in
typedef struct
{
    char *line;
    long long tssent_ms, tsexec_ms;
    int agenda;
} RecLine;

// One agenda of the record: "20261220/1134LT/2026-12-20-T1134L_agenda.txt",
// its uplink pass's AOS, and its summary
typedef struct
{
    char path[112];
    long long aos_ms;
    char summary[200];
} RecAgenda;

// The operations record (record.sh), as the local server hands it over:
// what was sent, from rao's pass folders; and the element sets of old weeks
typedef struct
{
    // The text last read, by its hash, so that an unchanged one is skipped
    unsigned long hash;
    RecLine *lines;
    int n_lines, lines_cap;
    RecAgenda *agendas;
    int n_agendas, agendas_cap;
    // Its commands in the order they run (entry -1, act -1), and their
    // order by text, to find a command of the plan among them
    Cmd *cmds;
    int *by_text;
    int n_cmds;
    char *tles;
    double next_fetch;
} Record;

// One activity's extent on the timeline: its first and last @tsexec
typedef struct
{
    long long t0, t1;
    int valid;
} Extent;

typedef struct
{
    plan_t plan;
    plan_rows_t rows;
    plan_entries_t entries;
    plan_findings_t findings;
    plan_spans_t spans;
    plan_check_ctx_t cctx;
    char build_err[320];
    int dirty;
    int count[4];
    int worst;
    // The table and commands; the whole file as Save writes it, with the
    // plan in its '#:' lines; and why its commands are held, if they are
    plan_text_t agenda;
    plan_text_t file;
    char hold[320];
    // Extents per activity, sized with the plan
    Extent *ext;
    int ext_cap;
    // The commands as they run, in order (Cmd)
    Cmd *cmds;
    int n_cmds, cmds_cap;
    // "2026-11-28-T2325L": the agenda's name without its suffix
    char name[64];
    long long built_at_ms;
} PlanModel;

typedef struct
{
    // The visible range, and where it is easing towards
    double t0, t1;
    double goal_t0, goal_t1;
    Clay_BoundingBox box;
    // Lane rows, CSS pixels from the top of the timeline element
    float lane_y[LANE_TOTAL];
    float lane_h[LANE_TOTAL];
    float lanes_top, lanes_bottom;
    HitKind hover;
    int hover_index;
    float hover_x;
    DragMode drag;
    float press_x, press_y;
    double press_t0, press_t1;
    int drag_act;
    long long drag_delta_ms;
    // The activity's time fields when the drag began
    char drag_orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
    int inited;
    // Where each activity's block was drawn last frame, for hit testing
    Rectangle *act_rect;
    int act_rect_cap;
    // The wheel gesture under way: 0 undecided, 1 pans, 2 zooms; when it
    // last moved, and how far it has gone while undecided (notches)
    int wheel_axis;
    double wheel_last_s;
    float wheel_acc_x, wheel_acc_y;
    // A second click on the same thing soon after the first
    double last_click_s;
    HitKind last_click_hit;
    int last_click_index;
} Timeline;

typedef struct
{
    char buf[PLAN_VAL_MAX];
    int len, caret;
    EditTarget target;
    int field;
    double blink_t;
} TextEdit;

typedef struct
{
    char msg[200];
    Clay_Color color;
    double until_s;
} Toast;

// Handed to a Clay custom element; lives in the frame arena
typedef struct
{
    CustomKind kind;
    int a, b;
    float value;
    const char *text;
} Custom;

typedef struct
{
    char arena[UI_ARENA_BYTES];
    int arena_used;
    int selected_act;
    int selected_pass;
    BottomTab tab;
    Modal modal;
    int enum_open_field;
    char field_err[256];
    int field_err_index;
    // The field whose name the pointer rests on, and since when; the one
    // it is on in the frame being laid out
    int tip_field;
    double tip_since;
    int tip_now;
    Toast toasts[MAX_TOASTS];
    Candidate cand[MAX_CANDIDATES];
    int n_cand;
    Texture2D preview;
    int preview_ok;
    char preview_err[256];
    // The right-click menu of activities to add: open, where, the time
    // there, and the crossing or umbra under it (an MPI run snaps to it);
    // the pass under it that could be the uplink one, or -1
    int menu_open;
    float menu_x, menu_y;
    long long menu_t;
    HitKind menu_hit;
    int menu_index;
    int menu_pass;
    // The 3D view's slider of orbits shown is being dragged
    int orbits_drag;
    // The text views' line counts and longest lines, rebuilt with the model
    int agenda_lines, file_lines;
    int agenda_cols, file_cols;
    // Side panel widths for this window, CSS pixels
    float left_w, right_w;
    Cursor cursor;
    // "New" asks for a second click before it drops an edited plan
    double new_armed_until;
    // The copy buttons that could be clicked in the frame being laid out
    // (where they are goes to the page after the layout)
    int copy_ok[COPY_SLOT_COUNT];
    // The sheet view: the plan as a section of the team's Google Sheet,
    // full width under the panels
    int sheet_open;
    // The simple view: the passes, a short timeline, the plan as a list and
    // each activity's main fields; 0 shows everything (the advanced view)
    int simple;
    // In the simple view, show all of the selected activity's fields
    int more_fields;
} Ui;

// The 3D orbit view: the Earth, fixed, with the satellite's track over it
// for the timeline's window
typedef struct
{
    // Shown in place of the timeline
    int open;
    Clay_BoundingBox box;
    // The camera looks at the Earth's centre from over (lat, lon), deg,
    // from dist Earth radii away, with north up turned by roll (deg,
    // towards the right): "Sun at left" leans the Earth's axis as the
    // Sun's declination does
    double cam_lat, cam_lon, cam_dist, cam_roll;
    // Turning to face a point (Now: the satellite), eased there; cleared
    // by a drag or a zoom
    int cam_goal;
    double goal_lat, goal_lon;
    // The Earth's axis kept upright in the plane of the screen: the camera
    // over the equator, north up, so a drag only spins the globe
    int axis_lock;
    Matrix view, proj, view_proj;
    Vector3 eye;
    // The track: the window and TLE it was sampled for, and the samples,
    // Earth-fixed in Earth radii
    long long ta, tb;
    long long epoch_ms;
    int n;
    long long t[O3_MAX_PTS];
    float p[O3_MAX_PTS][3];
    // Where each sample was drawn last frame, and whether the Earth hid it
    float sx[O3_MAX_PTS], sy[O3_MAX_PTS];
    unsigned char hidden[O3_MAX_PTS];
    // Each activity's marker last frame (at its first time), for picking
    Vector2 *act_xy;
    unsigned char *act_shown;
    int act_cap;
    SnapStep snap;
    // What the pointer is on: an activity's marker, else the track at
    // time hover_t, which snaps to hover_snap (when hover_snap_ok)
    int hover_act;
    int hover_track;
    long long hover_t, hover_snap;
    int hover_snap_ok;
    // Why there is no snapped time, when there is none
    const char *hover_why;
    // A command's dot or label under the pointer (an index into the
    // model's commands), else -1; whether the commands are hidden, by the
    // switch at the globe's top right; and whether the pointer is on it
    int hover_cmd;
    int hide_cmds;
    int hover_btn;
    Orbit3dDrag drag;
    float press_x, press_y;
    double press_lat, press_lon;
    // What the press was on: a marker, or the track at a time; with shift
    // on a marker, a drag moves that activity
    int press_act, press_track, press_shift;
    // A command's dot or label the press was on, or -1
    int press_cmd;
    long long press_t;
    // The activity being moved: its fields and first time as the drag
    // began, and how far it has moved
    int move_act;
    long long move_t0, move_delta;
    char move_orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
    // The look from RAO drawn this frame, for the tooltip
    int look;
    long long look_t;
    double look_az, look_el, look_range;
    // A second click on the same pass soon after the first
    double last_click_s;
    int last_click_pass;
    // The Sun's direction, Earth-fixed, easing towards the time of interest
    float sun[3];
    int sun_set;
    // The globe on the GPU, made on first use
    int gpu_ready;
    Model earth;
    Shader shader;
    Texture2D map;
    int loc_sun;
} Orbit3d;

// The agenda as an airport departures board, in place of the timeline
typedef struct
{
    int open;
    Clay_BoundingBox box;
    // The rows' area as last drawn, and how far it is scrolled (CSS px),
    // easing to goal
    float rows_y, rows_h;
    float scroll, goal;
    // Keeps now in sight until the board is scrolled by hand; jump there
    // (rather than ease) on the next frame
    int follow, jump;
    // The command under the pointer, and the one a press began on; a
    // press that moves drags the board
    int hover, press, dragging;
    float press_x, press_y, press_scroll;
    // GetTime() from which the tooltip may show: it hides while the board
    // scrolls, and comes back once it has been still a moment
    double tip_at;
} Board;

typedef struct
{
    int running;
    Screen screen;
    Input in;
    Fonts fonts;
    Orbit orbit;
    PlanModel model;
    Timeline tl;
    TextEdit edit;
    Ui ui;
    Orbit3d o3;
    Board board;
    Record record;
    char version[96];
} State;

#endif // STRUCTS_H
