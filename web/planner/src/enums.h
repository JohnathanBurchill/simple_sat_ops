#ifndef ENUMS_H
#define ENUMS_H

// The copy buttons, as the page knows them (js_set_copy_hot): the agenda
// text, the sheet table in the top bar and in the sheet view, the picture
typedef enum
{
    COPY_SLOT_TEXT,
    COPY_SLOT_SHEET,
    COPY_SLOT_SHEET_VIEW,
    COPY_SLOT_PICTURE,
    COPY_SLOT_COUNT
} CopySlot;

// Font families, the fontId in Clay's text configs
typedef enum
{
    FONT_SANS,
    FONT_SANS_SEMI,
    FONT_SANS_BOLD,
    FONT_MONO
} FontFamily;

// The rows of the timeline, top to bottom
typedef enum
{
    LANE_PASSES,
    LANE_SUN,
    LANE_REGIONS_N,
    LANE_REGIONS_S,
    LANE_K_PREAMBLE,
    LANE_K_BEACON,
    LANE_K_ADCS,
    LANE_K_MPI,
    LANE_K_GNSS,
    LANE_K_CAMERA,
    LANE_K_DOWNLINK,
    LANE_K_RAW,
    LANE_TOTAL
} Lane;

// What the pointer is over in the timeline
typedef enum
{
    HIT_NONE,
    HIT_PASS,
    HIT_SHADOW,
    HIT_XING,
    HIT_ACT,
    HIT_ENTRY,
    HIT_FINDING
} HitKind;

// What a press in the timeline turned into
typedef enum
{
    DRAG_NONE,
    DRAG_PRESS,
    DRAG_PAN,
    DRAG_MOVE_ACT,
    DRAG_OVERVIEW
} DragMode;

typedef enum
{
    MODAL_NONE,
    MODAL_PREVIEW,
    MODAL_HELP
} Modal;

typedef enum
{
    TAB_AGENDA,
    TAB_FINDINGS,
    // The agenda file as Save writes it, plan lines and all
    TAB_FILE,
    TAB_COUNT
} BottomTab;

// Which text box has the keyboard
typedef enum
{
    EDIT_NONE,
    EDIT_FIELD,
    EDIT_TITLE
} EditTarget;

// What a Clay custom element draws
typedef enum
{
    CUSTOM_TIMELINE,
    CUSTOM_LOGO,
    CUSTOM_TEXTVIEW,
    CUSTOM_EDITBOX,
    CUSTOM_SPINNER,
    CUSTOM_ELBAR,
    CUSTOM_TOGGLE,
    CUSTOM_IMAGE_FIT,
    CUSTOM_ORBIT3D,
    CUSTOM_SLIDER,
    CUSTOM_BOARD,
    CUSTOM_ARROW,
    // A line of text cut to the element's width
    CUSTOM_TEXT_FIT
} CustomKind;

// What a time picked on the 3D orbit's track rounds to: the clock steps
// round to the wall clock, as the timeline's drags do; the half orbit,
// orbit and day count from the uplink pass's LOS
typedef enum
{
    SNAP_30S,
    SNAP_1M,
    SNAP_2M,
    SNAP_5M,
    SNAP_10M,
    SNAP_30M,
    SNAP_HALF_ORBIT,
    SNAP_ORBIT,
    SNAP_DAY,
    SNAP_COUNT
} SnapStep;

// What a press in the 3D orbit view turned into
typedef enum
{
    O3_DRAG_NONE,
    O3_DRAG_PRESS,
    O3_DRAG_TURN,
    // Shift-dragging an activity's marker along the track
    O3_DRAG_MOVE
} Orbit3dDrag;

typedef enum
{
    BTN_GHOST,
    BTN_PRIMARY,
    BTN_DANGER,
    BTN_SUBTLE
} ButtonStyle;

typedef enum
{
    CURSOR_DEFAULT,
    CURSOR_POINTER,
    CURSOR_TEXT,
    CURSOR_GRAB,
    CURSOR_GRABBING
} Cursor;

#endif // ENUMS_H
