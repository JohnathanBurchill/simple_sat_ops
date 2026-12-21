#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <GLES2/gl2.h>

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"

#include "board.h"
#include "gfx.h"
#include "model.h"
#include "orbit.h"
#include "orbit3d.h"
#include "prediction.h"
#include "timeline.h"
#include "ui.h"

#define DOUBLE_CLICK_S 0.35
#define DEG (M_PI / 180.0)

// The globe's mesh: rings of latitude from pole to pole, and meridians
#define GLOBE_RINGS 48
#define GLOBE_SEGS 96


// The globe, lit from where the Sun stands at the time of interest: the
// night side at a quarter of the day's brightness, with a soft terminator
// about six degrees of the Sun's elevation either way (as the desktop
// viewers' globe draws it)
static const char *const EARTH_VS =
    "#version 100\n"
    "attribute vec3 vertexPosition;\n"
    "attribute vec2 vertexTexCoord;\n"
    "uniform mat4 mvp;\n"
    "varying vec2 fragTexCoord;\n"
    "varying vec3 fragNormal;\n"
    "void main()\n"
    "{\n"
    "    fragTexCoord = vertexTexCoord;\n"
    "    fragNormal = vertexPosition;\n"
    "    gl_Position = mvp * vec4(vertexPosition, 1.0);\n"
    "}\n";

static const char *const EARTH_FS =
    "#version 100\n"
    "precision mediump float;\n"
    "varying vec2 fragTexCoord;\n"
    "varying vec3 fragNormal;\n"
    "uniform sampler2D texture0;\n"
    "uniform vec4 colDiffuse;\n"
    "uniform vec3 sunDir;\n"
    "void main()\n"
    "{\n"
    "    float s = dot(normalize(fragNormal), sunDir);\n"
    "    float day = smoothstep(-0.10, 0.10, s);\n"
    "    vec3 c = texture2D(texture0, fragTexCoord).rgb * colDiffuse.rgb;\n"
    "    gl_FragColor = vec4(c * mix(0.24, 1.0, day), 1.0);\n"
    "}\n";

// ---- the orbit ---------------------------------------------------------------------------

long long orbit3d_period_ms(const State *state)
{
    const Orbit *o = &state->orbit;
    // Card 2, columns 53-63: revolutions a day
    if (o->loaded != 1 || strlen(o->l2) < 63) return 0;
    char mm[12] = { 0 };
    memcpy(mm, o->l2 + 52, 11);
    double n = atof(mm);
    return n > 0.0 ? llround(86400000.0 / n) : 0;
}

const char *orbit3d_snap_label(SnapStep s)
{
    static const char *const label[SNAP_COUNT] = { "30 s", "1 m", "2 m", "5 m", "10 m", "30 m", "\xC2\xBD orbit", "orbit", "day" };
    return s >= 0 && s < SNAP_COUNT ? label[s] : "";
}

// An inertial (TEME) vector turned Earth-fixed by Greenwich sidereal time
static void eci_to_ecef(double jd, double x, double y, double z, double out[3])
{
    double g = ThetaG_JD(jd);
    double cg = cos(g), sg = sin(g);
    out[0] = cg * x + sg * y;
    out[1] = -sg * x + cg * y;
    out[2] = z;
}

// The stretch of orbit the view shows: the timeline's window, widened
// about its middle to at least an orbit, inside the week worked out
static void track_window(State *state, long long *ta, long long *tb)
{
    const Timeline *tl = &state->tl;
    const Orbit *o = &state->orbit;
    double a = tl->goal_t0, b = tl->goal_t1;
    double p = (double) orbit3d_period_ms(state);
    if (b - a < p) {
        double c = 0.5 * (a + b);
        a = c - p / 2;
        b = c + p / 2;
    }
    if (a < (double) o->t0_ms) {
        b += (double) o->t0_ms - a;
        a = (double) o->t0_ms;
    }
    if (b > (double) o->t1_ms) {
        a -= b - (double) o->t1_ms;
        b = (double) o->t1_ms;
    }
    if (a < (double) o->t0_ms) a = (double) o->t0_ms;
    *ta = (long long) a;
    *tb = (long long) b;
}

// The track sampled again when its window or the elements change
static void sample_track(State *state)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    long long ta, tb;
    track_window(state, &ta, &tb);
    if (v->n >= 2 && ta == v->ta && tb == v->tb && v->epoch_ms == o->epoch_ms) return;
    long long span = tb - ta;
    if (span <= 0) {
        v->n = 0;
        return;
    }
    int n = (int) (span / O3_MIN_STEP_MS) + 1;
    if (n > O3_MAX_PTS) n = O3_MAX_PTS;
    if (n < 2) n = 2;
    for (int i = 0; i < n; i++) {
        long long t = ta + (long long) llround((double) span * i / (n - 1));
        double jd = ms_to_jd(t);
        update_satellite_position(&o->ctx.pred, jd);
        const vector_t *p = &o->ctx.pred.satellite_ephem.position;
        double e[3];
        eci_to_ecef(jd, p->x, p->y, p->z, e);
        v->t[i] = t;
        for (int k = 0; k < 3; k++) v->p[i][k] = (float) (e[k] / EARTH_KM);
    }
    v->ta = ta;
    v->tb = tb;
    v->epoch_ms = o->epoch_ms;
    v->n = n;
}

// The track's position at t, on the straight line between the samples
// either side (so a marker sits on the track as drawn). 0 outside it.
static int track_at(const Orbit3d *v, long long t, float out[3])
{
    if (v->n < 2 || t < v->ta || t > v->tb) return 0;
    double f = (double) (t - v->ta) / (double) (v->tb - v->ta) * (double) (v->n - 1);
    int k = (int) f;
    if (k > v->n - 2) k = v->n - 2;
    if (k < 0) k = 0;
    double dt = (double) (v->t[k + 1] - v->t[k]);
    float u = dt > 0 ? (float) ((double) (t - v->t[k]) / dt) : 0.0f;
    for (int i = 0; i < 3; i++) out[i] = v->p[k][i] + (v->p[k + 1][i] - v->p[k][i]) * u;
    return 1;
}

static int is_uplink(const State *state, int pass)
{
    return state->model.plan.aos_ms && state->orbit.passes[pass].aos_ms / 1000 * 1000 == state->model.plan.aos_ms;
}

// The time t snaps to, inside [lo, hi]: the nearer step of the chosen
// size, else the other one. The clock steps round to the wall clock; the
// half orbit, orbit and day count from the uplink pass's LOS. Returns 0,
// or -1 with *why saying why there is none.
static int snap_time(State *state, long long t, long long lo, long long hi, long long *out, const char **why)
{
    static const long long clock_ms[] = { 30000, 60000, 120000, 300000, 600000, 1800000 };
    SnapStep s = state->o3.snap;
    long long base = 0, step;
    if (s < SNAP_HALF_ORBIT) {
        step = clock_ms[s];
    } else {
        base = state->model.plan.los_ms;
        if (base == 0) {
            *why = "Choose an uplink pass first: this snap counts from its LOS";
            return -1;
        }
        long long p = orbit3d_period_ms(state);
        step = s == SNAP_DAY ? 86400000LL : s == SNAP_ORBIT ? p : p / 2;
        if (step <= 0) {
            *why = "No orbital period without a TLE";
            return -1;
        }
    }
    long long k = (long long) floor((double) (t - base) / (double) step);
    long long a = base + k * step, b = a + step;
    long long near = t - a <= b - t ? a : b, far = near == a ? b : a;
    // Whole seconds, as the plan keeps its times
    near = (near + 500) / 1000 * 1000;
    far = (far + 500) / 1000 * 1000;
    if (near >= lo && near <= hi) {
        *out = near;
        return 0;
    }
    if (far >= lo && far <= hi) {
        *out = far;
        return 0;
    }
    *why = "No step of this size from the uplink LOS falls on the track shown: move along the orbit, or snap finer";
    return -1;
}

// ---- the camera and the globe ---------------------------------------------------------

static void camera(Orbit3d *v)
{
    if (v->cam_dist <= 0) {
        // Over RAO, a little to the south, so the northern auroral zone shows
        v->cam_dist = O3_DIST_START;
        v->cam_lat = v->axis_lock ? 0.0 : 38.0;
        v->cam_lon = RAO_LONGITUDE;
    }
    double la = v->cam_lat * DEG, lo = v->cam_lon * DEG, d = v->cam_dist;
    v->eye = (Vector3) { (float) (d * cos(la) * cos(lo)), (float) (d * cos(la) * sin(lo)), (float) (d * sin(la)) };
    // Up: north as the camera sees it (the meridian's direction there),
    // turned by the roll towards the screen's right, which is east
    double r = v->cam_roll * DEG;
    double north[3] = { -sin(la) * cos(lo), -sin(la) * sin(lo), cos(la) };
    double east[3] = { -sin(lo), cos(lo), 0.0 };
    Vector3 up = { (float) (cos(r) * north[0] + sin(r) * east[0]), (float) (cos(r) * north[1] + sin(r) * east[1]), (float) (cos(r) * north[2] + sin(r) * east[2]) };
    v->view = MatrixLookAt(v->eye, (Vector3) { 0, 0, 0 }, up);
    double aspect = v->box.height > 0 ? v->box.width / v->box.height : 1.0;
    v->proj = MatrixPerspective(O3_FOV_DEG * DEG, aspect, 0.02, 40.0);
    v->view_proj = MatrixMultiply(v->view, v->proj);
}

// The Earth's radius on the screen, CSS pixels
static float earth_px(const Orbit3d *v)
{
    double a = asin(1.0 / v->cam_dist);
    return (float) (tan(a) / tan(O3_FOV_DEG * DEG / 2) * v->box.height / 2);
}

// Where an Earth-fixed point lands, CSS pixels; *hidden is set when the
// Earth stands between it and the camera
static Vector2 project(const Orbit3d *v, const float p[3], int *hidden)
{
    Quaternion q = QuaternionTransform((Quaternion) { p[0], p[1], p[2], 1.0f }, v->view_proj);
    float w = fabsf(q.w) > 1e-6f ? q.w : 1e-6f;
    Vector2 s = { v->box.x + (q.x / w + 1.0f) * 0.5f * v->box.width, v->box.y + (1.0f - q.y / w) * 0.5f * v->box.height };
    if (hidden) {
        // Does the ray from the eye meet the Earth (radius 1) before p?
        float d[3] = { p[0] - v->eye.x, p[1] - v->eye.y, p[2] - v->eye.z };
        float a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        float b = 2.0f * (v->eye.x * d[0] + v->eye.y * d[1] + v->eye.z * d[2]);
        float c = v->eye.x * v->eye.x + v->eye.y * v->eye.y + v->eye.z * v->eye.z - 1.0f;
        float disc = b * b - 4.0f * a * c;
        *hidden = 0;
        if (disc > 0.0f && a > 0.0f) {
            float s1 = (-b - sqrtf(disc)) / (2.0f * a);
            *hidden = s1 > 0.0f && s1 < 1.0f;
        }
    }
    return s;
}

// A sphere of rings and meridians, its texture the equirectangular map:
// u from 180 W to 180 E, v from the north pole down. Wound counter-
// clockwise seen from outside, so the back of the globe is culled.
static Mesh globe_mesh(void)
{
    Mesh m = { 0 };
    int cols = GLOBE_SEGS + 1;
    m.vertexCount = (GLOBE_RINGS + 1) * cols;
    m.triangleCount = GLOBE_RINGS * GLOBE_SEGS * 2;
    m.vertices = RL_CALLOC((size_t) m.vertexCount * 3, sizeof(float));
    m.normals = RL_CALLOC((size_t) m.vertexCount * 3, sizeof(float));
    m.texcoords = RL_CALLOC((size_t) m.vertexCount * 2, sizeof(float));
    m.indices = RL_CALLOC((size_t) m.triangleCount * 3, sizeof(unsigned short));
    for (int i = 0; i <= GLOBE_RINGS; i++) {
        double lat = M_PI / 2 - M_PI * i / GLOBE_RINGS;
        for (int j = 0; j <= GLOBE_SEGS; j++) {
            double lon = -M_PI + 2 * M_PI * j / GLOBE_SEGS;
            int k = i * cols + j;
            float p[3] = { (float) (cos(lat) * cos(lon)), (float) (cos(lat) * sin(lon)), (float) sin(lat) };
            for (int c = 0; c < 3; c++) m.vertices[3 * k + c] = m.normals[3 * k + c] = p[c];
            m.texcoords[2 * k] = (float) j / GLOBE_SEGS;
            m.texcoords[2 * k + 1] = (float) i / GLOBE_RINGS;
        }
    }
    int n = 0;
    for (int i = 0; i < GLOBE_RINGS; i++) {
        for (int j = 0; j < GLOBE_SEGS; j++) {
            unsigned short a = (unsigned short) (i * cols + j), b = (unsigned short) ((i + 1) * cols + j);
            unsigned short c = (unsigned short) (b + 1), d = (unsigned short) (a + 1);
            unsigned short tri[6] = { a, b, c, a, c, d };
            memcpy(m.indices + n, tri, sizeof tri);
            n += 6;
        }
    }
    UploadMesh(&m, false);
    return m;
}

static void gpu_init(State *state)
{
    Orbit3d *v = &state->o3;
    v->gpu_ready = 1;
    v->earth = LoadModelFromMesh(globe_mesh());
    v->shader = LoadShaderFromMemory(EARTH_VS, EARTH_FS);
    v->loc_sun = GetShaderLocation(v->shader, "sunDir");
    v->earth.materials[0].shader = v->shader;
    Image img = LoadImage(EARTH_MAP_PATH);
    if (img.data != NULL) {
        v->map = LoadTextureFromImage(img);
        UnloadImage(img);
        GenTextureMipmaps(&v->map);
        SetTextureFilter(v->map, TEXTURE_FILTER_TRILINEAR);
        // Round the globe east to west, but not over the poles
        rlTextureParameters(v->map.id, RL_TEXTURE_WRAP_T, RL_TEXTURE_WRAP_CLAMP);
        v->earth.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = v->map;
    } else {
        // Without its map the globe is the ocean's blue
        v->earth.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = (Color) { 40, 70, 120, 255 };
    }
}

// The moment the globe is lit for: under the pointer, else where the menu
// was opened, else now, else the middle of the track
static long long focus_time(State *state)
{
    Orbit3d *v = &state->o3;
    if (state->ui.menu_open) return state->ui.menu_t;
    if (v->hover_track) return v->hover_snap_ok ? v->hover_snap : v->hover_t;
    long long now = now_ms();
    if (now >= v->ta && now <= v->tb) return now;
    return (v->ta + v->tb) / 2;
}

static void update_sun(State *state)
{
    Orbit3d *v = &state->o3;
    double jd = ms_to_jd(focus_time(state));
    vector_t s = { 0 };
    Calculate_Solar_Position(jd, &s);
    double e[3];
    eci_to_ecef(jd, s.x, s.y, s.z, e);
    double r = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
    if (r <= 0) return;
    float goal[3] = { (float) (e[0] / r), (float) (e[1] / r), (float) (e[2] / r) };
    float k = v->sun_set ? 1.0f - expf(-GetFrameTime() * 10.0f) : 1.0f;
    float n = 0;
    for (int i = 0; i < 3; i++) {
        v->sun[i] += (goal[i] - v->sun[i]) * k;
        n += v->sun[i] * v->sun[i];
    }
    n = sqrtf(n);
    if (n > 0) for (int i = 0; i < 3; i++) v->sun[i] /= n;
    v->sun_set = 1;
}

void orbit3d_sun_left(State *state)
{
    Orbit3d *v = &state->o3;
    if (state->orbit.loaded != 1 || v->n < 2) return;
    long long t = focus_time(state);
    double jd = ms_to_jd(t);
    vector_t s = { 0 };
    Calculate_Solar_Position(jd, &s);
    double e[3];
    eci_to_ecef(jd, s.x, s.y, s.z, e);
    // Straight to the left, the day-night line down the middle: the camera
    // looks along the equator from 90 deg east of the Sun's longitude, with
    // north up turned by the Sun's declination. That leans the Earth's axis
    // as it leans to the Sun (away from it in the northern winter); with
    // north straight up, the Sun would sit off the left by its declination.
    double r = sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
    if (r <= 0) return;
    double sun_lon = atan2(e[1], e[0]) / DEG;
    v->cam_lat = 0.0;
    v->cam_lon = fmod(sun_lon + 90.0 + 540.0, 360.0) - 180.0;
    v->cam_roll = v->axis_lock ? 0.0 : asin(e[2] / r) / DEG;
    char l[40];
    fmt_local(t, "%a %d %b %H:%M L", l, sizeof l);
    ui_toast(state, COL_SUNLIT, "The Sun at the left, as it stands at %s", l);
}

void orbit3d_face_now(State *state)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    if (o->loaded != 1) return;
    double jd = ms_to_jd(now_ms());
    update_satellite_position(&o->ctx.pred, jd);
    const vector_t *p = &o->ctx.pred.satellite_ephem.position;
    double e[3];
    eci_to_ecef(jd, p->x, p->y, p->z, e);
    double lat = atan2(e[2], hypot(e[0], e[1])) / DEG;
    double lon = atan2(e[1], e[0]) / DEG;
    // As far towards a pole as a drag can turn it
    if (lat > 85.0) lat = 85.0;
    if (lat < -85.0) lat = -85.0;
    v->goal_lat = v->axis_lock ? 0.0 : lat;
    v->goal_lon = lon;
    if (v->open && v->cam_dist > 0) {
        v->cam_goal = 1;
    } else {
        // Out of sight: straight there
        if (v->cam_dist <= 0) v->cam_dist = O3_DIST_START;
        v->cam_lat = v->goal_lat;
        v->cam_lon = lon;
        v->cam_goal = 0;
    }
}

void orbit3d_set_axis_lock(State *state, int on)
{
    Orbit3d *v = &state->o3;
    v->axis_lock = on;
    if (!on || v->cam_dist <= 0) return;
    // North up at once, and a turn down to the equator
    v->cam_roll = 0.0;
    v->goal_lat = 0.0;
    v->goal_lon = v->cam_lon;
    v->cam_goal = 1;
}

// A step of the turn to the goal, the short way round in longitude
static void ease_camera(Orbit3d *v)
{
    if (!v->cam_goal) return;
    double k = GetFrameTime() * 7.0;
    if (k > 1.0) k = 1.0;
    double dl = fmod(v->goal_lon - v->cam_lon + 540.0, 360.0) - 180.0;
    double da = v->goal_lat - v->cam_lat;
    if (fabs(dl) < 0.05 && fabs(da) < 0.05) {
        v->cam_lat = v->goal_lat;
        v->cam_lon = v->goal_lon;
        v->cam_goal = 0;
        return;
    }
    v->cam_lon = fmod(v->cam_lon + dl * k + 540.0, 360.0) - 180.0;
    v->cam_lat += da * k;
}

static void draw_globe(State *state)
{
    Orbit3d *v = &state->o3;
    float d = state->screen.dpr;
    // A faint glow of atmosphere round the limb, under the globe
    Vector2 c = { v->box.x + v->box.width / 2, v->box.y + v->box.height / 2 };
    float r = earth_px(v);
    for (int k = 0; k < 8; k++) {
        float a = 0.16f * (1.0f - (float) k / 8.0f);
        DrawRing((Vector2) { c.x * d, c.y * d }, (r + 1.6f * k) * d, (r + 1.6f * (k + 1)) * d, 0, 360, 128, gfx_color(col_alpha(COL_ACCENT, a)));
    }
    // The globe itself, in the panel's own viewport
    rlDrawRenderBatchActive();
    GLint vp[4];
    glGetIntegerv(GL_VIEWPORT, vp);
    int x = (int) lroundf(v->box.x * d), y = (int) lroundf(v->box.y * d);
    int w = (int) lroundf(v->box.width * d), h = (int) lroundf(v->box.height * d);
    Matrix old_proj = rlGetMatrixProjection(), old_view = rlGetMatrixModelview();
    rlViewport(vp[0] + x, vp[1] + vp[3] - y - h, w, h);
    rlSetMatrixProjection(v->proj);
    rlSetMatrixModelview(v->view);
    SetShaderValue(v->shader, v->loc_sun, v->sun, SHADER_UNIFORM_VEC3);
    DrawModel(v->earth, (Vector3) { 0, 0, 0 }, 1.0f, WHITE);
    rlDrawRenderBatchActive();
    rlSetMatrixProjection(old_proj);
    rlSetMatrixModelview(old_view);
    rlViewport(vp[0], vp[1], vp[2], vp[3]);
}

// ---- labels ------------------------------------------------------------------------------
//
// Every label on the globe is queued with how much it matters, then placed
// most important first: where it would sit, else to the right of its
// point, the left, above or below; where every spot would cover one
// already placed, a marker or the caption, or run off the view, it is left
// off. Those that must show (the look's angles, the selected, hovered or
// moving activity) show anyway, on top.

#define O3_MAX_LABELS 512
#define O3_MAX_KEEP 96
#define LABEL_GAP 8.0f

typedef struct
{
    char s[200];
    // The point it labels, and its top left from there where it would sit
    // (centre: centred on the point)
    float x, y, dx, dy;
    int centre;
    int font, size;
    Clay_Color fg;
    // A stripe of colour at its left (alpha 0: none), a dark backing, and
    // a tick's dot at the point, drawn only with the label
    Clay_Color bar;
    int backing, dot;
    int prio, must;
    // The command it names, plus one (0: none), to pick it by its label
    int ref;
    float w, h;
    Rectangle r;
    int placed;
} Label;

static Label labels[O3_MAX_LABELS];
static int n_labels;
// Where no label may go: markers, the caption
static Rectangle keep[O3_MAX_KEEP];
static int n_keep;
// The commands as drawn last frame, to pick: their labels where they were
// placed, and their dots (indices into the model's commands)
#define O3_MAX_CMD_HITS 512
static struct
{
    Rectangle r;
    int cmd;
} cmd_label[O3_MAX_CMD_HITS];
static int n_cmd_label;
static struct
{
    float x, y;
    int cmd;
} cmd_dot[O3_MAX_CMD_HITS];
static int n_cmd_dot;
// The switch that shows or hides the commands, at the globe's top right
static Rectangle cmds_btn;

static void labels_reset(void)
{
    n_labels = 0;
    n_keep = 0;
    n_cmd_label = 0;
    n_cmd_dot = 0;
}

static void label_keep(float x, float y, float w, float h)
{
    if (n_keep < O3_MAX_KEEP) keep[n_keep++] = (Rectangle) { x, y, w, h };
}

static void label_add(State *state, const char *s, const Label *how)
{
    if (n_labels >= O3_MAX_LABELS) return;
    Label *l = &labels[n_labels++];
    *l = *how;
    snprintf(l->s, sizeof l->s, "%s", s);
    int n = (int) strlen(l->s);
    float pad = l->backing ? (l->bar.a > 0 ? 12.0f : 10.0f) : 2.0f;
    l->w = gfx_measure(state, l->font, l->size, l->s, n) + pad;
    l->h = l->backing ? (l->bar.a > 0 ? 18.0f : 16.0f) : (float) l->size + 4.0f;
    if (l->centre) {
        l->dx = -l->w / 2;
        l->dy = -l->h / 2;
    }
    l->placed = 0;
}

static int label_order(const void *a, const void *b)
{
    const Label *x = &labels[*(const int *) a], *y = &labels[*(const int *) b];
    if (x->prio != y->prio) return y->prio - x->prio;
    return *(const int *) a - *(const int *) b;
}

static int label_fits(const Orbit3d *v, Rectangle r, const Rectangle *placed, int n)
{
    float x0 = v->box.x + 6, y0 = v->box.y + 2, x1 = x0 + v->box.width - 12, y1 = y0 + v->box.height - 8;
    if (r.x < x0 || r.y < y0 || r.x + r.width > x1 || r.y + r.height > y1) return 0;
    for (int i = 0; i < n; i++)
        if (CheckCollisionRecs(r, placed[i])) return 0;
    for (int i = 0; i < n_keep; i++)
        if (CheckCollisionRecs(r, keep[i])) return 0;
    return 1;
}

static void label_draw(State *state, const Label *l)
{
    Rectangle r = l->r;
    int n = (int) strlen(l->s);
    if (l->dot) {
        gfx_circle(state, l->x, l->y, 2.4f, COL_BG0);
        gfx_circle(state, l->x, l->y, 1.6f, COL_TEXT);
    }
    if (!l->backing) {
        gfx_text(state, l->font, l->size, r.x + 1, r.y + 1, l->fg, l->s, n);
        return;
    }
    gfx_rrect(state, r.x, r.y, r.width, r.height, l->bar.a > 0 ? 5 : 4, col_alpha(COL_BG0, 0.8f));
    if (l->bar.a > 0) {
        gfx_rect(state, r.x, r.y + 3, 2, r.height - 6, l->bar);
        gfx_text(state, l->font, l->size, r.x + 7, r.y + 2.5f, l->fg, l->s, n);
    } else {
        gfx_text(state, l->font, l->size, r.x + 5, r.y + 1, l->fg, l->s, n);
    }
}

static void labels_flush(State *state)
{
    Orbit3d *v = &state->o3;
    static int order[O3_MAX_LABELS];
    static Rectangle placed[O3_MAX_LABELS];
    int n_placed = 0;
    for (int i = 0; i < n_labels; i++) order[i] = i;
    qsort(order, (size_t) n_labels, sizeof order[0], label_order);
    for (int k = 0; k < n_labels; k++) {
        Label *l = &labels[order[k]];
        float spot[5][2] = {
            { l->dx, l->dy },
            { LABEL_GAP, -l->h / 2 },
            { -LABEL_GAP - l->w, -l->h / 2 },
            { -l->w / 2, -LABEL_GAP - l->h },
            { -l->w / 2, LABEL_GAP },
        };
        for (int s = 0; s < 5 && !l->placed; s++) {
            Rectangle r = { l->x + spot[s][0], l->y + spot[s][1], l->w, l->h };
            if (label_fits(v, r, placed, n_placed)) {
                l->r = r;
                l->placed = 1;
            }
        }
        if (!l->placed && l->must) {
            l->r = (Rectangle) { l->x + l->dx, l->y + l->dy, l->w, l->h };
            l->placed = 1;
        }
        if (l->placed) placed[n_placed++] = l->r;
        if (l->placed && l->ref > 0 && n_cmd_label < O3_MAX_CMD_HITS) {
            cmd_label[n_cmd_label].r = l->r;
            cmd_label[n_cmd_label++].cmd = l->ref - 1;
        }
    }
    // The least important first, so the most important lie on top
    for (int k = n_labels - 1; k >= 0; k--)
        if (labels[order[k]].placed) label_draw(state, &labels[order[k]]);
}

// ---- the track ---------------------------------------------------------------------------

// The track between t0 and t1, where the Earth does not hide it
static void track_range(State *state, long long t0, long long t1, float thick, Clay_Color c)
{
    Orbit3d *v = &state->o3;
    if (t1 < v->ta || t0 > v->tb || t1 <= t0) return;
    if (t0 < v->ta) t0 = v->ta;
    if (t1 > v->tb) t1 = v->tb;
    float p[3];
    int h0, h1;
    track_at(v, t0, p);
    Vector2 a = project(v, p, &h0);
    double f = (double) (t0 - v->ta) / (double) (v->tb - v->ta) * (double) (v->n - 1);
    int k = (int) f + 1;
    for (; k < v->n && v->t[k] < t1; k++) {
        Vector2 b = { v->sx[k], v->sy[k] };
        h1 = v->hidden[k];
        if (!h0 && !h1) gfx_line(state, a.x, a.y, b.x, b.y, thick, c);
        a = b;
        h0 = h1;
    }
    track_at(v, t1, p);
    Vector2 b = project(v, p, &h1);
    if (!h0 && !h1) gfx_line(state, a.x, a.y, b.x, b.y, thick, c);
}

static void draw_track(State *state)
{
    static const Clay_Color rc[MAG_REGION_COUNT] = { COL_CUSP, COL_AURORA, COL_STEVE };
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    // Each activity, first time to last, as a broad band under the track
    for (int a = 0; a < m->plan.n_act && m->ext; a++) {
        if (!m->ext[a].valid || m->ext[a].t1 <= m->ext[a].t0) continue;
        Clay_Color c = kind_color(kind_index(m->plan.act[a].kind));
        track_range(state, m->ext[a].t0, m->ext[a].t1, 10.0f, col_alpha(c, state->ui.selected_act == a ? 0.75f : 0.45f));
    }
    // The track in sunlight, faint where the Earth hides it
    for (int i = 0; i + 1 < v->n; i++) {
        int hid = v->hidden[i] || v->hidden[i + 1];
        gfx_line(state, v->sx[i], v->sy[i], v->sx[i + 1], v->sy[i + 1], hid ? 1.0f : 1.8f, col_alpha(COL_TRACK_SUN, hid ? 0.18f : 1.0f));
    }
    // The Earth's shadow over it: penumbra, then the umbra inside it
    for (int pass = 0; pass < 2; pass++)
        for (int i = 0; i < o->n_shadow; i++) {
            int umbra = o->shadow[i].shadow == SHADOW_UMBRA;
            if ((pass == 1) != umbra) continue;
            track_range(state, jd_to_ms(o->shadow[i].jd0), jd_to_ms(o->shadow[i].jd1), 2.0f, umbra ? COL_TRACK_UMBRA : COL_TRACK_PENUMBRA);
        }
    for (int i = 0; i < o->n_xing; i++)
        track_range(state, jd_to_ms(o->xing[i].jd0), jd_to_ms(o->xing[i].jd1), 4.0f, col_alpha(rc[o->xing[i].region], 0.92f));
    for (int i = 0; i < o->n_passes; i++) {
        const Pass *p = &o->passes[i];
        int up = is_uplink(state, i);
        Clay_Color c = up ? COL_UPLINK : col_alpha(COL_PASS, p->max_el >= MIN_UPLINK_EL ? 0.95f : 0.4f);
        track_range(state, p->aos_ms, p->los_ms, up ? 5.0f : 4.0f, c);
    }
}

static int on_screen(const Orbit3d *v, float x, float y)
{
    return x >= v->box.x && x <= v->box.x + v->box.width && y >= v->box.y && y <= v->box.y + v->box.height;
}

// Times along the track, local, as close as O3_TICK_PX apart where the
// track shows: finer as the view comes in
static void draw_ticks(State *state)
{
    static const long long step_min[] = { 1, 2, 5, 10, 15, 30, 60, 120, 180, 360, 720, 1440 };
    enum { N_STEPS = (int) (sizeof step_min / sizeof step_min[0]) };
    Orbit3d *v = &state->o3;
    // How fast the track crosses the screen where it shows, px a ms
    double len = 0, dur = 0;
    for (int i = 0; i + 1 < v->n; i++) {
        if (v->hidden[i] || v->hidden[i + 1] || !on_screen(v, v->sx[i], v->sy[i])) continue;
        len += hypot(v->sx[i + 1] - v->sx[i], v->sy[i + 1] - v->sy[i]);
        dur += (double) (v->t[i + 1] - v->t[i]);
    }
    if (len <= 0 || dur <= 0) return;
    double px_ms = len / dur;
    long long st = step_min[N_STEPS - 1] * 60000LL;
    for (int i = 0; i < N_STEPS; i++) {
        if ((double) (step_min[i] * 60000LL) * px_ms >= O3_TICK_PX) {
            st = step_min[i] * 60000LL;
            break;
        }
    }
    long long off = (long long) local_offset_s(v->ta) * 1000LL;
    Label how = { .dx = 5, .dy = -19, .font = FONT_SANS_SEMI, .size = FS_TINY, .fg = col_alpha(COL_MUTED, 0.95f), .backing = 1, .dot = 1, .prio = 10 };
    // Only along the stretches that show, so the work stays with the screen
    for (int i = 0; i + 1 < v->n; i++) {
        if (v->hidden[i] || v->hidden[i + 1] || !on_screen(v, v->sx[i], v->sy[i])) continue;
        long long t0 = v->t[i], t1 = v->t[i + 1];
        for (long long t = ((t0 + off + st - 1) / st) * st - off; t < t1; t += st) {
            float p[3];
            int hid;
            if (!track_at(v, t, p)) continue;
            Vector2 s = project(v, p, &hid);
            if (hid) continue;
            char l[24];
            fmt_local(t, st >= 86400000LL ? "%a %d" : "%H:%M", l, sizeof l);
            how.x = s.x;
            how.y = s.y;
            label_add(state, l, &how);
        }
    }
}

// Each pass high enough to uplink on: its highest elevation at its peak
static void draw_pass_labels(State *state)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    for (int i = 0; i < o->n_passes; i++) {
        const Pass *p = &o->passes[i];
        if (p->max_el < MIN_UPLINK_EL || p->peak_ms < v->ta || p->peak_ms > v->tb) continue;
        float q[3];
        int hid;
        if (!track_at(v, p->peak_ms, q)) continue;
        Vector2 s = project(v, q, &hid);
        if (hid) continue;
        int up = is_uplink(state, i);
        char l[32];
        snprintf(l, sizeof l, up ? "UPLINK %.0f\xC2\xB0" : "%.0f\xC2\xB0", p->max_el);
        Label how = { .x = s.x, .y = s.y, .dx = 7, .dy = 3, .font = FONT_SANS_BOLD, .size = FS_TINY, .fg = up ? COL_UPLINK : COL_PASS, .backing = 1, .prio = up ? 60 : 40 };
        label_add(state, l, &how);
    }
}

static void draw_rao(State *state)
{
    Orbit3d *v = &state->o3;
    double la = RAO_LATITUDE * DEG, lo = RAO_LONGITUDE * DEG;
    float p[3] = { (float) (1.001 * cos(la) * cos(lo)), (float) (1.001 * cos(la) * sin(lo)), (float) (1.001 * sin(la)) };
    int hid;
    Vector2 s = project(v, p, &hid);
    if (hid) return;
    gfx_circle(state, s.x, s.y, 4.5f, COL_BG0);
    gfx_circle(state, s.x, s.y, 3.0f, COL_UPLINK);
    label_keep(s.x - 5, s.y - 5, 10, 10);
    Label how = { .x = s.x, .y = s.y, .dx = -14, .dy = 6, .font = FONT_SANS_BOLD, .size = FS_TINY, .fg = COL_UPLINK, .backing = 1, .prio = 65 };
    label_add(state, "RAO", &how);
}

// Each activity's first time as a marker with its label, and each command
// (once by its @tssent) where it runs, as a dot with its time and name.
// The selected, hovered or moving activity's label always shows, and the
// hovered command's; the rest where there is room.
static void draw_activities(State *state)
{
    Orbit3d *v = &state->o3;
    PlanModel *m = &state->model;
    int n = m->plan.n_act;
    if (v->act_cap < n) {
        int cap = n + 16;
        Vector2 *xy = realloc(v->act_xy, (size_t) cap * sizeof *xy);
        if (xy == NULL) return;
        v->act_xy = xy;
        unsigned char *shown = realloc(v->act_shown, (size_t) cap);
        if (shown == NULL) return;
        // None of the new ones has been drawn, so none can be picked yet
        memset(shown + v->act_cap, 0, (size_t) (cap - v->act_cap));
        v->act_shown = shown;
        v->act_cap = cap;
    }
    // The commands dim once they have run
    long long now = now_ms();
    for (int i = 0; i < m->n_cmds && !v->hide_cmds; i++) {
        const Cmd *c = &m->cmds[i];
        float p[3];
        int hid;
        if (c->act >= n || !track_at(v, c->t, p)) continue;
        Vector2 s = project(v, p, &hid);
        if (hid) continue;
        int hov = v->hover_cmd == i;
        float al = c->t <= now ? 0.5f : 1.0f;
        // The record's in the board's amber, the plan's in their activity's colour
        Clay_Color kc = col_alpha(c->act >= 0 ? kind_color(kind_index(m->plan.act[c->act].kind)) : COL_FLAP_INK, al);
        if (hov) gfx_circle(state, s.x, s.y, 5.5f, COL_BG0);
        gfx_circle(state, s.x, s.y, hov ? 4.0f : 2.6f, kc);
        if (n_cmd_dot < O3_MAX_CMD_HITS) {
            cmd_dot[n_cmd_dot].x = s.x;
            cmd_dot[n_cmd_dot].y = s.y;
            cmd_dot[n_cmd_dot++].cmd = i;
        }
        char name[96], t[16], lbl[120];
        board_cmd_name(state, i, name, sizeof name);
        fmt_local(c->t, "%H:%M:%S", t, sizeof t);
        snprintf(lbl, sizeof lbl, "%s %s", t, name);
        Label how = { .x = s.x, .y = s.y, .dx = 6, .dy = -8, .font = FONT_MONO, .size = FS_TINY, .fg = col_alpha(COL_TEXT, hov ? 1.0f : 0.8f * al),
                      .bar = kc, .backing = 1, .prio = hov ? 80 : 30, .must = hov, .ref = i + 1 };
        label_add(state, lbl, &how);
    }
    int sel = state->ui.selected_act;
    int moving = v->drag == O3_DRAG_MOVE ? v->move_act : -1;
    for (int a = 0; a < n; a++) {
        v->act_shown[a] = 0;
        float p[3];
        int hid;
        long long ts = model_act_start(state, a);
        if (ts == 0 || !track_at(v, ts, p)) continue;
        Vector2 s = project(v, p, &hid);
        Clay_Color c = kind_color(kind_index(m->plan.act[a].kind));
        if (hid) {
            gfx_circle(state, s.x, s.y, 3.0f, col_alpha(c, 0.3f));
            continue;
        }
        v->act_xy[a] = s;
        v->act_shown[a] = 1;
        int hov = v->hover_act == a;
        if (a == sel) gfx_circle(state, s.x, s.y, 9.0f, col_alpha(COL_TEXT, 0.9f));
        gfx_circle(state, s.x, s.y, hov ? 7.5f : 6.5f, COL_BG0);
        gfx_circle(state, s.x, s.y, hov ? 5.5f : 4.5f, c);
        label_keep(s.x - 7, s.y - 7, 14, 14);
        char lbl[160], t[24], s2[200];
        timeline_act_label(&m->plan.act[a], lbl, sizeof lbl);
        fmt_local(ts, "%H:%M:%S", t, sizeof t);
        snprintf(s2, sizeof s2, "%s  %s", lbl, t);
        int must = a == sel || hov || a == moving;
        Label how = { .x = s.x, .y = s.y, .dx = 10, .dy = -9, .font = FONT_SANS_SEMI, .size = FS_TINY, .fg = a == sel ? COL_TEXT : col_alpha(COL_TEXT, 0.85f),
                      .bar = c, .backing = 1, .prio = a == moving ? 95 : a == sel ? 90 : hov ? 85 : 50, .must = must };
        label_add(state, s2, &how);
    }
}

static void draw_now(State *state)
{
    Orbit3d *v = &state->o3;
    float p[3];
    int hid;
    if (!track_at(v, now_ms(), p)) return;
    Vector2 s = project(v, p, &hid);
    if (hid) return;
    gfx_circle(state, s.x, s.y, 6.0f, COL_BG0);
    gfx_circle(state, s.x, s.y, 4.5f, COL_NOW);
    label_keep(s.x - 6, s.y - 6, 12, 12);
    Label how = { .x = s.x, .y = s.y, .dx = 8, .dy = -19, .font = FONT_SANS_BOLD, .size = FS_TINY, .fg = COL_NOW, .backing = 1, .prio = 70 };
    label_add(state, "NOW", &how);
}

// A ring where the snapped time falls on the track
static void snap_ring(State *state, long long t)
{
    Orbit3d *v = &state->o3;
    float p[3];
    int hid;
    if (!track_at(v, t, p)) return;
    Vector2 s = project(v, p, &hid);
    gfx_circle(state, s.x, s.y, 8.0f, col_alpha(COL_BG0, hid ? 0.4f : 0.9f));
    gfx_circle(state, s.x, s.y, 6.5f, col_alpha(COL_ACCENT, hid ? 0.4f : 1.0f));
    gfx_circle(state, s.x, s.y, 2.5f, COL_BG0);
}

static int draw_look(State *state, long long t, double *az, double *el, double *range);

void orbit3d_draw(State *state, Clay_BoundingBox box)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    v->box = box;
    float ix = box.x + 6, iy = box.y + 2, iw = box.width - 12, ih = box.height - 8;
    gfx_rrect(state, ix, iy, iw, ih, 8, col_alpha(COL_BG0, 0.65f));
    if (o->loaded != 1) {
        v->n = 0;
        const char *msg = o->loaded == 0 ? "Loading the latest TLE\xE2\x80\xA6" : o->err;
        float tw = gfx_measure(state, FONT_SANS_SEMI, FS_BODY, msg, (int) strlen(msg));
        gfx_text(state, FONT_SANS_SEMI, FS_BODY, box.x + box.width / 2 - tw / 2, box.y + box.height / 2, o->loaded == 0 ? COL_MUTED : COL_ERROR, msg, (int) strlen(msg));
        return;
    }
    if (!v->gpu_ready) gpu_init(state);
    camera(v);
    sample_track(state);
    update_sun(state);
    for (int i = 0; i < v->n; i++) {
        int hid;
        Vector2 s = project(v, v->p[i], &hid);
        v->sx[i] = s.x;
        v->sy[i] = s.y;
        v->hidden[i] = (unsigned char) hid;
    }
    // What the track covers, kept clear of labels
    char a[32], b[32], s[160];
    fmt_local(v->ta, "%a %d %b %H:%M", a, sizeof a);
    fmt_local(v->tb, v->tb - v->ta >= 86400000LL ? "%a %d %b %H:%M L" : "%H:%M L", b, sizeof b);
    long long p = orbit3d_period_ms(state);
    snprintf(s, sizeof s, "%s \xE2\x80\x93 %s  \xC2\xB7  %.1f orbits  \xC2\xB7  snap %s", a, b, p > 0 ? (double) (v->tb - v->ta) / (double) p : 0.0, orbit3d_snap_label(v->snap));
    labels_reset();
    label_keep(ix + 8, iy + 6, gfx_measure(state, FONT_SANS_SEMI, FS_SMALL, s, (int) strlen(s)) + 8, 20);
    const char *cl = "Commands";
    float bw = gfx_measure(state, FONT_SANS_SEMI, FS_SMALL, cl, (int) strlen(cl)) + 30;
    cmds_btn = (Rectangle) { ix + iw - bw - 8, iy + 6, bw, 22 };
    label_keep(cmds_btn.x - 4, cmds_btn.y, cmds_btn.width + 4, cmds_btn.height + 4);
    gfx_clip_push(state, ix, iy, iw, ih);
    draw_globe(state);
    draw_rao(state);
    draw_track(state);
    draw_pass_labels(state);
    draw_activities(state);
    draw_now(state);
    // On a pass under the pointer: the look from RAO, at the snapped time
    // when that is in the pass too, else where the pointer is
    v->look = 0;
    if (v->hover_track && v->hover_cmd < 0 && !state->ui.menu_open && state->ui.modal == MODAL_NONE && v->drag != O3_DRAG_TURN) {
        long long ts = v->hover_snap_ok ? v->hover_snap : v->hover_t;
        long long tl = orbit_pass_during(o, ts) >= 0 ? ts : v->hover_t;
        if (orbit_pass_during(o, tl) >= 0 && draw_look(state, tl, &v->look_az, &v->look_el, &v->look_range)) {
            v->look = 1;
            v->look_t = tl;
        }
    }
    // The times last: they give way to everything else
    draw_ticks(state);
    labels_flush(state);
    // Where the right-click menu will add
    if (state->ui.menu_open) snap_ring(state, state->ui.menu_t);
    gfx_text(state, FONT_SANS_SEMI, FS_SMALL, ix + 12, iy + 10, COL_MUTED, s, (int) strlen(s));
    // The commands' switch: lit while they show
    int on = !v->hide_cmds;
    Rectangle r = cmds_btn;
    gfx_rrect(state, r.x, r.y, r.width, r.height, 6, on ? col_alpha(COL_ACCENT, 0.18f) : v->hover_btn ? COL_CARD_HI : COL_CARD);
    gfx_rrect_line(state, r.x, r.y, r.width, r.height, 6, 1, on ? col_alpha(COL_ACCENT, 0.7f) : COL_BORDER);
    gfx_circle(state, r.x + 11, r.y + r.height / 2, 3.5f, on ? COL_ACCENT : COL_FAINT);
    gfx_text(state, FONT_SANS_SEMI, FS_SMALL, r.x + 20, r.y + 4, on ? COL_ACCENT : COL_MUTED, cl, (int) strlen(cl));
    gfx_clip_pop(state);
}

// ---- input -------------------------------------------------------------------------------

static int in_box(const Orbit3d *v, float x, float y)
{
    return x >= v->box.x && x <= v->box.x + v->box.width && y >= v->box.y && y <= v->box.y + v->box.height;
}

// The camera from (lat0, lon0) turned so the globe moves (dx, dy) on the
// screen: a drag's way, the move turned back by the roll into east and
// north. Exact at the middle of the globe's face, less so towards its rim.
static void turn(Orbit3d *v, double lat0, double lon0, double dx, double dy)
{
    float r = earth_px(v);
    double k = 1.0 / (r > 1.0f ? r : 1.0f) / DEG;
    double cr = cos(v->cam_roll * DEG), sr = sin(v->cam_roll * DEG);
    v->cam_lon = lon0 - (dx * cr - dy * sr) * k;
    v->cam_lat = lat0 + (dx * sr + dy * cr) * k;
    if (v->cam_lat > 85.0) v->cam_lat = 85.0;
    if (v->cam_lat < -85.0) v->cam_lat = -85.0;
    v->cam_lon = fmod(v->cam_lon + 540.0, 360.0) - 180.0;
    // Held over the equator, the axis upright: the globe only spins
    if (v->axis_lock) v->cam_lat = 0.0;
}

// The ground under the screen point (x, y), Earth-fixed, Earth radii.
// 0 off the globe.
static int ground_at(const Orbit3d *v, float x, float y, float out[3])
{
    float nx = (x - v->box.x) / v->box.width * 2.0f - 1.0f;
    float ny = 1.0f - (y - v->box.y) / v->box.height * 2.0f;
    Quaternion q = QuaternionTransform((Quaternion) { nx, ny, 1.0f, 1.0f }, MatrixInvert(v->view_proj));
    if (fabsf(q.w) < 1e-12f) return 0;
    double e[3] = { v->eye.x, v->eye.y, v->eye.z };
    double d[3] = { q.x / q.w - e[0], q.y / q.w - e[1], q.z / q.w - e[2] };
    double dl = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (dl <= 0) return 0;
    for (int k = 0; k < 3; k++) d[k] /= dl;
    // Where the ray from the eye first meets the unit sphere
    double b = e[0] * d[0] + e[1] * d[1] + e[2] * d[2];
    double c = e[0] * e[0] + e[1] * e[1] + e[2] * e[2] - 1.0;
    double disc = b * b - c;
    if (disc < 0) return 0;
    double s = -b - sqrt(disc);
    if (s < 0) return 0;
    for (int k = 0; k < 3; k++) out[k] = (float) (e[k] + s * d[k]);
    return 1;
}

// Zoom by f (below 1: in), keeping what is under the pointer where it
// is: the track's point when the pointer is on the track, else the
// ground; off the globe, the view closes in on its middle. The turn that
// keeps the point in place is found a few steps at a time.
static void zoom_at(State *state, float x, float y, double f)
{
    Orbit3d *v = &state->o3;
    float a[3];
    int have = 0, hid;
    Vector2 goal = { x, y };
    if (v->hover_track && track_at(v, v->hover_t, a)) {
        goal = project(v, a, &hid);
        have = !hid;
    }
    if (!have) have = ground_at(v, x, y, a);
    v->cam_goal = 0;
    v->cam_dist = 1.0 + (v->cam_dist - 1.0) * f;
    if (v->cam_dist < O3_DIST_MIN) v->cam_dist = O3_DIST_MIN;
    if (v->cam_dist > O3_DIST_MAX) v->cam_dist = O3_DIST_MAX;
    camera(v);
    for (int i = 0; have && i < 8; i++) {
        Vector2 s = project(v, a, &hid);
        float ex = s.x - goal.x, ey = s.y - goal.y;
        if (hid || ex * ex + ey * ey < 0.25f) break;
        turn(v, v->cam_lat, v->cam_lon, -ex, -ey);
        camera(v);
    }
}

static void pick(State *state, float x, float y, int markers);

// The activity under a shift-drag follows the pointer along the track,
// its first time to the snapped time there; the globe stays still
static void move_to_pointer(State *state)
{
    Orbit3d *v = &state->o3;
    Input *in = &state->in;
    pick(state, in->x, in->y, 0);
    if (!v->hover_track) return;
    long long t = v->hover_snap_ok ? v->hover_snap : (v->hover_t + 500) / 1000 * 1000;
    long long delta = t - v->move_t0;
    if (delta == v->move_delta) return;
    v->move_delta = delta;
    model_shift_activity(state, v->move_act, v->move_orig, delta);
}

static void move_begin(State *state)
{
    Orbit3d *v = &state->o3;
    PlanModel *m = &state->model;
    int a = v->press_act;
    v->drag = O3_DRAG_MOVE;
    v->move_act = a;
    v->move_t0 = model_act_start(state, a);
    v->move_delta = 0;
    memcpy(v->move_orig, m->plan.act[a].val, sizeof v->move_orig);
    ui_select(state, a, -1);
}

void orbit3d_step(State *state, int dir)
{
    long long p = orbit3d_period_ms(state);
    if (p <= 0) return;
    double d = (double) (dir < 0 ? -p : p);
    timeline_goto(state, state->tl.goal_t0 + d, state->tl.goal_t1 + d);
}

int orbit3d_orbits(const State *state)
{
    const Orbit3d *v = &state->o3;
    long long p = orbit3d_period_ms(state);
    if (p <= 0 || v->tb <= v->ta) return 1;
    int n = (int) llround((double) (v->tb - v->ta) / (double) p);
    return n < 1 ? 1 : n;
}

void orbit3d_set_orbits(State *state, int n)
{
    Orbit3d *v = &state->o3;
    long long p = orbit3d_period_ms(state);
    if (p <= 0 || v->tb <= v->ta) return;
    if (n < 1) n = 1;
    if (n > O3_MAX_ORBITS) n = O3_MAX_ORBITS;
    // From the start of the stretch shown, so the orbits it had stay
    timeline_goto(state, (double) v->ta, (double) v->ta + (double) n * (double) p);
}

// What is at (x, y), as last drawn: an activity's marker (when markers is
// set), else the nearest point of the track in front of the Earth, its
// time, and the time that snaps to
static void pick(State *state, float x, float y, int markers)
{
    Orbit3d *v = &state->o3;
    PlanModel *m = &state->model;
    v->hover_act = -1;
    v->hover_cmd = -1;
    v->hover_track = 0;
    v->hover_snap_ok = 0;
    v->hover_why = NULL;
    if (markers) {
        float best = O3_MARKER_PICK_PX * O3_MARKER_PICK_PX;
        int sel = state->ui.selected_act;
        for (int a = 0; a < m->plan.n_act && a < v->act_cap; a++) {
            if (!v->act_shown[a]) continue;
            float dx = x - v->act_xy[a].x, dy = y - v->act_xy[a].y, d2 = dx * dx + dy * dy;
            if (d2 < best || (d2 <= best && a == sel)) {
                best = d2;
                v->hover_act = a;
            }
        }
        if (v->hover_act >= 0) return;
        // A command, by its label or its dot; the track under it is still
        // picked, so a right-click there adds as anywhere on the track
        if (!v->hide_cmds) {
            for (int i = 0; i < n_cmd_label && v->hover_cmd < 0; i++)
                if (CheckCollisionPointRec((Vector2) { x, y }, cmd_label[i].r)) v->hover_cmd = cmd_label[i].cmd;
            float bd = O3_CMD_PICK_PX * O3_CMD_PICK_PX;
            int near = -1;
            for (int i = 0; i < n_cmd_dot; i++) {
                float dx = x - cmd_dot[i].x, dy = y - cmd_dot[i].y, d2 = dx * dx + dy * dy;
                if (d2 < bd) {
                    bd = d2;
                    near = cmd_dot[i].cmd;
                }
            }
            if (v->hover_cmd < 0) v->hover_cmd = near;
            if (v->hover_cmd >= m->n_cmds) v->hover_cmd = -1;
        }
    }
    float best = O3_PICK_PX * O3_PICK_PX, bu = 0;
    int bk = -1;
    for (int k = 0; k + 1 < v->n; k++) {
        if (v->hidden[k] || v->hidden[k + 1]) continue;
        float ax = v->sx[k], ay = v->sy[k], ex = v->sx[k + 1] - ax, ey = v->sy[k + 1] - ay;
        float l2 = ex * ex + ey * ey;
        float u = l2 > 0 ? ((x - ax) * ex + (y - ay) * ey) / l2 : 0.0f;
        if (u < 0) u = 0;
        if (u > 1) u = 1;
        float dx = ax + u * ex - x, dy = ay + u * ey - y, d2 = dx * dx + dy * dy;
        if (d2 < best) {
            best = d2;
            bk = k;
            bu = u;
        }
    }
    if (bk < 0) return;
    v->hover_track = 1;
    v->hover_t = v->t[bk] + llround((double) bu * (double) (v->t[bk + 1] - v->t[bk]));
    v->hover_snap_ok = snap_time(state, v->hover_t, v->ta, v->tb, &v->hover_snap, &v->hover_why) == 0;
}

// A right click on the track opens the menu of activities to add at the
// snapped time there; an MPI run added snaps to the crossing or the umbra
// under it, and a pass under the pointer can be made the uplink one
static void open_menu(State *state, float x, float y)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    Ui *u = &state->ui;
    pick(state, x, y, 0);
    if (!v->hover_track) return;
    if (!v->hover_snap_ok) {
        ui_toast(state, COL_WARN, "%s", v->hover_why);
        return;
    }
    u->menu_open = 1;
    u->menu_x = x;
    u->menu_y = y;
    u->menu_t = v->hover_snap;
    int xi = orbit_xing_at(o, u->menu_t), ui = orbit_umbra_at(o, u->menu_t);
    u->menu_hit = xi >= 0 ? HIT_XING : ui >= 0 ? HIT_SHADOW : HIT_NONE;
    u->menu_index = xi >= 0 ? xi : ui;
    int p = orbit_pass_during(o, v->hover_t);
    u->menu_pass = p >= 0 && o->passes[p].max_el >= MIN_UPLINK_EL && !is_uplink(state, p) ? p : -1;
}

static void click(State *state)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    if (v->press_act >= 0 && v->press_act < m->plan.n_act) {
        ui_select(state, v->press_act, -1);
        return;
    }
    if (v->press_cmd >= 0 && v->press_cmd < m->n_cmds) {
        int a = m->cmds[v->press_cmd].act;
        ui_select(state, a >= 0 && a < m->plan.n_act ? a : -1, -1);
        return;
    }
    if (!v->press_track) {
        ui_select(state, -1, -1);
        return;
    }
    long long t = v->press_t;
    // An MPI run selected: a crossing or umbra clicked aims it there, as
    // on the timeline
    int sel = state->ui.selected_act;
    if (sel >= 0 && sel < m->plan.n_act && strcmp(m->plan.act[sel].kind->name, "mpi_run") == 0) {
        int x = orbit_xing_at(o, t), u = orbit_umbra_at(o, t);
        if (x >= 0 || u >= 0) {
            timeline_snap_selected(state, x >= 0 ? HIT_XING : HIT_SHADOW, x >= 0 ? x : u);
            return;
        }
    }
    int p = orbit_pass_during(o, t);
    if (p < 0) {
        v->last_click_pass = -1;
        ui_select(state, -1, -1);
        return;
    }
    int dbl = v->last_click_pass == p && state->in.time_s - v->last_click_s < DOUBLE_CLICK_S;
    v->last_click_pass = p;
    v->last_click_s = state->in.time_s;
    if (dbl && o->passes[p].max_el >= MIN_UPLINK_EL) {
        model_set_uplink(state, &o->passes[p]);
        char d[32];
        fmt_local(o->passes[p].aos_ms, "%a %d %b %H:%M L", d, sizeof d);
        ui_toast(state, COL_UPLINK, "Uplink pass set: %s", d);
    }
    ui_select(state, -1, p);
}

void orbit3d_input(State *state)
{
    Orbit3d *v = &state->o3;
    Input *in = &state->in;
    Timeline *tl = &state->tl;
    if (!v->open || v->box.width <= 0 || state->orbit.loaded != 1 || v->n < 2) {
        v->drag = O3_DRAG_NONE;
        v->hover_act = -1;
        v->hover_cmd = -1;
        v->hover_btn = 0;
        v->hover_track = 0;
        return;
    }
    ease_camera(v);
    if (state->ui.modal != MODAL_NONE) {
        v->drag = O3_DRAG_NONE;
        state->ui.menu_open = 0;
        v->hover_act = -1;
        v->hover_cmd = -1;
        v->hover_btn = 0;
        v->hover_track = 0;
        return;
    }
    // A right click on the track opens the menu (another one moves it);
    // while it is open the view is still
    if (in->right_pressed && v->drag == O3_DRAG_NONE && in_box(v, in->right_x, in->right_y)) open_menu(state, in->right_x, in->right_y);
    if (state->ui.menu_open) return;
    int inside = in_box(v, in->x, in->y);
    // The commands' switch, on the globe: pressed, it shows or hides them
    v->hover_btn = inside && v->drag == O3_DRAG_NONE && CheckCollisionPointRec((Vector2) { in->x, in->y }, cmds_btn);
    if (v->hover_btn && in->pressed && !in->taken) {
        in->taken = 1;
        v->hide_cmds = !v->hide_cmds;
    }
    if (v->drag == O3_DRAG_MOVE) {
        // The drag picks the track itself, past the marker it moves
    } else if (inside && !v->hover_btn && v->drag != O3_DRAG_TURN) {
        pick(state, in->x, in->y, 1);
    } else {
        v->hover_act = -1;
        v->hover_cmd = -1;
        v->hover_track = 0;
    }
    // Scroll zooms towards the pointer; sideways, or with shift, it moves
    // along the orbit, taking the timeline's window with it. A pinch
    // (ctrl) zooms.
    if (inside && v->drag == O3_DRAG_NONE && (in->wheel_x != 0 || in->wheel_y != 0)) {
        float wx = in->wheel_x, wy = in->wheel_y;
        if (in->shift && wx == 0) {
            wx = -wy;
            wy = 0;
        }
        if (!in->ctrl && fabsf(wx) > fabsf(wy)) {
            double span = v->tb - v->ta;
            double d = (double) wx * span * 0.06;
            timeline_goto(state, tl->goal_t0 + d, tl->goal_t1 + d);
        } else if (wy != 0) {
            zoom_at(state, in->x, in->y, exp(-(double) wy * 0.15));
        }
    }
    if (in->pressed && inside && !in->taken && v->drag == O3_DRAG_NONE) {
        in->taken = 1;
        v->drag = O3_DRAG_PRESS;
        v->press_x = in->x;
        v->press_y = in->y;
        v->cam_goal = 0;
        v->press_lat = v->cam_lat;
        v->press_lon = v->cam_lon;
        v->press_act = v->hover_act;
        v->press_cmd = v->hover_cmd;
        v->press_track = v->hover_track;
        v->press_t = v->hover_t;
        v->press_shift = in->shift;
    }
    // Past the threshold a press turns the globe, or with shift on a
    // marker moves that activity
    if (v->drag == O3_DRAG_PRESS && (in->down || in->released)) {
        float dx = in->x - v->press_x, dy = in->y - v->press_y;
        if (dx * dx + dy * dy > DRAG_THRESHOLD_PX * DRAG_THRESHOLD_PX) {
            PlanModel *m = &state->model;
            int a = v->press_act;
            if (v->press_shift && a >= 0 && a < m->plan.n_act && model_act_start(state, a) != 0) move_begin(state);
            else v->drag = O3_DRAG_TURN;
        }
    }
    if (v->drag == O3_DRAG_TURN && (in->down || in->released))
        turn(v, v->press_lat, v->press_lon, (double) (in->x - v->press_x), (double) (in->y - v->press_y));
    if (v->drag == O3_DRAG_MOVE && (in->down || in->released)) move_to_pointer(state);
    if (in->released) {
        if (v->drag == O3_DRAG_PRESS) click(state);
        if (v->drag == O3_DRAG_MOVE && v->move_delta != 0) {
            char d[32];
            fmt_dur((double) v->move_delta / 1000.0, d, sizeof d);
            ui_toast(state, COL_ACCENT, "Moved %s %s", v->move_delta > 0 ? "later by" : "earlier by", d[0] == '-' ? d + 1 : d);
        }
        v->drag = O3_DRAG_NONE;
    }
}

// ---- overlay -----------------------------------------------------------------------------

// The straight line from a to b (Earth-fixed, Earth radii) in pieces, each
// drawn where the Earth does not hide it
static void line3(State *state, const double a[3], const double b[3], float thick, Clay_Color c)
{
    Orbit3d *v = &state->o3;
    enum { PIECES = 12 };
    Vector2 prev = { 0 };
    int prev_hid = 1;
    for (int i = 0; i <= PIECES; i++) {
        double f = (double) i / PIECES;
        float p[3] = { (float) (a[0] + (b[0] - a[0]) * f), (float) (a[1] + (b[1] - a[1]) * f), (float) (a[2] + (b[2] - a[2]) * f) };
        int hid;
        Vector2 s = project(v, p, &hid);
        if (i > 0 && !hid && !prev_hid) gfx_line(state, prev.x, prev.y, s.x, s.y, thick, c);
        prev = s;
        prev_hid = hid;
    }
}

// An arc of radius r about the point o, from the direction u (angle 0)
// towards w (angle pi/2), out to angle a, in pieces
static void arc3(State *state, const double o[3], const double u[3], const double w[3], double r, double a, float thick, Clay_Color c)
{
    int n = (int) ceil(fabs(a) / (5.0 * DEG));
    if (n < 2) n = 2;
    double prev[3] = { 0 };
    for (int i = 0; i <= n; i++) {
        double t = a * i / n, p[3];
        for (int k = 0; k < 3; k++) p[k] = o[k] + r * (cos(t) * u[k] + sin(t) * w[k]);
        if (i > 0) line3(state, prev, p, thick, c);
        memcpy(prev, p, sizeof prev);
    }
}

// A label with a dark backing, centred at (x, y), that always shows
static void tag(State *state, float x, float y, Clay_Color c, const char *s)
{
    Label how = { .x = x, .y = y, .centre = 1, .font = FONT_SANS_BOLD, .size = FS_TINY, .fg = c, .backing = 1, .prio = 100, .must = 1 };
    label_add(state, s, &how);
}

static const char *compass(double az)
{
    static const char *const point[16] = { "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW" };
    int i = (int) floor(fmod(az + 11.25 + 360.0, 360.0) / 22.5);
    return point[i % 16];
}

// The look from RAO to the satellite at t, while it is above RAO's
// horizon: the line of sight; the elevation as an arc up from the ground
// beneath it; the azimuth as an arc round from north. The angles are
// SGP4's, for RAO as a point on the ellipsoid; the arcs are drawn on the
// globe's own geometry, which differs from them by a fraction of a degree.
// Returns 1 with the angles (deg) and range (km), or 0 below the horizon.
static int draw_look(State *state, long long t, double *az, double *el, double *range)
{
    Orbit3d *v = &state->o3;
    Orbit *o = &state->orbit;
    float sf[3];
    if (!track_at(v, t, sf)) return 0;
    update_satellite_position(&o->ctx.pred, ms_to_jd(t));
    *az = o->ctx.pred.satellite_ephem.azimuth;
    *el = o->ctx.pred.satellite_ephem.elevation;
    *range = o->ctx.pred.satellite_ephem.range_km;
    if (*el < 0.0) return 0;
    // RAO, and its local up, east and north
    double la = RAO_LATITUDE * DEG, lo = RAO_LONGITUDE * DEG;
    double up[3] = { cos(la) * cos(lo), cos(la) * sin(lo), sin(la) };
    double east[3] = { -sin(lo), cos(lo), 0.0 };
    double north[3] = { -sin(la) * cos(lo), -sin(la) * sin(lo), cos(la) };
    double r[3], s[3] = { sf[0], sf[1], sf[2] }, d[3];
    for (int k = 0; k < 3; k++) {
        r[k] = 1.001 * up[k];
        d[k] = s[k] - r[k];
    }
    double dlen = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (dlen <= 0.0) return 0;
    // The ground direction towards the satellite; straight overhead, north
    double dz = d[0] * up[0] + d[1] * up[1] + d[2] * up[2];
    double h[3];
    for (int k = 0; k < 3; k++) h[k] = d[k] - dz * up[k];
    double hlen = sqrt(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
    if (hlen < 1e-6 * dlen) memcpy(h, north, sizeof h);
    else for (int k = 0; k < 3; k++) h[k] /= hlen;
    double el_geo = atan2(dz, hlen);
    double az_geo = atan2(h[0] * east[0] + h[1] * east[1] + h[2] * east[2], h[0] * north[0] + h[1] * north[1] + h[2] * north[2]);
    if (az_geo < 0.0) az_geo += 2.0 * M_PI;
    // Sized to the line of sight, so they read at any zoom
    double ra = 0.32 * dlen;
    double ground[3], nend[3];
    for (int k = 0; k < 3; k++) {
        ground[k] = r[k] + 1.25 * ra * h[k];
        nend[k] = r[k] + 1.25 * ra * north[k];
    }
    Clay_Color c_el = COL_UPLINK, c_az = COL_AURORA;
    line3(state, r, s, 1.8f, col_alpha(COL_TEXT, 0.95f));
    line3(state, r, ground, 1.2f, col_alpha(COL_TEXT, 0.5f));
    line3(state, r, nend, 1.2f, col_alpha(c_az, 0.6f));
    arc3(state, r, h, up, ra, el_geo, 2.2f, c_el);
    arc3(state, r, north, east, 0.8 * ra, az_geo, 2.2f, c_az);
    // The labels: N at the end of the north line, each angle at its arc's
    // middle, pushed out a little
    int hid;
    char l[48];
    float p[3];
    for (int k = 0; k < 3; k++) p[k] = (float) nend[k];
    Vector2 q = project(v, p, &hid);
    if (!hid) tag(state, q.x, q.y, c_az, "N");
    double a = el_geo / 2;
    for (int k = 0; k < 3; k++) p[k] = (float) (r[k] + 1.25 * ra * (cos(a) * h[k] + sin(a) * up[k]));
    q = project(v, p, &hid);
    snprintf(l, sizeof l, "el %.0f\xC2\xB0", *el);
    if (!hid) tag(state, q.x, q.y, c_el, l);
    a = az_geo / 2;
    for (int k = 0; k < 3; k++) p[k] = (float) (r[k] + 1.05 * ra * (cos(a) * north[k] + sin(a) * east[k]));
    q = project(v, p, &hid);
    snprintf(l, sizeof l, "az %.0f\xC2\xB0 %s", *az, compass(*az));
    if (!hid) tag(state, q.x, q.y, c_az, l);
    return 1;
}

void orbit3d_draw_overlay(State *state)
{
    Orbit3d *v = &state->o3;
    Input *in = &state->in;
    PlanModel *m = &state->model;
    Orbit *o = &state->orbit;
    if (!v->open || state->ui.modal != MODAL_NONE || state->ui.menu_open || v->drag == O3_DRAG_TURN) return;
    Tip t = { 0 };
    char a[96], b[128], s[200];
    // Moving an activity: where it goes, and by how much
    if (v->drag == O3_DRAG_MOVE) {
        if (v->hover_track && v->hover_snap_ok) snap_ring(state, v->hover_snap);
        char l[32], d[32];
        fmt_local(v->move_t0 + v->move_delta, "%H:%M:%S L", l, sizeof l);
        fmt_dur((double) v->move_delta / 1000.0, d, sizeof d);
        snprintf(s, sizeof s, "%s  (%s%s)", l, v->move_delta >= 0 ? "+" : "", d);
        gfx_rrect(state, in->x + 14, in->y - 30, gfx_measure(state, FONT_MONO, FS_SMALL, s, (int) strlen(s)) + 14, 20, 5, COL_ACCENT);
        gfx_text(state, FONT_MONO, FS_SMALL, in->x + 21, in->y - 27, COL_ACCENT_INK, s, (int) strlen(s));
        return;
    }
    if (v->hover_act >= 0 && v->hover_act < m->plan.n_act) {
        const plan_activity_t *x = &m->plan.act[v->hover_act];
        tip_add(&t, kind_color(kind_index(x->kind)), "%s", x->kind->title);
        timeline_act_times(state, &t, v->hover_act);
        tip_add(&t, COL_FAINT, "%s", "Click to select it \xC2\xB7 shift-drag to move it along the track");
        tip_draw(state, in->x, in->y, &t);
        return;
    }
    if (v->hover_cmd >= 0 && v->hover_cmd < m->n_cmds) {
        board_cmd_tip(state, &t, v->hover_cmd);
        if (m->cmds[v->hover_cmd].act >= 0) tip_add(&t, COL_FAINT, "%s", "Click to select its activity");
        tip_draw(state, in->x, in->y, &t);
        return;
    }
    if (!v->hover_track) return;
    // Where the pointer meets the track, and where that snaps to
    float p[3];
    int hid;
    if (track_at(v, v->hover_t, p)) {
        Vector2 q = project(v, p, &hid);
        gfx_circle(state, q.x, q.y, 3.5f, col_alpha(COL_TEXT, 0.45f));
    }
    if (v->hover_snap_ok) snap_ring(state, v->hover_snap);
    long long ts = v->hover_snap_ok ? v->hover_snap : v->hover_t;
    // The look from RAO, as the globe drew it this frame
    int look = v->look;
    long long tl = v->look_t;
    double az = v->look_az, el = v->look_el, range = v->look_range;
    fmt_local(ts, "%a %d %b %H:%M:%S L", a, sizeof a);
    tip_add(&t, COL_ACCENT, "%s", a);
    fmt_utc(ts, "%H:%M:%SZ", a, sizeof a);
    if (m->plan.los_ms) {
        char r[48];
        fmt_relative("los", ts - m->plan.los_ms, r, sizeof r);
        long long per = orbit3d_period_ms(state);
        if (per > 0) snprintf(b, sizeof b, "%s  \xC2\xB7  %s  \xC2\xB7  %+.2f orbits", a, r, (double) (ts - m->plan.los_ms) / (double) per);
        else snprintf(b, sizeof b, "%s  \xC2\xB7  %s", a, r);
    } else {
        snprintf(b, sizeof b, "%s", a);
    }
    tip_add(&t, COL_TEXT, "%s", b);
    // What is there at that time
    int x = orbit_xing_at(o, ts), sh = orbit_shadow_at(o, ts), pi = orbit_pass_during(o, v->hover_t);
    s[0] = '\0';
    if (x >= 0) snprintf(s, sizeof s, "%s %s  \xC2\xB7  ", o->regions[o->xing[x].region].name, o->xing[x].hemi > 0 ? "north" : "south");
    size_t n = strlen(s);
    snprintf(s + n, sizeof s - n, "%s", sh == SHADOW_UMBRA ? "umbra" : sh == SHADOW_PENUMBRA ? "penumbra" : "sunlit");
    tip_add(&t, x >= 0 ? COL_AURORA : COL_MUTED, "%s", s);
    if (pi >= 0) {
        fmt_local(o->passes[pi].aos_ms, "%H:%M L", a, sizeof a);
        snprintf(s, sizeof s, "Pass over RAO from %s, %.0f\xC2\xB0 high%s", a, o->passes[pi].max_el, is_uplink(state, pi) ? ": the uplink pass" : "");
        tip_add(&t, is_uplink(state, pi) ? COL_UPLINK : COL_PASS, "%s", s);
    }
    if (look) {
        snprintf(s, sizeof s, "From RAO: az %.0f\xC2\xB0 %s  \xC2\xB7  el %.1f\xC2\xB0  \xC2\xB7  %.0f km", az, compass(az), el, range);
        if (tl != ts) {
            fmt_local(tl, "%H:%M:%S L", a, sizeof a);
            n = strlen(s);
            snprintf(s + n, sizeof s - n, "  (at %s)", a);
        }
        tip_add(&t, COL_TEXT, "%s", s);
    }
    if (!v->hover_snap_ok) tip_add(&t, COL_WARN, "%s", v->hover_why ? v->hover_why : "No snapped time here");
    else tip_add(&t, COL_FAINT, "%s", "Right-click to add an activity here");
    if (pi >= 0 && !is_uplink(state, pi) && o->passes[pi].max_el >= MIN_UPLINK_EL) tip_add(&t, COL_FAINT, "%s", "Double-click to make this pass the uplink");
    tip_draw(state, in->x, in->y, &t);
}
