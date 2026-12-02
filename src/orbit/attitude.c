/*

    Simple Satellite Operations  attitude.c

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include "attitude.h"

#include <math.h>
#include <string.h>

static double vdot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void vcross(const double a[3], const double b[3], double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

// Scale to unit length. A zero-length input is left alone, which is how
// a degenerate orbit frame comes back as zeros rather than as NaNs.
static void vnorm(double v[3])
{
    double n = sqrt(vdot(v, v));
    if (n <= 0.0) return;
    v[0] /= n; v[1] /= n; v[2] /= n;
}

void attitude_orbit_frame(const double r[3], const double v[3],
                          double ox[3], double oy[3], double oz[3])
{
    memset(ox, 0, 3 * sizeof *ox);
    memset(oy, 0, 3 * sizeof *oy);
    memset(oz, 0, 3 * sizeof *oz);

    // Z at nadir: straight down the position vector.
    oz[0] = -r[0]; oz[1] = -r[1]; oz[2] = -r[2];
    vnorm(oz);

    // Y along the negative orbit normal. r x v is the normal, so the
    // orbit frame's Y is the other way.
    double n[3];
    vcross(r, v, n);
    double nn = sqrt(vdot(n, n));
    if (nn <= 0.0) return;   // r parallel to v: no orbit plane to work in
    oy[0] = -n[0] / nn; oy[1] = -n[1] / nn; oy[2] = -n[2] / nn;

    // X completes the right-handed set, which puts it along the flight
    // direction for a circular orbit and within a fraction of a degree
    // of it for one as round as this satellite's.
    vcross(oy, oz, ox);
    vnorm(ox);
}

void attitude_body_axes(const double ox[3], const double oy[3],
                        const double oz[3], const attitude_rpy_t *rpy,
                        double bx[3], double by[3], double bz[3])
{
    const double d2r = M_PI / 180.0;
    const double cr = cos(rpy->roll_deg  * d2r), sr = sin(rpy->roll_deg  * d2r);
    const double cp = cos(rpy->pitch_deg * d2r), sp = sin(rpy->pitch_deg * d2r);
    const double cy = cos(rpy->yaw_deg   * d2r), sy = sin(rpy->yaw_deg   * d2r);

    // The 2-1-3 rotation matrix M taking a vector's orbit-frame
    // components to its body-frame ones, M = Rz(yaw) Rx(roll) Ry(pitch):
    // pitch about the orbit Y axis first, then roll about the X axis that
    // leaves, then yaw about the body's own Z. A body axis expressed in
    // the orbit frame is then a row of M: body +X is M's first row, +Y its
    // second, +Z its third. (Because e_orbit = M^T e_body, and M^T's
    // columns are M's rows.) Body +Z has no yaw in it: yaw turns the
    // satellite about the nadir face's own look.
    const double m[3][3] = {
        { cy * cp + sy * sr * sp,  sy * cr, -cy * sp + sy * sr * cp },
        { -sy * cp + cy * sr * sp, cy * cr,  sy * sp + cy * sr * cp },
        { cr * sp,                 -sr,      cr * cp                },
    };

    // Each row, read back out into the inertial frame through the orbit
    // frame's own axes.
    double *b[3] = { bx, by, bz };
    for (int i = 0; i < 3; i++) {
        for (int k = 0; k < 3; k++) {
            b[i][k] = m[i][0] * ox[k] + m[i][1] * oy[k] + m[i][2] * oz[k];
        }
        vnorm(b[i]);
    }
}

// The quaternion of the same 2-1-3 rotation attitude_body_axes builds as a
// matrix, w first: the product of the half-angle rotations about Y, then X,
// then Z.
static void rpy_to_quat(const attitude_rpy_t *rpy, double q[4])
{
    const double h = M_PI / 360.0;
    const double cr = cos(rpy->roll_deg  * h), sr = sin(rpy->roll_deg  * h);
    const double cp = cos(rpy->pitch_deg * h), sp = sin(rpy->pitch_deg * h);
    const double cy = cos(rpy->yaw_deg   * h), sy = sin(rpy->yaw_deg   * h);
    q[0] = cr * cp * cy + sr * sp * sy;
    q[1] = sr * cp * cy + cr * sp * sy;
    q[2] = cr * sp * cy - sr * cp * sy;
    q[3] = cr * cp * sy - sr * sp * cy;
}

// And back. Roll is the middle angle of the sequence, so it is the one
// that comes out of an arcsine, inside +-90 degrees -- as it does in the
// ADCS's own reports -- while pitch and yaw take the whole circle.
static void quat_to_rpy(const double q[4], attitude_rpy_t *rpy)
{
    const double r2d = 180.0 / M_PI;
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    double s = 2.0 * (w * x - y * z);
    if (s > 1.0) s = 1.0;
    if (s < -1.0) s = -1.0;
    rpy->roll_deg  = asin(s) * r2d;
    rpy->pitch_deg = atan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y)) * r2d;
    rpy->yaw_deg   = atan2(2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z)) * r2d;
}

void attitude_slerp_rpy(const attitude_rpy_t *a, const attitude_rpy_t *b,
                        double f, attitude_rpy_t *out)
{
    double qa[4], qb[4], q[4];
    rpy_to_quat(a, qa);
    rpy_to_quat(b, qb);

    // q and -q are the same rotation; flipping b onto a's side of the
    // sphere is what makes this the shorter way round.
    double d = qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3];
    if (d < 0.0) {
        d = -d;
        for (int i = 0; i < 4; i++) qb[i] = -qb[i];
    }

    // Two rotations all but equal leave sin(theta) near zero; there a
    // straight blend, renormalized, is the same to rounding.
    double ka = 1.0 - f, kb = f;
    if (d < 0.9995) {
        const double th = acos(d), st = sin(th);
        ka = sin((1.0 - f) * th) / st;
        kb = sin(f * th) / st;
    }
    double n = 0.0;
    for (int i = 0; i < 4; i++) {
        q[i] = ka * qa[i] + kb * qb[i];
        n += q[i] * q[i];
    }
    n = sqrt(n);
    for (int i = 0; i < 4; i++) q[i] /= n;
    quat_to_rpy(q, out);
}

int attitude_ray_sphere(const double p[3], const double d[3],
                        double R_km, double *t_km)
{
    // |p + t d|^2 = R^2 with d a unit vector, so t^2 + 2 (p.d) t +
    // (p.p - R^2) = 0.
    const double b = vdot(p, d);
    const double c = vdot(p, p) - R_km * R_km;
    const double disc = b * b - c;
    if (disc < 0.0) return 0;              // the ray misses entirely
    const double t = -b - sqrt(disc);      // the near intersection
    if (t <= 0.0) return 0;                // behind the start, or inside
    if (t_km != NULL) *t_km = t;
    return 1;
}

void attitude_solve(const double r[3], const double v[3],
                    const attitude_rpy_t *rpy, attitude_frame_t *out)
{
    if (out == NULL) return;
    memset(out, 0, sizeof *out);

    double ox[3], oy[3], oz[3];
    attitude_orbit_frame(r, v, ox, oy, oz);
    attitude_body_axes(ox, oy, oz, rpy, out->bx, out->by, out->bz);

    // How far off straight down the nadir face was looking. Clamped
    // before the arccosine: two unit vectors can dot to 1 + 1e-16.
    double c = vdot(out->bz, oz);
    if (c >  1.0) c =  1.0;
    if (c < -1.0) c = -1.0;
    out->off_nadir_deg = acos(c) * (180.0 / M_PI);

    // Which side of the flight path it was looking. The component along
    // the orbit frame's Y is the across-track one, and Y is the negative
    // orbit normal, so a positive component is to the right of flight;
    // report it the other way round so positive reads as left, the way
    // a bearing off the nose does.
    out->cross_track_deg = -asin(vdot(out->bz, oy)) * (180.0 / M_PI);

    double t = 0.0;
    if (attitude_ray_sphere(r, out->bz, ATTITUDE_EARTH_MEAN_KM, &t)) {
        out->hit = 1;
        out->hit_range_km = t;
        for (int k = 0; k < 3; k++) out->hit_eci[k] = r[k] + t * out->bz[k];
    }
}

void attitude_eci_to_earth_fixed(double jul_utc, const double v[3],
                                 double out[3])
{
    // Calculate_LatLonAlt takes the Earth-fixed longitude to be the
    // inertial right ascension less the Greenwich sidereal angle, so the
    // Earth-fixed frame is the inertial one turned by -theta about Z.
    // Turning a vector by that same angle is this.
    const double th = ThetaG_JD(jul_utc);
    const double c = cos(th), s = sin(th);
    const double x = v[0], y = v[1];
    out[0] =  x * c + y * s;
    out[1] = -x * s + y * c;
    out[2] =  v[2];
}

void attitude_eci_to_geodetic(double jul_utc, const double p[3],
                              double *lat_deg, double *lon_deg,
                              double *alt_km)
{
    vector_t pos = {0};
    geodetic_t geo = {0};
    pos.x = p[0]; pos.y = p[1]; pos.z = p[2];
    pos.w = sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    Calculate_LatLonAlt(jul_utc, &pos, &geo);
    double lon = geo.lon * (180.0 / M_PI);
    // Calculate_LatLonAlt returns 0..2pi; the globe wants -180..180.
    while (lon > 180.0)  lon -= 360.0;
    while (lon < -180.0) lon += 360.0;
    if (lat_deg != NULL) *lat_deg = geo.lat * (180.0 / M_PI);
    if (lon_deg != NULL) *lon_deg = lon;
    if (alt_km  != NULL) *alt_km  = geo.alt;
}
