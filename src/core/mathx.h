// mathx.h - small templated vector / quaternion / matrix library shared by the
// flight software (float) and the simulator (double). No heap, no exceptions,
// no STL containers: it compiles unchanged for the ESP32.
//
// Conventions (used everywhere, in sim, FSW, telemetry and the 3D view):
//   * Quaternions are Hamilton, scalar-first: q = (w, x, y, z).
//   * The attitude quaternion q_ib rotates BODY vectors into the INERTIAL frame:
//         v_inertial = q (x) v_body (x) q*        (DCM  R = Dcm(q),  v_i = R v_b)
//   * Kinematics: q_dot = 1/2 q (x) (0, w_body)
//   * Error quaternions are body-frame:  q_true = q_est (x) dq,  dq ~ (1, dtheta/2)
#pragma once
#include <cmath>
#include <cstdint>

namespace sc {

template <class T> constexpr T kPiT = static_cast<T>(3.14159265358979323846);
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;

template <class T> inline T Clamp(T v, T lo, T hi) { return v < lo ? lo : (v > hi ? hi : v); }
template <class T> inline T Sign(T v) { return v < T(0) ? T(-1) : T(1); }

// ------------------------------------------------------------------ Vec3
template <class T> struct V3 {
    T x{}, y{}, z{};
    constexpr V3() = default;
    constexpr V3(T a, T b, T c) : x(a), y(b), z(c) {}
    V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(T s) const { return {x * s, y * s, z * s}; }
    V3 operator/(T s) const { return {x / s, y / s, z / s}; }
    V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    V3& operator-=(const V3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    V3& operator*=(T s) { x *= s; y *= s; z *= s; return *this; }
    T& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    const T& operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    template <class U> V3<U> as() const { return {static_cast<U>(x), static_cast<U>(y), static_cast<U>(z)}; }
};
template <class T> inline V3<T> operator*(T s, const V3<T>& v) { return v * s; }
template <class T> inline T Dot(const V3<T>& a, const V3<T>& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
template <class T> inline V3<T> Cross(const V3<T>& a, const V3<T>& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
template <class T> inline T Norm(const V3<T>& v) { return std::sqrt(Dot(v, v)); }
template <class T> inline V3<T> Normalized(const V3<T>& v, const V3<T>& fallback = V3<T>(1, 0, 0)) {
    T n = Norm(v);
    return n > T(1e-12) ? v / n : fallback;
}
template <class T> inline bool Finite(const V3<T>& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
template <class T> inline T AngleBetween(const V3<T>& a, const V3<T>& b) {
    T na = Norm(a), nb = Norm(b);
    if (na < T(1e-12) || nb < T(1e-12)) return T(0);
    return std::acos(Clamp(Dot(a, b) / (na * nb), T(-1), T(1)));
}

using Vec3f = V3<float>;
using Vec3d = V3<double>;

// ------------------------------------------------------------------ Mat3
template <class T> struct M3 {
    T m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    static M3 Zero() { M3 r; for (auto& row : r.m) for (auto& c : row) c = 0; return r; }
    static M3 Diag(T a, T b, T c) { M3 r = Zero(); r.m[0][0] = a; r.m[1][1] = b; r.m[2][2] = c; return r; }
    template <class U> M3<U> as() const { M3<U> r; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = static_cast<U>(m[i][j]); return r; }
};
template <class T> inline V3<T> operator*(const M3<T>& a, const V3<T>& v) {
    return {a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z, a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
            a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}
template <class T> inline M3<T> operator*(const M3<T>& a, const M3<T>& b) {
    M3<T> r = M3<T>::Zero();
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}
template <class T> inline M3<T> operator+(const M3<T>& a, const M3<T>& b) {
    M3<T> r; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[i][j] + b.m[i][j]; return r;
}
template <class T> inline M3<T> operator*(const M3<T>& a, T s) {
    M3<T> r; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[i][j] * s; return r;
}
template <class T> inline M3<T> Transpose(const M3<T>& a) {
    M3<T> r; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) r.m[i][j] = a.m[j][i]; return r;
}
template <class T> inline M3<T> Skew(const V3<T>& v) {
    M3<T> r = M3<T>::Zero();
    r.m[0][1] = -v.z; r.m[0][2] = v.y; r.m[1][0] = v.z; r.m[1][2] = -v.x; r.m[2][0] = -v.y; r.m[2][1] = v.x;
    return r;
}
template <class T> inline T Det(const M3<T>& a) {
    const auto& m = a.m;
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}
// Returns identity if singular (callers feed it well-conditioned covariances / inertias).
template <class T> inline M3<T> Inverse(const M3<T>& a) {
    const auto& m = a.m;
    T d = Det(a);
    if (std::fabs(d) < T(1e-30)) return M3<T>();
    T id = T(1) / d;
    M3<T> r;
    r.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * id;
    r.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
    r.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
    r.m[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * id;
    r.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
    r.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
    r.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * id;
    r.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
    r.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;
    return r;
}
using Mat3f = M3<float>;
using Mat3d = M3<double>;

// ------------------------------------------------------------------ Quaternion
template <class T> struct Q4 {
    T w{1}, x{}, y{}, z{};
    constexpr Q4() = default;
    constexpr Q4(T w_, T x_, T y_, T z_) : w(w_), x(x_), y(y_), z(z_) {}
    V3<T> vec() const { return {x, y, z}; }
    template <class U> Q4<U> as() const { return {static_cast<U>(w), static_cast<U>(x), static_cast<U>(y), static_cast<U>(z)}; }
};
template <class T> inline Q4<T> operator*(const Q4<T>& a, const Q4<T>& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
template <class T> inline Q4<T> Conj(const Q4<T>& q) { return {q.w, -q.x, -q.y, -q.z}; }
template <class T> inline T Norm(const Q4<T>& q) { return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z); }
template <class T> inline Q4<T> Normalized(const Q4<T>& q) {
    T n = Norm(q);
    if (n < T(1e-12)) return Q4<T>();
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}
template <class T> inline Q4<T> Neg(const Q4<T>& q) { return {-q.w, -q.x, -q.y, -q.z}; }
template <class T> inline T Dot(const Q4<T>& a, const Q4<T>& b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
template <class T> inline bool Finite(const Q4<T>& q) { return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z); }

// Exact quaternion for a rotation vector (axis * angle).
template <class T> inline Q4<T> FromRotVec(const V3<T>& r) {
    T a = Norm(r);
    if (a < T(1e-9)) return Normalized(Q4<T>(1, r.x * T(0.5), r.y * T(0.5), r.z * T(0.5)));
    T s = std::sin(a * T(0.5)) / a;
    return {std::cos(a * T(0.5)), r.x * s, r.y * s, r.z * s};
}
template <class T> inline Q4<T> FromAxisAngle(const V3<T>& axis, T angle) { return FromRotVec(Normalized(axis) * angle); }
// Rotation vector of a quaternion (shortest way).
template <class T> inline V3<T> ToRotVec(Q4<T> q) {
    if (q.w < 0) q = Neg(q);
    V3<T> v = q.vec();
    T s = Norm(v);
    if (s < T(1e-9)) return v * T(2);
    T angle = T(2) * std::atan2(s, q.w);
    return v * (angle / s);
}
template <class T> inline V3<T> Rotate(const Q4<T>& q, const V3<T>& v) {  // body -> inertial
    V3<T> u = q.vec();
    V3<T> t = Cross(u, v) * T(2);
    return v + t * q.w + Cross(u, t);
}
template <class T> inline V3<T> RotateInv(const Q4<T>& q, const V3<T>& v) { return Rotate(Conj(q), v); }  // inertial -> body
template <class T> inline M3<T> Dcm(const Q4<T>& q) {  // body -> inertial
    T w = q.w, x = q.x, y = q.y, z = q.z;
    M3<T> r;
    r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z);     r.m[0][2] = 2 * (x * z + w * y);
    r.m[1][0] = 2 * (x * y + w * z);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
    r.m[2][0] = 2 * (x * z - w * y);     r.m[2][1] = 2 * (y * z + w * x);     r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
}
// DCM (body -> inertial) to quaternion (Shepperd's method).
template <class T> inline Q4<T> FromDcm(const M3<T>& R) {
    const auto& m = R.m;
    T tr = m[0][0] + m[1][1] + m[2][2];
    Q4<T> q;
    if (tr > 0) {
        T s = std::sqrt(tr + 1) * 2;
        q = {s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s};
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
        T s = std::sqrt(1 + m[0][0] - m[1][1] - m[2][2]) * 2;
        q = {(m[2][1] - m[1][2]) / s, s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s};
    } else if (m[1][1] > m[2][2]) {
        T s = std::sqrt(1 + m[1][1] - m[0][0] - m[2][2]) * 2;
        q = {(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s};
    } else {
        T s = std::sqrt(1 + m[2][2] - m[0][0] - m[1][1]) * 2;
        q = {(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4};
    }
    return Normalized(q);
}
// Angle (rad) of the rotation between two attitudes. atan2 form: accurate for tiny angles
// (acos of a dot product near 1 collapses to zero in float precision).
template <class T> inline T AngleBetween(const Q4<T>& a, const Q4<T>& b) {
    Q4<T> e = Conj(Normalized(a)) * Normalized(b);
    return T(2) * std::atan2(Norm(e.vec()), std::fabs(e.w));
}
// Error rotation vector (body frame) so that q_true ~= q_est (x) FromRotVec(result).
template <class T> inline V3<T> ErrorVec(const Q4<T>& q_est, const Q4<T>& q_true) { return ToRotVec(Conj(q_est) * q_true); }

template <class T> inline Q4<T> Slerp(Q4<T> a, Q4<T> b, T t) {
    T d = Dot(a, b);
    if (d < 0) { b = Neg(b); d = -d; }
    if (d > T(0.9995)) return Normalized(Q4<T>(a.w + (b.w - a.w) * t, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t));
    T th = std::acos(d), s = std::sin(th);
    T wa = std::sin((1 - t) * th) / s, wb = std::sin(t * th) / s;
    return {a.w * wa + b.w * wb, a.x * wa + b.x * wb, a.y * wa + b.y * wb, a.z * wa + b.z * wb};
}
// Advance an attitude by a body rate over dt (exact for constant rate).
template <class T> inline Q4<T> Integrate(const Q4<T>& q, const V3<T>& w_body, T dt) { return Normalized(q * FromRotVec(w_body * dt)); }

// Z-Y-X (yaw, pitch, roll) Euler angles of the body->inertial rotation, radians.
template <class T> inline V3<T> ToEulerZYX(const Q4<T>& q) {
    T sinr = 2 * (q.w * q.x + q.y * q.z), cosr = 1 - 2 * (q.x * q.x + q.y * q.y);
    T sinp = Clamp(2 * (q.w * q.y - q.z * q.x), T(-1), T(1));
    T siny = 2 * (q.w * q.z + q.x * q.y), cosy = 1 - 2 * (q.y * q.y + q.z * q.z);
    return {std::atan2(sinr, cosr), std::asin(sinp), std::atan2(siny, cosy)};  // (roll, pitch, yaw)
}
template <class T> inline Q4<T> FromEulerZYX(T roll, T pitch, T yaw) {
    T cr = std::cos(roll / 2), sr = std::sin(roll / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
    T cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
}

using Quatf = Q4<float>;
using Quatd = Q4<double>;

// Right-handed frame whose axes are given by two directions: `primary` becomes column
// `pa`, and `secondary` is kept as close as possible to column `sa`. Returns body->ref DCM
// columns; used to build pointing references (nadir, sun, ground station).
template <class T> inline M3<T> FrameFromTwoAxes(const V3<T>& primary, int pa, const V3<T>& secondary, int sa) {
    V3<T> p = Normalized(primary);
    V3<T> s = secondary - p * Dot(secondary, p);
    if (Norm(s) < T(1e-6)) {  // degenerate: pick any perpendicular
        s = std::fabs(p.x) < T(0.9) ? V3<T>(1, 0, 0) : V3<T>(0, 1, 0);
        s = s - p * Dot(s, p);
    }
    s = Normalized(s);
    V3<T> col[3];
    col[pa] = p;
    col[sa] = s;
    int third = 3 - pa - sa;
    // right-handedness: x = y * z, y = z * x, z = x * y
    bool even = ((sa - pa + 3) % 3) == 1;  // sa follows pa cyclically
    col[third] = even ? Cross(p, s) : Cross(s, p);
    M3<T> R = M3<T>::Zero();
    for (int c = 0; c < 3; ++c) { R.m[0][c] = col[c].x; R.m[1][c] = col[c].y; R.m[2][c] = col[c].z; }
    return R;
}

}  // namespace sc
