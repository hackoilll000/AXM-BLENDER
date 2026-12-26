#ifndef AXM_MATH3D_HPP
#define AXM_MATH3D_HPP

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <limits>

namespace axm {

constexpr double PI = 3.14159265358979323846;

struct Vec2 {
    float x = 0.0f, y = 0.0f;
    Vec2 operator+(const Vec2& b) const { return {x + b.x, y + b.y}; }
    Vec2 operator-(const Vec2& b) const { return {x - b.x, y - b.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }
};

struct Vec4 {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
    Vec4 operator+(const Vec4& b) const { return {x + b.x, y + b.y, z + b.z, w + b.w}; }
    Vec4 operator-(const Vec4& b) const { return {x - b.x, y - b.y, z - b.z, w - b.w}; }
    Vec4 operator*(float s) const { return {x * s, y * s, z * s, w * s}; }
};

struct Vec3 {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3 operator-(const Vec3& b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator*(const Vec3& b) const { return {x * b.x, y * b.y, z * b.z}; }
    Vec3 operator/(float s) const { float inv = 1.0f / s; return {x * inv, y * inv, z * inv}; }
    Vec3& operator+=(const Vec3& b) { x += b.x; y += b.y; z += b.z; return *this; }
    Vec3& operator-=(const Vec3& b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    Vec3& operator*=(const Vec3& b) { x *= b.x; y *= b.y; z *= b.z; return *this; }
    float& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
    float operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length_sq(const Vec3& a) { return dot(a, a); }
inline float length(const Vec3& a) { return std::sqrt(length_sq(a)); }
inline Vec3 normalize(const Vec3& a) {
    float l = length(a);
    return l > 1e-12f ? a / l : Vec3(0.0f, 1.0f, 0.0f);
}
inline Vec3 vmin(const Vec3& a, const Vec3& b) {
    return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)};
}
inline Vec3 vmax(const Vec3& a, const Vec3& b) {
    return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)};
}
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
inline Vec3 reflect(const Vec3& v, const Vec3& n) { return v - n * (2.0f * dot(v, n)); }
inline bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
inline Vec3 clamp01(const Vec3& v) {
    return {std::clamp(v.x, 0.0f, 1.0f), std::clamp(v.y, 0.0f, 1.0f), std::clamp(v.z, 0.0f, 1.0f)};
}

// Double-precision vector for robust CSG BSP splitting
struct Vec3d {
    double x = 0.0, y = 0.0, z = 0.0;
    Vec3d() = default;
    Vec3d(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    explicit Vec3d(const Vec3& v) : x(v.x), y(v.y), z(v.z) {}
    Vec3 to_f() const { return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}; }
    Vec3d operator+(const Vec3d& b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3d operator-(const Vec3d& b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3d operator-() const { return {-x, -y, -z}; }
    Vec3d operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3d operator/(double s) const { double inv = 1.0 / s; return {x * inv, y * inv, z * inv}; }
};
inline double dot(const Vec3d& a, const Vec3d& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3d cross(const Vec3d& a, const Vec3d& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Vec3d& a) { return std::sqrt(dot(a, a)); }
inline Vec3d normalize(const Vec3d& a) {
    double l = length(a);
    return l > 1e-15 ? a / l : Vec3d(0.0, 1.0, 0.0);
}
inline Vec3d lerp(const Vec3d& a, const Vec3d& b, double t) { return a + (b - a) * t; }

// Branchless orthonormal basis (Duff et al. 2017)
inline void build_onb(const Vec3& n, Vec3& b1, Vec3& b2) {
    float s = std::copysign(1.0f, n.z);
    float a = -1.0f / (s + n.z);
    float b = n.x * n.y * a;
    b1 = {1.0f + s * n.x * n.x * a, s * b, -s * n.x};
    b2 = {b, s + n.y * n.y * a, -n.y};
}

struct Ray {
    Vec3 origin;
    Vec3 dir;
    Vec3 inv_dir;
    Ray(const Vec3& o, const Vec3& d) : origin(o), dir(d) {
        inv_dir = {
            std::fabs(d.x) > 1e-12f ? 1.0f / d.x : (d.x >= 0 ? 1e30f : -1e30f),
            std::fabs(d.y) > 1e-12f ? 1.0f / d.y : (d.y >= 0 ? 1e30f : -1e30f),
            std::fabs(d.z) > 1e-12f ? 1.0f / d.z : (d.z >= 0 ? 1e30f : -1e30f)
        };
    }
};

struct AABB {
    Vec3 bmin{std::numeric_limits<float>::infinity(),
              std::numeric_limits<float>::infinity(),
              std::numeric_limits<float>::infinity()};
    Vec3 bmax{-std::numeric_limits<float>::infinity(),
              -std::numeric_limits<float>::infinity(),
              -std::numeric_limits<float>::infinity()};

    void expand(const Vec3& p) {
        bmin = vmin(bmin, p);
        bmax = vmax(bmax, p);
    }
    void expand(const AABB& b) {
        bmin = vmin(bmin, b.bmin);
        bmax = vmax(bmax, b.bmax);
    }
    Vec3 extent() const { return bmax - bmin; }
    Vec3 center() const { return (bmin + bmax) * 0.5f; }
    float half_area() const {
        Vec3 e = extent();
        if (e.x < 0 || e.y < 0 || e.z < 0) return 0.0f;
        return e.x * e.y + e.y * e.z + e.z * e.x;
    }
    float surface_area() const {
        return 2.0f * half_area();
    }
    int longest_axis() const {
        Vec3 e = extent();
        if (e.x >= e.y && e.x >= e.z) return 0;
        if (e.y >= e.z) return 1;
        return 2;
    }
    inline bool hit(const Ray& r, float tmin, float tmax) const {
        float tx0 = (bmin.x - r.origin.x) * r.inv_dir.x;
        float tx1 = (bmax.x - r.origin.x) * r.inv_dir.x;
        tmin = std::max(tmin, std::min(tx0, tx1));
        tmax = std::min(tmax, std::max(tx0, tx1));

        float ty0 = (bmin.y - r.origin.y) * r.inv_dir.y;
        float ty1 = (bmax.y - r.origin.y) * r.inv_dir.y;
        tmin = std::max(tmin, std::min(ty0, ty1));
        tmax = std::min(tmax, std::max(ty0, ty1));

        float tz0 = (bmin.z - r.origin.z) * r.inv_dir.z;
        float tz1 = (bmax.z - r.origin.z) * r.inv_dir.z;
        tmin = std::max(tmin, std::min(tz0, tz1));
        tmax = std::min(tmax, std::max(tz0, tz1));
        return tmax >= tmin;
    }
    inline bool hit_dist(const Ray& r, float tmin, float tmax, float& out_t) const {
        float tx0 = (bmin.x - r.origin.x) * r.inv_dir.x;
        float tx1 = (bmax.x - r.origin.x) * r.inv_dir.x;
        tmin = std::max(tmin, std::min(tx0, tx1));
        tmax = std::min(tmax, std::max(tx0, tx1));

        float ty0 = (bmin.y - r.origin.y) * r.inv_dir.y;
        float ty1 = (bmax.y - r.origin.y) * r.inv_dir.y;
        tmin = std::max(tmin, std::min(ty0, ty1));
        tmax = std::min(tmax, std::max(ty0, ty1));

        float tz0 = (bmin.z - r.origin.z) * r.inv_dir.z;
        float tz1 = (bmax.z - r.origin.z) * r.inv_dir.z;
        tmin = std::max(tmin, std::min(tz0, tz1));
        tmax = std::min(tmax, std::max(tz0, tz1));
        out_t = tmin;
        return tmax >= tmin;
    }
};

// Moller-Trumbore ray-triangle intersection
inline bool ray_triangle(const Ray& r, const Vec3& v0, const Vec3& v1, const Vec3& v2,
                         float tmax, float& out_t, float& out_u, float& out_v) {
    Vec3 e1 = v1 - v0;
    Vec3 e2 = v2 - v0;
    Vec3 p = cross(r.dir, e2);
    float det = dot(e1, p);
    if (std::fabs(det) < 1e-9f) return false;
    float inv_det = 1.0f / det;
    Vec3 tvec = r.origin - v0;
    float u = dot(tvec, p) * inv_det;
    if (u < -1e-6f || u > 1.0f + 1e-6f) return false;
    Vec3 q = cross(tvec, e1);
    float v = dot(r.dir, q) * inv_det;
    if (v < -1e-6f || u + v > 1.0f + 1e-6f) return false;
    float t = dot(e2, q) * inv_det;
    if (t > 1e-4f && t < tmax) {
        out_t = t;
        out_u = std::clamp(u, 0.0f, 1.0f);
        out_v = std::clamp(v, 0.0f, 1.0f - out_u);
        return true;
    }
    return false;
}

// Fast deterministic PCG32 RNG
struct Rng {
    uint64_t state;
    uint64_t inc;
    explicit Rng(uint64_t seed = 0x853c49e6748fea9bULL, uint64_t seq = 1) {
        state = 0;
        inc = (seq << 1u) | 1u;
        next_u32();
        state += seed;
        next_u32();
    }
    uint32_t next_u32() {
        uint64_t old = state;
        state = old * 6364136223846793005ULL + inc;
        uint32_t xorshifted = static_cast<uint32_t>(((old >> 18u) ^ old) >> 27u);
        uint32_t rot = static_cast<uint32_t>(old >> 59u);
        return (xorshifted >> rot) | (xorshifted << ((32u - rot) & 31u));
    }
    float next_f32() {
        return (next_u32() >> 8) * (1.0f / 16777216.0f);
    }
};

// Rotate vector by Euler angles (XYZ degrees)
inline Vec3 rotate_euler_deg(const Vec3& p, const Vec3& deg) {
    float rx = deg.x * static_cast<float>(PI / 180.0);
    float ry = deg.y * static_cast<float>(PI / 180.0);
    float rz = deg.z * static_cast<float>(PI / 180.0);
    // X
    float cx = std::cos(rx), sx = std::sin(rx);
    Vec3 a = {p.x, p.y * cx - p.z * sx, p.y * sx + p.z * cx};
    // Y
    float cy = std::cos(ry), sy = std::sin(ry);
    Vec3 b = {a.x * cy + a.z * sy, a.y, -a.x * sy + a.z * cy};
    // Z
    float cz = std::cos(rz), sz = std::sin(rz);
    return {b.x * cz - b.y * sz, b.x * sz + b.y * cz, b.z};
}

// Quaternion for glTF 2.0 rotation export, rigid-body physics, IK, and interpolation
struct Quat {
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;

    Quat normalized() const {
        float l = std::sqrt(x * x + y * y + z * z + w * w);
        if (l < 1e-12f) return {0, 0, 0, 1};
        float inv = 1.0f / l;
        return {x * inv, y * inv, z * inv, w * inv};
    }

    Quat operator*(const Quat& b) const {
        return {
            w * b.x + x * b.w + y * b.z - z * b.y,
            w * b.y - x * b.z + y * b.w + z * b.x,
            w * b.z + x * b.y - y * b.x + z * b.w,
            w * b.w - x * b.x - y * b.y - z * b.z
        };
    }

    Vec3 rotate_vec(const Vec3& v) const {
        Vec3 qv(x, y, z);
        Vec3 t = cross(qv, v) * 2.0f;
        return v + t * w + cross(qv, t);
    }

    static Quat from_axis_angle(const Vec3& axis, float rad) {
        Vec3 a = normalize(axis);
        float h = rad * 0.5f;
        float s = std::sin(h);
        return Quat{a.x * s, a.y * s, a.z * s, std::cos(h)}.normalized();
    }

    static Quat from_to_rotation(const Vec3& from_v, const Vec3& to_v) {
        Vec3 f = normalize(from_v);
        Vec3 t = normalize(to_v);
        float d = std::clamp(dot(f, t), -1.0f, 1.0f);
        if (d > 0.99999f) return {0, 0, 0, 1};
        if (d < -0.99999f) {
            Vec3 ortho = std::fabs(f.x) < 0.8f ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
            Vec3 ax = normalize(cross(f, ortho));
            return {ax.x, ax.y, ax.z, 0.0f};
        }
        Vec3 cr = cross(f, t);
        return Quat{cr.x, cr.y, cr.z, 1.0f + d}.normalized();
    }

    static Quat from_euler_deg(const Vec3& deg) {
        // Matches rotate_euler_deg order: Rz * Ry * Rx
        float hx = deg.x * static_cast<float>(PI / 360.0);
        float hy = deg.y * static_cast<float>(PI / 360.0);
        float hz = deg.z * static_cast<float>(PI / 360.0);
        float cx = std::cos(hx), sx = std::sin(hx);
        float cy = std::cos(hy), sy = std::sin(hy);
        float cz = std::cos(hz), sz = std::sin(hz);
        Quat qx{sx, 0, 0, cx};
        Quat qy{0, sy, 0, cy};
        Quat qz{0, 0, sz, cz};
        return ((qz * qy) * qx).normalized();
    }

    // Extract XYZ Euler degrees matching Rz * Ry * Rx
    Vec3 to_euler_deg() const {
        Quat q = normalized();
        float r00 = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
        float r10 = 2.0f * (q.x * q.y + q.w * q.z);
        float r20 = 2.0f * (q.x * q.z - q.w * q.y);
        float r21 = 2.0f * (q.y * q.z + q.w * q.x);
        float r22 = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);

        float rx = 0.0f, ry = 0.0f, rz = 0.0f;
        float sy = -std::clamp(r20, -1.0f, 1.0f);
        if (std::fabs(sy) < 0.99999f) {
            ry = std::asin(sy);
            rx = std::atan2(r21, r22);
            rz = std::atan2(r10, r00);
        } else {
            ry = sy > 0 ? static_cast<float>(PI * 0.5) : static_cast<float>(-PI * 0.5);
            float r01 = 2.0f * (q.x * q.y - q.w * q.z);
            float r11 = 1.0f - 2.0f * (q.x * q.x + q.z * q.z);
            rx = std::atan2(-r01, r11);
            rz = 0.0f;
        }
        const float r2d = static_cast<float>(180.0 / PI);
        return {rx * r2d, ry * r2d, rz * r2d};
    }

    static Quat slerp(const Quat& a, Quat b, float t) {
        t = std::clamp(t, 0.0f, 1.0f);
        float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
        if (d < 0.0f) {
            d = -d;
            b = {-b.x, -b.y, -b.z, -b.w};
        }
        if (d > 0.9995f) {
            return Quat{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y),
                        a.z + t * (b.z - a.z), a.w + t * (b.w - a.w)}.normalized();
        }
        float theta = std::acos(std::clamp(d, -1.0f, 1.0f));
        float s0 = std::sin((1.0f - t) * theta);
        float s1 = std::sin(t * theta);
        float inv = 1.0f / std::max(1e-6f, std::sin(theta));
        return Quat{
            (a.x * s0 + b.x * s1) * inv,
            (a.y * s0 + b.y * s1) * inv,
            (a.z * s0 + b.z * s1) * inv,
            (a.w * s0 + b.w * s1) * inv
        }.normalized();
    }
};

// Row-major 4x4 affine matrix for scene graph & TLAS/BLAS transforms
struct Mat4 {
    float m[4][4] = {
        {1, 0, 0, 0},
        {0, 1, 0, 0},
        {0, 0, 1, 0},
        {0, 0, 0, 1}
    };

    static Mat4 identity() { return Mat4{}; }

    static Mat4 from_trs(const Vec3& pos, const Vec3& rot_deg, const Vec3& scl) {
        Vec3 ex = rotate_euler_deg(Vec3(1, 0, 0), rot_deg) * scl.x;
        Vec3 ey = rotate_euler_deg(Vec3(0, 1, 0), rot_deg) * scl.y;
        Vec3 ez = rotate_euler_deg(Vec3(0, 0, 1), rot_deg) * scl.z;
        Mat4 r;
        r.m[0][0] = ex.x; r.m[0][1] = ey.x; r.m[0][2] = ez.x; r.m[0][3] = pos.x;
        r.m[1][0] = ex.y; r.m[1][1] = ey.y; r.m[1][2] = ez.y; r.m[1][3] = pos.y;
        r.m[2][0] = ex.z; r.m[2][1] = ey.z; r.m[2][2] = ez.z; r.m[2][3] = pos.z;
        r.m[3][0] = 0;    r.m[3][1] = 0;    r.m[3][2] = 0;    r.m[3][3] = 1;
        return r;
    }

    Mat4 operator*(const Mat4& b) const {
        Mat4 out;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                out.m[r][c] = m[r][0] * b.m[0][c] + m[r][1] * b.m[1][c] +
                              m[r][2] * b.m[2][c] + m[r][3] * b.m[3][c];
            }
        }
        return out;
    }

    Vec3 transform_point(const Vec3& p) const {
        return {
            m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
            m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]
        };
    }

    Vec3 transform_vector(const Vec3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    // Transform normal using upper-left 3x3 of inverse matrix (transposed)
    Vec3 transform_normal_from_inv(const Vec3& n) const {
        return normalize(Vec3{
            m[0][0] * n.x + m[1][0] * n.y + m[2][0] * n.z,
            m[0][1] * n.x + m[1][1] * n.y + m[2][1] * n.z,
            m[0][2] * n.x + m[1][2] * n.y + m[2][2] * n.z
        });
    }

    Mat4 inverse_affine() const {
        float a00 = m[0][0], a01 = m[0][1], a02 = m[0][2];
        float a10 = m[1][0], a11 = m[1][1], a12 = m[1][2];
        float a20 = m[2][0], a21 = m[2][1], a22 = m[2][2];

        float c00 =  (a11 * a22 - a12 * a21);
        float c01 = -(a10 * a22 - a12 * a20);
        float c02 =  (a10 * a21 - a11 * a20);
        float det = a00 * c00 + a01 * c01 + a02 * c02;
        if (std::fabs(det) < 1e-12f) return Mat4::identity();
        float inv_det = 1.0f / det;

        Mat4 inv;
        inv.m[0][0] = c00 * inv_det;
        inv.m[0][1] = -(a01 * a22 - a02 * a21) * inv_det;
        inv.m[0][2] =  (a01 * a12 - a02 * a11) * inv_det;
        inv.m[1][0] = c01 * inv_det;
        inv.m[1][1] =  (a00 * a22 - a02 * a20) * inv_det;
        inv.m[1][2] = -(a00 * a12 - a02 * a10) * inv_det;
        inv.m[2][0] = c02 * inv_det;
        inv.m[2][1] = -(a00 * a21 - a01 * a20) * inv_det;
        inv.m[2][2] =  (a00 * a11 - a01 * a10) * inv_det;

        Vec3 t(m[0][3], m[1][3], m[2][3]);
        Vec3 it = inv.transform_vector(-t);
        inv.m[0][3] = it.x;
        inv.m[1][3] = it.y;
        inv.m[2][3] = it.z;
        inv.m[3][0] = 0; inv.m[3][1] = 0; inv.m[3][2] = 0; inv.m[3][3] = 1;
        return inv;
    }

    AABB transform_aabb(const AABB& local) const {
        AABB w;
        if (!std::isfinite(local.bmin.x)) return w;
        for (int ix = 0; ix < 2; ++ix)
            for (int iy = 0; iy < 2; ++iy)
                for (int iz = 0; iz < 2; ++iz)
                    w.expand(transform_point({
                        ix ? local.bmax.x : local.bmin.x,
                        iy ? local.bmax.y : local.bmin.y,
                        iz ? local.bmax.z : local.bmin.z
                    }));
        return w;
    }
};

// 6-Plane Camera View Frustum for fast AABB culling
struct Frustum {
    Vec4 planes[6]; // inward normals: (nx, ny, nz, d) where dot(p, n) + d >= 0 is inside

    static Frustum build(const Vec3& eye, const Vec3& fwd_in, const Vec3& right_in, const Vec3& up_in,
                         float fov_deg, float aspect, float znear = 0.05f, float zfar = 5000.0f) {
        Frustum fr;
        Vec3 fwd = normalize(fwd_in);
        Vec3 right = normalize(right_in);
        Vec3 up = normalize(up_in);
        float tan_y = std::tan(fov_deg * static_cast<float>(PI / 360.0));
        float tan_x = tan_y * std::max(0.1f, aspect);

        auto make_plane = [](const Vec3& n_in, const Vec3& pt) -> Vec4 {
            Vec3 n = normalize(n_in);
            return {n.x, n.y, n.z, -dot(n, pt)};
        };

        // Slight margin (1.03x) preserves edge triangles cleanly
        float tx = tan_x * 1.03f;
        float ty = tan_y * 1.03f;
        fr.planes[0] = make_plane(fwd * tx + right, eye);  // Left
        fr.planes[1] = make_plane(fwd * tx - right, eye);  // Right
        fr.planes[2] = make_plane(fwd * ty + up, eye);     // Bottom
        fr.planes[3] = make_plane(fwd * ty - up, eye);     // Top
        fr.planes[4] = make_plane(fwd, eye + fwd * znear); // Near
        fr.planes[5] = make_plane(-fwd, eye + fwd * zfar); // Far
        return fr;
    }

    bool intersects_aabb(const AABB& b) const {
        if (!std::isfinite(b.bmin.x)) return false;
        for (int i = 0; i < 6; ++i) {
            const Vec4& pl = planes[i];
            Vec3 pv{
                pl.x >= 0.0f ? b.bmax.x : b.bmin.x,
                pl.y >= 0.0f ? b.bmax.y : b.bmin.y,
                pl.z >= 0.0f ? b.bmax.z : b.bmin.z
            };
            if (pl.x * pv.x + pl.y * pv.y + pl.z * pv.z + pl.w < 0.0f) return false;
        }
        return true;
    }
};

} // namespace axm

#endif
