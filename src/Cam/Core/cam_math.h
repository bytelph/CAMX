#pragma once

// CAM 内核数学基础（Qt-free / OCCT-free）。
//
// 方案 V1.0 的数据结构以 Eigen 表达向量/矩阵/姿态。CAMX 当前未引入 Eigen，
// 这里提供一套最小但完整的 Vec2/Vec3/Quat/Mat4/Frame，语义与方案一致：
//   * 列向量约定：p' = M * p，组合 A*B 表示先 B 后 A；
//   * Mat4 为 4x4 齐次矩阵（行主序存储 m[row][col]）；
//   * 长度单位 mm，角度单位 rad。
// 后续若引入 Eigen，可在本文件内部替换实现而不改调用方。

#include <array>
#include <cmath>
#include <cstddef>

namespace camx::cam {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 2.0 * kPi;

inline constexpr double deg2rad(double deg) { return deg * kPi / 180.0; }
inline constexpr double rad2deg(double rad) { return rad * 180.0 / kPi; }

// ---------------------------------------------------------------------------
// Vec2
// ---------------------------------------------------------------------------
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2() = default;
    constexpr Vec2(double xx, double yy) : x(xx), y(yy) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    Vec2 operator/(double s) const { return {x / s, y / s}; }
    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(double s) { x *= s; y *= s; return *this; }
    Vec2 operator-() const { return {-x, -y}; }

    double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    double cross(const Vec2& o) const { return x * o.y - y * o.x; }
    double length() const { return std::sqrt(x * x + y * y); }
    double lengthSquared() const { return x * x + y * y; }
    Vec2 normalized() const {
        const double l = length();
        return l > 1e-15 ? Vec2{x / l, y / l} : Vec2{0.0, 0.0};
    }
    Vec2 perpendicular() const { return {-y, x}; }   // 逆时针 90°
};

inline Vec2 operator*(double s, const Vec2& v) { return v * s; }
inline double distance(const Vec2& a, const Vec2& b) { return (a - b).length(); }

// ---------------------------------------------------------------------------
// Vec3
// ---------------------------------------------------------------------------
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
    Vec3 operator-() const { return {-x, -y, -z}; }

    double& operator[](std::size_t i) { return (&x)[i]; }
    double operator[](std::size_t i) const { return (&x)[i]; }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double length() const { return std::sqrt(x * x + y * y + z * z); }
    double lengthSquared() const { return x * x + y * y + z * z; }
    Vec3 normalized() const {
        const double l = length();
        return l > 1e-15 ? Vec3{x / l, y / l, z / l} : Vec3{0.0, 0.0, 0.0};
    }
    bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }
inline double distance(const Vec3& a, const Vec3& b) { return (a - b).length(); }
inline Vec3 lerp(const Vec3& a, const Vec3& b, double t) { return a + (b - a) * t; }

struct Mat4;   // 定义见下；Quat 的转换函数引用它

// ---------------------------------------------------------------------------
// Quat（单位四元数，表示姿态）
// ---------------------------------------------------------------------------
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double ww, double xx, double yy, double zz)
        : w(ww), x(xx), y(yy), z(zz) {}

    static Quat identity() { return {}; }

    static Quat fromAxisAngle(const Vec3& axis, double angle) {
        const Vec3 n = axis.normalized();
        const double h = 0.5 * angle;
        const double s = std::sin(h);
        return {std::cos(h), n.x * s, n.y * s, n.z * s};
    }

    Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }

    Quat conjugate() const { return {w, -x, -y, -z}; }
    double norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }
    Quat normalized() const {
        const double n = norm();
        return n > 1e-15 ? Quat{w / n, x / n, y / n, z / n} : Quat::identity();
    }

    Vec3 rotate(const Vec3& v) const {
        // v' = q * v * q^-1（单位四元数）
        const Quat p{0.0, v.x, v.y, v.z};
        const Quat r = (*this) * p * conjugate();
        return {r.x, r.y, r.z};
    }

    Mat4 toMat4() const;
    static Quat fromMat4(const Mat4& m);
    static Quat slerp(const Quat& a, const Quat& b, double t);
};

// ---------------------------------------------------------------------------
// Mat4（行主序，列向量约定）
// ---------------------------------------------------------------------------
struct Mat4 {
    double m[4][4] = {
        {1.0, 0.0, 0.0, 0.0},
        {0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0}};

    static Mat4 identity() { return {}; }

    static Mat4 translation(const Vec3& t) {
        Mat4 r;
        r.m[0][3] = t.x;
        r.m[1][3] = t.y;
        r.m[2][3] = t.z;
        return r;
    }

    static Mat4 scaling(double s) {
        Mat4 r;
        r.m[0][0] = s;
        r.m[1][1] = s;
        r.m[2][2] = s;
        return r;
    }

    static Mat4 rotation(const Quat& q) { return q.toMat4(); }

    static Mat4 rotation(const Vec3& axis, double angle) {
        return Quat::fromAxisAngle(axis, angle).toMat4();
    }

    // 绕通过 pivot 的 axis 旋转（用于机床旋转轴）。
    static Mat4 rotationAbout(const Vec3& axis, double angle, const Vec3& pivot) {
        return translation(pivot) * rotation(axis, angle) * translation(-pivot);
    }

    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                r.m[i][j] = 0.0;
                for (int k = 0; k < 4; ++k)
                    r.m[i][j] += m[i][k] * o.m[k][j];
            }
        }
        return r;
    }

    Vec3 transformPoint(const Vec3& p) const {
        const double x = m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3];
        const double y = m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3];
        const double z = m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3];
        const double w = m[3][0] * p.x + m[3][1] * p.y + m[3][2] * p.z + m[3][3];
        return std::abs(w) > 1e-15 ? Vec3{x / w, y / w, z / w} : Vec3{x, y, z};
    }

    Vec3 transformDirection(const Vec3& d) const {
        return {m[0][0] * d.x + m[0][1] * d.y + m[0][2] * d.z,
                m[1][0] * d.x + m[1][1] * d.y + m[1][2] * d.z,
                m[2][0] * d.x + m[2][1] * d.y + m[2][2] * d.z};
    }

    // 刚体/仿射逆：先求左上 3x3 逆，再处理平移。
    Mat4 inverseAffine() const;
};

// ---------------------------------------------------------------------------
// Frame：局部坐标系（原点 + 正交轴）
// ---------------------------------------------------------------------------
struct Frame {
    Vec3 origin{0.0, 0.0, 0.0};
    Vec3 xAxis{1.0, 0.0, 0.0};
    Vec3 yAxis{0.0, 1.0, 0.0};
    Vec3 zAxis{0.0, 0.0, 1.0};

    static Frame world() { return {}; }

    void orthonormalize() {
        xAxis = xAxis.normalized();
        zAxis = zAxis.normalized();
        yAxis = zAxis.cross(xAxis).normalized();
        xAxis = yAxis.cross(zAxis).normalized();
    }

    Mat4 toMatrix() const {
        Mat4 r;
        r.m[0][0] = xAxis.x; r.m[0][1] = yAxis.x; r.m[0][2] = zAxis.x; r.m[0][3] = origin.x;
        r.m[1][0] = xAxis.y; r.m[1][1] = yAxis.y; r.m[1][2] = zAxis.y; r.m[1][3] = origin.y;
        r.m[2][0] = xAxis.z; r.m[2][1] = yAxis.z; r.m[2][2] = zAxis.z; r.m[2][3] = origin.z;
        return r;
    }

    Vec3 toLocal(const Vec3& world) const {
        const Vec3 d = world - origin;
        return {d.dot(xAxis), d.dot(yAxis), d.dot(zAxis)};
    }

    Vec3 toWorld(const Vec3& local) const {
        return origin + xAxis * local.x + yAxis * local.y + zAxis * local.z;
    }

    Vec2 toLocal2d(const Vec3& world) const {
        const Vec3 d = world - origin;
        return {d.dot(xAxis), d.dot(yAxis)};
    }

    Vec3 toWorld(const Vec2& local, double height = 0.0) const {
        return origin + xAxis * local.x + yAxis * local.y + zAxis * height;
    }
};

// ---------------------------------------------------------------------------
// Quat/Mat4 依赖彼此，函数体放到末尾
// ---------------------------------------------------------------------------
inline Mat4 Quat::toMat4() const {
    const Quat q = normalized();
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    Mat4 r;
    r.m[0][0] = 1.0 - 2.0 * (yy + zz);
    r.m[0][1] = 2.0 * (xy - wz);
    r.m[0][2] = 2.0 * (xz + wy);
    r.m[1][0] = 2.0 * (xy + wz);
    r.m[1][1] = 1.0 - 2.0 * (xx + zz);
    r.m[1][2] = 2.0 * (yz - wx);
    r.m[2][0] = 2.0 * (xz - wy);
    r.m[2][1] = 2.0 * (yz + wx);
    r.m[2][2] = 1.0 - 2.0 * (xx + yy);
    return r;
}

inline Quat Quat::fromMat4(const Mat4& m) {
    const double trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
    Quat q;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m.m[2][1] - m.m[1][2]) / s;
        q.y = (m.m[0][2] - m.m[2][0]) / s;
        q.z = (m.m[1][0] - m.m[0][1]) / s;
    } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0;
        q.w = (m.m[2][1] - m.m[1][2]) / s;
        q.x = 0.25 * s;
        q.y = (m.m[0][1] + m.m[1][0]) / s;
        q.z = (m.m[0][2] + m.m[2][0]) / s;
    } else if (m.m[1][1] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0;
        q.w = (m.m[0][2] - m.m[2][0]) / s;
        q.x = (m.m[0][1] + m.m[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (m.m[1][2] + m.m[2][1]) / s;
    } else {
        const double s = std::sqrt(1.0 + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0;
        q.w = (m.m[1][0] - m.m[0][1]) / s;
        q.x = (m.m[0][2] + m.m[2][0]) / s;
        q.y = (m.m[1][2] + m.m[2][1]) / s;
        q.z = 0.25 * s;
    }
    return q.normalized();
}

inline Quat Quat::slerp(const Quat& a, const Quat& b, double t) {
    Quat qa = a.normalized();
    Quat qb = b.normalized();
    double dot = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
    if (dot < 0.0) {
        qb = {-qb.w, -qb.x, -qb.y, -qb.z};
        dot = -dot;
    }
    if (dot > 0.9995) {
        return Quat{qa.w + (qb.w - qa.w) * t,
                    qa.x + (qb.x - qa.x) * t,
                    qa.y + (qb.y - qa.y) * t,
                    qa.z + (qb.z - qa.z) * t}
            .normalized();
    }
    const double theta0 = std::acos(dot);
    const double theta = theta0 * t;
    const double sinTheta = std::sin(theta);
    const double sinTheta0 = std::sin(theta0);
    const double s0 = std::cos(theta) - dot * sinTheta / sinTheta0;
    const double s1 = sinTheta / sinTheta0;
    return Quat{qa.w * s0 + qb.w * s1,
                qa.x * s0 + qb.x * s1,
                qa.y * s0 + qb.y * s1,
                qa.z * s0 + qb.z * s1}
        .normalized();
}

inline Mat4 Mat4::inverseAffine() const {
    // 3x3 逆
    const double a = m[0][0], b = m[0][1], c = m[0][2];
    const double d = m[1][0], e = m[1][1], f = m[1][2];
    const double g = m[2][0], h = m[2][1], i = m[2][2];
    const double det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    Mat4 r;
    if (std::abs(det) < 1e-15)
        return r;
    const double invDet = 1.0 / det;
    r.m[0][0] = (e * i - f * h) * invDet;
    r.m[0][1] = (c * h - b * i) * invDet;
    r.m[0][2] = (b * f - c * e) * invDet;
    r.m[1][0] = (f * g - d * i) * invDet;
    r.m[1][1] = (a * i - c * g) * invDet;
    r.m[1][2] = (c * d - a * f) * invDet;
    r.m[2][0] = (d * h - e * g) * invDet;
    r.m[2][1] = (b * g - a * h) * invDet;
    r.m[2][2] = (a * e - b * d) * invDet;

    const Vec3 t{m[0][3], m[1][3], m[2][3]};
    const Vec3 it = Vec3{r.m[0][0] * t.x + r.m[0][1] * t.y + r.m[0][2] * t.z,
                         r.m[1][0] * t.x + r.m[1][1] * t.y + r.m[1][2] * t.z,
                         r.m[2][0] * t.x + r.m[2][1] * t.y + r.m[2][2] * t.z};
    r.m[0][3] = -it.x;
    r.m[1][3] = -it.y;
    r.m[2][3] = -it.z;
    return r;
}

inline Mat4 makeFrame(const Vec3& origin, const Vec3& zAxis, const Vec3& referenceX = {1, 0, 0}) {
    Frame f;
    f.origin = origin;
    f.zAxis = zAxis.normalized();
    Vec3 x = referenceX - f.zAxis * referenceX.dot(f.zAxis);
    if (x.lengthSquared() < 1e-12) {
        // 参考轴与 z 平行，换一个参考轴
        const Vec3 alt = std::abs(f.zAxis.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
        x = alt - f.zAxis * alt.dot(f.zAxis);
    }
    f.xAxis = x.normalized();
    f.yAxis = f.zAxis.cross(f.xAxis).normalized();
    return f.toMatrix();
}

} // namespace camx::cam

// 去掉上面那个占位 operator*(Mat4,Vec3)：改为具名函数，避免误用。
namespace camx::cam {
inline Vec3 transformPoint(const Mat4& m, const Vec3& p) { return m.transformPoint(p); }
inline Vec3 transformDirection(const Mat4& m, const Vec3& d) { return m.transformDirection(d); }
} // namespace camx::cam
