#pragma once

// 4x4 矩阵与四元数(Phase 2 位姿变换 / SLERP 插值 / GPU 矩阵上传)。
// 矩阵为**列主序**(GLSL mat4 约定),元素 m[col*4+row]。列向量语义:v' = M * v。
// 技术方案 §3.1 要求 GPU/CPU 矩阵约定一致:此处列主序直接对应 glUniformMatrix4fv
// 与 instanced 属性上传,上传时不再转置。

#include "Sim/Common/sim_types.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {

constexpr double kPi = 3.14159265358979323846;

inline double clamp01(double v) { return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v); }

struct Mat4; // 前向声明:Quat::toMat4 返回 Mat4,定义见后

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    static Quat identity() { return {1.0, 0.0, 0.0, 0.0}; }

    // 绕单位轴 axis 旋转 angle(弧度)。
    static Quat fromAxisAngle(const Vec3& axis, double angle) {
        const double h = 0.5 * angle;
        const double s = std::sin(h);
        return {std::cos(h), axis.x * s, axis.y * s, axis.z * s};
    }

    // 从方向 from 旋转到方向 to 的最短弧(用于把 +Z 刀轴旋转到目标刀轴)。
    static Quat fromTwoVectors(const Vec3& from, const Vec3& to) {
        const Vec3 f = from.normalized();
        const Vec3 t = to.normalized();
        const double d = f.dot(t);
        if (d > 1.0 - 1e-12) {
            return identity();
        }
        if (d < -1.0 + 1e-12) {
            // 180°:任选一个与 f 正交的轴。
            Vec3 axis = (std::fabs(f.x) < 0.9) ? Vec3{1, 0, 0}.cross(f)
                                               : Vec3{0, 1, 0}.cross(f);
            return fromAxisAngle(axis.normalized(), kPi);
        }
        const Vec3 axis = f.cross(t);
        const double angle = std::acos(std::max(-1.0, std::min(1.0, d)));
        return fromAxisAngle(axis.normalized(), angle);
    }

    double dot(const Quat& o) const { return w * o.w + x * o.x + y * o.y + z * o.z; }

    Quat normalized() const {
        const double n = std::sqrt(dot(*this));
        return (n > 1e-30) ? Quat{w / n, x / n, y / n, z / n} : identity();
    }

    // Hamilton 积(q1 * q2 表示先应用 q2 再应用 q1)。
    Quat operator*(const Quat& o) const {
        return {w * o.w - x * o.x - y * o.y - z * o.z,
                w * o.x + x * o.w + y * o.z - z * o.y,
                w * o.y - x * o.z + y * o.w + z * o.x,
                w * o.z + x * o.y - y * o.x + z * o.w};
    }

    // 球面线性插值。
    static Quat slerp(const Quat& a, const Quat& b, double t) {
        Quat qa = a.normalized();
        Quat qb = b.normalized();
        double d = qa.dot(qb);
        if (d < 0.0) { // 取最短弧
            d = -d;
            qb = {-qb.w, -qb.x, -qb.y, -qb.z};
        }
        const double k = 1e-6;
        if (d > 1.0 - k) {
            // 近乎平行:线性插值并归一化
            Quat r{qa.w + (qb.w - qa.w) * t, qa.x + (qb.x - qa.x) * t,
                   qa.y + (qb.y - qa.y) * t, qa.z + (qb.z - qa.z) * t};
            return r.normalized();
        }
        const double theta = std::acos(d);
        const double s = std::sin(theta);
        const double wa = std::sin((1.0 - t) * theta) / s;
        const double wb = std::sin(t * theta) / s;
        return Quat{wa * qa.w + wb * qb.w, wa * qa.x + wb * qb.x,
                    wa * qa.y + wb * qb.y, wa * qa.z + wb * qb.z}.normalized();
    }

    // 旋转向量 v(等价 q * (0,v) * q^-1)。
    Vec3 rotate(const Vec3& v) const {
        const Vec3 u{x, y, z};
        // v + 2*w*(u×v) + 2*u×(u×v)
        const Vec3 uv = u.cross(v);
        return v + uv * (2.0 * w) + u.cross(uv) * 2.0;
    }

    // 旋转矩阵(列主序,无平移)。
    Mat4 toMat4() const;
};

struct Mat4 {
    // 列主序:m[col*4+row]。默认单位阵。
    double m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    static Mat4 identity() { return {}; }

    static Mat4 translation(const Vec3& t) {
        Mat4 r;
        r.m[12] = t.x;
        r.m[13] = t.y;
        r.m[14] = t.z;
        return r;
    }

    static Mat4 rotation(const Quat& q) { return q.toMat4(); }

    // 点变换(w=1)。
    Vec3 transformPoint(const Vec3& p) const {
        return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12],
                m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
                m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
    }

    // 方向变换(w=0,仅旋转)。
    Vec3 transformDirection(const Vec3& d) const {
        return {m[0] * d.x + m[4] * d.y + m[8] * d.z,
                m[1] * d.x + m[5] * d.y + m[9] * d.z,
                m[2] * d.x + m[6] * d.y + m[10] * d.z};
    }

    // 矩阵乘法:C = this * o。
    Mat4 operator*(const Mat4& o) const {
        Mat4 r;
        for (int c = 0; c < 4; ++c) {
            for (int row = 0; row < 4; ++row) {
                r.m[c * 4 + row] = m[0 * 4 + row] * o.m[c * 4 + 0] +
                                   m[1 * 4 + row] * o.m[c * 4 + 1] +
                                   m[2 * 4 + row] * o.m[c * 4 + 2] +
                                   m[3 * 4 + row] * o.m[c * 4 + 3];
            }
        }
        return r;
    }

    // 刚体(旋转+平移)矩阵的逆:R^T | -R^T t。用于把世界射线变换到刀具局部。
    Mat4 inverseRigid() const {
        Mat4 r;
        // 旋转部分转置(左上 3x3 列主序)
        r.m[0] = m[0]; r.m[1] = m[4]; r.m[2] = m[8];
        r.m[4] = m[1]; r.m[5] = m[5]; r.m[6] = m[9];
        r.m[8] = m[2]; r.m[9] = m[6]; r.m[10] = m[10];
        // 平移 = -R^T t
        const double tx = m[12], ty = m[13], tz = m[14];
        r.m[12] = -(r.m[0] * tx + r.m[4] * ty + r.m[8] * tz);
        r.m[13] = -(r.m[1] * tx + r.m[5] * ty + r.m[9] * tz);
        r.m[14] = -(r.m[2] * tx + r.m[6] * ty + r.m[10] * tz);
        r.m[15] = 1.0;
        return r;
    }

    // 转 float 列主序数组(直接用于 glUniformMatrix4fv / instanced 属性上传)。
    void toColumnMajorFloat(float out[16]) const {
        for (int i = 0; i < 16; ++i) out[i] = static_cast<float>(m[i]);
    }
};

inline Mat4 Quat::toMat4() const {
    const Quat q = normalized();
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    Mat4 r;
    // 列主序
    r.m[0] = 1 - 2 * (y * y + z * z); r.m[1] = 2 * (x * y + w * z);     r.m[2] = 2 * (x * z - w * y);     r.m[3] = 0;
    r.m[4] = 2 * (x * y - w * z);     r.m[5] = 1 - 2 * (x * x + z * z); r.m[6] = 2 * (y * z + w * x);     r.m[7] = 0;
    r.m[8] = 2 * (x * z + w * y);     r.m[9] = 2 * (y * z - w * x);     r.m[10] = 1 - 2 * (x * x + y * y); r.m[11] = 0;
    r.m[12] = 0; r.m[13] = 0; r.m[14] = 0; r.m[15] = 1;
    return r;
}

} // namespace camx::sim
