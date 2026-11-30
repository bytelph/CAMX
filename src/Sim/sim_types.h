#pragma once

// Sim 模块基础类型(P0)。
// 自包含实现,P0/P1 暂不依赖 Eigen/OCCT/OpenVDB;后续可替换为 Base(Eigen)。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace camx::sim {

// 三维向量
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double lengthSq() const { return dot(*this); }
    double length() const { return std::sqrt(lengthSq()); }
    Vec3 normalized() const {
        const double l = length();
        return l > 1e-30 ? *this / l : Vec3{};
    }

    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }
};

// 二维向量(用于刀具回转母线所在平面,见 tool_profile.h)
struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
    double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    double lengthSq() const { return x * x + y * y; }
    double length() const { return std::sqrt(lengthSq()); }
};

// 轴对齐包围盒
struct Aabb {
    Vec3 min;
    Vec3 max;

    Vec3 center() const { return (min + max) * 0.5; }
    Vec3 extent() const { return max - min; }

    bool contains(const Vec3& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y &&
               p.z >= min.z && p.z <= max.z;
    }

    bool intersects(const Aabb& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y &&
               max.y >= o.min.y && min.z <= o.max.z && max.z >= o.min.z;
    }

    // 8 个角顶点:索引按 (x<<0)|(y<<1)|(z<<2) 位编码
    Vec3 corner(int i) const {
        return {(i & 1) ? max.x : min.x, (i & 2) ? max.y : min.y,
                (i & 4) ? max.z : min.z};
    }
};

// 三角网格(顶点 + 三角形索引)
struct TriMesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<uint32_t, 3>> triangles;

    Aabb boundingBox() const {
        Aabb b{};
        if (vertices.empty()) {
            b.min = b.max = Vec3{};
            return b;
        }
        b.min = b.max = vertices.front();
        for (const Vec3& v : vertices) {
            b.min.x = std::min(b.min.x, v.x);
            b.min.y = std::min(b.min.y, v.y);
            b.min.z = std::min(b.min.z, v.z);
            b.max.x = std::max(b.max.x, v.x);
            b.max.y = std::max(b.max.y, v.y);
            b.max.z = std::max(b.max.z, v.z);
        }
        return b;
    }
};

} // namespace camx::sim
