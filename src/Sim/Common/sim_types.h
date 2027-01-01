#pragma once

// Sim 模块基础数学类型(Phase 1 自包含实现)。
//
// 技术方案 §3.1 约定使用 Eigen,但本项目仓库当前未引入 Eigen,且先前的 Sim 内核
// 明确采用「自包含、P0/P1 不依赖 Eigen/OCCT/OpenVDB」的做法(见历史 commit 90a73f3
// 的 sim_types.h)。为保持内核 Qt-free / OCCT-free / 无第三方依赖、并能在无 GUI 环境
// 下独立编译测试,Phase 1 继续沿用自包含向量/包围盒实现;后续如需引入 Base(Eigen),
// 只需替换本文件并保持接口一致。
//
// 注意:数学约定必须与 GPU/GLSL 端一致(技术方案 §3.1)。当前为列向量、右手系。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace camx::sim {

// 三维向量(列向量语义)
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
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }

    bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
    bool operator!=(const Vec3& o) const { return !(*this == o); }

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

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

// 二维向量(回转母线所在平面,见 tool_profile)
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
    bool empty() const { return min.x > max.x || min.y > max.y || min.z > max.z; }

    bool contains(const Vec3& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y &&
               p.z >= min.z && p.z <= max.z;
    }

    bool intersects(const Aabb& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y &&
               max.y >= o.min.y && min.z <= o.max.z && max.z >= o.min.z;
    }

    // 求交;无交集返回空盒(min > max)。
    Aabb intersection(const Aabb& o) const {
        return {{std::max(min.x, o.min.x), std::max(min.y, o.min.y),
                 std::max(min.z, o.min.z)},
                {std::min(max.x, o.max.x), std::min(max.y, o.max.y),
                 std::min(max.z, o.max.z)}};
    }

    // 8 个角顶点:索引按 (x<<0)|(y<<1)|(z<<2) 位编码
    Vec3 corner(int i) const {
        return {(i & 1) ? max.x : min.x, (i & 2) ? max.y : min.y,
                (i & 4) ? max.z : min.z};
    }
};

// 三角网格(顶点 + 三角形索引);STL 初始化 / 刀具表面网格使用。
enum class SurfaceSource : std::uint8_t { Original, Trimmed, Machined };

struct TriMesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<std::uint32_t, 3>> triangles;
    std::vector<SurfaceSource> sources; // 可选，逐面记录来源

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
