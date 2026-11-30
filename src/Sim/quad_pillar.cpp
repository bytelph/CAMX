#include "Sim/quad_pillar.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace camx::sim {

namespace {

// Dir → 采样轴(深度轴)编号:Z→2、X→0、Y→1(与 tri_dexel.cpp 的 gridAxes 一致)。
int depthAxisOf(Dir d) {
    switch (d) {
        case Dir::Z: return 2;
        case Dir::X: return 0;
        case Dir::Y: return 1;
    }
    return 2;
}

// Dir → 深度轴 + 两个网格轴(循环约定:Z→(X,Y)、X→(Y,Z)、Y→(X,Z),同 tri_dexel.cpp)。
void gridAxes(Dir d, int& depthAxis, int& axisA, int& axisB) {
    switch (d) {
        case Dir::Z: depthAxis = 2; axisA = 0; axisB = 1; break;
        case Dir::X: depthAxis = 0; axisA = 1; axisB = 2; break;
        case Dir::Y: depthAxis = 1; axisA = 0; axisB = 2; break;
    }
}

// 采样轴单位向量(沿该轴正方向)。
Vec3 axisVec(Dir d) {
    switch (d) {
        case Dir::Z: return {0.0, 0.0, 1.0};
        case Dir::X: return {1.0, 0.0, 0.0};
        case Dir::Y: return {0.0, 1.0, 0.0};
    }
    return {0.0, 0.0, 1.0};
}

// 追加一个四棱柱 cap 面片:4 角 p[0..3] 按网格序 (0,0)(1,0)(1,1)(0,1),拆成两三角形。
// top=true 时法向朝 +depthAxis,false 朝 -depthAxis;据几何法向符号自动翻转绕向,
// 保证面片外法向一致(不依赖 axisA/axisB 循环的左右手约定)。
void emitQuad(QuadPillarResult& out, const Vec3 p[4], int depthAxis, bool top) {
    const double want = top ? 1.0 : -1.0;
    Vec3 q[4] = {p[0], p[1], p[2], p[3]};

    const Vec3 n0 = (q[1] - q[0]).cross(q[2] - q[0]);
    const double s = n0[depthAxis] > 0.0 ? 1.0 : (n0[depthAxis] < 0.0 ? -1.0 : 0.0);
    if (s != 0.0 && s != want) std::swap(q[1], q[3]);

    auto push = [&](const Vec3& a, const Vec3& b, const Vec3& c) {
        const uint32_t i0 = uint32_t(out.mesh.vertices.size());
        out.mesh.vertices.push_back(a);
        out.mesh.vertices.push_back(b);
        out.mesh.vertices.push_back(c);
        out.mesh.triangles.push_back({i0, i0 + 1, i0 + 2});
        out.normals.push_back((b - a).cross(c - a).normalized());
    };
    push(q[0], q[1], q[2]);
    push(q[0], q[2], q[3]);
}

} // namespace

QuadPillarResult quadPillar(const DexelArray& arr) {
    QuadPillarResult out;
    if (arr.N < 1) return out;

    int depthAxis = 0, axisA = 0, axisB = 0;
    gridAxes(arr.dir, depthAxis, axisA, axisB);
    const double ul = arr.unitLength;

    // 网格角点(gi,gj)∈[0,N] 的平面位置:gi=N → box.max(补齐 N 个单元格到包围盒边界,
    // 避免角落锚定射线下最后一个单元丢失、重建体偏小)。
    auto cornerBase = [&](int gi, int gj) {
        Vec3 p = arr.origin;
        p[axisA] = arr.origin[axisA] + double(gi) * ul;
        p[axisB] = arr.origin[axisB] + double(gj) * ul;
        return p;  // 深度轴坐标留待调用者按区间 start/end 赋值
    };
    // 网格角点坐标越出射线索引域(N)时夹取到最近射线(N-1),其区间作为该角点深度。
    auto clampIdx = [&](int g) { return std::max(0, std::min(g, arr.N - 1)); };

    std::vector<std::pair<double, double>> seg[4];
    auto collect = [&](int gi, int gj, std::vector<std::pair<double, double>>& s) {
        s.clear();
        for (const DexelNode* n = arr.head(clampIdx(gi), clampIdx(gj)); n; n = n->next)
            s.emplace_back(n->start, n->end);
    };

    // 遍历 N×N 个单元格(四棱柱),每个单元格四角为 (0,0)(1,0)(1,1)(0,1)(网格序)。
    for (int j = 0; j < arr.N; ++j) {
        for (int i = 0; i < arr.N; ++i) {
            const int gi[4] = {i, i + 1, i + 1, i};
            const int gj[4] = {j, j, j + 1, j + 1};
            for (int r = 0; r < 4; ++r) collect(gi[r], gj[r], seg[r]);

            // 四棱柱按层配对:取四条链公共的层数(某角层缺失 → 该层缺口由其余两向互补)。
            int layers = int(seg[0].size());
            for (int r = 1; r < 4; ++r) layers = std::min(layers, int(seg[r].size()));

            for (int l = 0; l < layers; ++l) {
                Vec3 topPts[4], botPts[4];
                for (int r = 0; r < 4; ++r) {
                    Vec3 base = cornerBase(gi[r], gj[r]);
                    Vec3 tp = base;
                    tp[depthAxis] = seg[r][l].second;  // 顶面(end)
                    Vec3 bp = base;
                    bp[depthAxis] = seg[r][l].first;   // 底面(start)
                    topPts[r] = tp;
                    botPts[r] = bp;
                }
                emitQuad(out, topPts, depthAxis, /*top*/ true);
                emitQuad(out, botPts, depthAxis, /*top*/ false);
            }
        }
    }
    return out;
}

TriMesh triDexelQuadPillar(const TriDexelModel& model, double cosThreshold) {
    TriMesh out;
    const Dir dirs[3] = {Dir::Z, Dir::X, Dir::Y};

    for (Dir d : dirs) {
        const QuadPillarResult res = quadPillar(model.array(d));
        const Vec3 axis = axisVec(d);

        for (std::size_t t = 0; t < res.mesh.triangles.size(); ++t) {
            // 动态阈值:面片法向与采样方向夹角余弦过小(接近垂直 / 坡度大)→ 丢弃。
            if (std::fabs(res.normals[t].dot(axis)) < cosThreshold) continue;

            const auto& tri = res.mesh.triangles[t];
            const uint32_t i0 = uint32_t(out.vertices.size());
            out.vertices.push_back(res.mesh.vertices[tri[0]]);
            out.vertices.push_back(res.mesh.vertices[tri[1]]);
            out.vertices.push_back(res.mesh.vertices[tri[2]]);
            out.triangles.push_back({i0, i0 + 1, i0 + 2});
        }
    }
    return out;
}

} // namespace camx::sim
