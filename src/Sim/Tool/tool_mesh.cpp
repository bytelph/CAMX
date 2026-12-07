#include "Sim/Tool/tool_mesh.h"

#include "Sim/Common/mat4.h" // kPi

#include <algorithm>

#include <cmath>

namespace camx::sim {

ToolMesh revolveProfile(const ToolProfile& profile, int angularSubdiv, int arcSubdiv) {
    ToolMesh out;
    const Generatrix g = buildGeneratrix(profile, arcSubdiv);
    const int K = static_cast<int>(g.points.size());
    const int M = angularSubdiv;
    if (K < 2 || M < 3) {
        return out;
    }

    // 顶点:母线点 i 回转出 M 个顶点(θ_j = 2π j / M),索引 i*M + j;顶点携带母线段 id。
    std::vector<Vec3>& V = out.mesh.vertices;
    V.reserve(static_cast<std::size_t>(K) * static_cast<std::size_t>(M));
    out.vertexSegmentId.reserve(V.capacity());
    for (int i = 0; i < K; ++i) {
        const double r = g.points[i].x;
        const double z = g.points[i].y;
        for (int j = 0; j < M; ++j) {
            const double th = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(M);
            V.push_back({r * std::cos(th), r * std::sin(th), z});
            out.vertexSegmentId.push_back(g.segmentId[i]);
        }
    }

    // 三角形:相邻母线点 i/i+1 与相邻角度 j/j+1 围成侧环;极点(r≈0)用扇形封盖。
    // 双面求交(Phase 2 不回剔除背面),故绕序在此阶段不作强约束。
    auto& T = out.mesh.triangles;
    for (int i = 0; i < K - 1; ++i) {
        const double rI = g.points[i].x;
        const double rJ = g.points[i + 1].x;
        for (int j = 0; j < M; ++j) {
            const int j2 = (j + 1) % M;
            if (rI < 1e-12) {
                T.push_back({static_cast<std::uint32_t>(i * M),
                             static_cast<std::uint32_t>((i + 1) * M + j),
                             static_cast<std::uint32_t>((i + 1) * M + j2)});
            } else if (rJ < 1e-12) {
                T.push_back({static_cast<std::uint32_t>(i * M + j),
                             static_cast<std::uint32_t>((i + 1) * M),
                             static_cast<std::uint32_t>(i * M + j2)});
            } else {
                const std::uint32_t a = static_cast<std::uint32_t>(i * M + j);
                const std::uint32_t b = static_cast<std::uint32_t>((i + 1) * M + j);
                const std::uint32_t c = static_cast<std::uint32_t>((i + 1) * M + j2);
                const std::uint32_t d = static_cast<std::uint32_t>(i * M + j2);
                T.push_back({a, b, c});
                T.push_back({a, c, d});
            }
        }
    }

    out.bounds = out.mesh.boundingBox();
    return out;
}

ToolMesh revolveProfileWithTolerance(const ToolProfile& profile, double chordTolerance) {
    // 母线最大半径 → 方位离散;每段圆弧按自身半径与张角 → 母线离散。
    double maxR = 0.0;
    int arcSubdiv = 8;
    for (const ProfileSegment& s : profile.segments) {
        if (s.type == ProfileSegmentType::Line) {
            maxR = std::max({maxR, s.r0, s.r1});
        } else {
            maxR = std::max({maxR, s.centerR + std::fabs(s.radius)});
            const double span = std::fabs(s.endAngle - s.startAngle);
            arcSubdiv = std::max(
                arcSubdiv,
                samplesForChord(std::fabs(s.radius), span, chordTolerance, 4, 128) - 1);
        }
    }
    const int angular =
        samplesForChord(maxR, 2.0 * kPi, chordTolerance, 24, 256);
    return revolveProfile(profile, angular, arcSubdiv);
}

} // namespace camx::sim
