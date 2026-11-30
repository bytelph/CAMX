#include "Sim/tool_profile.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace camx::sim {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kHalfPi = 1.57079632679489661923;
constexpr int kArcSubdiv = 32;  // 母线圆弧细分段数(与 tool_sdf 的 kArcSubdiv 一致)

// 归一化角度到 [0, 2π)
double normAngle(double a) {
    const double tpi = 2.0 * kPi;
    a = std::fmod(a, tpi);
    if (a < 0.0) a += tpi;
    return a;
}

// 闭合母线 → 细分折线(圆弧 32 段),供 SDF 内外判断做零分配查询。
std::vector<Vec2> buildClosedPolygon(const Tool& tool) {
    std::vector<Vec2> poly;
    for (const ToolSegment& s : tool.profile) {
        if (poly.empty()) poly.push_back(s.p0);
        if (s.isLine()) {
            poly.push_back(s.p1);
        } else {
            const double a0 = std::atan2(s.p0.y - s.center.y, s.p0.x - s.center.x);
            const double a1 = std::atan2(s.p1.y - s.center.y, s.p1.x - s.center.x);
            const double sweep = s.ccw ? normAngle(a1 - a0) : normAngle(a0 - a1);
            for (int i = 1; i <= kArcSubdiv; ++i) {
                const double t = double(i) / double(kArcSubdiv);
                const double ang = s.ccw ? a0 + sweep * t : a0 - sweep * t;
                poly.push_back({s.center.x + s.radius * std::cos(ang),
                                s.center.y + s.radius * std::sin(ang)});
            }
        }
    }
    return poly;
}
} // namespace

Tool makeTool(double diameter, double cornerRadius, double taperAngle,
              double fluteLength, double length) {
    Tool t;
    t.diameter = diameter;
    t.cornerRadius = cornerRadius;
    t.taperAngle = taperAngle;
    t.fluteLength = fluteLength;
    t.length = length;
    t.compensation = 0.0;
    t.toolNumber = -1;

    if (diameter <= 0.0) return t;

    const double D2 = diameter / 2.0;                          // 刀体半径(锥刀:刃部顶端 FL 处半径)
    const double R = std::clamp(cornerRadius, 0.0, D2);        // 圆角半径
    const double A = std::clamp(taperAngle, 0.0, kHalfPi - 1e-6);  // 半锥角(自刀轴)
    const double cosA = std::cos(A);
    const double sinA = std::sin(A);
    const double tanA = std::tan(A);

    // 圆角顶部(与锥面相切点)高度/半径:式 3-15/3-16
    //   h_c = R·(1 - sinA),r_c = r_b + R·cosA
    const double hc = R * (1.0 - sinA);
    // 底平面半径 r_b:由「锥面顶端(FL)半径 = D/2」反解(论文 L1_rad_end=D/2 为笔误,见计划 §6.6)
    //   D/2 = r_b + R·cosA + (FL - hc)·tanA
    double rb = D2 - R * cosA - (fluteLength - hc) * tanA;
    if (rb < 0.0) rb = 0.0;   // 球头刀等退化:底平面退化为一点

    const double rc = rb + R * cosA;  // 圆角顶端半径

    auto& segs = t.profile;
    segs.clear();

    // L1 底部直线(底平面):(0,0) → (rb,0),平行 r 轴(CosAng=1)
    if (rb > 0.0) {
        ToolSegment s;
        s.type = ToolSegment::Type::Line;
        s.p0 = {0.0, 0.0};
        s.p1 = {rb, 0.0};
        segs.push_back(s);
    }

    // A1 圆角圆弧:半径 R,圆心 (rb,R),起点 (rb,0) → 终点 (rc,hc),与 L1/锥面相切
    if (R > 0.0) {
        ToolSegment s;
        s.type = ToolSegment::Type::Arc;
        s.p0 = {rb, 0.0};
        s.p1 = {rc, hc};
        s.center = {rb, R};
        s.radius = R;
        s.ccw = true;
        segs.push_back(s);
    }

    Vec2 cur = {rc, hc};

    // L2 锥面直线:cur → (D2, FL)(式 3-16)
    if (fluteLength > cur.y + 1e-12) {
        ToolSegment s;
        s.type = ToolSegment::Type::Line;
        s.p0 = cur;
        s.p1 = {D2, fluteLength};
        segs.push_back(s);
        cur = s.p1;
    }

    // L3 刀身竖直直线:cur → (D2, L)
    if (length > cur.y) {
        ToolSegment s;
        s.type = ToolSegment::Type::Line;
        s.p0 = cur;
        s.p1 = {D2, length};
        segs.push_back(s);
        cur = s.p1;
    }

    // L4 顶部直线:cur → (0, L),闭合到旋转轴
    {
        ToolSegment s;
        s.type = ToolSegment::Type::Line;
        s.p0 = cur;
        s.p1 = {0.0, length};
        segs.push_back(s);
    }

    t.profilePolygon = buildClosedPolygon(t);

    return t;
}

int ToolLibrary::indexByNumber(int toolNumber) const {
    for (std::size_t i = 0; i < tools.size(); ++i) {
        if (tools[i].toolNumber == toolNumber) return int(i);
    }
    return -1;
}

const Tool* ToolLibrary::byNumber(int toolNumber) const {
    const int i = indexByNumber(toolNumber);
    return i < 0 ? nullptr : &tools[std::size_t(i)];
}

Tool* ToolLibrary::byNumber(int toolNumber) {
    const int i = indexByNumber(toolNumber);
    return i < 0 ? nullptr : &tools[std::size_t(i)];
}

TriMesh generateToolSurfaceMesh(const Tool& tool, int angularSegments) {
    TriMesh m;
    if (tool.profile.empty()) return m;

    const int nTheta = std::max(3, angularSegments);   // 绕 Z 轴周向分段数
    const int arcDiv = std::max(4, angularSegments);   // 圆弧母线离散段数(式 3-18:α=ArcAng/k)
    const double epsR = 1e-9;

    // 1. 采样母线 (r, z),首尾相连(直线取两端点,圆弧按固定弧度离散)
    std::vector<Vec2> gen;
    gen.push_back(tool.profile.front().p0);
    for (const auto& seg : tool.profile) {
        if (seg.isLine()) {
            gen.push_back(seg.p1);
        } else {
            const double a0 = std::atan2(seg.p0.y - seg.center.y, seg.p0.x - seg.center.x);
            const double a1 = std::atan2(seg.p1.y - seg.center.y, seg.p1.x - seg.center.x);
            double sweep = a1 - a0;
            if (seg.ccw) { if (sweep < 0.0) sweep += 2.0 * kPi; }
            else { if (sweep > 0.0) sweep -= 2.0 * kPi; }
            for (int t = 1; t <= arcDiv; ++t) {
                const double ang = a0 + sweep * double(t) / double(arcDiv);
                gen.push_back({seg.center.x + seg.radius * std::cos(ang),
                               seg.center.y + seg.radius * std::sin(ang)});
            }
        }
    }

    // 2. 每个母线点绕 Z 轴旋转一周:r=0 为极点(单顶点),否则闭环(nTheta+1 顶点)
    struct Ring { int begin = 0; int count = 0; };
    std::vector<Ring> rings(gen.size());
    for (std::size_t g = 0; g < gen.size(); ++g) {
        const double r = gen[g].x;
        const double z = gen[g].y;
        Ring& rg = rings[g];
        rg.begin = int(m.vertices.size());
        if (r <= epsR) {
            m.vertices.push_back({0.0, 0.0, z});
            rg.count = 1;
        } else {
            for (int t = 0; t <= nTheta; ++t) {
                const double ang = 2.0 * kPi * double(t) / double(nTheta);
                m.vertices.push_back({r * std::cos(ang), r * std::sin(ang), z});
            }
            rg.count = nTheta + 1;
        }
    }

    // 3. 相邻母线环之间连接成面(极点用扇形三角化,普通环用四边形 → 两个三角形)
    for (std::size_t g = 0; g + 1 < gen.size(); ++g) {
        const Ring& r0 = rings[g];
        const Ring& r1 = rings[g + 1];
        if (r0.count == 1 && r1.count == 1) continue;   // 两极点之间无面
        if (r0.count == 1) {
            const uint32_t pole = uint32_t(r0.begin);
            for (int t = 0; t < nTheta; ++t)
                m.triangles.push_back({pole, uint32_t(r1.begin + t + 1), uint32_t(r1.begin + t)});
        } else if (r1.count == 1) {
            const uint32_t pole = uint32_t(r1.begin);
            for (int t = 0; t < nTheta; ++t)
                m.triangles.push_back({uint32_t(r0.begin + t), uint32_t(r0.begin + t + 1), pole});
        } else {
            for (int t = 0; t < nTheta; ++t) {
                const uint32_t a = uint32_t(r0.begin + t);
                const uint32_t b = uint32_t(r0.begin + t + 1);
                const uint32_t c = uint32_t(r1.begin + t);
                const uint32_t d = uint32_t(r1.begin + t + 1);
                m.triangles.push_back({a, c, b});
                m.triangles.push_back({b, c, d});
            }
        }
    }

    return m;
}

} // namespace camx::sim
