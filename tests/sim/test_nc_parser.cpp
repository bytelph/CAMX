// NC 解析器测试：注释、G53 机器坐标、模态坐标、绝对/增量、直线/圆弧、整圆、
// 半径不一致圆弧、螺旋 Z、非零旋转轴与非法圆弧的告警计数。

#include "Sim/NC/nc_program.h"
#include "test_runner.h"

#include <cmath>
#include <string>

namespace {

using namespace camx::sim;

constexpr double kPi = 3.14159265358979323846;

ArcFlattenOptions angleDrivenOptions() {
    ArcFlattenOptions o;
    o.sagittaTolerance = 1000.0; // 只让最大角步长起作用
    o.maxAngleRad = kPi / 2.0;
    o.maxSegments = 4096;
    return o;
}

ArcFlattenOptions sagittaDrivenOptions() {
    ArcFlattenOptions o;
    o.sagittaTolerance = 1.0; // 只让弦高容差起作用
    o.maxAngleRad = kPi;
    o.maxSegments = 4096;
    return o;
}

} // namespace

int main() {
    // ---- 1. 真实文件头部片段：注释、G53、G43.4、模态坐标、圆弧、直线 ----
    {
        const std::string text =
            "(TOOLPATH_Header||Name:CAVITY_MILL||ID:0)\n"
            "(PATHSEGMENT_Header||Type:POLY_LINE||ID:0)\n"
            "G0 G90 G53 Z0.0\n"
            "G0 G90 G53 X-1.0 Y-1.0\n"
            "G0 G90 G53 A0.0 C0.0\n"
            "T1 M06 \n"
            "(PATHSEGMENT_Header||Type:POLY_LINE_COORSYS||ID:1)\n"
            "G54\n"
            "G0 G90 A0.000000 C0.000000\n"
            "G43.4 H1\n"
            "G00 Z55.000\n"
            "G00 X13.369 Y-4.086\n"
            "G00 X13.369 Y-4.086 Z8.000 \n"
            "G94\n"
            "G17 \n"
            "G03 X0.000 Y4.300 Z3.542 I-13.369 J-6.464 F2250.000 S8500.000\n"
            "G01 X-249.100 Y4.300 Z3.542 F2250.000 S8500.000\n";

        const NcProgram p = parseNcText(text);
        CHECK(p.ok);
        CHECK(!p.hasRotaryMotion);
        CHECK(p.moves.size() == 4u);

        // G53 不更新工件坐标；首个工件坐标运动块 (G00 Z55) 只初始化，不产生运动。
        CHECK(p.moves[0].kind == NcMoveKind::Rapid);
        CHECK_NEAR(p.moves[0].start.x, 0.0, 1e-9);
        CHECK_NEAR(p.moves[0].start.y, 0.0, 1e-9);
        CHECK_NEAR(p.moves[0].start.z, 55.0, 1e-9);
        CHECK_NEAR(p.moves[0].end.x, 13.369, 1e-9);
        CHECK_NEAR(p.moves[0].end.y, -4.086, 1e-9);
        CHECK_NEAR(p.moves[0].end.z, 55.0, 1e-9);

        CHECK(p.moves[1].kind == NcMoveKind::Rapid);
        CHECK_NEAR(p.moves[1].start.z, 55.0, 1e-9);
        CHECK_NEAR(p.moves[1].end.z, 8.0, 1e-9);

        const NcMove& arc = p.moves[2];
        CHECK(arc.kind == NcMoveKind::Arc);
        CHECK(!arc.clockwise); // G03
        CHECK(arc.helical);
        CHECK_NEAR(arc.start.x, 13.369, 1e-9);
        CHECK_NEAR(arc.start.y, -4.086, 1e-9);
        CHECK_NEAR(arc.start.z, 8.0, 1e-9);
        CHECK_NEAR(arc.end.x, 0.0, 1e-9);
        CHECK_NEAR(arc.end.y, 4.3, 1e-9);
        CHECK_NEAR(arc.end.z, 3.542, 1e-9);
        CHECK_NEAR(arc.arcCenter.x, 0.0, 1e-9);
        CHECK_NEAR(arc.arcCenter.y, -10.55, 1e-9);

        CHECK(p.moves[3].kind == NcMoveKind::Linear);
        CHECK_NEAR(p.moves[3].start.x, 0.0, 1e-9);
        CHECK_NEAR(p.moves[3].end.x, -249.1, 1e-9);
        CHECK_NEAR(p.moves[3].end.y, 4.3, 1e-9);
    }

    // ---- 2. 模态坐标：后续块省略 G 与未变化的轴 ----
    {
        const NcProgram p = parseNcText("G21 G90 G17\nG0 X0 Y0 Z10\nG1 X10\nX20\n");
        CHECK(p.ok);
        CHECK(p.moves.size() == 2u);
        CHECK(p.moves[0].kind == NcMoveKind::Linear);
        CHECK_NEAR(p.moves[0].start.x, 0.0, 1e-9);
        CHECK_NEAR(p.moves[0].end.x, 10.0, 1e-9);
        CHECK_NEAR(p.moves[1].start.x, 10.0, 1e-9);
        CHECK_NEAR(p.moves[1].end.x, 20.0, 1e-9);
    }

    // ---- 3. G91 增量坐标 ----
    {
        const NcProgram p = parseNcText("G21 G91 G17\nG0 X10 Y0 Z5\nG1 X5\n");
        CHECK(p.ok);
        CHECK(p.moves.size() == 1u);
        CHECK_NEAR(p.moves[0].start.x, 10.0, 1e-9);
        CHECK_NEAR(p.moves[0].end.x, 15.0, 1e-9);
        CHECK_NEAR(p.moves[0].end.z, 5.0, 1e-9);
    }

    // ---- 4. 整圆：起终点重合、按方向补满 2π、离散首尾闭合 ----
    {
        const NcProgram p = parseNcText("G21 G90 G17\nG0 X5 Y0 Z0\nG2 X5 Y0 I-5 J0\n");
        CHECK(p.ok);
        CHECK(p.moves.size() == 1u);
        const NcMove& arc = p.moves[0];
        CHECK(arc.kind == NcMoveKind::Arc);
        CHECK(arc.clockwise);

        const std::vector<Vec3> pts = flattenArc(arc, angleDrivenOptions());
        CHECK(pts.size() == 5u); // 4 个 90° 扇区 + 闭合点
        for (const Vec3& v : pts) CHECK_NEAR(std::hypot(v.x, v.y), 5.0, 1e-9);
        CHECK_NEAR(pts.front().x, 5.0, 1e-9);
        CHECK_NEAR(pts.front().y, 0.0, 1e-9);
        CHECK_NEAR(pts.back().x, 5.0, 1e-9);
        CHECK_NEAR(pts.back().y, 0.0, 1e-9);
        // 顺时针：第一个中间点应在 -Y 半平面。
        CHECK(pts[1].y < 0.0);
    }

    // ---- 5. 起终点半径不一致：保留两端点，半径随角度过渡 ----
    {
        const NcProgram p = parseNcText("G21 G90 G17\nG0 X10 Y0 Z0\nG3 X0 Y20 I-10 J0\n");
        CHECK(p.ok);
        CHECK(p.moves.size() == 1u);
        const std::vector<Vec3> pts = flattenArc(p.moves[0], sagittaDrivenOptions());
        CHECK(pts.size() >= 3u);
        CHECK_NEAR(pts.front().x, 10.0, 1e-9);
        CHECK_NEAR(pts.front().y, 0.0, 1e-9);
        CHECK_NEAR(pts.back().x, 0.0, 1e-9);
        CHECK_NEAR(pts.back().y, 20.0, 1e-9);
        // 中点半径应介于 10 与 20 之间。
        const Vec3 mid = pts[pts.size() / 2];
        const double r = std::hypot(mid.x, mid.y);
        CHECK(r > 10.0 && r < 20.0);
    }

    // ---- 6. 螺旋圆弧：Z 随角度线性过渡 ----
    {
        const NcProgram p =
            parseNcText("G21 G90 G17\nG0 X10 Y0 Z0\nG3 X0 Y10 Z-5 I-10 J0\n");
        CHECK(p.ok);
        CHECK(p.moves.size() == 1u);
        CHECK(p.moves[0].helical);
        const std::vector<Vec3> pts = flattenArc(p.moves[0], sagittaDrivenOptions());
        CHECK(pts.size() >= 3u);
        CHECK_NEAR(pts.front().z, 0.0, 1e-9);
        CHECK_NEAR(pts.back().z, -5.0, 1e-9);
        CHECK(pts[pts.size() / 2].z < 0.0 && pts[pts.size() / 2].z > -5.0);
    }

    // ---- 7. 非零 A/C：标记旋转运动（本案例不支持） ----
    {
        const NcProgram p = parseNcText("G0 A10.0\nG1 X1\n");
        CHECK(p.ok);
        CHECK(p.hasRotaryMotion);
    }

    // ---- 8. 缺少 I/J 的圆弧：计入不支持块，不产生运动 ----
    {
        const NcProgram p = parseNcText("G21 G90 G17\nG0 X0 Y0 Z0\nG2 X10 Y0\n");
        CHECK(p.ok);
        CHECK(p.unsupportedArcBlocks == 1u);
        CHECK(p.moves.empty());
    }

    // ---- 9. 只解析前 N 行：截断后不再产生新的运动段 ----
    {
        const NcProgram p =
            parseNcText("G21 G90 G17\nG0 X0 Y0 Z0\nG1 X1\nG1 X2\nG1 X3\n", 4);
        CHECK(p.ok);
        CHECK(p.moves.size() == 2u); // 第 5 行的 G1 X3 被截断
    }

    // ---- 10. 文件不存在：整体失败并带错误信息 ----
    {
        const NcProgram p = parseNcFile("Z:/definitely/not/here.nc");
        CHECK(!p.ok);
        CHECK(!p.error.empty());
    }

    {
        auto p = parseNcText("G17 G90 G0 X0 Y0 Z10\nG98 G81 X1 R6 Z2\nX2 Z1\nG80\n");
        CHECK(p.ok && p.moves.size() == 8);
        if (p.moves.size() == 8) {
            CHECK(p.moves[2].kind == NcMoveKind::Linear);
            CHECK(p.moves[4].start.z == 10 && p.moves[4].end.z == 10);
            CHECK(p.moves[6].end.z == 1 && p.moves[7].end.z == 10);
        }
    }
    {
        const auto p = parseNcText("G17 G90 G0 X1 Y0 Z2\nG3 Z1 I-1 J0\nI-1 J0\n");
        CHECK(p.ok && p.moves.size() == 2);
        if (p.moves.size() == 2) {
            CHECK(p.moves[0].helical);
            CHECK(p.moves[1].kind == NcMoveKind::Arc && !p.moves[1].helical);
            CHECK(p.moves[1].start == p.moves[1].end);
        }
    }
    return camx::test::reportAndExit();
}
