// APT/CLS 刀路解析单元测试（无 OCCT/Qt）：运动分类映射 + reference/path.txt 全量解析。

#include "Cam/Toolpath/apt_parser.h"
#include "Cam/Toolpath/cls_motion.h"

#include <filesystem>
#include <string>
#include <variant>

#include "test_runner.h"

using namespace camx;
using namespace camx::cam;

namespace {

// 定位 reference/path.txt：优先 CAMX_SOURCE_DIR 编译定义，其次相对工作目录回退。
std::string findPathTxt() {
#ifdef CAMX_SOURCE_DIR
    {
        const std::string p = std::string(CAMX_SOURCE_DIR) + "/reference/path.txt";
        if (std::filesystem::exists(p))
            return p;
    }
#endif
    const std::vector<std::string> cands = {
        "reference/path.txt",
        "../reference/path.txt",
        "../../reference/path.txt"};
    for (const auto& c : cands)
        if (std::filesystem::exists(c))
            return c;
    return {};
}

void testClsMotionMapping() {
    CHECK(motionTypeFromClsColor(186) == MotionType::Rapid);
    CHECK(motionTypeFromClsColor(211) == MotionType::Approach);
    CHECK(motionTypeFromClsColor(6) == MotionType::Engage);
    CHECK(motionTypeFromClsColor(37) == MotionType::Engage);
    CHECK(motionTypeFromClsColor(31) == MotionType::Cutting);
    CHECK(motionTypeFromClsColor(36) == MotionType::StepOver);
    CHECK(motionTypeFromClsColor(1) == MotionType::Retract);
    CHECK(motionTypeFromClsColor(42) == MotionType::Retract);
    CHECK(motionTypeFromClsColor(999) == MotionType::Cutting);   // 未知码回退切削

    CHECK(clsColorForMotion(MotionType::Rapid) == 186);
    CHECK(clsColorForMotion(MotionType::StepOver) == 36);

    // 六类运动颜色均非全零（可辨认）。
    const MotionType types[] = {MotionType::Rapid, MotionType::Approach, MotionType::Engage,
                                MotionType::Cutting, MotionType::StepOver, MotionType::Retract};
    for (const MotionType m : types) {
        const DisplayColor c = motionDisplayColor(m);
        CHECK(c.r + c.g + c.b > 1e-6);
    }
}

void testParsePathTxt() {
    const std::string path = findPathTxt();
    if (path.empty()) {
        std::printf("SKIP testParsePathTxt: reference/path.txt 未找到\n");
        return;
    }
    const AptParseResult result = parseAptFile(path);
    CHECK(result.ok);
    const Toolpath& tp = result.apt.toolpath;

    // 88 GOTO − 1 起始点 = 87 段；40 圆弧 + 47 直线。
    CHECK(tp.segments.size() == 87);
    std::size_t lines = 0, arcs = 0;
    for (const auto& seg : tp.segments) {
        if (std::holds_alternative<LineGeometry>(seg.geometry))
            ++lines;
        else if (std::holds_alternative<ArcGeometry>(seg.geometry))
            ++arcs;
    }
    CHECK(lines == 47);
    CHECK(arcs == 40);

    // 元数据：TOOL PATH 名称 / 刀具 / TLDATA。
    CHECK(tp.name == "平面铣_COPY_COPY");
    CHECK(tp.toolId == "D10");
    CHECK(result.apt.toolType == "MILL");
    CHECK(result.apt.toolParameters.size() >= 3);
    if (result.apt.toolParameters.size() >= 3) {
        CHECK_NEAR(result.apt.toolParameters[0], 10.0, 1e-9);   // 直径
        CHECK_NEAR(result.apt.toolParameters[1], 0.0, 1e-9);    // 圆角
        CHECK_NEAR(result.apt.toolParameters[2], 75.0, 1e-9);   // 长度
    }

    // 工具显示事件：调刀(LOAD/TOOL)在第 13 行显示刀具，PAINT/TOOL,NOMORE 在第 168 行隐藏。
    CHECK(result.apt.toolDisplayEvents.size() == 2);
    if (result.apt.toolDisplayEvents.size() == 2) {
        CHECK(result.apt.toolDisplayEvents[0].line == 13);
        CHECK(result.apt.toolDisplayEvents[0].show == true);
        CHECK(result.apt.toolDisplayEvents[1].line == 168);
        CHECK(result.apt.toolDisplayEvents[1].show == false);
    }

    // 刀轴 ijk：起始 GOTO（第 16 行）带 0,0,1；三轴刀路恒为 +Z。
    CHECK_NEAR(result.apt.startToolAxis.x, 0.0, 1e-6);
    CHECK_NEAR(result.apt.startToolAxis.y, 0.0, 1e-6);
    CHECK_NEAR(result.apt.startToolAxis.z, 1.0, 1e-6);
    CHECK_NEAR(tp.segments.front().toolAxis.x, 0.0, 1e-6);
    CHECK_NEAR(tp.segments.front().toolAxis.y, 0.0, 1e-6);
    CHECK_NEAR(tp.segments.front().toolAxis.z, 1.0, 1e-6);

    // 首段起点 = 起始刀位点。
    const Vec3 first = segmentStart(tp.segments.front().geometry);
    CHECK_NEAR(first.x, -70.8, 1e-6);
    CHECK_NEAR(first.y, -5.0, 1e-6);
    CHECK_NEAR(first.z, 63.1183, 1e-6);

    // 末段终点 = 最后一条 GOTO（快速回原点）。
    const Vec3 last = segmentEnd(tp.segments.back().geometry);
    CHECK_NEAR(last.x, 70.8, 1e-6);
    CHECK_NEAR(last.y, -5.0, 1e-6);
    CHECK_NEAR(last.z, 63.1183, 1e-6);

    // 首个圆弧段：圆心 (-66.8,0,4)、法向 (0,0,-1)、半径 5，起止 (-66.8,-5,4)→(-61.8,0,4)。
    bool arcChecked = false;
    for (const auto& seg : tp.segments) {
        if (!std::holds_alternative<ArcGeometry>(seg.geometry))
            continue;
        const ArcGeometry& arc = std::get<ArcGeometry>(seg.geometry);
        if (std::abs(arc.center.x - (-66.8)) < 1e-6) {
            CHECK_NEAR(arc.center.y, 0.0, 1e-6);
            CHECK_NEAR(arc.center.z, 4.0, 1e-6);
            CHECK_NEAR(arc.normal.x, 0.0, 1e-6);
            CHECK_NEAR(arc.normal.y, 0.0, 1e-6);
            CHECK_NEAR(arc.normal.z, -1.0, 1e-6);
            CHECK_NEAR(arc.radius, 5.0, 1e-6);
            const Vec3 s = segmentStart(seg.geometry);
            const Vec3 e = segmentEnd(seg.geometry);
            CHECK_NEAR(s.x, -66.8, 1e-6);
            CHECK_NEAR(s.y, -5.0, 1e-6);
            CHECK_NEAR(s.z, 4.0, 1e-6);
            CHECK_NEAR(e.x, -61.8, 1e-6);
            CHECK_NEAR(e.y, 0.0, 1e-6);
            CHECK_NEAR(e.z, 4.0, 1e-6);
            arcChecked = true;
            break;
        }
    }
    CHECK(arcChecked);

    // 六类运动类型均应出现。
    std::size_t rapid = 0, approach = 0, engage = 0, cutting = 0, stepover = 0, retract = 0;
    for (const auto& seg : tp.segments) {
        switch (seg.motionType) {
        case MotionType::Rapid: ++rapid; break;
        case MotionType::Approach: ++approach; break;
        case MotionType::Engage: ++engage; break;
        case MotionType::Cutting: ++cutting; break;
        case MotionType::StepOver: ++stepover; break;
        case MotionType::Retract: ++retract; break;
        default: break;
        }
    }
    CHECK(rapid > 0);
    CHECK(approach > 0);
    CHECK(engage > 0);
    CHECK(cutting > 0);
    CHECK(stepover > 0);
    CHECK(retract > 0);

    // 总长有限且 > 0。
    CHECK(tp.totalLength > 0.0);
    CHECK(std::isfinite(tp.totalLength));
}

// GOTO 刀轴 ijk：每条 GOTO 可带 i,j,k（第 4~6 个数字）；缺省继承上一刀位点的刀轴。
void testGotoToolAxis() {
    const std::string cls =
        "TOOL PATH/TEST,TOOL,T1\n"
        "TLDATA/MILL,10.0000,0.0000,75.0000\n"
        "PAINT/COLOR,31\n"
        "FEDRAT/MMPM,1000.0000\n"
        "GOTO/0.0000,0.0000,0.0000,0.0000000,0.0000000,1.0000000\n"   // 起始：轴 +Z
        "GOTO/10.0000,0.0000,0.0000,0.0000000,1.0000000,0.0000000\n"  // 轴 +Y
        "GOTO/20.0000,0.0000,0.0000,1.0000000,0.0000000,0.0000000\n"  // 轴 +X
        "GOTO/30.0000,0.0000,0.0000\n"                                // 无 ijk：继承 +X
        "END-OF-PATH\n";

    const AptParseResult result = parseApt(cls);
    CHECK(result.ok);
    const Toolpath& tp = result.apt.toolpath;
    CHECK(tp.segments.size() == 3);

    CHECK_NEAR(result.apt.startToolAxis.x, 0.0, 1e-6);
    CHECK_NEAR(result.apt.startToolAxis.y, 0.0, 1e-6);
    CHECK_NEAR(result.apt.startToolAxis.z, 1.0, 1e-6);

    CHECK_NEAR(tp.segments[0].toolAxis.x, 0.0, 1e-6);
    CHECK_NEAR(tp.segments[0].toolAxis.y, 1.0, 1e-6);
    CHECK_NEAR(tp.segments[0].toolAxis.z, 0.0, 1e-6);

    CHECK_NEAR(tp.segments[1].toolAxis.x, 1.0, 1e-6);
    CHECK_NEAR(tp.segments[1].toolAxis.y, 0.0, 1e-6);
    CHECK_NEAR(tp.segments[1].toolAxis.z, 0.0, 1e-6);

    // 无 ijk 的 GOTO 继承上一刀位点刀轴（+X）。
    CHECK_NEAR(tp.segments[2].toolAxis.x, 1.0, 1e-6);
    CHECK_NEAR(tp.segments[2].toolAxis.y, 0.0, 1e-6);
    CHECK_NEAR(tp.segments[2].toolAxis.z, 0.0, 1e-6);
}

} // namespace

int main() {
    testClsMotionMapping();
    testParsePathTxt();
    testGotoToolAxis();
    return camx::test::reportAndExit();
}
