#include "Sim/Demo/three_axis_demo.h"

#include "Sim/Dexel/dexel_interval.h"
#include "Sim/Tool/tool_factory.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace {

using namespace camx::sim;

// 实心长方体沿一个采样方向填满材料:u/v 覆盖 [0,uMax]×[0,vMax],深度方向 [dMin,dMax]。
// 整料用 tile Solid 状态表示,不逐射线存区间(O(tile 数) 内存/时间)。
void fillSolidGrid(DexelGrid& grid, double uMax, double vMax, double dMin, double dMax,
                   double step) {
    const int uCount = static_cast<int>(std::lround(uMax / step)) + 1;
    const int vCount = static_cast<int>(std::lround(vMax / step)) + 1;
    grid.configure(uCount, vCount, 0.0, 0.0, step, step);
    grid.fillSolid({dMin, dMax});
}

// 以下 op 构造器供单独演示与综合测试共用，保证刀路形状/顺序一致。

DemoOperation makeLineOp(DemoOperation::ToolKind kind, ToolProfile profile, double x0,
                         double x1, double y, double z, int segments) {
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segments);
    DemoOperation op;
    op.tool = kind;
    op.profile = std::move(profile);
    op.poses.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        op.poses.push_back(makeToolPose({x0 + (x1 - x0) * t, y, z}, toolAxis));
    }
    return op;
}

DemoOperation makeFlatCircleOp(double cx, double cy, double radius, double layer1Z,
                               double layer2Z, int segmentsPerLayer) {
    constexpr double kPi = 3.14159265358979323846;
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerLayer);
    DemoOperation op;
    op.tool = DemoOperation::ToolKind::FlatEndMill;
    op.profile = makeFlatEndProfile(6.0, 20.0);
    op.poses.reserve(static_cast<std::size_t>(2 * n + 2));
    auto circlePose = [&](int i, double z) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        return makeToolPose({cx + radius * std::cos(a), cy + radius * std::sin(a), z},
                            toolAxis);
    };
    // 第一层整圈（含闭合点）
    for (int i = 0; i <= n; ++i) op.poses.push_back(circlePose(i, layer1Z));
    // 起点竖直下刀进入第二层（与上一层终点同 XY，仅 Z 变化）
    op.poses.push_back(circlePose(0, layer2Z));
    // 第二层整圈（从 i=1 续走，最终仍回到起点）
    for (int i = 1; i <= n; ++i) op.poses.push_back(circlePose(i, layer2Z));
    return op;
}

DemoOperation makeSquareRingOp(double cx, double cy, double half, double z,
                               int segmentsPerSide) {
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const Vec3 corners[4] = {{cx - half, cy - half, z},
                             {cx + half, cy - half, z},
                             {cx + half, cy + half, z},
                             {cx - half, cy + half, z}};
    DemoOperation op;
    op.tool = DemoOperation::ToolKind::FlatEndMill;
    op.profile = makeFlatEndProfile(6.0, 20.0);
    op.poses.reserve(static_cast<std::size_t>(4 * n) + 1);
    // 四条边:每条边从角点出发,不含终点角(由下一条边/闭合点提供)。
    for (int k = 0; k < 4; ++k) {
        const Vec3& a = corners[k];
        const Vec3& b = corners[(k + 1) % 4];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, z}, toolAxis));
        }
    }
    op.poses.push_back(makeToolPose(corners[0], toolAxis)); // 闭合
    return op;
}

DemoOperation makeTriangleRingOp(double cx, double cy, double side, double z,
                                 int segmentsPerSide) {
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const double s = std::sqrt(3.0);
    const double R = (side / 3.0) * s;     // 等边三角形外接圆半径
    const double half = 0.5 * side;        // 半边长
    const double botY = cy - 0.5 * R;
    // 逆时针顶点:左下 → 右下 → 上。
    const Vec3 vertices[3] = {{cx - half, botY, z},
                              {cx + half, botY, z},
                              {cx, cy + R, z}};
    DemoOperation op;
    op.tool = DemoOperation::ToolKind::FlatEndMill;
    op.profile = makeFlatEndProfile(6.0, 20.0);
    op.poses.reserve(static_cast<std::size_t>(3 * n) + 1);
    // 三条边:每条边从顶点出发,不含终点顶点(由下一条边/闭合点提供)。
    for (int k = 0; k < 3; ++k) {
        const Vec3& a = vertices[k];
        const Vec3& b = vertices[(k + 1) % 3];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, z}, toolAxis));
        }
    }
    op.poses.push_back(makeToolPose(vertices[0], toolAxis)); // 闭合
    return op;
}

DemoOperation makeSLineOp(double cx, double cy, double radius, double z,
                          int segmentsPerArc) {
    constexpr double kPi = 3.14159265358979323846;
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerArc);
    DemoOperation op;
    op.tool = DemoOperation::ToolKind::FlatEndMill;
    op.profile = makeFlatEndProfile(6.0, 20.0);
    op.poses.reserve(static_cast<std::size_t>(2 * n + 1));
    auto arcPose = [&](double centerY, double angle) {
        return makeToolPose({cx + radius * std::cos(angle),
                             centerY + radius * std::sin(angle), z},
                            toolAxis);
    };
    // 上弧：圆心 (cx, cy+R)，从顶部 +90° 经右侧 0° 到下端 -90°（与中点相切）。
    const double upperCy = cy + radius;
    for (int i = 0; i <= n; ++i) {
        const double a = kPi * 0.5 - kPi * static_cast<double>(i) / static_cast<double>(n);
        op.poses.push_back(arcPose(upperCy, a));
    }
    // 下弧：圆心 (cx, cy-R)，从 +90°（中点，与上弧终点重合并跳过）经左侧 180° 到 -90°。
    const double lowerCy = cy - radius;
    for (int i = 1; i <= n; ++i) {
        const double a = kPi * 0.5 + kPi * static_cast<double>(i) / static_cast<double>(n);
        op.poses.push_back(arcPose(lowerCy, a));
    }
    return op;
}

DemoOperation makeBallHoleOp(double cx, double cy, double startTipZ, double endTipZ,
                             int segments) {
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segments);
    DemoOperation op;
    op.tool = DemoOperation::ToolKind::BallEndMill;
    op.profile = makeBallEndProfile(6.0, 20.0);
    op.poses.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        const double z = startTipZ + (endTipZ - startTipZ) * t;
        op.poses.push_back(makeToolPose({cx, cy, z}, toolAxis));
    }
    return op;
}

} // namespace

namespace camx::sim {

TriDexelModel makeSolidStock(const RectangularStockSpec& spec, double step)
{
    TriDexelModel model;
    // X-Dexel: YZ 网格,沿 +X 记录深度;Y-Dexel: XZ 网格;Z-Dexel: XY 网格。
    fillSolidGrid(model.xGrid, spec.yMax, spec.zMax, 0.0, spec.xMax, step);
    fillSolidGrid(model.yGrid, spec.xMax, spec.zMax, 0.0, spec.yMax, step);
    fillSolidGrid(model.zGrid, spec.xMax, spec.yMax, 0.0, spec.zMax, step);
    model.version = 0;
    return model;
}

ThreeAxisTwoLineDemo buildThreeAxisTwoLineDemo(double dexelStep, int segmentsPerLine)
{
    ThreeAxisTwoLineDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);

    constexpr double kStartX = 25.0;
    constexpr double kEndX = 75.0;
    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    demo.flatOp = makeLineOp(DemoOperation::ToolKind::FlatEndMill,
                             makeFlatEndProfile(6.0, 20.0), kStartX, kEndX, 20.0,
                             kCutTipZ, segmentsPerLine);
    demo.ballOp = makeLineOp(DemoOperation::ToolKind::BallEndMill,
                             makeBallEndProfile(6.0, 20.0), kStartX, kEndX, 40.0,
                             kCutTipZ, segmentsPerLine);
    return demo;
}

BallHoleDemo buildBallHoleDemo(double dexelStep, int segments)
{
    BallHoleDemo demo;
    demo.spec = RectangularStockSpec{40.0, 40.0, 20.0};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);
    demo.op = makeBallHoleOp(20.0, 20.0, 18.0, 14.0, segments);
    return demo;
}

FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segmentsPerLayer)
{
    FlatCircleDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);
    const int n = std::max(1, segmentsPerLayer);
    demo.segmentsPerLayer = n;
    demo.layer1Z = 18.0; // 第一层：切深 2 mm
    demo.layer2Z = 16.0; // 第二层：总切深 4 mm
    demo.op = makeFlatCircleOp(50.0, 30.0, 15.0, demo.layer1Z, demo.layer2Z, n);
    return demo;
}

SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide)
{
    SquareRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);
    demo.op = makeSquareRingOp(50.0, 30.0, 15.0, 18.0, segmentsPerSide);
    return demo;
}

TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide)
{
    TriangleRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);
    demo.op = makeTriangleRingOp(50.0, 30.0, 30.0, 18.0, segmentsPerSide);
    return demo;
}

SLineDemo buildSLineDemo(double dexelStep, int segmentsPerArc)
{
    SLineDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);
    demo.op = makeSLineOp(50.0, 30.0, 12.0, 18.0, segmentsPerArc);
    return demo;
}

ThreeAxisCombinedDemo buildThreeAxisCombinedDemo(
    double dexelStep, int circleSegmentsPerLayer, int squareSegmentsPerSide,
    int triangleSegmentsPerSide, int lineSegments, int holeSegments)
{
    ThreeAxisCombinedDemo demo;
    demo.spec = RectangularStockSpec{150.0, 80.0, 20.0};
    demo.stock = makeBoxZMapStock(demo.spec.xMax, demo.spec.yMax, demo.spec.zMax, dexelStep);

    demo.circleSegmentsPerLayer = std::max(1, circleSegmentsPerLayer);
    demo.squareSegmentsPerSide = std::max(1, squareSegmentsPerSide);
    demo.triangleSegmentsPerSide = std::max(1, triangleSegmentsPerSide);
    demo.lineSegments = std::max(1, lineSegments);
    demo.holeSegments = std::max(1, holeSegments);

    demo.circleOp = makeFlatCircleOp(demo.circleCx, demo.circleCy, demo.circleRadius,
                                     demo.circleLayer1Z, demo.circleLayer2Z,
                                     demo.circleSegmentsPerLayer);
    demo.squareOp = makeSquareRingOp(demo.squareCx, demo.squareCy, demo.squareHalf,
                                     demo.cutTipZ, demo.squareSegmentsPerSide);
    demo.triangleOp = makeTriangleRingOp(demo.triangleCx, demo.triangleCy,
                                         demo.triangleSide, demo.cutTipZ,
                                         demo.triangleSegmentsPerSide);
    demo.flatLineOp = makeLineOp(DemoOperation::ToolKind::FlatEndMill,
                                 makeFlatEndProfile(6.0, 20.0), demo.lineX0,
                                 demo.lineX1, demo.flatLineY, demo.cutTipZ,
                                 demo.lineSegments);
    demo.ballLineOp = makeLineOp(DemoOperation::ToolKind::BallEndMill,
                                 makeBallEndProfile(6.0, 20.0), demo.lineX0,
                                 demo.lineX1, demo.ballLineY, demo.cutTipZ,
                                 demo.lineSegments);
    demo.ballHoleOp = makeBallHoleOp(demo.holeX, demo.holeY, demo.holeStartZ,
                                     demo.holeEndZ, demo.holeSegments);
    return demo;
}

} // namespace camx::sim
