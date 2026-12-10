#include "Sim/Demo/three_axis_demo.h"

#include "Sim/Dexel/dexel_interval.h"
#include "Sim/Tool/tool_factory.h"

#include <algorithm>
#include <cmath>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace camx::sim;

// 射线数低于该阈值时串行填充,避免线程创建开销超过填充本身。
constexpr std::size_t kParallelFillThreshold = 200000;
constexpr int kMaxFillThreads = 8;

// 填充一个网格的 v 行区间(每行 u 方向全部射线)。
void fillRows(DexelGrid& grid, int vBegin, int vEnd, double dMin, double dMax) {
    for (int j = vBegin; j < vEnd; ++j) {
        for (int i = 0; i < grid.uCount; ++i)
            grid.ray(i, j) = DexelIntervals{{dMin, dMax}};
    }
}

// 实心长方体沿一个采样方向填满材料:u/v 覆盖 [0,uMax]×[0,vMax],深度方向 [dMin,dMax]。
// 细分辨率(如 0.1 mm)下射线数很大,按 v 行分块并行填充;各行写入互不重叠的索引。
void fillSolidGrid(DexelGrid& grid, double uMax, double vMax, double dMin, double dMax,
                   double step) {
    const int uCount = static_cast<int>(std::lround(uMax / step)) + 1;
    const int vCount = static_cast<int>(std::lround(vMax / step)) + 1;
    grid.configure(uCount, vCount, 0.0, 0.0, step, step);

    const std::size_t cells = static_cast<std::size_t>(uCount) *
                              static_cast<std::size_t>(vCount);
    const unsigned hc = std::thread::hardware_concurrency();
    const int threads = static_cast<int>(
        std::min<unsigned>(static_cast<unsigned>(kMaxFillThreads),
                           std::max<unsigned>(1u, hc == 0 ? 4u : hc)));
    if (cells < kParallelFillThreshold || threads <= 1 || vCount < 2) {
        fillRows(grid, 0, vCount, dMin, dMax);
        return;
    }

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(threads));
    for (int t = 0; t < threads; ++t) {
        const int begin = vCount * t / threads;
        const int end = vCount * (t + 1) / threads;
        if (begin >= end) continue;
        workers.emplace_back([&grid, begin, end, dMin, dMax] {
            fillRows(grid, begin, end, dMin, dMax);
        });
    }
    for (std::thread& w : workers) w.join();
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
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kStartX = 25.0;
    constexpr double kEndX = 75.0;
    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int segments = std::max(1, segmentsPerLine);

    auto makeLine = [&](DemoOperation::ToolKind kind, ToolProfile profile,
                        double y) {
        DemoOperation op;
        op.tool = kind;
        op.profile = std::move(profile);
        op.poses.reserve(static_cast<std::size_t>(segments) + 1);
        for (int i = 0; i <= segments; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(segments);
            const double x = kStartX + (kEndX - kStartX) * t;
            op.poses.push_back(makeToolPose({x, y, kCutTipZ}, toolAxis));
        }
        return op;
    };

    demo.flatOp = makeLine(DemoOperation::ToolKind::FlatEndMill,
                           makeFlatEndProfile(6.0, 20.0), 20.0);
    demo.ballOp = makeLine(DemoOperation::ToolKind::BallEndMill,
                           makeBallEndProfile(6.0, 20.0), 40.0);
    return demo;
}

BallHoleDemo buildBallHoleDemo(double dexelStep, int segments)
{
    BallHoleDemo demo;
    demo.spec = RectangularStockSpec{40.0, 40.0, 20.0};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCenterX = 20.0;
    constexpr double kCenterY = 20.0;
    constexpr double kStartTipZ = 18.0; // 毛坯顶面 20,起始已切入 2 mm
    constexpr double kEndTipZ = 14.0;   // 竖直下刀 4 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segments);

    demo.op.tool = DemoOperation::ToolKind::BallEndMill;
    demo.op.profile = makeBallEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        const double z = kStartTipZ + (kEndTipZ - kStartTipZ) * t;
        demo.op.poses.push_back(makeToolPose({kCenterX, kCenterY, z}, toolAxis));
    }
    return demo;
}

FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segments)
{
    FlatCircleDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCenterX = 50.0;
    constexpr double kCenterY = 30.0;
    constexpr double kRadius = 15.0;
    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    constexpr double kPi = 3.14159265358979323846;
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segments);

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(n);
        demo.op.poses.push_back(makeToolPose(
            {kCenterX + kRadius * std::cos(a), kCenterY + kRadius * std::sin(a),
             kCutTipZ},
            toolAxis));
    }
    return demo;
}

SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide)
{
    SquareRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const Vec3 corners[4] = {{35.0, 15.0, kCutTipZ}, {65.0, 15.0, kCutTipZ},
                             {65.0, 45.0, kCutTipZ}, {35.0, 45.0, kCutTipZ}};

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(4 * n) + 1);
    // 四条边:每条边从角点出发,不含终点角(由下一条边/闭合点提供)。
    for (int k = 0; k < 4; ++k) {
        const Vec3& a = corners[k];
        const Vec3& b = corners[(k + 1) % 4];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            demo.op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, kCutTipZ}, toolAxis));
        }
    }
    demo.op.poses.push_back(makeToolPose(corners[0], toolAxis)); // 闭合
    return demo;
}

TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide)
{
    TriangleRingDemo demo;
    demo.spec = RectangularStockSpec{};
    demo.stock = makeSolidStock(demo.spec, dexelStep);

    constexpr double kCutTipZ = 18.0; // 毛坯顶面 20,切深 2 mm
    const Vec3 toolAxis{0.0, 0.0, 1.0};
    const int n = std::max(1, segmentsPerSide);
    const double s = std::sqrt(3.0);
    const double R = 10.0 * s;            // 边长 30 的外接圆半径
    const double half = 0.5 * s * R;      // 15
    const double botY = 30.0 - 0.5 * R;
    // 逆时针顶点:左下 → 右下 → 上。
    const Vec3 vertices[3] = {{50.0 - half, botY, kCutTipZ},
                              {50.0 + half, botY, kCutTipZ},
                              {50.0, 30.0 + R, kCutTipZ}};

    demo.op.tool = DemoOperation::ToolKind::FlatEndMill;
    demo.op.profile = makeFlatEndProfile(6.0, 20.0);
    demo.op.poses.reserve(static_cast<std::size_t>(3 * n) + 1);
    // 三条边:每条边从顶点出发,不含终点顶点(由下一条边/闭合点提供)。
    for (int k = 0; k < 3; ++k) {
        const Vec3& a = vertices[k];
        const Vec3& b = vertices[(k + 1) % 3];
        for (int i = 0; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(n);
            demo.op.poses.push_back(makeToolPose(
                {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, kCutTipZ}, toolAxis));
        }
    }
    demo.op.poses.push_back(makeToolPose(vertices[0], toolAxis)); // 闭合
    return demo;
}

} // namespace camx::sim
