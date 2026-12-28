#pragma once

// 3 轴演示场景（平底刀 + 球头刀），驱动数据模型为 Z-MAP 高度场。
//
// 与 GUI「仿真」页共用同一份场景定义,便于集成测试在无 GUI 环境下复现同样的
// 毛坯与刀路。场景为 Qt-free / OCCT-free,只依赖 Sim 内核。makeSolidStock 仍保留
// 给五轴 S 件的 Tri-Dexel 仿真使用。

#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Tool/revolved_profile.h"

#include <vector>

namespace camx::sim {

struct RectangularStockSpec {
    double xMax = 100.0;
    double yMax = 60.0;
    double zMax = 20.0;
};

// 一条直线切削工序:刀具母线 + 离散位姿(相邻位姿构成一个运动段)。
struct DemoOperation {
    enum class ToolKind { FlatEndMill, BallEndMill };

    ToolKind tool = ToolKind::FlatEndMill;
    ToolProfile profile;
    std::vector<ToolPose> poses;
};

struct ThreeAxisTwoLineDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation flatOp;
    DemoOperation ballOp;
};

// 实心长方体毛坯 [0,xMax]×[0,yMax]×[0,zMax] 的三方向 Dexel。
TriDexelModel makeSolidStock(const RectangularStockSpec& spec, double step);

// 3 轴双直线演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿 y=20、Φ6 球头刀沿 y=40,均从 x=25 到 x=75;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z;
//   - 每条线分成 segmentsPerLine 段。
ThreeAxisTwoLineDemo buildThreeAxisTwoLineDemo(double dexelStep,
                                               int segmentsPerLine = 10);

// 球头刀竖直下刀(钻)演示:
//   - 毛坯 40×40×20;
//   - Φ6 球头刀在 (20,20) 竖直向下,只有 Z 改变:刀尖 z 18 → 14;
//   - 刀轴始终 +Z,分 segments 段(相邻位姿沿 Z 均匀)。
// 结果:半径 3 的孔(x/y 固定),孔底为下刀终点处球面的下半球(球心 z=17)。
struct BallHoleDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation op;
};

BallHoleDemo buildBallHoleDemo(double dexelStep, int segments = 12);

// 三轴整圆铣削演示（两层分层铣削）:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿圆心 (50,30)、半径 15 的整圆分两层加工;
//   - 第一层 z=18（切深 2 mm），在起点竖直下刀到第二层 z=16（总切深 4 mm），
//     第二层再走一圈整圆；每层 segmentsPerLayer 段（首尾重合）。
//   - poses 排布：[0..n] 第一层，[n+1] 第二层起点（竖直下刀终点），[n+1..2n+1] 第二层。
// 结果：半径 [12,18] 的环形槽底 z=16，中心岛与外圈保持 z=20。
struct FlatCircleDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation op;
    int segmentsPerLayer = 48;
    double layer1Z = 18.0;
    double layer2Z = 16.0;
};

FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segmentsPerLayer = 48);

// 三轴方形环槽演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿中心 (50,30)、边长 30 的正方形走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,每边 segmentsPerSide 段,首尾重合。
// 结果:方形环槽槽底 z=18,中心方岛与外圈保持 z=20。
struct SquareRingDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation op;
};

SquareRingDemo buildSquareRingDemo(double dexelStep, int segmentsPerSide = 12);

// 三轴三角环槽演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿边长 30、形心 (50,30)、尖角朝上的等边三角形走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,每边 segmentsPerSide 段,首尾重合。
// 结果:三角环槽槽底 z=18,中心三角岛与外圈保持 z=20。
struct TriangleRingDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation op;
};

TriangleRingDemo buildTriangleRingDemo(double dexelStep, int segmentsPerSide = 12);

// 三轴 S 线铣削演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿 S 形曲线走一刀：上、下两段半径 12 的半圆弧相切于 (50,30)
//     （上弧圆心 (50,42) 向右凸、下弧圆心 (50,18) 向左凸，y 范围 6..54）；
//   - 刀尖 z=18（切深 2 mm），刀轴始终 +Z，每段半圆 segmentsPerArc 段。
// 结果:S 形槽槽底 z=18，其余表面保持 z=20。
struct SLineDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation op;
};

SLineDemo buildSLineDemo(double dexelStep, int segmentsPerArc = 12);

// 三轴综合测试：把 3 轴各演示特征放到同一块毛坯上（150×80×20，顶面 z=20）：
//   - 两层圆环：Φ6 平底刀，圆心 (24,24)、路径半径 15，z=18→下刀→z=16；
//   - 方形环槽：Φ6 平底刀，中心 (70,24)、边长 30，z=18；
//   - 三角环槽：Φ6 平底刀，形心 (114,24)、边长 30、尖角朝上，z=18；
//   - 平底刀直线槽：y=58，x=34→134，刀尖 z=18；
//   - 球头刀直线槽：y=70，x=34→134，刀尖 z=18；
//   - 球头竖直下刀：中心 (14,64)，刀尖 z=18→14。
// 工序顺序先平底刀（圆/方/三角/直线），后球头刀（直线/下刀），动画中只换刀一次。
struct ThreeAxisCombinedDemo {
    RectangularStockSpec spec;
    ZMapModel stock;
    DemoOperation circleOp;
    DemoOperation squareOp;
    DemoOperation triangleOp;
    DemoOperation flatLineOp;
    DemoOperation ballLineOp;
    DemoOperation ballHoleOp;

    // 布局与默认参数（测试与 GUI 共用）。
    double circleCx = 24.0, circleCy = 24.0, circleRadius = 15.0;
    double squareCx = 70.0, squareCy = 24.0, squareHalf = 15.0;
    double triangleCx = 114.0, triangleCy = 24.0, triangleSide = 30.0;
    double holeX = 14.0, holeY = 64.0;
    double lineX0 = 34.0, lineX1 = 134.0, flatLineY = 58.0, ballLineY = 70.0;
    double cutTipZ = 18.0;
    double circleLayer1Z = 18.0, circleLayer2Z = 16.0;
    double holeStartZ = 18.0, holeEndZ = 14.0;
    int circleSegmentsPerLayer = 48;
    int squareSegmentsPerSide = 12;
    int triangleSegmentsPerSide = 12;
    int lineSegments = 10;
    int holeSegments = 12;
};

ThreeAxisCombinedDemo buildThreeAxisCombinedDemo(
    double dexelStep, int circleSegmentsPerLayer = 48,
    int squareSegmentsPerSide = 12, int triangleSegmentsPerSide = 12,
    int lineSegments = 10, int holeSegments = 12);

} // namespace camx::sim
