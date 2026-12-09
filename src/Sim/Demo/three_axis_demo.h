#pragma once

// 3 轴双刀演示场景(平底刀 + 球头刀)。
//
// 与 GUI「仿真」页共用同一份场景定义,便于集成测试在无 GUI 环境下复现同样的
// 毛坯与刀路。场景为 Qt-free / OCCT-free,只依赖 Sim 内核。

#include "Sim/Common/sim_types.h"
#include "Sim/Dexel/dexel_grid.h"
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
    TriDexelModel stock;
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
    TriDexelModel stock;
    DemoOperation op;
};

BallHoleDemo buildBallHoleDemo(double dexelStep, int segments = 12);

// 三轴整圆铣削演示:
//   - 毛坯 100×60×20;
//   - Φ6 平底刀沿圆心 (50,30)、半径 15 的整圆走一圈;
//   - 刀尖 z=18(切深 2 mm),刀轴始终 +Z,分 segments 段(首尾重合)。
// 结果:半径 [12,18] 的环形槽底 z=18,中心岛与外圈保持 z=20。
struct FlatCircleDemo {
    RectangularStockSpec spec;
    TriDexelModel stock;
    DemoOperation op;
};

FlatCircleDemo buildFlatCircleDemo(double dexelStep, int segments = 48);

} // namespace camx::sim
