#pragma once

#include "Sim/NC/nc_program.h"

#include <string>

namespace camx::sim {

struct NcMillingJob;

// 局部约束与全局网格分离，后续可按扫掠区域分配局部间距。
struct SegmentPrecision {
    double gridStep = 0;
    double poseStep = 0;
    double arcSagitta = 0;
    bool analyticFlat = false;
    const char* feature = "";
};

struct PrecisionPlan {
    double target = 0;
    double toolChord = 0; // 母线、周向各自的弦高
    double arcSagitta = 0;
    double motionTolerance = 0;
    double surfaceTolerance = 0;
    double gridStep = 0;
    Vec3 spacing{};
    double gridMiB = 0; // 三向 Tile 全部物化，单区间估算
    int limitingTool = 0;
    unsigned limitingLine = 0;
    std::string feature;
    std::string error;
    bool toolMeshLimited = false;
};

SegmentPrecision planSegment(const PrecisionPlan& plan, const NcMove& move,
                             double diameter, double cornerRadius);
PrecisionPlan planTriDexel(const NcMillingJob& job, const NcProgram& program,
                           std::size_t blocks, const Aabb& stock, bool trimOriginal = false);

} // namespace camx::sim
