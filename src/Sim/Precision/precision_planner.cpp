#include "Sim/Precision/precision_planner.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Sweep/planar_tool_sweep.h"

#include <algorithm>
#include <cmath>

namespace camx::sim {
namespace {
double chord(double r, double e) {
    e = std::min(e, r);
    return 2 * std::sqrt(e * (2 * r - e));
}
} // namespace

SegmentPrecision planSegment(const PrecisionPlan& p, const NcMove& m, double d, double corner) {
    SegmentPrecision s;
    s.analyticFlat = corner <= 1e-9;
    s.arcSagitta = s.analyticFlat ? std::min(p.arcSagitta, .002) : p.arcSagitta;
    const double r = d * .5;
    s.poseStep = s.analyticFlat ? 0 : std::min(d * .25, chord(corner, p.motionTolerance));
    s.gridStep = d / 10;
    s.feature = "刀具直径";
    auto limit = [&](double h, const char* name) {
        if (h < s.gridStep) {
            s.gridStep = h;
            s.feature = name;
        }
    };
    auto curve = [&](double radius, const char* name) {
        limit(chord(radius, p.surfaceTolerance) / std::sqrt(2.), name);
    };
    curve(r, "刀具外圆");
    if (!s.analyticFlat) curve(corner, "刀尖圆角");
    if (m.kind == NcMoveKind::Arc) {
        for (const auto& pt : {m.start, m.end}) {
            const double inner = std::hypot(pt.x - m.arcCenter.x, pt.y - m.arcCenter.y) - r;
            if (inner > 1e-9) {
                curve(inner, "圆弧内壁");
                limit(inner * .5, "中心料芯");
            }
        }
    }
    return s;
}

PrecisionPlan planTriDexel(const NcMillingJob& job, const NcProgram& program,
                           std::size_t blocks, const Aabb& stock, bool trimOriginal) {
    PrecisionPlan p;
    p.target = job.cutTolerance;
    if (!std::isfinite(p.target) || p.target < 1e-6 || p.target > 1.) {
        p.error = "切削公差应在 0.000001 到 1 mm 之间";
        return p;
    }
    p.toolChord = .08 * p.target;
    p.arcSagitta = .20 * p.target;
    p.motionTolerance = .16 * p.target;
    p.surfaceTolerance = .40 * p.target;
    for (std::size_t i = 0; i < std::min(blocks, program.moves.size()); ++i) {
        const auto& m = program.moves[i];
        if ((m.kind == NcMoveKind::Rapid && !job.includeRapids) ||
            std::min(m.start.z, m.end.z) > stock.max.z) continue;
        const auto it = job.tools.find(m.tool);
        const double d = it == job.tools.end() ? job.toolDiameter : it->second.diameter;
        const double c = it == job.tools.end() ? job.toolCornerRadius : it->second.cornerRadius;
        const double r = d * .5;
        const double length = it == job.tools.end() ? job.toolLength : it->second.length;
        Aabb bounds{{std::min(m.start.x, m.end.x) - r, std::min(m.start.y, m.end.y) - r,
                     std::min(m.start.z, m.end.z)},
                    {std::max(m.start.x, m.end.x) + r, std::max(m.start.y, m.end.y) + r,
                     std::max(m.start.z, m.end.z) + length}};
        if (m.kind == NcMoveKind::Arc) {
            const double orbit = std::max(std::hypot(m.start.x - m.arcCenter.x, m.start.y - m.arcCenter.y),
                                          std::hypot(m.end.x - m.arcCenter.x, m.end.y - m.arcCenter.y));
            bounds.min.x = m.arcCenter.x - orbit - r;
            bounds.min.y = m.arcCenter.y - orbit - r;
            bounds.max.x = m.arcCenter.x + orbit + r;
            bounds.max.y = m.arcCenter.y + orbit + r;
        }
        if (!bounds.intersects(stock)) continue;
        const auto s = planSegment(p, m, d, c);
        if (p.gridStep == 0 || s.gridStep < p.gridStep) {
            p.gridStep = s.gridStep;
            p.limitingLine = m.line;
            p.limitingTool = m.tool;
            p.feature = s.feature;
        }
        // 刀具网格周向最多 256 段，按实际可达弦高提示。
        const bool planar = PlanarToolSweep::supports(m, c, length);
        if (!planar && !s.analyticFlat && d * std::pow(std::sin(3.141592653589793 / 512), 2) > p.toolChord)
            p.toolMeshLimited = true;
        if (!planar && s.poseStep > 0 && (m.end - m.start).length() / s.poseStep > 1000000) {
            p.error = "单段刀位采样过多，请放宽公差或拆分程序段";
            return p;
        }
        if (m.kind == NcMoveKind::Arc && (!planar || trimOriginal)) {
            ArcFlattenOptions opts;
            opts.sagittaTolerance = s.arcSagitta;
            opts.maxAngleRad = std::clamp(job.arcMaxAngleDeg, .1, 90.) * 0.017453292519943295;
            if (requiredArcSegments(m, opts) > opts.maxSegments) {
                p.error = "圆弧分段超过上限，请拆分圆弧或放宽公差（行 " +
                          std::to_string(m.line) + "）";
                return p;
            }
        }
    }
    if (p.gridStep == 0) {
        p.gridStep = 1.;
        p.feature = "无接触运动";
    }
    const Vec3 size = stock.max - stock.min;
    auto tiles = [&](double length, double& spacing) {
        const double n = std::max(1., std::ceil(length / p.gridStep));
        spacing = length / n;
        if (!std::isfinite(length) || length <= 0 || n > 10000000)
            p.error = "毛坯尺寸或网格轴节点数超出范围";
        return std::ceil((n + 1) / DexelGrid::kTileSize);
    };
    const double x = tiles(size.x, p.spacing.x);
    const double y = tiles(size.y, p.spacing.y);
    const double z = tiles(size.z, p.spacing.z);
    p.gridMiB = (x*y + y*z + z*x) * (sizeof(DexelGrid::Tile) +
        DexelGrid::kTileSize * DexelGrid::kTileSize * sizeof(DexelIntervals)) / 1048576.;
    if (p.error.empty() && !(p.gridMiB <= job.gridBudgetMiB))
        p.error = "预计三向网格内存 " + std::to_string(p.gridMiB) +
                  " MiB 超出预算，请放宽切削公差或改用手动步长";
    return p;
}
} // namespace camx::sim
