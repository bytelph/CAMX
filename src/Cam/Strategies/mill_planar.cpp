#include "Cam/Strategies/mill_planar.h"

#include "Cam/CadAdapter/topology.h"
#include "Cam/Geometry/planar_ops.h"
#include "Cam/Geometry/scanline.h"
#include "Cam/Geometry/zlevel.h"
#include "Cam/Strategies/contour_emit.h"
#include "Cam/Strategies/path_writer.h"
#include "Cam/Strategies/region_resolver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace camx::cam {

namespace {

std::vector<std::vector<Vec2>> shrinkOrRaw(const Frame& frame,
                                           const std::vector<std::vector<Vec2>>& loops,
                                           double delta, double maxStep, bool& shrunk) {
    std::vector<std::vector<Vec2>> result;
    if (delta > 1e-9 && shrinkLoops(frame, loops, delta, result, maxStep)) {
        shrunk = true;
        return result;
    }
    shrunk = false;
    return loops;
}

Vec2 averagePoint(const std::vector<std::vector<Vec2>>& loops) {
    Vec2 sum{0.0, 0.0};
    std::size_t n = 0;
    for (const auto& loop : loops) {
        for (const auto& p : loop) {
            sum += p;
            ++n;
        }
    }
    return n ? sum / static_cast<double>(n) : Vec2{0.0, 0.0};
}

struct ZRange {
    double top = 0.0;
    double bottom = 0.0;
};

ZRange regionZRange(const Operation& operation, const CadModel& model,
                    const PlanarRegion& region) {
    ZRange range;
    const double floorZ = region.frame.origin.z;
    Vec3 lo, hi;
    const bool hasBounds = topology::shapeBounds(model.shape, lo, hi);

    const MachiningRegion* machining =
        operation.regions.empty() ? nullptr : &operation.regions.front();
    const bool useLevels = operation.params.useRegionLevels && machining != nullptr;

    if (useLevels && machining->topLevel > floorZ + 1e-6) {
        range.top = machining->topLevel;
    } else if (operation.params.topZ > floorZ + 1e-6) {
        range.top = operation.params.topZ;
    } else if (hasBounds && hi.z > floorZ + 1e-6 &&
               (operation.type == OperationType::Pocket ||
                operation.type == OperationType::ZLevelRoughing)) {
        range.top = hi.z;
    } else {
        range.top = floorZ;
    }

    if (useLevels && machining->bottomLevel < range.top - 1e-6 &&
        machining->bottomLevel < floorZ + 1e-6) {
        range.bottom = machining->bottomLevel;
    } else if (operation.params.bottomZ < range.top - 1e-6) {
        // bottomZ 默认 0；同时限制在模型包围盒内，避免加工到毛坯下方。
        range.bottom = hasBounds ? std::max(operation.params.bottomZ, lo.z)
                                 : operation.params.bottomZ;
    } else if (operation.type == OperationType::PlanarProfile && hasBounds) {
        range.bottom = std::min(floorZ, lo.z);
    } else {
        range.bottom = floorZ;
    }

    if (range.bottom >= range.top - 1e-6)
        range.bottom = range.top - std::max(operation.params.stepdown, 1e-3);
    return range;
}

StrategyResult generateFaceMilling(const Operation& operation, const CadModel& model,
                                   const PlanarRegion& region, const StrategyOptions& options) {
    StrategyResult result;
    ValidationResult validation;
    const std::vector<std::vector<Vec2>> loops = region.allClosedLoops();
    if (loops.empty()) {
        validation.error(ErrorCode::RegionInvalid, "平面区域没有闭合边界");
        result.validation = validation;
        return result;
    }

    const double cutZ = region.frame.origin.z - std::max(0.0, operation.params.stockAllowanceZ);
    const double safeZ = std::max(operation.params.safeZ, cutZ + 5.0);
    const double clearanceZ = std::max(operation.params.clearanceZ, safeZ + 5.0);

    const double toolRadius = operation.tool.effectiveRadius();
    const double delta = toolRadius + operation.params.stockAllowanceXY;
    bool shrunk = false;
    std::vector<std::vector<Vec2>> toolLoops =
        shrinkOrRaw(region.frame, loops, delta, options.maxStep, shrunk);
    if (!shrunk)
        validation.warning("轮廓向内偏置失败，按原始边界生成刀路（可能过切）");

    double stepover = operation.params.stepover;
    if (stepover <= 1e-9)
        stepover = std::max(0.5 * operation.tool.diameter, 0.1);
    const bool zigzag = operation.type == OperationType::FaceMillingZigzag;
    const bool centerPattern = operation.type == OperationType::FaceMillingCenter;

    std::vector<ScanSegment> segments =
        scanlinePasses(toolLoops, operation.params.cutAngle, stepover, zigzag);
    if (segments.empty()) {
        validation.error(ErrorCode::PathEmpty, "扫描线没有产生有效刀路（区域可能小于刀具）");
        result.validation = validation;
        return result;
    }

    if (centerPattern) {
        const Vec2 center = averagePoint(toolLoops);
        const Vec2 normal{-std::sin(operation.params.cutAngle),
                          std::cos(operation.params.cutAngle)};
        std::sort(segments.begin(), segments.end(), [&](const ScanSegment& a, const ScanSegment& b) {
            const Vec2 ma = (a.start + a.end) * 0.5 - center;
            const Vec2 mb = (b.start + b.end) * 0.5 - center;
            return std::abs(ma.dot(normal)) < std::abs(mb.dot(normal));
        });
    }

    PathWriter writer(operation, options);
    const Vec2 firstStart = segments.front().start;
    writer.rapidTo({firstStart.x, firstStart.y, clearanceZ});
    writer.rapidTo({firstStart.x, firstStart.y, safeZ});
    writer.approachTo(contourPoint(region.frame, firstStart, cutZ));

    bool first = true;
    for (const auto& segment : segments) {
        if (!first) {
            if (zigzag) {
                writer.linkTo(contourPoint(region.frame, segment.start, cutZ));
            } else {
                writer.retractToSafe(safeZ);
                writer.rapidTo({segment.start.x, segment.start.y, safeZ});
                writer.approachTo(contourPoint(region.frame, segment.start, cutZ));
            }
        }
        writer.cutTo(contourPoint(region.frame, segment.end, cutZ));
        first = false;
    }
    writer.retractToSafe(safeZ);
    writer.retractTo({writer.current().x, writer.current().y, clearanceZ});

    return finalizeToolpath(operation, options, writer, validation);
}

StrategyResult generatePocket(const Operation& operation, const CadModel& model,
                              const PlanarRegion& region, const StrategyOptions& options) {
    StrategyResult result;
    ValidationResult validation;
    const std::vector<std::vector<Vec2>> loops = region.allClosedLoops();
    if (loops.empty()) {
        validation.error(ErrorCode::RegionInvalid, "腔铣区域没有闭合边界");
        result.validation = validation;
        return result;
    }

    const ZRange range = regionZRange(operation, model, region);
    const double safeZ = std::max(operation.params.safeZ, range.top + 5.0);
    const double clearanceZ = std::max(operation.params.clearanceZ, safeZ + 5.0);
    const double stepover = operation.params.stepover > 1e-9
                                ? operation.params.stepover
                                : std::max(0.5 * operation.tool.diameter, 0.1);
    const double stepdown = operation.params.stepdown > 1e-9 ? operation.params.stepdown : 1.0;
    const double startDelta = operation.tool.effectiveRadius() +
                              operation.params.stockAllowanceXY;

    // 2D 包围盒尺寸用于限制偏置圈数。
    double maxCoord = 1.0;
    for (const auto& loop : loops)
        for (const auto& p : loop)
            maxCoord = std::max(maxCoord, std::max(std::abs(p.x), std::abs(p.y)));
    const double maxDelta = 2.0 * maxCoord + 1.0;

    PathWriter writer(operation, options);
    writer.rapidTo({0.0, 0.0, clearanceZ});

    const std::vector<double> levels = zLevels(range.top, range.bottom, stepdown);
    bool produced = false;
    for (double z : levels) {
        double delta = startDelta;
        int passes = 0;
        while (delta < maxDelta && passes < 2000) {
            std::vector<std::vector<Vec2>> passLoops;
            if (!shrinkLoops(region.frame, loops, delta, passLoops, options.maxStep))
                break;
            if (passLoops.empty())
                break;
            emitContourPass(writer, region.frame, passLoops, z, safeZ);
            produced = true;
            delta += stepover;
            ++passes;
        }
        if (passes == 0 && !produced)
            validation.warning("某一层无法向内偏置（型腔可能小于刀具），已跳过");
    }

    if (!produced)
        validation.error(ErrorCode::OffsetFailed, "腔铣没有生成有效轮廓（检查刀具直径与区域）");
    writer.retractTo({writer.current().x, writer.current().y, clearanceZ});
    return finalizeToolpath(operation, options, writer, validation);
}

StrategyResult generateProfile(const Operation& operation, const CadModel& model,
                               const PlanarRegion& region, const StrategyOptions& options) {
    StrategyResult result;
    ValidationResult validation;
    const std::vector<std::vector<Vec2>> loops = region.allClosedLoops();
    if (loops.empty()) {
        validation.error(ErrorCode::RegionInvalid, "轮廓区域没有闭合边界");
        result.validation = validation;
        return result;
    }

    const ZRange range = regionZRange(operation, model, region);
    const double safeZ = std::max(operation.params.safeZ, range.top + 5.0);
    const double clearanceZ = std::max(operation.params.clearanceZ, safeZ + 5.0);
    const double stepdown = operation.params.stepdown > 1e-9 ? operation.params.stepdown : 1.0;
    const double delta = operation.tool.effectiveRadius() +
                         operation.params.stockAllowanceXY;

    const bool inside = operation.type == OperationType::Pocket ||
                        (!operation.regions.empty() &&
                         operation.regions.front().type == RegionType::Pocket);
    std::vector<std::vector<Vec2>> toolLoops;
    bool okOffset = inside ? shrinkLoops(region.frame, loops, delta, toolLoops, options.maxStep)
                           : growLoops(region.frame, loops, delta, toolLoops, options.maxStep);
    if (!okOffset) {
        okOffset = inside ? growLoops(region.frame, loops, delta, toolLoops, options.maxStep)
                          : shrinkLoops(region.frame, loops, delta, toolLoops, options.maxStep);
    }
    if (!okOffset) {
        validation.warning("轮廓偏置失败，按原始边界生成（未补偿刀具半径）");
        toolLoops = loops;
    }

    PathWriter writer(operation, options);
    writer.rapidTo({0.0, 0.0, clearanceZ});

    const std::vector<double> levels = zLevels(range.top, range.bottom, stepdown);
    for (double z : levels) {
        emitContourPass(writer, region.frame, toolLoops, z, safeZ,
                        std::max(0.0, operation.params.leadInLength),
                        std::max(0.0, operation.params.leadOutLength));
    }
    writer.retractTo({writer.current().x, writer.current().y, clearanceZ});
    return finalizeToolpath(operation, options, writer, validation);
}

} // namespace

bool MillPlanarStrategy::supports(OperationType type) const {
    switch (type) {
    case OperationType::FaceMillingZigzag:
    case OperationType::FaceMillingOneWay:
    case OperationType::FaceMillingCenter:
    case OperationType::PlanarProfile:
    case OperationType::Pocket:
        return true;
    default:
        return false;
    }
}

StrategyResult MillPlanarStrategy::generate(const Operation& operation, const CadModel& model,
                                            const StrategyOptions& options) const {
    StrategyResult result;
    if (model.empty()) {
        result.validation.error(ErrorCode::EmptyGeometry, "模型为空");
        return result;
    }
    if (operation.tool.diameter <= 0.0) {
        result.validation.error(ErrorCode::ToolInvalid, "刀具直径必须大于 0");
        return result;
    }

    ResolvedRegions resolved = resolveOperationRegion(operation, model, options.maxStep);
    if (resolved.planar.empty()) {
        result.validation.error(ErrorCode::RegionInvalid,
                                resolved.diagnostic.empty() ? "没有可加工的平面区域"
                                                            : resolved.diagnostic);
        return result;
    }
    if (resolved.fallback)
        result.validation.warning(resolved.diagnostic);

    const PlanarRegion& region = resolved.planar.front();
    switch (operation.type) {
    case OperationType::FaceMillingZigzag:
    case OperationType::FaceMillingOneWay:
    case OperationType::FaceMillingCenter: {
        StrategyResult r = generateFaceMilling(operation, model, region, options);
        // 保留解析阶段的警告。
        for (const auto& m : result.validation.messages)
            r.validation.messages.insert(r.validation.messages.begin(), m);
        return r;
    }
    case OperationType::Pocket: {
        StrategyResult r = generatePocket(operation, model, region, options);
        for (const auto& m : result.validation.messages)
            r.validation.messages.insert(r.validation.messages.begin(), m);
        return r;
    }
    case OperationType::PlanarProfile: {
        StrategyResult r = generateProfile(operation, model, region, options);
        for (const auto& m : result.validation.messages)
            r.validation.messages.insert(r.validation.messages.begin(), m);
        return r;
    }
    default:
        result.validation.error(ErrorCode::NotSupported, "mill_planar 不支持该工序类型");
        return result;
    }
}

} // namespace camx::cam
