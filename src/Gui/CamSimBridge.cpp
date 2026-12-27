#include "Gui/CamSimBridge.h"

#include "Sim/Tool/tool_display_mesh.h"
#include "Sim/Tool/tool_factory.h"
#include "Sim/Tool/tool_mesh.h"

#include <algorithm>
#include <cmath>

namespace camx::gui {

namespace {

camx::sim::Vec3 toSim(const camx::cam::Vec3& v) {
    return {v.x, v.y, v.z};
}

// 合并采样所有刀路：返回每个采样的工件坐标 sim 位姿 + 是否切削 + 运动类型。
// 刀轴按段起终点线性插值（首段起点用 startToolAxis），三轴恒 +Z，五轴得到连续刀轴。
struct SampledStream {
    std::vector<camx::sim::ToolPose> poses;
    std::vector<bool> cutting;
};

SampledStream sampleAll(const std::vector<camx::cam::Toolpath>& toolpaths,
                        const camx::cam::Vec3& startToolAxis) {
    SampledStream out;
    camx::cam::SamplingOptions options;
    options.chordTolerance = 0.01;   // 与刀具显示网格回转容差一致
    options.maxStepLength = 1.0;     // 与默认 Dexel 步长一致

    camx::cam::Vec3 prevAxis = startToolAxis;
    for (const auto& path : toolpaths) {
        for (const auto& seg : path.segments) {
            const camx::cam::Vec3 endAxis = seg.toolAxis;
            const auto samples = camx::cam::sampleSegment(seg, options);
            if (samples.empty())
                continue;
            const std::size_t n = samples.size() - 1;
            for (std::size_t i = 0; i < samples.size(); ++i) {
                const double t = n ? static_cast<double>(i) / static_cast<double>(n) : 1.0;
                camx::cam::Vec3 axis = prevAxis + (endAxis - prevAxis) * t;
                if (axis.lengthSquared() < 1e-12)
                    axis = {0.0, 0.0, 1.0};
                else
                    axis = axis.normalized();

                const camx::cam::SampledPose& sp = samples[i];
                out.poses.push_back(
                    camx::sim::makeToolPose(toSim(sp.pose.tcpPosition), toSim(axis)));
                // 与内核校验同规：段标记切削或运动类型属切削即视为切削运动。
                out.cutting.push_back(sp.isCutting || camx::cam::isCuttingMotion(sp.motion));
            }
            prevAxis = endAxis;
        }
    }
    return out;
}

} // namespace

CamSimCuttingInput buildCamSimCuttingInput(
    const std::vector<camx::cam::Toolpath>& toolpaths, double toolDiameter,
    double toolCornerRadius, double toolCuttingLength, bool hasStockBox,
    const camx::cam::Vec3& stockMin, const camx::cam::Vec3& stockMax,
    const camx::cam::Vec3& startToolAxis)
{
    CamSimCuttingInput out;
    if (toolpaths.empty() || toolDiameter <= 0.0) {
        out.error = "刀路为空或刀具直径无效";
        return out;
    }

    const SampledStream stream = sampleAll(toolpaths, startToolAxis);
    if (stream.poses.size() < 2) {
        out.error = "刀路采样点不足（少于 2 个）";
        return out;
    }

    // 刀具显示网格：刀尖在原点、刀轴 +Z，含刀杆/刀柄（仅显示，不参与材料去除）。
    const double D = toolDiameter;
    const double R = std::clamp(toolCornerRadius, 0.0, D * 0.5);
    const double L = std::max(0.1, toolCuttingLength);
    camx::sim::ToolProfile profile;
    if (R <= 1e-9)
        profile = camx::sim::makeFlatEndProfile(D, L);
    else if (R >= D * 0.5 - 1e-9)
        profile = camx::sim::makeBallEndProfile(D, L);
    else
        profile = camx::sim::makeCornerRadiusProfile(D, R, L);
    const camx::sim::TriMesh cuttingMesh =
        camx::sim::revolveProfileWithTolerance(profile, 0.01).mesh;
    const auto toolMesh = std::make_shared<camx::sim::TriMesh>(
        camx::sim::buildToolDisplayMesh(cuttingMesh, 50.0, 60.0, 22.5, 0.0));

    // 毛坯盒：优先工件毛坯，否则按刀路 AABB + 余量生成（APT 仅导入刀路、无模型时）。
    camx::sim::Aabb box;
    if (hasStockBox) {
        box.min = toSim(stockMin);
        box.max = toSim(stockMax);
    } else {
        camx::sim::Vec3 lo = stream.poses.front().tipPosition;
        camx::sim::Vec3 hi = lo;
        for (const auto& p : stream.poses) {
            lo.x = std::min(lo.x, p.tipPosition.x);
            lo.y = std::min(lo.y, p.tipPosition.y);
            lo.z = std::min(lo.z, p.tipPosition.z);
            hi.x = std::max(hi.x, p.tipPosition.x);
            hi.y = std::max(hi.y, p.tipPosition.y);
            hi.z = std::max(hi.z, p.tipPosition.z);
        }
        const double margin = 5.0;
        lo.x -= margin;
        lo.y -= margin;
        hi.x += margin;
        hi.y += margin;
        hi.z += margin;
        lo.z -= 1.0;   // 比最低刀位再深一点，保证毛坯覆盖最深切削
        box.min = lo;
        box.max = hi;
    }
    if (box.empty()) {
        out.error = "毛坯包围盒无效";
        return out;
    }
    const auto stockMesh =
        std::make_shared<camx::sim::TriMesh>(camx::sim::makeBoxStockMesh(box));

    // 切削段：相邻采样都属于切削运动的连续对（跳过空行程与零长度重复点）。
    camx::sim::MachineCutToolSpec spec;
    spec.diameter = D;
    spec.length = L;
    spec.cornerRadius = R;

    const int total = static_cast<int>(stream.poses.size());
    std::vector<camx::sim::MachineCutSegment> segments;
    std::vector<int> segmentSamples;
    for (int i = 1; i < total; ++i) {
        if (!stream.cutting[static_cast<std::size_t>(i - 1)] ||
            !stream.cutting[static_cast<std::size_t>(i)])
            continue;
        const camx::sim::Vec3& a = stream.poses[static_cast<std::size_t>(i - 1)].tipPosition;
        const camx::sim::Vec3& b = stream.poses[static_cast<std::size_t>(i)].tipPosition;
        if ((b - a).lengthSq() < 1e-12)
            continue;
        camx::sim::MachineCutSegment seg;
        seg.start = stream.poses[static_cast<std::size_t>(i - 1)];
        seg.end = stream.poses[static_cast<std::size_t>(i)];
        seg.tool = spec;
        segments.push_back(seg);
        segmentSamples.push_back(i);
    }

    out.stockMesh = stockMesh;
    out.segments = std::move(segments);
    out.segmentSamples = std::move(segmentSamples);
    out.totalSamples = total;
    out.samplePoses = std::move(stream.poses);
    out.sampleToolMeshes.assign(static_cast<std::size_t>(total), toolMesh);
    return out;
}

} // namespace camx::gui
