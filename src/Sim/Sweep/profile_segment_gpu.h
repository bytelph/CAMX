#pragma once

// 母线段 GPU 数据布局(技术方案 §6.1 的 ProfileSegmentGpu / ToolProfileGpu,Phase 3)。
//
// 与 sweep_corrected_shaders.h 里的 GLSL `struct Segment`(std140)逐字段一一对应:
//   meta  = (type, pad, pad, pad)         type = 0 直线 / 1 圆弧
//   line  = (r0, z0, r1, z1)              直线两端点
//   arc0  = (centerR, centerZ, radius, pad)
//   arc1  = (startAngle, endAngle, pad, pad)
// 每段固定 64 字节(4×vec4),全 16 字节对齐,std140 布局与 std430 一致(无需填充)。
// 注:GL 3.3 core 的 UBO 只支持 std140(SSBO 的 std430 需 GL 4.3+ / NV 扩展),故此处用
// std140 以在无专用驱动(如微软软件光栅)上可移植。
//
// GPU 修正片元着色器以 segmentId 索引该数组,读取 type 后分发到直线/圆弧解析求交。

#include "Sim/Tool/revolved_profile.h"

#include <cstdint>

namespace camx::sim {

struct alignas(16) ProfileSegmentGpu {
    float type = 0.0f; // 0 = Line, 1 = Arc
    float pad0 = 0.0f;
    float pad1 = 0.0f;
    float pad2 = 0.0f;
    float r0 = 0.0f, z0 = 0.0f, r1 = 0.0f, z1 = 0.0f;
    float centerR = 0.0f, centerZ = 0.0f, radius = 0.0f, padArc = 0.0f;
    float startAngle = 0.0f, endAngle = 0.0f, pad3 = 0.0f, pad4 = 0.0f;

    static ProfileSegmentGpu fromSegment(const ProfileSegment& s) {
        ProfileSegmentGpu g;
        g.type = (s.type == ProfileSegmentType::Arc) ? 1.0f : 0.0f;
        g.r0 = static_cast<float>(s.r0);
        g.z0 = static_cast<float>(s.z0);
        g.r1 = static_cast<float>(s.r1);
        g.z1 = static_cast<float>(s.z1);
        g.centerR = static_cast<float>(s.centerR);
        g.centerZ = static_cast<float>(s.centerZ);
        g.radius = static_cast<float>(s.radius);
        g.startAngle = static_cast<float>(s.startAngle);
        g.endAngle = static_cast<float>(s.endAngle);
        return g;
    }
};
static_assert(sizeof(ProfileSegmentGpu) == 64, "ProfileSegmentGpu 必须为 64 字节(std140 4×vec4)");

// 整刀母线段集合(GPU 上传用)。
struct ToolProfileGpu {
    static constexpr int kMaxSegments = 8;
    ProfileSegmentGpu segments[kMaxSegments];
    int segmentCount = 0;

    static ToolProfileGpu fromProfile(const ToolProfile& p) {
        ToolProfileGpu g;
        g.segmentCount = 0;
        for (const ProfileSegment& s : p.segments) {
            if (g.segmentCount >= kMaxSegments) {
                break;
            }
            g.segments[g.segmentCount++] = ProfileSegmentGpu::fromSegment(s);
        }
        return g;
    }
};

} // namespace camx::sim
