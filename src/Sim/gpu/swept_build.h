#pragma once

// GPU 扫掠体建场后端(论文 §4.3.1.2 图 4-28,P5)—— host 端。
// 仅 Windows + MSVC:隐藏窗口 + WGL 无头上下文 + wglGetProcAddress 加载 GL 4.3 核心函数,
// 编译计算着色器(swept_build_shader.h),把一批世界坐标点的 sweptToolSdf(粗扫描 + 黄金分割)
// 一次性在 GPU 上求值,回传 float SDF。语义与 CPU sweep.cpp 的 sweptToolSdf 一致。
// 任何一步失败(无 GPU / 不支持 4.3 / 编译失败 / 读回不完整)→ available()==false 或
// computeSweptSdf()==false,调用方回退 CPU sweptToolSdf(生产路径不变)。
// Qt-free / 无 OCCT;仅链接系统 OpenGL 1.1(opengl32)+ 窗口/设备上下文(user32/gdi32)。

#include "Sim/instruction.h"
#include "Sim/sim_types.h"
#include "Sim/tool_profile.h"

#include <memory>
#include <vector>

namespace camx::sim::gpu {

class SweptBuildBackend {
public:
    SweptBuildBackend();
    ~SweptBuildBackend();
    SweptBuildBackend(const SweptBuildBackend&) = delete;
    SweptBuildBackend& operator=(const SweptBuildBackend&) = delete;
    SweptBuildBackend(SweptBuildBackend&&) noexcept;
    SweptBuildBackend& operator=(SweptBuildBackend&&) noexcept;

    bool available() const;

    // 批量求扫掠体 SDF:out[i] = sweptToolSdf(tool, from, to, stepSize, pts[i],
    // slerpDirections)(float,~1e-6 相对误差,符号安全)。失败 / 不可用返回 false(out 不变);
    // pts 为空直接返回 true(out 清空)。tool.profile 为空(非法刀具)返回 false。
    bool computeSweptSdf(const Tool& tool, const Posture& from, const Posture& to,
                         double stepSize, bool slerpDirections,
                         const std::vector<Vec3>& pts, std::vector<float>& out);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim::gpu
