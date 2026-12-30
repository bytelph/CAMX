#pragma once

// 基于高斯映射/相切条件的连续刀具扫掠体构建(论文 2.2/2.3)。
//
// 刀具表面被离散为结构化网格(profile 环 × 方位角)。对每个插补位姿:
//   - 每个环对应一个轴点 A=(0,0,zA),轴点速度 v_A 由相邻位姿中心差分得到;
//   - 顶点 f = n · (R^{-1} v_A),f=0 即包络线(高斯球交大圆);
//   - 用 marching-triangles 在刀具网格上提取包络线;
//   - 起点按 f<0(后区)、终点按 f>0(前区)裁剪刀具表面,相邻位姿之间放样包络线。
//
// 输出为封闭/顶部开放的扫掠体三角网格(顶部开放边界应高于毛坯;由调用方校验/回退)。
// Qt-free / OCCT-free。

#include "Sim/Common/geometry_tolerance.h"
#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Tool/revolved_profile.h"

#include <string>
#include <vector>

namespace camx::sim {

struct SweptVolumeConfig {
    int ringsPerSegment = 8;   // 每个母线段的环数
    int angularSubdiv = 48;    // 方位角离散数(下限;实际按弦高容差取更大者)
    double epsilon = 1e-9;     // 相切/焊接容差
    double chordTolerance = 0.008; // mm:球面/圆弧采样的最大弦高(决定球头精度)
    bool requireClosed = false; // 顶部可开放(高于毛坯时不参与布尔)
    // true: 用凸边界环封住刀具顶面开口,得到闭合扫掠体。刀轴接近水平时顶面会进入
    // 毛坯范围,Dexel 射线穿过开放顶面会产生奇数交点并被误判为掠射伪影而漏切;
    // 近水平五轴连续扫掠应开启(默认 false 保持历史“顶面开放”行为)。
    bool capTop = false;
    // 仅 Tri-Dexel 机床仿真开启。复用球头刀采样模板，不缓存世界坐标。
    bool reuseBallTemplate = false;
};

struct SweptVolumeMesh {
    TriMesh mesh;
    bool closed = false;
    bool fallbackRecommended = false; // 网格不可用 / 拓扑变化,应回退离散
    std::string fallbackReason;
    std::vector<std::string> warnings;
};

class SweptVolumeBuilder {
public:
    explicit SweptVolumeBuilder(const SweptVolumeConfig& cfg = {});

    // poses 为一段运动的插补位姿(N>=2)。失败时 mesh 为空且 fallbackRecommended=true。
    SweptVolumeMesh build(const ToolProfile& profile,
                          const std::vector<ToolPose>& poses) const;

private:
    SweptVolumeConfig cfg_;
};

} // namespace camx::sim
