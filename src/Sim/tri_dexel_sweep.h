#pragma once

// TriDexel GPU 路线 —— OpenGL 实例化渲染采样(论文 4.2.1)。
// 本头文件提供 GPU 算法在 CPU 端的全部几何/数据准备:
//   离散次数 N(式 4-2)、位姿集 CurrPostureSet(式 4-1)、模型矩阵集 ModelMatrixSet(式 4-3)、
//   扫掠体包围盒 SweptBox、屏幕空间变换(式 4-5)、帧缓冲池 FBO_Pointers(图 4-7/4-8)。
// 实际 GL 渲染在 src/Sim/gpu/(着色器 + GL 实现);CPU 端提供等价的参考采样
// `sampleSweptDepthCpu`(面片深度,未矫正),供无 GL 环境下测试与 M5.2 矫正的输入。
// 保持 Qt-free / 无 OCCT。

#include "Sim/instruction.h"   // Posture / lerpPosture
#include "Sim/sim_types.h"     // Vec3 / Aabb / TriMesh
#include "Sim/tool_profile.h"  // Tool
#include "Sim/tri_dexel.h"     // Dir / TriDexelModel

#include <cstdint>
#include <utility>
#include <vector>

namespace camx::sim {

// 4×4 齐次变换矩阵(列主序,GL 约定:m[col*4 + row])。
struct Mat4 {
    float m[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

    float& operator()(int row, int col) { return m[col * 4 + row]; }
    float operator()(int row, int col) const { return m[col * 4 + row]; }
};

Mat4 mat4Identity();
// 位姿 → 刀具局部→世界 的模型矩阵(刀轴 +Z 旋转到 direction,刀尖平移 position)。
Mat4 makeModelMatrix(const Posture& p);
// 刚体变换的逆矩阵(R^T, -R^T·t),精确求逆。
Mat4 invertModelMatrix(const Mat4& m);
// 点(齐次 w=1)与方向(w=0)的矩阵变换(双精度累加)。
Vec3 transformPoint(const Mat4& m, const Vec3& p);
Vec3 transformDirection(const Mat4& m, const Vec3& d);

// 式 4-2:离散次数 N = (max extent / UnitLength) * k(k>1 可调,向上取整,至少 1)。
int discretizeCount(double maxExtent, double unitLength, double k);

// 式 4-1:位姿集(线性插值,n+1 个,含首尾;刀轴 LERP 后归一化)。
std::vector<Posture> discretizePostures(const Posture& last, const Posture& target, int n);

// 式 4-3:位姿集 → ModelMatrixSet。
std::vector<Mat4> buildModelMatrixSet(const std::vector<Posture>& postures);

// 刀具局部系包围盒(由回转母线直接解析:r_max 与 z 范围)。
Aabb toolLocalBounds(const Tool& tool);
// 刀具局部包围盒在位姿 p 下的世界包围盒。
Aabb transformBox(const Aabb& box, const Posture& p);

// 式 4-4:扫掠体在模型网格上的投影索引范围(axisA/axisB 为该方向的两网格轴)。
struct SweptRange {
    int minA = 0;
    int minB = 0;
    int w = 0;  // maxA - minA + 1(<=0 表示无覆盖)
    int h = 0;  // maxB - minB + 1
};
SweptRange sweepGridRange(const Aabb& sweptBox, const Aabb& modelBox, double unitLength,
                          int N, int axisA, int axisB);

// 式 4-5:世界坐标 → 屏幕空间(对齐 Dexel 网格中心)。
// x/y 用模型原点与 SweptIndex 偏移,depth 轴仅标准化到 [-1,1];分母均为 (sxmax-sxmin)。
Vec3 screenTransform(const Vec3& world, const Aabb& sweptBox, const Aabb& modelBox,
                     const SweptRange& range, int depthAxis, int axisA, int axisB,
                     double unitLength);

// 帧缓冲池(图 4-7/4-8):按 (⌈W/g⌉·g, ⌈H/g⌉·g) 梯度延迟初始化 + 复用。
// 本类只负责尺寸分级与槽位生命周期记录(handle 为占位 id);真实 GL 帧缓冲创建见 gpu/。
class FboPool {
public:
    explicit FboPool(int gradient = 100) : gradient_(gradient > 0 ? gradient : 100) {}

    struct Slot {
        int p = 0;
        int q = 0;
        uint32_t handle = 0;
        bool inUse = false;
    };

    // 获取能容纳 W×H 的槽(p,q 为 ⌈·/g⌉·g);存在空闲同尺寸槽则复用,否则新建。
    const Slot* acquire(int w, int h);
    void release(const Slot* slot);

    std::size_t size() const { return slots_.size(); }  // 已分配槽数(泄漏/复用检测)
    int gradient() const { return gradient_; }

private:
    int gradient_;
    std::vector<Slot> slots_;
    uint32_t nextHandle_ = 1;
};

// 某一方向上的扫掠体采样深度场(未矫正或已矫正)。
struct SweptDepth {
    Dir dir = Dir::Z;
    Aabb modelBox{};
    int N = 0;                 // 模型网格分辨率(该方向)
    double unitLength = 0.0;
    SweptRange range{};        // 扫掠体覆盖的网格范围
    // depth[局部 a + b*w] = (hbot, htop);first > second 表示该射线无覆盖(空)。
    std::vector<std::pair<float, float>> depth;

    int w() const { return range.w; }
    int h() const { return range.h; }
    bool empty(int a, int b) const {
        const auto& p = depth[std::size_t(a) + std::size_t(b) * range.w];
        return p.first > p.second;
    }
    std::pair<double, double> at(int a, int b) const {
        const auto& p = depth[std::size_t(a) + std::size_t(b) * range.w];
        return {p.first, p.second};
    }
};

// 扫掠采样的公共准备:离散位姿集 + 模型矩阵集 + 扫掠体包围盒 + 网格范围 + 轴向分解。
// 供 sampleSweptDepthCpu / sampleSweptDepthAnalytic 复用。
struct SweepSampleSetup {
    std::vector<Posture> postures;
    std::vector<Mat4> matrices;
    Aabb sweptBox{};
    SweptRange range{};
    int depthAxis = 0;
    int axisA = 0;
    int axisB = 0;
};
SweepSampleSetup prepareSweepSample(const Tool& tool, const Posture& last,
                                    const Posture& target, const TriDexelModel& model,
                                    Dir dir, double k);

// CPU 参考采样(面片深度,未矫正):等价于 GPU 实例化渲染 + 深度测试取 min/max 的语义,
// 直接对每条网格射线与各姿态刀具表面三角网格求交,取最近/最远深度。
SweptDepth sampleSweptDepthCpu(const Tool& tool, const Posture& last,
                               const Posture& target, const TriDexelModel& model,
                               Dir dir, double k);

} // namespace camx::sim
