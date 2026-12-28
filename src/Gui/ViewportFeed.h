#pragma once

// 纯虚旁路接口：GraphicsViewport 在 GUI 线程把收到的显示数据原样转给 feed，
// 供 WebBridge（浏览器 WebGL2 视口）等旁路消费者镜像同一份显示数据。
// 方法名用 on* 前缀，参数与 GraphicsViewport 同名方法一致；实现方必须快速返回
// （只拷贝 shared_ptr / 小对象入队），不得做编码或网络 IO。

#include "Sim/Common/mat4.h"
#include "Sim/Common/sim_types.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/chunk_page.h"

#include <memory>
#include <vector>

// 机床部件显示网格（由 MachineSimulationController 在 GUI 线程提供）：
// 部件/组件局部网格（已烘焙 STL ModelMatrix）+ 颜色/透明度/可见性。
struct MachinePartMesh {
    int id = 0;                      // 部件/组件下标
    camx::sim::TriMesh mesh;         // 部件局部网格（已烘焙 STL ModelMatrix）
    float r = 0.7f, g = 0.7f, b = 0.7f;
    double transparency = 0.0;       // >0 时 SetTransparency
    // 材质：环境/漫反射/高光强度(0..1)与光泽度(0..1)。
    float ambient = 0.22f;
    float diffuse = 0.80f;
    float specular = 0.45f;
    float shininess = 0.45f;
    bool visible = true;
};

class ViewportFeed {
public:
    virtual ~ViewportFeed() = default;

    // —— 普通仿真显示 ——
    virtual void onSimulationBegin(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationShowWorkpiece(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationSetStockReferenceMesh(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationSetPages(const camx::sim::Aabb& stockBounds,
                                      const std::vector<camx::sim::ChunkPageMesh>& pages,
                                      bool fit) = 0;
    virtual void onSimulationShowPages(const std::vector<camx::sim::ChunkPageMesh>&) = 0;
    virtual void onSimulationRemovePages(const std::vector<camx::sim::ChunkCoord>&) = 0;
    virtual void onSimulationSetToolMesh(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationShowTool(const camx::sim::ToolPose&) = 0;
    virtual void onSimulationSetToolVisible(bool) = 0;
    virtual void onSimulationSetSweptVolume(const camx::sim::TriMesh&) = 0;
    virtual void onSimulationClearSweptVolume() = 0;
    virtual void onSimulationClear() = 0;
    virtual void onSimulationSetStockPose(const camx::sim::Mat4&) = 0;
    virtual void onSimulationSetStockVisible(bool) = 0;

    // —— 机床仿真显示 ——
    virtual void onMachineSetParts(const std::vector<MachinePartMesh>&) = 0;
    virtual void onMachineSetPartTransforms(const std::vector<camx::sim::Mat4>&) = 0;
    virtual void onMachineSetVisibility(const std::vector<bool>&) = 0;
    virtual void onMachineSetToolMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetToolPose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetToolVisible(bool) = 0;
    virtual void onMachineSetStockMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetStockPose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetStockVisible(bool) = 0;
    virtual void onMachineSetWorkpieceMesh(const camx::sim::TriMesh&) = 0;
    virtual void onMachineSetWorkpiecePose(const camx::sim::Mat4&) = 0;
    virtual void onMachineSetWorkpieceVisible(bool) = 0;
    virtual void onMachineClear() = 0;

    // —— 导入模型（阶段 D）——
    virtual void onModelMeshChanged(const std::shared_ptr<const camx::sim::TriMesh>&) {}
    virtual void onModelCleared() {}
};
