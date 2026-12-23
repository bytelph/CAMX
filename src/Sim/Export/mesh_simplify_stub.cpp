#include "Sim/Export/mesh_simplify.h"

namespace camx::sim {

// 未启用 CGAL（CAMX_WITH_CGAL=OFF 或头文件缺失）时的占位实现：
// 仍执行阶段 1 焊接/预检并填充报告统计，随后返回明确错误。
MeshSimplifyResult simplifyMeshForExport(const TriMesh& rawSoup,
                                         const MeshSimplifyParams& params,
                                         const std::atomic<bool>* cancel) {
    MeshSimplifyResult result;
    const MeshWeldResult weld = weldExportMesh(rawSoup, params);
    MeshSimplifyReport& rep = result.report;
    rep.inputTriangles = weld.inputTriangles;
    rep.weldedVertices = weld.weldedVertices;
    rep.weldedTriangles = weld.weldedTriangles;
    rep.inputOpenEdges = weld.openEdges;
    rep.inputNonManifoldEdges = weld.nonManifoldEdges;
    if (!weld.ok) {
        rep.ok = false;
        rep.error = weld.error;
        return result;
    }
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        return result;
    }
    rep.closed = true;
    rep.manifold = true;
    rep.ok = false;
    rep.error = "CGAL 未启用（CAMX_WITH_CGAL=OFF）";
    return result;
}

} // namespace camx::sim
