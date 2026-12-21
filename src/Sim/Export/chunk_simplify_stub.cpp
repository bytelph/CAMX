#include "Sim/Export/chunk_simplify.h"

#include "Sim/Export/mesh_simplify.h"

namespace camx::sim {

// 未启用 CGAL（CAMX_WITH_CGAL=OFF 或头文件缺失）时的占位实现：
// 仍先执行基础表面焊接/预检并填充统计；预检错误优先于 CGAL 未启用提示。
ChunkSimplifyResult simplifyChunksLocal(const TriMesh& fullTruthMesh,
                                        const ChunkSimplifyParams& params,
                                        const std::atomic<bool>* cancel) {
    ChunkSimplifyResult result;
    ChunkSimplifyReport& rep = result.report;
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        return result;
    }
    MeshSimplifyParams wp;
    wp.weldEpsilonMm = params.weldEpsilonMm;
    const MeshWeldResult weld = weldExportMesh(fullTruthMesh, wp);
    rep.inputTriangles = weld.inputTriangles;
    if (!weld.ok) {
        rep.ok = false;
        rep.error = weld.error;
        return result;
    }
    rep.inputTriangles = weld.weldedTriangles;
    rep.ok = false;
    rep.error = "CGAL 未启用（CAMX_WITH_CGAL=OFF）";
    return result;
}

ChunkSimplifyResult simplifyDisplayChunksLocal(
    const std::map<ChunkCoord, ChunkMesh>& displayChunks,
    const ChunkSimplifyParams& params, const std::atomic<bool>* cancel) {
    (void)params;
    ChunkSimplifyResult result;
    ChunkSimplifyReport& rep = result.report;
    if (cancel && cancel->load()) {
        rep.cancelled = true;
        rep.error = "已取消";
        return result;
    }
    if (displayChunks.empty()) {
        rep.ok = false;
        rep.error = "没有可导出的网格";
        return result;
    }
    std::size_t tris = 0;
    for (const auto& kv : displayChunks) tris += kv.second.indices.size() / 3u;
    rep.inputTriangles = tris;
    rep.chunkCount = displayChunks.size();
    rep.ok = false;
    rep.error = "CGAL 未启用（CAMX_WITH_CGAL=OFF）";
    return result;
}

} // namespace camx::sim
