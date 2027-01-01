#include "Sim/Export/export_mesh_capture.h"

#include "Sim/Surface/dexel_surface_reconstructor.h"
#include "Sim/ZMap/zmap_surface.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace camx::sim {

TriMesh mergeExportChunks(const std::map<ChunkCoord, ChunkMesh>& visible) {
    TriMesh out;
    std::size_t verts = 0;
    std::size_t tris = 0;
    for (const auto& kv : visible) {
        const ChunkMesh& cm = kv.second;
        if (cm.empty() || cm.indices.size() % 3u != 0u) continue;
        verts += cm.vertices.size();
        tris += cm.indices.size() / 3u;
    }
    out.vertices.reserve(verts);
    out.triangles.reserve(tris);
    for (const auto& kv : visible) {
        const ChunkMesh& cm = kv.second;
        if (cm.empty() || cm.indices.size() % 3u != 0u) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (const MeshVertex& v : cm.vertices) {
            out.vertices.push_back(Vec3{v.px, v.py, v.pz});
        }
        out.sources.insert(out.sources.end(), cm.sources.begin(), cm.sources.end());
        for (std::size_t k = 0; k + 2 < cm.indices.size(); k += 3) {
            out.triangles.push_back({base + cm.indices[k], base + cm.indices[k + 1],
                                     base + cm.indices[k + 2]});
        }
    }
    return out;
}

TriMesh reconstructZMapExportMesh(const ZMapModel& model) {
    return buildZMapSurfaceMesh(model);
}

TriMesh reconstructTriDexelExportMesh(const TriDexelModel& model) {
    DexelSurfaceReconstructor rec(GeometryTolerance{}, SurfaceReconstructionConfig{});
    const ReconstructionResult r = rec.reconstruct(model);
    TriMesh out;
    out.vertices = r.mesh.positions;
    out.triangles = r.mesh.triangles;
    return out;
}

double effectiveSamplingStepMm(const TriDexelModel& model) {
    double step = 0.0;
    const DexelGrid* grids[3] = {&model.xGrid, &model.yGrid, &model.zGrid};
    for (const DexelGrid* g : grids) {
        if (g->du > 0.0) step = std::max(step, g->du);
        if (g->dv > 0.0) step = std::max(step, g->dv);
    }
    return step;
}

double effectiveSamplingStepMm(const ZMapModel& model) {
    double step = 0.0;
    if (model.dx > 0.0) step = std::max(step, model.dx);
    if (model.dy > 0.0) step = std::max(step, model.dy);
    return step;
}

} // namespace camx::sim
