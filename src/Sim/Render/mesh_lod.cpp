#include "Sim/Render/mesh_lod.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <tuple>
#include <vector>

namespace camx::sim {

ChunkMesh decimateChunkMesh(const ChunkMesh& mesh, double cellSize) {
    if (mesh.empty() || cellSize <= 0.0 || mesh.indices.size() % 3 != 0) {
        return mesh;
    }

    const Vec3 o = mesh.bounds.min; // chunk 局部原点(聚类网格对齐)

    // 聚类:key → 输出顶点索引。
    std::map<std::tuple<int, int, int>, int> keyToIdx;
    std::vector<MeshVertex> clusterRep; // 聚类代表点(平均)
    std::vector<Vec3> accum;            // double 位置累计
    std::vector<int> cnt;

    auto clusterOf = [&](const MeshVertex& v) -> int {
        const int ix = static_cast<int>(std::floor((static_cast<double>(v.px) - o.x) / cellSize));
        const int iy = static_cast<int>(std::floor((static_cast<double>(v.py) - o.y) / cellSize));
        const int iz = static_cast<int>(std::floor((static_cast<double>(v.pz) - o.z) / cellSize));
        const auto key = std::make_tuple(ix, iy, iz);
        auto it = keyToIdx.find(key);
        if (it != keyToIdx.end()) return it->second;
        const int idx = static_cast<int>(clusterRep.size());
        keyToIdx.emplace(key, idx);
        clusterRep.push_back({});
        accum.push_back({0.0, 0.0, 0.0});
        cnt.push_back(0);
        return idx;
    };

    // 第一遍:分配聚类并累计位置。
    for (const MeshVertex& v : mesh.vertices) {
        const int idx = clusterOf(v);
        accum[idx] += Vec3{static_cast<double>(v.px), static_cast<double>(v.py),
                           static_cast<double>(v.pz)};
        cnt[idx] += 1;
    }
    for (std::size_t i = 0; i < clusterRep.size(); ++i) {
        const double n = static_cast<double>(cnt[i]);
        clusterRep[i].px = static_cast<float>(accum[i].x / n);
        clusterRep[i].py = static_cast<float>(accum[i].y / n);
        clusterRep[i].pz = static_cast<float>(accum[i].z / n);
    }

    // 第二遍:重建三角形,剔除退化(≥2 顶点同簇),重算法线(平面着色)。
    ChunkMesh out;
    out.sourceTriDexelVersion = mesh.sourceTriDexelVersion;
    out.meshVersion = mesh.meshVersion;
    out.bounds = mesh.bounds;
    for (std::size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
        const int ia = clusterOf(mesh.vertices[mesh.indices[t]]);
        const int ib = clusterOf(mesh.vertices[mesh.indices[t + 1]]);
        const int ic = clusterOf(mesh.vertices[mesh.indices[t + 2]]);
        if (ia == ib || ib == ic || ia == ic) continue;

        const Vec3 a{clusterRep[ia].px, clusterRep[ia].py, clusterRep[ia].pz};
        const Vec3 b{clusterRep[ib].px, clusterRep[ib].py, clusterRep[ib].pz};
        const Vec3 c{clusterRep[ic].px, clusterRep[ic].py, clusterRep[ic].pz};
        const Vec3 n = (b - a).cross(c - a).normalized();
        if (n.lengthSq() <= 0.0) continue;

        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        out.vertices.push_back({clusterRep[ia].px, clusterRep[ia].py, clusterRep[ia].pz,
                                static_cast<float>(n.x), static_cast<float>(n.y),
                                static_cast<float>(n.z)});
        out.vertices.push_back({clusterRep[ib].px, clusterRep[ib].py, clusterRep[ib].pz,
                                static_cast<float>(n.x), static_cast<float>(n.y),
                                static_cast<float>(n.z)});
        out.vertices.push_back({clusterRep[ic].px, clusterRep[ic].py, clusterRep[ic].pz,
                                static_cast<float>(n.x), static_cast<float>(n.y),
                                static_cast<float>(n.z)});
        out.indices.push_back(base);
        out.indices.push_back(base + 1u);
        out.indices.push_back(base + 2u);
    }
    return out;
}

} // namespace camx::sim
