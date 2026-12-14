#include "Sim/Render/chunk_page_builder.h"

#include <memory>
#include <utility>

namespace camx::sim {
namespace {

std::uint64_t pageContentHash(const std::vector<const ChunkMesh*>& chunks) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](std::uint64_t v) {
        h ^= v;
        h *= 1099511628211ull;
    };
    for (const ChunkMesh* cm : chunks) {
        if (cm == nullptr) continue;
        mix(cm->meshVersion);
        mix(static_cast<std::uint64_t>(cm->vertices.size()));
        mix(static_cast<std::uint64_t>(cm->indices.size()));
    }
    return h;
}

std::shared_ptr<const TriMesh> mergeChunkList(const std::vector<const ChunkMesh*>& chunks) {
    auto out = std::make_shared<TriMesh>();
    std::size_t verts = 0;
    std::size_t tris = 0;
    for (const ChunkMesh* cm : chunks) {
        if (cm == nullptr || cm->empty() || cm->indices.size() % 3 != 0) continue;
        verts += cm->vertices.size();
        tris += cm->indices.size() / 3;
    }
    out->vertices.reserve(verts);
    out->triangles.reserve(tris);

    for (const ChunkMesh* cm : chunks) {
        if (cm == nullptr || cm->empty() || cm->indices.size() % 3 != 0) continue;
        const std::uint32_t base = static_cast<std::uint32_t>(out->vertices.size());
        for (const MeshVertex& v : cm->vertices)
            out->vertices.push_back(Vec3{v.px, v.py, v.pz});
        for (std::size_t k = 0; k + 2 < cm->indices.size(); k += 3) {
            out->triangles.push_back({base + cm->indices[k], base + cm->indices[k + 1],
                                      base + cm->indices[k + 2]});
        }
    }
    return out;
}

} // namespace

void ChunkPageBuilder::reset(const Aabb& stockBounds) {
    stockBounds_ = stockBounds;
    posted_.clear();
}

ChunkPageBatch ChunkPageBuilder::build(const std::map<ChunkCoord, ChunkMesh>& visible,
                                       bool fit) {
    ChunkPageBatch batch;
    batch.stockBounds = stockBounds_;
    batch.fit = fit;
    batch.replaceAll = fit || posted_.empty();

    std::map<ChunkCoord, std::vector<const ChunkMesh*>> groups;
    for (const auto& kv : visible) {
        if (kv.second.empty()) continue;
        groups[pageOfChunk(kv.first)].push_back(&kv.second);
    }

    if (batch.replaceAll) {
        posted_.clear();
        for (const auto& kv : groups) {
            batch.pages.push_back({kv.first, mergeChunkList(kv.second)});
            posted_[kv.first] = pageContentHash(kv.second);
        }
        return batch;
    }

    for (const auto& kv : groups) {
        const std::uint64_t hash = pageContentHash(kv.second);
        const auto it = posted_.find(kv.first);
        if (it == posted_.end() || it->second != hash) {
            batch.pages.push_back({kv.first, mergeChunkList(kv.second)});
            posted_[kv.first] = hash;
        }
    }

    for (auto it = posted_.begin(); it != posted_.end();) {
        if (groups.find(it->first) == groups.end()) {
            batch.removals.push_back(it->first);
            it = posted_.erase(it);
        } else {
            ++it;
        }
    }
    return batch;
}

} // namespace camx::sim
