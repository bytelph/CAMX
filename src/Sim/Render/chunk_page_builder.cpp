#include "Sim/Render/chunk_page_builder.h"

#include "Sim/Render/stock_cut_rim.h"

#include <cstring>
#include <memory>
#include <utility>

namespace camx::sim {
namespace {

// A stock-wide revision changes after every pass. Tagged patches can still
// share untouched pages and replay chunks across revisions.
std::uint64_t displayRevision(const ChunkMesh& chunk) {
    if (chunk.sources.empty() || chunk.sources.size() * 3 != chunk.indices.size())
        return chunk.meshVersion;
    std::uint64_t hash = 1469598103934665603ull;
    for (auto index : chunk.indices) {
        const auto& v = chunk.vertices[index];
        for (float coordinate : {v.px, v.py, v.pz}) {
            std::uint32_t bits;
            std::memcpy(&bits, &coordinate, sizeof(bits));
            hash = (hash ^ bits) * 1099511628211ull;
        }
    }
    for (auto tag : chunk.sources)
        hash = (hash ^ static_cast<unsigned>(tag)) * 1099511628211ull;
    return hash;
}

std::uint64_t pageContentHash(const std::vector<const ChunkMesh*>& chunks) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](std::uint64_t v) {
        h ^= v;
        h *= 1099511628211ull;
    };
    for (const ChunkMesh* cm : chunks) {
        if (cm == nullptr) continue;
        mix(displayRevision(*cm));
        mix(static_cast<std::uint64_t>(cm->vertices.size()));
        mix(static_cast<std::uint64_t>(cm->indices.size()));
    }
    return h;
}

std::uint64_t chunkContentHash(const ChunkMesh& chunk) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](std::uint64_t v) {
        h ^= v;
        h *= 1099511628211ull;
    };
    mix(displayRevision(chunk));
    mix(static_cast<std::uint64_t>(chunk.vertices.size()));
    mix(static_cast<std::uint64_t>(chunk.indices.size()));
    return h;
}

std::shared_ptr<const TriMesh> mergeChunkList(const std::vector<const ChunkMesh*>& chunks,
                                            const StockCutRimSmoother* smoother,
                                            const Aabb* pageBounds) {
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
        out->sources.insert(out->sources.end(), cm->sources.begin(), cm->sources.end());
        for (std::size_t k = 0; k + 2 < cm->indices.size(); k += 3) {
            out->triangles.push_back({base + cm->indices[k], base + cm->indices[k + 1],
                                      base + cm->indices[k + 2]});
        }
    }
    if (smoother != nullptr && out->sources.empty()) smoother->smooth(*out, pageBounds);
    return out;
}

} // namespace

void ChunkPageBuilder::reset(const Aabb& stockBounds) {
    stockBounds_ = stockBounds;
    chunkSize_ = 0.0;
    smoother_.reset();
    posted_.clear();
    postedChunks_.clear();
}

void ChunkPageBuilder::setChunkSize(double chunkSize) {
    chunkSize_ = chunkSize > 0.0 ? chunkSize : 0.0;
}

std::shared_ptr<const StockSurfaceIndex> ChunkPageBuilder::setStockReferenceMesh(const TriMesh& stockMesh) {
    smoother_ = std::make_shared<StockCutRimSmoother>(stockMesh);
    return smoother_->reference();
}

Aabb ChunkPageBuilder::pageBounds(const ChunkCoord& key) const {
    if (!(chunkSize_ > 0.0)) return {};
    const double pageSize = chunkSize_ * static_cast<double>(kChunksPerPage);
    const Vec3 mn{stockBounds_.min.x + static_cast<double>(key.x) * pageSize,
                  stockBounds_.min.y + static_cast<double>(key.y) * pageSize,
                  stockBounds_.min.z + static_cast<double>(key.z) * pageSize};
    return {mn, {mn.x + pageSize, mn.y + pageSize, mn.z + pageSize}};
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

    // Chunk 级增量快照（回放时间轴用）：小粒度增量，避免每帧保存整页合并网格。
    if (batch.replaceAll) {
        postedChunks_.clear();
        for (const auto& kv : visible) {
            if (kv.second.empty()) continue;
            batch.chunks.push_back(
                {kv.first, std::make_shared<const ChunkMesh>(kv.second)});
            postedChunks_[kv.first] = chunkContentHash(kv.second);
        }
    } else {
        for (const auto& kv : visible) {
            const std::uint64_t hash = chunkContentHash(kv.second);
            const auto it = postedChunks_.find(kv.first);
            if (kv.second.empty()) {
                if (it != postedChunks_.end()) {
                    batch.chunks.push_back(
                        {kv.first, std::make_shared<const ChunkMesh>(kv.second)});
                    postedChunks_.erase(it);
                }
                continue;
            }
            if (it == postedChunks_.end() || it->second != hash) {
                batch.chunks.push_back(
                    {kv.first, std::make_shared<const ChunkMesh>(kv.second)});
                postedChunks_[kv.first] = hash;
            }
        }
        for (auto it = postedChunks_.begin(); it != postedChunks_.end();) {
            if (visible.find(it->first) == visible.end()) {
                ChunkMesh empty;
                batch.chunks.push_back(
                    {it->first, std::make_shared<const ChunkMesh>(empty)});
                it = postedChunks_.erase(it);
            } else {
                ++it;
            }
        }
    }

    if (batch.replaceAll) {
        posted_.clear();
        for (const auto& kv : groups) {
            const Aabb pb = pageBounds(kv.first);
            batch.pages.push_back(
                {kv.first, mergeChunkList(kv.second, smoother_.get(),
                                          chunkSize_ > 0.0 ? &pb : nullptr)});
            posted_[kv.first] = pageContentHash(kv.second);
        }
        return batch;
    }

    for (const auto& kv : groups) {
        const std::uint64_t hash = pageContentHash(kv.second);
        const auto it = posted_.find(kv.first);
        if (it == posted_.end() || it->second != hash) {
            const Aabb pb = pageBounds(kv.first);
            batch.pages.push_back(
                {kv.first, mergeChunkList(kv.second, smoother_.get(),
                                          chunkSize_ > 0.0 ? &pb : nullptr)});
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
