#pragma once
#include "Sim/Chunk/chunk.h"
#include "Sim/NC/tool_pose.h"
#include <map>

namespace camx::sim {
class TaskPool;
using StockChunks = std::map<ChunkCoord, ChunkMesh>;
StockChunks originalStockChunks(const TriMesh& mesh, Vec3 origin, double size,
                                std::uint64_t version);

// Display-only sweep history. Never mutate the material model on a failed trim.
class LocalStockTrim {
  public:
    struct Stroke {
        Vec3 p, d, axis, delta;
        double radius, corner, length;
    };
    void add(const ToolPose& a, const ToolPose& b, double diameter, double corner, double length);
    bool build(const TriMesh& stock, const Aabb& bounds, double step, double size,
               std::uint64_t version, StockChunks& result, TaskPool* pool = nullptr);

  private:
    struct Patch {
        Aabb bounds;
        std::vector<Stroke> strokes;
        TriMesh sweep;
    };
    std::vector<Patch> patches_;
    std::size_t count_ = 0;
    bool disabled_ = false;
};
// Repeated vertical flat-tool paths with the flute above the entire stock.
// Keep finish passes even if they missed all rays of a coarse dexel grid.
class FlatSweepHistory {
  public:
    void add(Vec3 a, Vec3 b, double radius, double length, const Aabb& stock);
    void disable() { disabled_ = true; }
    bool build(const TriMesh& stock, Vec3 origin, double size, std::uint64_t version,
               StockChunks& result) const;

  private:
    std::map<std::array<double, 5>, LocalStockTrim::Stroke> paths_;
    std::vector<LocalStockTrim::Stroke> crossing_;
    bool disabled_ = false;
};
} // namespace camx::sim
