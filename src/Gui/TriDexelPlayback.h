#pragma once

#include "Gui/SimulationPlayback.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Sweep/planar_tool_sweep.h"
#include "Sim/Sweep/dexel_projection.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/Common/task_pool.h"
#include <atomic>
#include <mutex>

namespace camx::playback {

// Published packets contain only the rays modified by a successful SIM operation.
// Their interval endpoints retain full precision, including disjoint material.
struct TriChange {
    struct Ray {
        uint32_t u, v, end;
        DexelAxis axis;
    };
    double first, end;
    Aabb bounds;
    NcToolSpec tool;
    std::vector<NcMove> moves;
    std::vector<Ray> rays;
    std::vector<DexelInterval> intervals;
};

class TriHistory {
public:
    const TriDexelModel initial;
    const Aabb bounds;
    const double chunkSize;
    TriHistory(const TriDexelModel& model,const Aabb& box,double size)
        : initial(model), bounds(box), chunkSize(size) {}

    // Single writer (SIM), one reader (preview). Never hold the lock during meshing.
    void record(const TriDexelModel& model,const std::vector<ChangedDexelRay>& changed,
                const Aabb& box,double first,double end,const NcMove* moves,
                size_t count,const NcToolSpec& tool)
    {
        if (disabled || changed.empty()) return;
        const size_t fixed = sizeof(TriChange)+64+count*sizeof(NcMove)+changed.size()*sizeof(TriChange::Ray);
        if (fixed+changed.size()*sizeof(DexelInterval)>remaining) {
            disabled=true;
            return;
        }
        auto packet=std::make_shared<TriChange>();
        packet->first=first;
        packet->end=end;
        packet->bounds=box;
        packet->tool=tool;
        packet->moves.assign(moves,moves+count);
        packet->rays.reserve(changed.size());
        packet->intervals.reserve(changed.size());
        for (const auto& ray:changed) {
            const auto& data=model.grid(ray.axis).ray(ray.u,ray.v);
            packet->intervals.insert(packet->intervals.end(),data.begin(),data.end());
            packet->rays.push_back({ray.u,ray.v,uint32_t(packet->intervals.size()),ray.axis});
        }
        const size_t cost=fixed+packet->intervals.capacity()*sizeof(DexelInterval);
        if (cost>remaining) {
            disabled=true;
            return;
        }
        remaining-=cost;
        std::lock_guard<std::mutex> guard(lock);
        packets.push_back(std::move(packet));
    }

    std::shared_ptr<const TriChange> at(size_t i) const
    {
        std::lock_guard<std::mutex> guard(lock);
        return i<packets.size()?packets[i]:nullptr;
    }
    std::atomic<bool> disabled{false};

private:
    size_t remaining=64ull*1024*1024;
    mutable std::mutex lock;
    std::vector<std::shared_ptr<const TriChange>> packets;
};

// Owned by the presentation worker. The authoritative SIM grids are never modified.
class TriSurface {
public:
    TriSurface(const std::shared_ptr<TriHistory>& log,const TriMesh& stock)
        : history(log), grid(log->initial)
    {
        // Bound work per display tile without changing the ray spacing.
        const double size=std::min(log->chunkSize,std::clamp(grid.zGrid.du*16.,5.,10.));
        pages.reset(log->bounds);
        pages.setChunkSize(size);
        SurfaceReconstructionConfig surface;
        surface.stockReference=pages.setStockReferenceMesh(stock);
        if (surface.stockReference) surface.extraction=SurfaceExtractionMode::SmoothBoundaryLoop;
        chunks=std::make_unique<ChunkManager>(ChunkManagerConfig{log->bounds.min,size,1,true},
                                              GeometryTolerance{},surface);
        visible=buildStockChunkMeshes(stock,log->bounds.min,size);
    }

    const TriDexelModel& model() const { return grid; }

    // Completed sweeps use exact recorded intervals. Only the active sweep needs
    // intersection at an intermediate tool position, restricted to its changed rays.
    void advance(double target, const std::atomic<bool>* cancelled = nullptr)
    {
        while (auto change=history->at(next)) {
            if (change->first>=target || history->disabled || (cancelled && cancelled->load())) break;
            if (change->end<=target) {
                apply(*change,nullptr);
                ++next;
            } else {
                double from=std::max(change->first,cursor);
                while (from<target) {
                    const int i=int(from);
                    const double until=std::min(target,i+1.);
                    const auto& move=change->moves.at(size_t(i-int(change->first)));
                    partial(*change,move,from-i,until-i);
                    from=until;
                }
                break;
            }
        }
        cursor=target;
    }

    ChunkPageBatch render(double target, const std::atomic<bool>* cancelled = nullptr)
    {
        advance(target,cancelled);
        if (cancelled && cancelled->load()) return {};
        const auto jobs=chunks->consumeDirtyChunks();
        if (jobs.empty()) return {};
        const auto snapshot=chunks->snapshotBatch(grid);
        std::vector<ChunkMesh> meshes(jobs.size());
        pool.parallelFor(0,int(jobs.size()),[&](int lo,int hi) {
            for (int i=lo;i<hi;++i) {
                if (history->disabled || (cancelled && cancelled->load())) return;
                meshes[i]=chunks->rebuild(snapshot(jobs[i].coord));
            }
        });
        if (history->disabled || (cancelled && cancelled->load())) return {};
        for (size_t i=0;i<jobs.size();++i) {
            const auto coord=jobs[i].coord;
            auto& mesh=meshes[i];
            mesh.meshVersion=grid.version+1;
            if (mesh.empty()) visible.erase(coord);
            else visible[coord]=std::move(mesh);
            chunks->markUploaded(coord,jobs[i].requestedVersion);
        }
        auto batch=pages.build(visible,firstFrame);
        firstFrame=false;
        return batch;
    }

private:
    void partial(const TriChange& c,const NcMove& move,double from,double to)
    {
        const auto& tool=c.tool;
        const bool analytic=PlanarToolSweep::supports(move,tool.cornerRadius,tool.length);
        int slices=1;
        if (!analytic) {
            const double dz=std::abs(move.end.z-move.start.z)*(to-from);
            const double angle=move.kind==NcMoveKind::Arc?std::abs(arcSweep(move))*(to-from):0.;
            slices=int(std::clamp(std::ceil(std::max(dz/grid.xGrid.dv,angle/.05)),1.,64.));
        }
        NcMove part=move;
        part.start=position(move,from);
        for (int j=1;j<=slices;++j) {
            const Vec3 end=position(move,from+(to-from)*j/slices);
            part.end=end;
            if (!analytic) {
                part.kind=NcMoveKind::Linear;
                part.end.z=part.start.z=(position(move,from+(to-from)*(j-.5)/slices)).z;
            }
            const PlanarToolSweep sweep(part,tool.diameter*.5,tool.cornerRadius,tool.length);
            apply(c,&sweep);
            part.start=end;
        }
    }

    void apply(const TriChange& change,const PlanarToolSweep* sweep)
    {
        Aabb region=change.bounds;
        if (sweep) region=region.intersection(sweep->bounds());
        if (region.empty()) return;
        Aabb dirty{};
        bool changed=false;
        uint32_t offset=0;
        for (const auto& r:change.rays) {
            auto& g=grid.grid(r.axis);
            const auto begin=offset;
            offset=r.end;
            DexelIntervals hit;
            if (sweep) {
                const auto pr=axisProjection(r.axis);
                const double u=g.uMin+r.u*g.du, v=g.vMin+r.v*g.dv;
                if (u<region.min[pr.uAxis]-1e-8 || u>region.max[pr.uAxis]+1e-8 ||
                    v<region.min[pr.vAxis]-1e-8 || v>region.max[pr.vAxis]+1e-8) continue;
                sweep->intersect(r.axis,u,v,hit);
                if (hit.empty()) continue;
            }
            DexelIntervals data;
            data.insert(data.end(),change.intervals.begin()+begin,change.intervals.begin()+offset);
            const auto& old=g.ray(r.u,r.v);
            // Clip the partial removal to what SIM actually removed, even on ramps.
            if (sweep) data=unionIntervals(data,subtractIntervals(old,hit,{}),{});
            if (intervalsEqual(old,data,0.)) continue;
            // A completed long move may already be almost entirely visible.
            // Bound only the changed interval endpoints, including tiny corrections.
            const auto pr=axisProjection(r.axis);
            Vec3 point{};
            point[pr.uAxis]=g.uMin+r.u*g.du;
            point[pr.vAxis]=g.vMin+r.v*g.dv;
            auto include=[&](double depth) {
                point[pr.depthAxis]=depth;
                if (!changed) dirty={point,point};
                changed=true;
                for (int i=0;i<3;++i) {
                    dirty.min[i]=std::min(dirty.min[i],point[i]);
                    dirty.max[i]=std::max(dirty.max[i],point[i]);
                }
            };
            auto endpoint=[](const DexelIntervals& rays,size_t i) {
                return i%2?rays[i/2].end:rays[i/2].begin;
            };
            size_t a=0,b=0;
            while (a<2*old.size() && b<2*data.size()) {
                const double x=endpoint(old,a),y=endpoint(data,b);
                if (x!=y) include(std::min(x,y));
                if (x<=y) ++a;
                if (y<=x) ++b;
            }
            while (a<2*old.size()) include(endpoint(old,a++));
            while (b<2*data.size()) include(endpoint(data,b++));
            g.mutableRay(r.u,r.v)=std::move(data);
        }
        if (!changed) return;
        const double h=1.01*std::max({grid.xGrid.du,grid.xGrid.dv,grid.zGrid.du});
        const Vec3 pad{h,h,h};
        chunks->markDirtyRegion(Aabb{dirty.min-pad,dirty.max+pad}.intersection(history->bounds),
                                ++grid.version);
    }

    std::shared_ptr<TriHistory> history;
    TriDexelModel grid;
    std::unique_ptr<ChunkManager> chunks;
    std::map<ChunkCoord,ChunkMesh> visible;
    TaskPool pool{std::clamp(std::thread::hardware_concurrency()/2,1u,6u)};
    ChunkPageBuilder pages;
    double cursor=0;
    size_t next=0;
    bool firstFrame=true;
};
} // namespace camx::playback
