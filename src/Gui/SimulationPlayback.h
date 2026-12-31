#pragma once

#include "Sim/NC/nc_program.h"
#include "Sim/Render/chunk_page_builder.h"
#include "Sim/Chunk/chunk_manager.h"
#include "Sim/ZMap/zmap_sweep.h"
#include <algorithm>
#include <cmath>

namespace camx::playback {
using namespace camx::sim;

inline double arcSweep(const NcMove& m)
{
    const Vec3 a = m.start - m.arcCenter, b = m.end - m.arcCenter;
    double angle = std::atan2(a.x*b.y-a.y*b.x, a.x*b.x+a.y*b.y);
    constexpr double turn = 6.283185307179586;
    if (m.clockwise && angle >= 0) angle -= turn;
    if (!m.clockwise && angle <= 0) angle += turn;
    return angle;
}

inline Vec3 position(const NcMove& m, double t)
{
    if (t <= 0) return m.start;
    if (t >= 1) return m.end;
    Vec3 p = m.start + (m.end-m.start)*t;
    if (m.kind == NcMoveKind::Arc) {
        const double a = arcSweep(m)*t;
        const Vec3 r = m.start-m.arcCenter;
        p.x = m.arcCenter.x + r.x*std::cos(a)-r.y*std::sin(a);
        p.y = m.arcCenter.y + r.x*std::sin(a)+r.y*std::cos(a);
    }
    return p;
}

inline double duration(const NcMove& m, bool feedMode)
{
    const Vec3 r = m.start-m.arcCenter;
    const double length = m.kind == NcMoveKind::Arc
        ? std::hypot(arcSweep(m)*std::hypot(r.x,r.y), m.end.z-m.start.z)
        : (m.end-m.start).length();
    const bool rapid = m.kind == NcMoveKind::Rapid;
    const double speed = feedMode ? (rapid ? 200. : (m.feed > 0 ? m.feed/60. : 20.))
                                  : (rapid ? 800. : 400.);
    return std::max(1e-6, length/speed);
}

// Independent presentation surface. It is never read by the detector, export or SIM worker.
struct Preview {
    ZMapModel grid;
    ChunkManager tiles;
    ChunkPageBuilder pages;
    std::map<ChunkCoord, ChunkMesh> visible;
    double cursor = 0;
    bool installed = false;
    struct Entry { double t; int u,v; };
    std::vector<Entry> entries;
    size_t next = 0;
    int prepared = -1;

    Preview(const Aabb& box, double pitch)
        : grid(makeBoxZMapStock(box,pitch)), tiles(ChunkManagerConfig{box.min,20.,1}) {}

    // Compute the first coverage of each node once, even at 2% playback speed.
    bool flat(int index, const NcMove& m, double t, double radius)
    {
        const Vec3 d = m.end-m.start;
        const double length = d.length();
        if (m.kind == NcMoveKind::Arc || d.z != 0 || length < 2*radius) return false;
        if (prepared != index) {
            const auto lo = [&](double a,double b,double origin,double step,int n) {
                return int(std::clamp(std::floor((std::min(a,b)-radius-origin)/step),0.,double(n-1)));
            };
            const auto hi = [&](double a,double b,double origin,double step,int n) {
                return int(std::clamp(std::ceil((std::max(a,b)+radius-origin)/step),0.,double(n-1)));
            };
            int x0=lo(m.start.x,m.end.x,grid.xMin,grid.dx,grid.nx);
            int x1=hi(m.start.x,m.end.x,grid.xMin,grid.dx,grid.nx);
            int y0=lo(m.start.y,m.end.y,grid.yMin,grid.dy,grid.ny);
            int y1=hi(m.start.y,m.end.y,grid.yMin,grid.dy,grid.ny);
            if (double(x1-x0+1)*(y1-y0+1)>250000) return false;
            prepared=index;
            entries.clear();
            next=0;
            const Vec3 axis=d/length;
            for (int v=y0;v<=y1;++v) for (int u=x0;u<=x1;++u) {
                if (grid.heightAt(u,v)<=m.end.z) continue;
                const double x=grid.xMin+u*grid.dx-m.start.x;
                const double y=grid.yMin+v*grid.dy-m.start.y;
                const double along=x*axis.x+y*axis.y, side=x*axis.y-y*axis.x;
                const double square=radius*radius-side*side;
                if (square<0) continue;
                const double half=std::sqrt(square);
                if (along+half>=0 && along-half<=length)
                    entries.push_back({std::max(0.,(along-half)/length),u,v});
            }
            std::sort(entries.begin(),entries.end(),[](auto a,auto b){return a.t<b.t;});
        }
        if (next>=entries.size() || entries[next].t>t) return true;
        int u0=grid.nx,v0=grid.ny,u1=0,v1=0;
        while (next<entries.size() && entries[next].t<=t) {
            auto e=entries[next++];
            grid.mutableHeight(e.u,e.v)=std::max(grid.zBase,m.end.z);
            u0=std::min(u0,e.u); u1=std::max(u1,e.u);
            v0=std::min(v0,e.v); v1=std::max(v1,e.v);
        }
        tiles.markDirtyZMap({{grid.xMin+(u0-1)*grid.dx,grid.yMin+(v0-1)*grid.dy,grid.zBase},
                             {grid.xMin+(u1+1)*grid.dx,grid.yMin+(v1+1)*grid.dy,grid.stockTop}},++grid.version);
        return true;
    }
};
} // namespace camx::playback
