// 机床仿真材料去除 job 单元测试：ZMap 三轴 + Tri-Dexel 倾斜刀轴回退。

#include "Sim/Machine/machine_cutting.h"
#include "Sim/Machine/machine_preview_mesh.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/NC/tool_pose.h"
#include "Sim/Render/local_stock_trim.h"
#include "test_runner.h"

#include <cmath>
#include <map>
#include <memory>

namespace {

using camx::sim::Aabb;
using camx::sim::ChunkCoord;
using camx::sim::ChunkPageBatch;
using camx::sim::ChunkPageMesh;
using camx::sim::MachineCutSegment;
using camx::sim::MachineCuttingCallbacks;
using camx::sim::MachineCuttingJob;
using camx::sim::MachineCuttingProgress;
using camx::sim::MachineCuttingSummary;
using camx::sim::MachineCutToolSpec;
using camx::sim::TriMesh;
using camx::sim::Vec3;

std::shared_ptr<const TriMesh> makeStock()
{
    const TriMesh mesh = camx::sim::makeBoxStockMesh(
        Aabb{{0.0, 0.0, 0.0}, {100.0, 60.0, 20.0}});
    return std::make_shared<const TriMesh>(mesh);
}

} // namespace

int main() {
    using namespace camx::sim;

    // 刀轴沿 X，两层沿 Y 进给。在两球心的等距平面 z=0 上，交线
    // 应为 x=8-sqrt(6²-2²)，不随切削方向换到世界 Z 轴而变。
    {
        auto stock = makeBoxStockMesh({{0,0,-10},{10,10,10}});
        machine_detail::BallContacts field(stock, 1.0);
        for (double z : {-2., 2.}) {
            field.add({makeToolPose({2,1,z},{1,0,0}), makeToolPose({2,9,z},{1,0,0}),
                       {12,30,6}});
        }
        ChunkMesh strip;
        for (double z : {-0.6,-0.12,0.4,0.9}) {
            const double dz = 2 - std::fabs(z);
            const double x = 8 - std::sqrt(36-dz*dz);
            for(float y : {4.f,5.f,6.f})
                strip.vertices.push_back({float(x),y,float(z)});
        }
        for (unsigned i=0;i<9;++i) if (i%3!=2)
            strip.indices.insert(strip.indices.end(), {i,i+1,i+3, i+1,i+4,i+3});
        machine_detail::PreviewMesh preview;
        preview.add(strip, {-10,-10,-10}, 20);
        preview.optimize(0.001,0.01,false,&field,1.0);
        int ridge=0;
        for (const auto& p : strip.vertices) {
            if (std::abs(p.pz)>0.08) continue;
            CHECK_NEAR(p.px,8-std::sqrt(32.),0.02);
            ++ridge;
        }
        CHECK(ridge>=3);
        CHECK(strip.indices.size()==36);
    }
    // 平面内部的短边可折叠，外边界四角必须保留。
    {
        ChunkMesh patch;
        patch.vertices={{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0.01f,0.01f,0}};
        patch.indices={0,1,4,1,2,4,2,3,4,3,0,4};
        machine_detail::PreviewMesh preview;
        preview.add(patch,{-5,-5,-5},10);
        preview.optimize(0.001,1.0,false);
        CHECK(patch.indices.size()==6);
        for(const auto& v:patch.vertices) CHECK(v.px==0 || v.px==1);
    }

    // ---- Z-MAP 三轴直线槽 ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.totalSamples = 2;
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.dataModel = SimulationModelKind::ZMap;

        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 0.0;
        for (int i = 0; i < 10; ++i) {
            const double x0 = 25.0 + 5.0 * i;
            const double x1 = x0 + 5.0;
            MachineCutSegment seg;
            seg.start = makeToolPose(Vec3{x0, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.end = makeToolPose(Vec3{x1, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 2);
        }
        job.totalSamples = 12;

        std::map<ChunkCoord, std::shared_ptr<const TriMesh>> latest;
        int frames = 0;
        bool sawFinal = false;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            ++frames;
            if (batch.replaceAll) {
                latest.clear();
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            } else {
                for (const ChunkCoord& key : batch.removals) latest.erase(key);
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            }
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.usedTriDexel);
        CHECK(r.appliedSegments == job.segments.size());
        CHECK(r.rejectedSegments == 0);
        CHECK(frames >= 2);
        CHECK(!latest.empty());
        // 最终毛坯：槽底应出现在 z≈18，且最高点仍为 20。
        double maxZ = -1e9;
        bool hasSlotBottomAtCenter = false;
        for (const auto& kv : latest) {
            for (const Vec3& v : kv.second->vertices) {
                maxZ = std::max(maxZ, v.z);
                if (std::fabs(v.z - 18.0) < 1e-6 &&
                    std::fabs(v.x - 50.0) < 10.0 && std::fabs(v.y - 30.0) < 4.0)
                    hasSlotBottomAtCenter = true;
            }
        }
        CHECK_NEAR(maxZ, 20.0, 1e-6);
        CHECK(hasSlotBottomAtCenter);
        (void)sawFinal;
    }

    // ---- 非竖直刀轴（倾斜）自动回退 Tri-Dexel ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.dataModel = SimulationModelKind::ZMap; // 应自动回退 Tri-Dexel

        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 3.0; // 球头刀
        const double deg = kPi / 180.0;
        const Vec3 axis{std::sin(20.0 * deg), 0.0, std::cos(20.0 * deg)};
        for (int i = 0; i < 4; ++i) {
            MachineCutSegment seg;
            const double x0 = 30.0 + 6.0 * i;
            const double x1 = x0 + 6.0;
            seg.start = makeToolPose(Vec3{x0, 30.0, 18.5}, axis);
            seg.end = makeToolPose(Vec3{x1, 30.0, 18.5}, axis);
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 2);
        }
        job.totalSamples = 6;

        std::map<ChunkCoord, std::shared_ptr<const TriMesh>> latest;
        bool anyApply = false;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            if (batch.replaceAll) {
                latest.clear();
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            } else {
                for (const ChunkCoord& key : batch.removals) latest.erase(key);
                for (const ChunkPageMesh& p : batch.pages)
                    if (p.mesh) latest[p.key] = p.mesh;
            }
            anyApply = true;
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(r.usedTriDexel);
        CHECK(anyApply);
        CHECK(!latest.empty());
        bool hasCut = false;
        double minZ = 1e9;
        for (const auto& kv : latest) {
            for (const Vec3& v : kv.second->vertices) {
                minZ = std::min(minZ, v.z);
                if (v.z < 19.9) hasCut = true;
            }
        }
        CHECK(hasCut);
        CHECK(minZ < 19.9);
    }

    // ---- finalOnly：中间帧为心跳空批次，最终帧仍有结果 ----
    {
        MachineCuttingJob job;
        job.stockMesh = makeStock();
        job.dexelStep = 1.0;
        job.chunkSize = 20.0;
        job.finalOnly = true;
        MachineCutToolSpec tool;
        tool.diameter = 6.0;
        tool.length = 8.0;
        tool.cornerRadius = 0.0;
        for (int i = 0; i < 20; ++i) {
            MachineCutSegment seg;
            seg.start = makeToolPose(Vec3{20.0 + 2.0 * i, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.end = makeToolPose(Vec3{22.0 + 2.0 * i, 30.0, 18.0}, Vec3{0, 0, 1});
            seg.tool = tool;
            job.segments.push_back(seg);
            job.segmentSamples.push_back(i + 1);
        }
        job.totalSamples = 21;
        int actualBatches = 0;
        int heartbeats = 0;
        MachineCuttingCallbacks cb;
        cb.onPreviewPages = [&](const MachineCuttingProgress&, const ChunkPageBatch& batch) {
            const bool heartbeat =
                batch.pages.empty() && batch.removals.empty() && !batch.replaceAll;
            if (heartbeat)
                ++heartbeats;
            else
                ++actualBatches;
            return true;
        };
        MachineCuttingSummary r = runMachineCuttingJob(job, cb);
        CHECK(r.ok);
        CHECK(actualBatches == 2); // 初始 + 最终
        CHECK(heartbeats >= 0);
    }

#ifdef CAMX_HAS_CGAL
    // Inclined stock and repeated contour passes. The global stock top is
    // above the flute, but the flute clears the stock locally.
    for (double step : {1.0, 0.5, 0.1}) {
        auto stock = makeBoxStockMesh({{0,0,0}, {40,24,10}});
        for (auto& p : stock.vertices) if (p.z > 0) p.z += .35 * p.x;
        LocalStockTrim trim;
        StockChunks chunks;
        auto pose = [](double x, double y, double z) {
            return makeToolPose({x,y,z}, {0,0,1});
        };
        auto verify = [&](double depth, bool partial) {
            bool ok = trim.build(stock, stock.boundingBox(), step, 10., 1, chunks);
            CHECK(ok);
            if (!ok) return;
            int intact = 0, walls = 0, upper = 0, bottom = 0;
            for (const auto& [key, mesh] : chunks) {
                for (std::size_t i = 0; i < mesh.sources.size(); ++i) {
                    intact += mesh.sources[i] == SurfaceSource::Original;
                    if (mesh.sources[i] != SurfaceSource::Machined) continue;
                    auto point = [&](int j) {
                        auto v = mesh.vertices[mesh.indices[3*i+j]];
                        return Vec3{v.px,v.py,v.pz};
                    };
                    auto a = point(0), b = point(1), c = point(2);
                    auto n = (b-a).cross(c-a).normalized();
                    if (a.z != b.z || b.z != c.z) {
                        ++walls;
                        if (!partial) {
                            CHECK(std::abs(n.z) < 1e-4);
                        } else if (std::min({a.z,b.z,c.z}) < 10.25) {
                            // At a partial pass the lower wall is the first segment's capsule.
                            // The two levels can share a cell along the shoulder.
                            for (auto p : {a,b,c}) {
                                double dx = p.x - std::clamp(p.x, 5., 9.);
                                CHECK_NEAR(std::hypot(dx,p.y-6.), 1.25, std::min(.125,step*.55));
                            }
                        }
                    } else {
                        CHECK(std::abs(n.z) > .9999);
                        if (std::abs(a.z-depth) < 1e-5) ++bottom;
                        else if (std::abs(a.z-10.25) < 1e-5) ++upper;
                        else CHECK(false);
                    }
                }
            }
            CHECK(intact >= 10);
            CHECK(walls > 0 && bottom > 0);
            CHECK((upper > 0) == partial);
        };
        for (double z : {10.25, 9.5}) {
            trim.add(pose(5,6,z+3), pose(5,6,z), 2.5, 0, 8);
            trim.add(pose(5,6,z), pose(9,6,z), 2.5, 0, 8);
            if (z == 9.5) verify(z, true);
            trim.add(pose(9,6,z), pose(8.75,8.25,z), 2.5, 0, 8);
            trim.add(pose(8.75,8.25,z), pose(6.25,8,z), 2.5, 0, 8);
            verify(z, false);
        }
    }

    // Two slots on the same pair of large top triangles, then a changing-axis pass.
    // Tilt the sides so this exercises the STL path, including duplicated STL vertices.
    for (double step : {1.0, 0.5}) {
        auto stock = makeBoxStockMesh({{0,0,0}, {40,20,10}});
        for (auto& p : stock.vertices) p.x += 0.125 * p.z;
        const auto bounds = stock.boundingBox();
        auto pose = [](double x, double y, double tilt = 0.) {
            return makeToolPose({x,y,8.2}, {tilt,0,1});
        };
        LocalStockTrim trim;
        StockChunks chunks;
        auto checkSurface = [&](int revision) {
            const bool ok = trim.build(stock, bounds, step, 10., revision, chunks);
            CHECK(ok);
            if (!ok) return;
            using Point = std::array<float,3>;
            std::map<std::pair<Point,Point>, int> edges;
            int original = 0, machined = 0;
            for (auto& kv : chunks) {
                auto& mesh = kv.second;
                CHECK(mesh.sources.size() * 3 == mesh.indices.size());
                auto point = [&](int i) {
                    const auto& p = mesh.vertices[mesh.indices[i]];
                    return Point{p.px,p.py,p.pz};
                };
                for (int i = 0; i < int(mesh.sources.size()); ++i) {
                    original += mesh.sources[i] == SurfaceSource::Original;
                    machined += mesh.sources[i] == SurfaceSource::Machined;
                    for (int k = 0; k < 3; ++k)
                        ++edges[{point(3*i+k),point(3*i+(k+1)%3)}];
                }
            }
            CHECK(original >= 10);
            CHECK(machined > 0);
            bool closed = true;
            for (auto& [edge,count] : edges)
                closed &= count == 1 && edges.count({edge.second,edge.first}) == 1;
            CHECK(closed);
        };
        trim.add(pose(5,5), pose(11,5), 3, 0, 8);
        checkSurface(1);
        trim.add(pose(26,14), pose(33,14), 3, .5, 8);
        checkSurface(2);
        trim.add(pose(26,14), pose(28,11,.12), 3, 1.5, 8);
        trim.add(pose(28,11,.12), pose(31,10,.24), 3, 1.5, 8);
        checkSurface(3);
        const auto before = chunks.size();
        trim.add(pose(8,9), pose(9,9,2), 3, 1.5, 8);
        CHECK(!trim.build(stock, bounds, step, 10., 4, chunks));
        CHECK(chunks.size() == before);
        MachineCuttingJob job;
        job.stockMesh = std::make_shared<TriMesh>(stock);
        job.dataModel = SimulationModelKind::TriDexel;
        job.dexelStep = step;
        job.segments.push_back({pose(5,5), pose(11,5,.42), {3,8,1.5}});
        auto result = runMachineCuttingJob(job, {});
        CHECK(result.ok && result.rejectedSegments == 0);
        int faces = 0;
        for (auto& kv : result.displayChunks)
            faces += std::count(kv.second.sources.begin(), kv.second.sources.end(), SurfaceSource::Original);
        CHECK(faces >= 10);
    }
#endif

    return camx::test::reportAndExit();
}
