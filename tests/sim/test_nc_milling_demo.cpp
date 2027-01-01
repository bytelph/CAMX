// 全量 NC 仿真 job 集成测试：小型 STL 毛坯 + 小型 NC（快速/下刀/直线/抬刀），
// 验证解析→装料→切削→最终网格与探针几何，以及取消路径。

#include "Gui/TriDexelPlayback.h"
#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Stock/stock_cut_split.h"
#include "Sim/Render/flat_stock_trim.h"
#include "Sim/Stock/stl_reader.h"
#include "Sim/Sweep/planar_tool_sweep.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Export/chunk_simplify.h"
#include "Sim/Export/mesh_simplify.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace {

using namespace camx::sim;

struct P3 {
    float x, y, z;
};

void writeBoxStl(const std::filesystem::path& path, const Vec3& lo, const Vec3& hi) {
    TriMesh m;
    const Vec3 c[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z},
                       {lo.x, hi.y, lo.z}, {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z},
                       {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    const int faces[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                             {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    std::vector<P3> tris;
    for (const auto& f : faces) {
        const int idx[6] = {f[0], f[1], f[2], f[0], f[2], f[3]};
        for (int k = 0; k < 6; ++k) {
            const Vec3& v = c[idx[k]];
            tris.push_back({static_cast<float>(v.x), static_cast<float>(v.y),
                            static_cast<float>(v.z)});
        }
    }
    std::ofstream out(path, std::ios::binary);
    std::vector<char> header(80, 0);
    out.write(header.data(), 80);
    const std::uint32_t count = static_cast<std::uint32_t>(tris.size() / 3);
    out.write(reinterpret_cast<const char*>(&count), 4);
    for (std::size_t i = 0; i + 2 < tris.size(); i += 3) {
        const float zero[3] = {0, 0, 0};
        out.write(reinterpret_cast<const char*>(zero), 12);
        for (int k = 0; k < 3; ++k) {
            const P3& p = tris[i + k];
            out.write(reinterpret_cast<const char*>(&p), 12);
        }
        const std::uint16_t attr = 0;
        out.write(reinterpret_cast<const char*>(&attr), 2);
    }
}

double topZ(const ZMapModel& model, double x, double y) {
    double h = 0.0;
    return model.sampleHeight(x, y, h) ? h : -1e300;
}

double triTopZ(const DexelGrid& grid, double x, double y) {
    if (grid.du <= 0.0 || grid.dv <= 0.0) return -1e300;
    const int u = static_cast<int>(std::lround((x - grid.uMin) / grid.du));
    const int v = static_cast<int>(std::lround((y - grid.vMin) / grid.dv));
    if (!grid.inRange(u, v)) return -1e300;
    const DexelIntervals& ray = grid.ray(u, v);
    return ray.empty() ? -1e300 : ray.back().end;
}

NcMillingJob smallJob(const std::filesystem::path& nc,
                      const std::filesystem::path& stl) {
    NcMillingJob job;
    job.ncPath = nc.string();
    job.blankStlPath = stl.string();
    job.dexelStep = 2.0;
    job.toolDiameter = 6.0;
    job.toolLength = 20.0;
    job.chunkSize = 20.0;
    job.arcSagittaTolerance = 0.5;
    job.arcMaxAngleDeg = 10.0;
    job.retainStock = true;
    return job;
}

} // namespace

int main() {
    const std::filesystem::path dir = std::filesystem::temp_directory_path();
    const std::filesystem::path stlPath = dir / "camx_test_nc_milling_blank.stl";
    const std::filesystem::path ncPath = dir / "camx_test_nc_milling.nc";
    const std::filesystem::path ncMultiPath = dir / "camx_test_nc_milling_multitool.nc";
    const std::filesystem::path badPath = dir / "camx_test_nc_milling_missing.nc";

    writeBoxStl(stlPath, {0, 0, 0}, {100, 60, 20});
    {
        std::ofstream out(ncPath, std::ios::binary);
        out << "G21 G90 G17\n"
               "G0 Z25\n"
               "G0 X20 Y30\n"
               "G1 Z18 F100\n"
               "G1 X80 Y30\n"
               "G0 Z25\n";
    }

    {
        using namespace camx::playback;
        NcMove move;
        move.start={20,30,18};
        move.end={80,30,18};
        move.feed=120.;
        move.kind=NcMoveKind::Linear;
        CHECK_NEAR(duration(move,true),30.,1e-10);
        CHECK_NEAR(position(move,.25).x,35.,1e-10);
        Preview preview({{0,0,0},{100,60,20}},1.);
        CHECK(preview.flat(0,move,.25,5.));
        CHECK_NEAR(preview.grid.heightAt(40,30),18.,1e-10);
        CHECK_NEAR(preview.grid.heightAt(41,30),20.,1e-10);
        CHECK_NEAR(preview.grid.heightAt(40,34),20.,1e-10);
        CHECK(!preview.tiles.consumeDirtyChunks().empty());
        for (int i=26;i<=100;++i) preview.flat(0,move,i*.01,5.);
        CHECK_NEAR(preview.grid.heightAt(85,30),18.,1e-10);
        CHECK_NEAR(preview.grid.heightAt(20,36),20.,1e-10);
        move.kind=NcMoveKind::Arc;
        move.arcCenter={50,30,18};
        move.end.z=16;
        CHECK_NEAR(position(move,.5).y,0.,1e-10);
        CHECK_NEAR(position(move,.5).z,17.,1e-10);
        move.clockwise=true;
        CHECK_NEAR(position(move,.5).y,60.,1e-10);
        move.end=move.start;
        CHECK_NEAR(position(move,.5).x,80.,1e-10);
    }
    {
        NcMillingJob job;
        job.ncPath=ncPath.string();
        job.blankStlPath=stlPath.string();
        job.toolDiameter=10;
        job.toolLength=25;
        job.retainStock=true;
        job.collision.enabled=true;
        job.finalOnlyBatch=true;
        int paths=0;
        NcMillingCallbacks callbacks;
        callbacks.onPath=[&](const auto& moves,double,bool box,SimulationModelKind kind) {
            CHECK(kind==SimulationModelKind::ZMap);
            ++paths;
            CHECK(box && moves.size()==4);
            CHECK_NEAR(moves.at(2).feed,100.,1e-10);
        };
        callbacks.onPreviewPages=[](const auto&,const auto&){return true;};
        auto reference=runNcMillingJob(job,callbacks);
        CHECK(reference.ok && paths==0);
        job.finalOnlyBatch=false;
        auto animated=runNcMillingJob(job,callbacks);
        CHECK(animated.ok && paths==1);
        CHECK(reference.processCalls==animated.processCalls);
        CHECK(!reference.stock.height.empty() && reference.stock.height==animated.stock.height);
        CHECK(reference.collisions.events.size()==animated.collisions.events.size());

        // A rectangular stock must not silently select the 2.5D display when
        // the solver is Tri-Dexel. Check partial removal and all final intervals.
        using namespace camx::playback;
        std::shared_ptr<TriHistory> history;
        callbacks.onPath=[&](const auto&,double,bool box,SimulationModelKind actual) {
            CHECK(box && actual==SimulationModelKind::TriDexel);
            ++paths;
        };
        callbacks.onTriStock=[&](const auto& model,const auto& bounds) {
            history=std::make_shared<TriHistory>(model,bounds,job.chunkSize);
        };
        callbacks.onTriChange=[&](const auto&... data) { history->record(data...); };
        job.dataModel=SimulationModelKind::TriDexel;
        job.finalOnlyBatch=true;
        auto finalTri=runNcMillingJob(job,callbacks);
        CHECK(finalTri.ok && !history && paths==1);
        job.finalOnlyBatch=false;
        auto active=runNcMillingJob(job,callbacks);
        CHECK(active.ok && history && paths==2);
        CHECK(active.processCalls==finalTri.processCalls);
        if (history && active.ok && finalTri.ok) {
            auto stock=readStlFile(stlPath);
            TriSurface preview(history,stock.mesh);
            auto frame=preview.render(2.5);
            CHECK(frame.replaceAll && !frame.pages.empty());
            CHECK_NEAR(triTopZ(preview.model().zGrid,40.,30.),18.,.01);
            CHECK_NEAR(triTopZ(preview.model().zGrid,72.,30.),20.,.01);
            CHECK_NEAR(triTopZ(history->initial.zGrid,40.,30.),20.,.01);
            auto later=preview.render(2.9);
            CHECK(!later.replaceAll && !later.pages.empty());
            CHECK_NEAR(triTopZ(preview.model().zGrid,72.,30.),18.,.01);
            // Repeating a cursor must not requeue previously uploaded tiles.
            auto unchanged=preview.render(2.9);
            CHECK(!unchanged.replaceAll && unchanged.pages.empty() && unchanged.removals.empty());
            preview.render(4);
            for (auto axis:kAllAxes) {
                const auto& expected=finalTri.triDexelStock.grid(axis);
                const auto& live=active.triDexelStock.grid(axis);
                const auto& replay=preview.model().grid(axis);
                bool equal=expected.sameSampling(live,0) && expected.sameSampling(replay,0);
                for(int v=0;equal && v<expected.vCount;++v) for(int u=0;u<expected.uCount;++u) {
                    equal=intervalsEqual(expected.ray(u,v),live.ray(u,v),0.) &&
                          intervalsEqual(expected.ray(u,v),replay.ray(u,v),0.);
                    if(!equal) break;
                }
                CHECK(equal);
            }
        }

        // A short flute in a lateral cut leaves a roof. A height field cannot
        // represent the two disjoint Z intervals, including during slow playback.
        history.reset();
        job.dataModel=SimulationModelKind::ZMap;
        job.toolLength=1.;
        auto promoted=runNcMillingJob(job,callbacks);
        CHECK(promoted.ok && history && paths==3 && !promoted.exportTwoPointFiveAxis);
        if (history && promoted.ok) {
            auto stock=readStlFile(stlPath);
            TriSurface preview(history,stock.mesh);
            preview.advance(2.5);
            const auto& g=preview.model().zGrid;
            const int u=int(std::round((40.-g.uMin)/g.du));
            const int v=int(std::round((30.-g.vMin)/g.dv));
            const auto& ray=g.ray(u,v);
            CHECK(ray.size()==2);
            if (ray.size()==2) {
                CHECK_NEAR(ray[0].end,18.,1e-9);
                CHECK_NEAR(ray[1].begin,19.,1e-9);
                CHECK_NEAR(ray[1].end,20.,1e-9);
            }
            preview.advance(4);
            CHECK(intervalsEqual(g.ray(u,v),promoted.triDexelStock.zGrid.ray(u,v),0.));
        }
    }

    // 解析面上的射线交点与刀具显示网格、姿态采样间距无关。
    {
        NcMove line;
        line.kind = NcMoveKind::Linear;
        line.start = {-10, 0, 2};
        line.end = {10, 0, 2};
        auto sample = [](const PlanarToolSweep& sweep, DexelAxis axis, double u, double v) {
            DexelIntervals hit;
            sweep.intersect(axis, u, v, hit);
            return hit;
        };
        const PlanarToolSweep ball(line, 5, 5, 20);
        for (double x : {-10., -3.14159, .123, 8.75, 10.}) {
            const auto z = sample(ball, DexelAxis::Z, x, 3);
            CHECK(z.size() == 1);
            if (!z.empty()) CHECK_NEAR(z.front().begin, 3, 1e-10);
        }
        const auto side = sample(ball, DexelAxis::Y, 0, 3);
        CHECK(side.size() == 1);
        if (!side.empty()) CHECK_NEAR(side.front().end, 3, 1e-10);
        const auto corner = sample(PlanarToolSweep(line, 5, 2, 20), DexelAxis::Z, 0, 4);
        CHECK(corner.size() == 1);
        if (!corner.empty()) CHECK_NEAR(corner.front().begin, 4 - std::sqrt(3.), 1e-10);
        line.end.z = 3;
        CHECK(!PlanarToolSweep::supports(line, 2, 20));
        line.end = {-10, 0, 10};
        const auto vertical = sample(PlanarToolSweep(line, 5, 5, 20), DexelAxis::Z, -10, 3);
        CHECK(vertical.size() == 1);
        if (!vertical.empty()) {
            CHECK_NEAR(vertical.front().begin, 3., 1e-10);
            CHECK_NEAR(vertical.front().end, 30., 1e-10);
        }
        NcMove arc;
        arc.kind = NcMoveKind::Arc;
        arc.start = arc.end = {6, 0, 2};
        const PlanarToolSweep ring(arc, 5, 0, 20);
        for (auto axis : {DexelAxis::X, DexelAxis::Y}) {
            const auto spans = sample(ring, axis, 0, 5);
            CHECK(spans.size() == 2);
            if (spans.size() == 2) {
                CHECK_NEAR(spans[0].begin, -11, 1e-10);
                CHECK_NEAR(spans[0].end, -1, 1e-10);
                CHECK_NEAR(spans[1].begin, 1, 1e-10);
                CHECK_NEAR(spans[1].end, 11, 1e-10);
            }
        }
        CHECK(sample(ring, DexelAxis::Z, 0, 0).empty());
        arc.end = {0, 6, 2};
        const PlanarToolSweep quarter(arc, 1, 0, 10);
        CHECK(sample(quarter, DexelAxis::Z, -6, 0).empty());
        CHECK(!sample(quarter, DexelAxis::Z, 6, -.5).empty());
        const auto cut = sample(quarter, DexelAxis::X, 3, 4);
        CHECK(cut.size() == 1);
        if (!cut.empty()) {
            CHECK_NEAR(cut.front().begin, 4, 1e-10);
            CHECK_NEAR(cut.front().end, std::sqrt(40.), 1e-10);
        }
        arc.clockwise = true;
        const PlanarToolSweep major(arc, 1, 0, 10);
        CHECK(!sample(major, DexelAxis::Z, -6, 0).empty());
        CHECK(sample(major, DexelAxis::Z, 4, 4).empty());
        arc.end.z = 1;
        CHECK(!PlanarToolSweep::supports(arc, 0, 10));
    }

    // 贯穿圆槽的水平射线应留下两侧和中心三段，圆柱刃部各高度一致。
    {
        const auto path = dir / "camx_analytic_annulus.nc";
        std::ofstream(path) << "G21 G90 G17\nG0 X56 Y30 Z25\nG1 Z2 F100\n"
                               "G3 X56 Y30 I-6 J0\nM30\n";
        auto job = smallJob(path, stlPath);
        job.dataModel = SimulationModelKind::TriDexel;
        job.cutTolerance = .1;
        job.toolDiameter = 4;
        const auto result = runNcMillingJob(job);
        CHECK(result.ok && !result.rejectedMoves);
        CHECK(result.analyticArcs == 1 && result.arcChords == 0);
        const auto& g = result.triDexelStock.xGrid;
        if (result.ok && g.uCount > 0 && g.vCount > 0) {
            const int u = g.uCount / 2;
            const auto dy = g.uMin + u * g.du - 30.;
            for (int v = g.vCount / 4; v < g.vCount; ++v) {
                const auto& ray = g.ray(u, v);
                CHECK(ray.size() == 3);
                if (ray.size() != 3) continue;
                CHECK_NEAR(ray[0].end, 50 - std::sqrt(64 - dy*dy), 1e-9);
                CHECK_NEAR(ray[1].begin, 50 - std::sqrt(16 - dy*dy), 1e-9);
                CHECK_NEAR(ray[1].end, 50 + std::sqrt(16 - dy*dy), 1e-9);
                CHECK_NEAR(ray[2].begin, 50 + std::sqrt(64 - dy*dy), 1e-9);
            }
        }
        std::filesystem::remove(path);
    }

    // 自动公差仅三轴 Tri-Dexel 生效。检查规划结果与实际装料间距。
    {
        auto job = smallJob(ncPath, stlPath);
        job.dataModel = SimulationModelKind::TriDexel;
        job.cutTolerance = .05;
        job.finalOnlyBatch = true;
        bool reported = false;
        NcMillingCallbacks callbacks;
        callbacks.onPrecision = [&](const PrecisionPlan& plan) {
            reported = true;
            CHECK(plan.gridMiB > 0);
            CHECK_NEAR(plan.arcSagitta, .01, 1e-12);
        };
        const auto run = runNcMillingJob(job, callbacks);
        CHECK(run.ok && reported);
        CHECK(run.effectiveDexelStep < job.dexelStep);
        CHECK_NEAR(run.triDexelStock.zGrid.du, run.precision.spacing.x, 1e-12);
        CHECK(run.triDexelStock.zGrid.du <= run.effectiveDexelStep);
        job.gridBudgetMiB = .001;
        CHECK(!runNcMillingJob(job).ok);
        job.dataModel = SimulationModelKind::ZMap;
        CHECK(runNcMillingJob(job).precision.target == 0);
    }
    {
        NcMillingJob job;
        job.cutTolerance = .025;
        job.toolDiameter = 10;
        NcMove arc;
        arc.kind = NcMoveKind::Arc;
        arc.start = arc.end = {6, 0, 1};
        arc.line = 42;
        NcProgram program;
        program.moves.push_back(arc);
        const Aabb stock{{-15,-15,0}, {15,15,10}};
        const auto plan = planTriDexel(job, program, 1, stock);
        CHECK(plan.error.empty());
        CHECK(plan.limitingLine == 42);
        CHECK_NEAR(plan.gridStep, std::sqrt(.0398), 1e-10);
        CHECK_NEAR(planSegment(plan, arc, 10, 5).poseStep, .39992, 1e-6);
        CHECK_NEAR(planSegment(plan, arc, 10, 0).arcSagitta, .002, 1e-12);
        job.cutTolerance = .01;
        CHECK(planTriDexel(job, program, 1, stock).gridStep < plan.gridStep);
        job.cutTolerance = 1e-6;
        CHECK(!planTriDexel(job, program, 1, stock, true).error.empty());
        job.gridBudgetMiB = 1e9;
        CHECK(planTriDexel(job, program, 1, stock).error.empty());
    }

    // ---- 1. 正常运行：4 个运动块、1 个毛坯上方快速跳过、3 次切削调用 ----
    {
        NcMillingJob job = smallJob(ncPath, stlPath);
        job.buildExportMesh = true;

        int toolMeshCount = 0;
        double toolMaxRadius = 0.0;
        int previewCount = 0;
        std::size_t firstPreviewTris = 0, lastPreviewTris = 0;
        int pagePreviewCount = 0;
        bool firstReplaceAll = false;
        std::size_t firstPageTris = 0;
        int progressCount = 0;
        int toolPoseCount = 0;
        std::vector<std::string> statuses;

        NcMillingCallbacks cb;
        cb.onStatus = [&](const std::string& s) { statuses.push_back(s); };
        cb.onProgress = [&](const NcMillingProgress&) { ++progressCount; };
        cb.onPreview = [&](const NcMillingProgress& p,
                           const std::shared_ptr<const TriMesh>& mesh) {
            if (previewCount == 0) firstPreviewTris = mesh->triangles.size();
            lastPreviewTris = mesh->triangles.size();
            ++previewCount;
            return true;
        };
        cb.onPreviewPages = [&](const NcMillingProgress&,
                                const ChunkPageBatch& pages) {
            std::size_t tris = 0;
            for (const ChunkPageMesh& p : pages.pages)
                if (p.mesh) tris += p.mesh->triangles.size();
            if (pagePreviewCount == 0) {
                firstReplaceAll = pages.replaceAll;
                firstPageTris = tris;
            }
            ++pagePreviewCount;
            return true;
        };
        cb.onToolMesh = [&](const TriMesh& mesh) {
            ++toolMeshCount;
            for (const Vec3& v : mesh.vertices)
                toolMaxRadius = std::max(toolMaxRadius, std::hypot(v.x, v.y));
        };
        cb.onToolPose = [&](const ToolPose&) { ++toolPoseCount; };
        cb.cancelled = [] { return false; };

        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.cancelled);
        CHECK(r.totalBlocks == 4u);
        CHECK(r.processedBlocks == 4u);
        CHECK(r.skippedRapids == 1u); // G0 X20 Y30 在 Z25（毛坯顶面 20 之上）
        CHECK(r.appliedMoves == 3u);  // 下刀、直线、抬刀
        CHECK(r.rejectedMoves == 0u);
        CHECK(r.arcChords == 0u);
        CHECK(r.initialChunks > 0u);
        CHECK(!r.finalMesh.triangles.empty());
        CHECK(r.finalMesh.triangles.size() > 0u); // 毛坯直显 + 切削网格
        CHECK_NEAR(r.effectiveDexelStep, 0.6, 1e-12);
        CHECK_NEAR(r.exportChunkOrigin.x, 0.0, 1e-12);
        CHECK_NEAR(r.exportChunkOrigin.y, 0.0, 1e-12);
        CHECK_NEAR(r.exportChunkOrigin.z, 0.0, 1e-12);
        CHECK_NEAR(r.exportChunkSize, 20.0, 1e-12);
        CHECK(r.exportTwoPointFiveAxis);
        const Aabb layout = r.stock.bounds();
        CHECK_NEAR(r.exportLayoutBounds.min.x, layout.min.x, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.min.y, layout.min.y, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.min.z, layout.min.z, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.x, layout.max.x, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.y, layout.max.y, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.z, layout.max.z, 1e-9);
        {
            // NC 最终可见网格混合了毛坯 STL 直显 tile 与 ZMap 重建 tile，tile 边界存在
            // T 型接点（开放边）；按 spec 红线不猜补面，预检必须明确拒绝并给出数量。
            MeshSimplifyParams sp;
            sp.dexelStepMm = r.effectiveDexelStep;
            const MeshSimplifyResult sr = simplifyMeshForExport(r.finalMesh, sp);
            CHECK(!sr.report.ok);
            CHECK(sr.report.inputOpenEdges > 0u);
            CHECK(sr.report.error.find("不闭合") != std::string::npos);
        }
        {
            // 导出路径：由最终真值 ZMap 整模型重建，应为闭合可简化网格。
            CHECK(!r.exportMesh.triangles.empty());
            const MeshWeldResult we =
                weldExportMesh(r.exportMesh, MeshSimplifyParams{});
            CHECK(we.ok);
            if (!we.ok)
                std::printf("nc export mesh weld error: %s (open=%zu nm=%zu)\n",
                            we.error.c_str(), we.openEdges, we.nonManifoldEdges);
            MeshSimplifyParams sp;
            sp.dexelStepMm = r.effectiveDexelStep;
            const MeshSimplifyResult se = simplifyMeshForExport(r.exportMesh, sp);
#ifdef CAMX_HAS_CGAL
            CHECK(se.report.ok);
            if (!se.report.ok)
                std::printf("nc export mesh simplify error: %s\n",
                            se.report.error.c_str());
            CHECK(se.report.closed && se.report.manifold && se.report.outward);
            CHECK(se.report.simplifiedTriangles < se.report.inputTriangles);
            CHECK(se.report.maxDeviationOutToInMm <= 0.012 + 1e-5);
            CHECK(se.report.maxDeviationInToOutMm <= 0.012 + 1e-5);
#else
            CHECK(!se.report.ok);
            CHECK(se.report.error == "CGAL 未启用（CAMX_WITH_CGAL=OFF）");
#endif
        }

        CHECK(toolMeshCount == 1);
        CHECK_NEAR(toolMaxRadius, 3.0, 1e-3); // Φ6
        CHECK(!statuses.empty());
        CHECK(progressCount == static_cast<int>(r.totalBlocks));
        CHECK(toolPoseCount > 0);
        CHECK(pagePreviewCount >= 2); // 初始 + 最终
        CHECK(firstReplaceAll);
        CHECK(firstPageTris > 0u);
        (void)previewCount;
        (void)firstPreviewTris;
        (void)lastPreviewTris;

        // 槽底 z=18，槽外保持 z=20。
        CHECK_NEAR(topZ(r.stock, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock, 50.0, 10.0), 20.0, 1e-9);
        // 槽宽 Φ6：y=30±2 在槽内，±5 在槽外。
        CHECK_NEAR(topZ(r.stock, 50.0, 32.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock, 50.0, 25.0), 20.0, 1e-9);
    }

    // ---- 1b. FinalOnlyBatch：并集掩码 + 一次布尔，长 G1 必须插值 ----
    {
        NcMillingJob job = smallJob(ncPath, stlPath);
        job.finalOnlyBatch = true;
        job.previewPercentStep = 1000.0;
        int pages = 0;
        NcMillingCallbacks cb;
        cb.onPreviewPages = [&](const NcMillingProgress&, const ChunkPageBatch& b) {
            ++pages;
            if (pages == 1) CHECK(b.replaceAll); // 初始毛坯整页替换
            return true;
        };
        cb.cancelled = [] { return false; };
        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.cancelled);
        // 只看结果：初始毛坯 + 最终结果，共 2 次回调（无中间网格刷新）。
        CHECK(pages == 2);
        CHECK(r.processedBlocks == 4u);
        // 60 mm 的 G1 只取两个端点会漏切中间；插值后槽底应为 18。
        CHECK_NEAR(topZ(r.stock, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock, 70.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock, 50.0, 10.0), 20.0, 1e-9);
    }

    // ---- 1c. batchPerPreview：每预览区间批量切削 ----
    {
        NcMillingJob job = smallJob(ncPath, stlPath);
        job.batchPerPreview = true;
        job.previewPercentStep = 10.0;
        int previews = 0;
        NcMillingCallbacks cb;
        cb.onPreviewPages = [&](const NcMillingProgress&, const ChunkPageBatch&) {
            ++previews;
            return true;
        };
        cb.cancelled = [] { return false; };
        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(previews >= 2);
        CHECK_NEAR(topZ(r.stock, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock, 50.0, 10.0), 20.0, 1e-9);
    }

    // ---- 1d. 下拉选择 Tri-Dexel：三轴 NC 走 Tri-Dexel 数据模型 ----
    {
        NcMillingJob job = smallJob(ncPath, stlPath);
        job.dataModel = SimulationModelKind::TriDexel;
        job.previewPercentStep = 1000.0;
        int pages = 0;
        NcMillingCallbacks cb;
        cb.onPreviewPages = [&](const NcMillingProgress&, const ChunkPageBatch& b) {
            ++pages;
            CHECK(b.replaceAll || pages > 1);
            return true;
        };
        cb.cancelled = [] { return false; };
        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.cancelled);
        CHECK(pages >= 2); // 初始 + 最终
        CHECK(!r.exportTwoPointFiveAxis);
        CHECK_NEAR(r.exportChunkSize, 20.0, 1e-12);
        const Aabb tLayout = triDexelModelAabb(r.triDexelStock);
        CHECK_NEAR(r.exportLayoutBounds.min.x, tLayout.min.x, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.x, tLayout.max.x, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.y, tLayout.max.y, 1e-9);
        CHECK_NEAR(r.exportLayoutBounds.max.z, tLayout.max.z, 1e-9);
        CHECK(r.processedBlocks == 4u);
        CHECK(r.appliedMoves == 3u);
        CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 50.0, 10.0), 20.0, 1e-9);
        CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 50.0, 32.0), 18.0, 0.1);
        CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 50.0, 25.0), 20.0, 1e-9);

        // Tri-Dexel 只看结果同样只提交初始 + 最终两次。
        NcMillingJob finalOnly = job;
        finalOnly.finalOnlyBatch = true;
        int finalPages = 0;
        NcMillingCallbacks finalCb;
        finalCb.onPreviewPages = [&](const NcMillingProgress&, const ChunkPageBatch&) {
            ++finalPages;
            return true;
        };
        finalCb.cancelled = [] { return false; };
        const NcMillingSummary rf = runNcMillingJob(finalOnly, finalCb);
        CHECK(rf.ok);
        CHECK(finalPages == 2);
        CHECK_NEAR(triTopZ(rf.triDexelStock.zGrid, 50.0, 30.0), 18.0, 0.1);
    }

    // 同几何刀具交替编号强制逐段，作连续短线批处理的参考结果。
    {
        const auto path = dir / "camx_test_short_lines.nc";
        auto job = smallJob(path, stlPath);
        job.dataModel = SimulationModelKind::TriDexel;
        job.dexelStep = 1;
        job.adaptGridToSmallTool = false;
        job.tools[1] = job.tools[2] = NcToolSpec{6, 20, 0};
        auto writePath = [&](bool separate) {
            std::ofstream nc(path);
            nc << "G21 G90 G17\nT1 M06\nG0 Z25\nG0 X20 Y20\nG1 Z17 F100\n";
            for (int i = 1; i <= 140; ++i) {
                if (separate || i == 101) nc << "T" << (i % 2 + 1) << " M06\n";
                const int x = i <= 70 ? i : 140 - i;
                nc << "G1 X" << 20 + x * 0.25 << " Y" << 20 + (i % 9) * 0.1 << "\n";
            }
            nc << "G1 Z15\nG1 X21\nG1 X22\nG0 Z25\n";
        };
        writePath(true);
        job.finalOnlyBatch = true;
        const auto ref = runNcMillingJob(job);
        writePath(false);
        job.finalOnlyBatch = false;
        NcMillingCallbacks cb;
        std::size_t last = 0;
        cb.onPreviewPages = [&](const NcMillingProgress& p, const ChunkPageBatch&) {
            CHECK(p.block >= last);
            last = p.block;
            return true;
        };
        const auto batched = runNcMillingJob(job, cb);
        CHECK(ref.ok && batched.ok);
        CHECK(last == batched.totalBlocks);
        CHECK(batched.appliedMoves == ref.appliedMoves);
        CHECK(batched.rejectedMoves == 0);
        CHECK(batched.triDexelStock.version == ref.triDexelStock.version);
        for (auto axis : kAllAxes) {
            const auto& a = ref.triDexelStock.grid(axis);
            const auto& b = batched.triDexelStock.grid(axis);
            CHECK(a.uCount == b.uCount && a.vCount == b.vCount);
            std::size_t differences = 0;
            for (int v = 0; v < a.vCount; ++v)
                for (int u = 0; u < a.uCount; ++u)
                    if (!b.inRange(u, v) || !intervalsEqual(a.ray(u,v), b.ray(u,v), 0))
                        ++differences;
            CHECK(differences == 0);
        }
        cb.onPreviewPages = [](const NcMillingProgress& p, const ChunkPageBatch&) {
            return p.block == 0;
        };
        CHECK(runNcMillingJob(job, cb).cancelled);
        std::filesystem::remove(path);
    }

    // 等高直槽：让两侧壁落在采样行之间，检查刀位间的残留和最终网格。
    {
        const auto slotStl = dir / "camx_test_slot.stl";
        const auto slotNc = dir / "camx_test_slot.nc";
        writeBoxStl(slotStl, {0, 0, 0}, {40, 20, 10});
        {
            std::ofstream out(slotNc);
            out << "G21 G90 G17\nG0 Z15\nG0 X6.3 Y9.18\n"
                   "G1 Z6 F100\nG1 X33.7 Y9.18 F200\nG0 Z15\n";
        }
        NcMillingJob job = smallJob(slotNc, slotStl);
        job.dataModel = SimulationModelKind::TriDexel;
        job.dexelStep = 0.25;
        job.finalOnlyBatch = true;
        job.buildDisplayChunks = true;
        NcMillingCallbacks cb;
        std::size_t bottom = 0;
        cb.onPreviewPages = [&](const NcMillingProgress& progress, const ChunkPageBatch& pages) {
            if (progress.percent != 100) return true;
            for (const auto& entry : pages.chunks) {
                const auto& m = *entry.second;
                for (std::size_t i = 0; i < m.indices.size(); i += 3) {
                    if (m.vertices[m.indices[i]].pz == 0 &&
                        m.vertices[m.indices[i + 1]].pz == 0 &&
                        m.vertices[m.indices[i + 2]].pz == 0) ++bottom;
                }
            }
            return true;
        };
        const auto r = runNcMillingJob(job, cb);
        CHECK(bottom == 4u); // 两个切削块的底面各保留两片
        CHECK(r.ok);
        CHECK(r.rejectedMoves == 0u);
        CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 20, 9), 6.0, 1e-6);
        const auto& grid = r.triDexelStock.yGrid;
        // z=8 截面：Φ6 刀中心 Y=9.18，槽宽应沿整段保持不变。
        const int row = static_cast<int>(std::lround((8.0 - grid.vMin) / grid.dv));
        for (int i = 0; i < grid.uCount; ++i) {
            const double x = grid.uMin + i * grid.du;
            if (x < 10 || x > 30) continue;
            const auto& ray = grid.ray(i, row);
            CHECK(ray.size() == 2u);
            if (ray.size() != 2u) continue;
            CHECK_NEAR(ray.front().end, 6.18, 1e-5);
            CHECK_NEAR(ray.back().begin, 12.18, 1e-5);
        }
#ifdef CAMX_HAS_CGAL
        ChunkSimplifyParams params;
        params.dexelStepMm = r.effectiveDexelStep;
        params.chunkSize = r.exportChunkSize;
        params.chunkOrigin = r.exportChunkOrigin;
        params.layoutBounds = r.exportLayoutBounds;
        params.toleranceMm = 0.005; // 手动公差优先于小步长圆弧的自动公差。
        const auto reduced = simplifyDisplayChunksLocal(r.displayChunks, params);
        CHECK(reduced.report.ok);
        CHECK(reduced.report.fallbackChunks == 0u);
        CHECK(reduced.report.maxDeviationInToOutMm <= 0.005 + 1e-5);
        CHECK(reduced.report.maxDeviationOutToInMm <= 0.005 + 1e-5);
        CHECK(weldExportMesh(reduced.exportMesh, MeshSimplifyParams{}).ok);
        std::size_t middle = 0, ends = 0;
        const auto& mesh = reduced.exportMesh;
        for (const auto& t : mesh.triangles) {
            const Vec3& a = mesh.vertices[t[0]];
            const Vec3& b = mesh.vertices[t[1]];
            const Vec3& c = mesh.vertices[t[2]];
            if (a.z == b.z && a.z == c.z) continue;
            const Vec3 center = (a + b + c) / 3.0;
            // 排除毛坯外壁（包括分块缝合生成的窄片）。
            if (center.x < 3 || center.x > 37 || std::fabs(center.y - 9.18) > 3.01)
                continue;
            if (center.x >= 10.1 && center.x <= 29.9) ++middle;
            if (center.x < 6.3 || center.x > 33.7) ++ends;
        }
        // 旧版直壁中段约 248 片。两侧各跨两块，允许少量过渡三角形。
        CHECK(middle > 0u && middle <= 16u);
        CHECK(ends > middle);
        std::printf("Tri-Dexel slot: middle=%zu roundedEnds=%zu total=%zu\n",
                    middle, ends, mesh.triangles.size());
#endif
        std::error_code ec;
        std::filesystem::remove(slotStl, ec);
        std::filesystem::remove(slotNc, ec);
    }

    // ---- 1e. 刀具参数 D/L/R：非法 R 拒绝；圆角/球头刀可正常仿真 ----
    {
        NcMillingJob bad = smallJob(ncPath, stlPath);
        bad.toolCornerRadius = bad.toolDiameter * 0.5 + 0.5;
        const NcMillingSummary r = runNcMillingJob(bad, {});
        CHECK(!r.ok);
        CHECK(r.message.find("R") != std::string::npos);

        NcMillingJob corner = smallJob(ncPath, stlPath);
        corner.toolCornerRadius = 1.0; // D=6 → R=1 圆角刀
        NcMillingCallbacks cb;
        cb.cancelled = [] { return false; };
        const NcMillingSummary rc = runNcMillingJob(corner, cb);
        CHECK(rc.ok);
        CHECK(!rc.toolMesh.triangles.empty());
        CHECK_NEAR(topZ(rc.stock, 50.0, 30.0), 18.0, 0.15);
        CHECK_NEAR(topZ(rc.stock, 50.0, 10.0), 20.0, 1e-9);

        NcMillingJob ball = smallJob(ncPath, stlPath);
        ball.toolCornerRadius = ball.toolDiameter * 0.5; // R=D/2 球头刀
        const NcMillingSummary rb = runNcMillingJob(ball, cb);
        CHECK(rb.ok);
        CHECK(!rb.toolMesh.triangles.empty());
        CHECK_NEAR(topZ(rb.stock, 50.0, 30.0), 18.0, 0.15);
    }

    // ---- 1f. 多刀具 T1/T2：按 M06 切换 D/L/R，不把 T1 刀径误用到 T2 刀路 ----
    {
        std::ofstream out(ncMultiPath, std::ios::binary);
        out << "G21 G90 G17\n"
               "T1 M06\n"
               "G0 Z25\n"
               "G0 X20 Y20\n"
               "G1 Z18 F100\n"
               "G1 X80 Y20 F200\n"
               "G0 Z25\n"
               "T2 M06\n"
               "G0 Z25\n"
               "G0 X20 Y40\n"
               "G1 Z18 F100\n"
               "G1 X80 Y40 F200\n"
               "G0 Z25\n";
    }
    for (SimulationModelKind modelKind :
         {SimulationModelKind::ZMap, SimulationModelKind::TriDexel}) {
        NcMillingJob job = smallJob(ncMultiPath, stlPath);
        job.dataModel = modelKind;
        job.toolDiameter = 6.0;
        job.toolLength = 20.0;
        job.toolCornerRadius = 0.0;
        job.tools[1] = NcToolSpec{6.0, 20.0, 0.0};
        job.tools[2] = NcToolSpec{2.0, 20.0, 0.0};
        std::vector<double> toolRadii;
        NcMillingCallbacks cb;
        cb.onToolMesh = [&](const TriMesh& mesh) {
            double r = 0.0;
            for (const Vec3& v : mesh.vertices) r = std::max(r, std::hypot(v.x, v.y));
            toolRadii.push_back(r);
        };
        cb.cancelled = [] { return false; };
        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(r.appliedMoves == 6u); // 两把刀各 下刀+直线+抬刀
        CHECK(toolRadii.size() == 2u); // 换刀时切换刀具网格
        if (toolRadii.size() == 2u) {
            CHECK_NEAR(toolRadii[0], 3.0, 1e-3);
            CHECK_NEAR(toolRadii[1], 1.0, 1e-3);
        }
        auto heightAt = [&](double x, double y) {
            return modelKind == SimulationModelKind::ZMap
                       ? topZ(r.stock, x, y)
                       : triTopZ(r.triDexelStock.zGrid, x, y);
        };
        // T1 Ø6 槽宽 6：y=22 已切、y=24 未切
        CHECK_NEAR(heightAt(50.0, 22.0), 18.0, 0.15);
        CHECK_NEAR(heightAt(50.0, 24.0), 20.0, 1e-9);
        // T2 Ø2 槽宽 2：y=40 已切、y=42 未切（若误用 Ø6 会切到 18）
        CHECK_NEAR(heightAt(50.0, 40.0), 18.0, 0.15);
        CHECK_NEAR(heightAt(50.0, 42.0), 20.0, 1e-9);
    }

    // ---- 2. 取消：第一块进度后停止，不再做最终重建 ----
    {
        NcMillingJob job = smallJob(ncPath, stlPath);
        bool stop = false;
        NcMillingCallbacks cb;
        cb.onProgress = [&](const NcMillingProgress&) { stop = true; };
        cb.cancelled = [&] { return stop; };
        cb.onPreview = [](const NcMillingProgress&,
                          const std::shared_ptr<const TriMesh>&) { return true; };

        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(!r.ok);
        CHECK(r.cancelled);
        CHECK(r.processedBlocks >= 1u);
    }

    // ---- 3. NC 文件缺失：整体失败 ----
    {
        NcMillingJob job = smallJob(badPath, stlPath);
        const NcMillingSummary r = runNcMillingJob(job, {});
        CHECK(!r.ok);
        CHECK(!r.message.empty());
    }

    // ---- 4. STL 文件缺失：整体失败 ----
    {
        NcMillingJob job = smallJob(ncPath, badPath);
        const NcMillingSummary r = runNcMillingJob(job, {});
        CHECK(!r.ok);
        CHECK(!r.message.empty());
    }

    // 双槽贯穿圆柱斜顶。两个实际分辨率应产生同一条 STL 交线。
    {
        const auto ring = dir / "camx_twin_trim.stl";
        const auto path = dir / "camx_twin_trim.nc";
        {
            std::ofstream out(ring);
            auto point = [](int i, bool upper) {
                const double a = 6.283185307179586 * (i % 64) / 64;
                return Vec3{10 * std::cos(a), 10 * std::sin(a), upper ? 5.0 : 0.0};
            };
            out << "solid blank\n";
            for (int i = 0; i < 64; ++i) {
                auto a = point(i, false), b = point(i + 1, false);
                auto c = point(i + 1, true), d = point(i, true);
                for (auto p : {a,b,c, a,c,d, Vec3{0,0,4},d,c, Vec3{0,0,0},b,a})
                    out << "vertex " << p.x << ' ' << p.y << ' ' << p.z << '\n';
            }
            out << "endsolid blank\n";
            std::ofstream(path) << "G21 G90 G17\nG0 Z12\nG0 X-14 Y-2\nG1 Z3.12 F100\n"
                                  "G1 X14\nG0 Z12\nG0 X-14 Y2\nG1 Z3.12 F100\n"
                                  "G1 X14\nG0 Z12\nM30\n";
        }
        const auto stock = readStlFile(ring);
        CHECK(stock.ok);
        std::vector<Vec3> baseline;
        for (double step : {1.0, 0.5}) {
            auto job = smallJob(path, ring);
            job.dataModel = SimulationModelKind::TriDexel;
            job.adaptGridToSmallTool = false;
            job.dexelStep = step;
            job.toolDiameter = 2.5;
            job.toolLength = 8;
            job.chunkSize = 8;
            job.buildDisplayChunks = true;
            job.buildExportMesh = true;
            auto r = runNcMillingJob(job, {});
            CHECK(r.ok);
            CHECK(r.effectiveDexelStep == step);
            const auto& m = r.finalMesh;
            CHECK(!m.sources.empty());
            CHECK(m.sources == r.exportMesh.sources);
            CHECK(m.sources.size() == m.triangles.size());
            CHECK(std::count(m.sources.begin(), m.sources.end(), SurfaceSource::Original) >= 64);
            auto split = splitStockAndCutTris(m, stock.mesh.boundingBox(), 0, nullptr);
            CHECK(!split.cut.empty());
            CHECK(!split.stock.empty());
            using Key = std::array<double,3>;
            std::map<std::pair<Key,Key>,int> uses;
            for (auto t : m.triangles) {
                auto key = [&](int i) {
                    const auto& p = m.vertices[t[i % 3]];
                    return Key{p.x,p.y,p.z};
                };
                for (int i = 0; i < 3; ++i)
                    ++uses[std::minmax(key(i), key(i+1))];
            }
            for (const auto& edge : uses) CHECK(edge.second == 2);
            for (auto t : split.cut) {
                for (auto id : t) {
                    auto p = m.vertices[id];
                    if (std::abs(p.z - 3.12) > 1e-5)
                        CHECK_NEAR(std::abs(std::abs(p.y) - 2.0), 1.25, 1e-5);
                }
            }
            if (baseline.empty()) baseline = m.vertices;
            else CHECK(m.vertices == baseline);
        }
        std::map<ChunkCoord, ChunkMesh> visible;
        CHECK(!trimFlatStock(stock.mesh, {{{-14,2,3.12},{0,2,3.12},1.25}},
                             {}, 8, 1, visible));
        CHECK(visible.empty());
#ifdef CAMX_HAS_CGAL
        // Blind entry and a curved ball pass must keep the stock outside the cuts.
        for (double step : {1.0, 0.5}) {
            for (bool arc : {false, true}) {
                std::ofstream(path) << "G21 G90 G17\nG0 Z12\nG0 X-4 Y1.7\nG1 Z3.12 F100\n"
                    << (arc ? "G2 X4 Y1.7 I4 J0\n" : "G1 X4\n") << "G0 Z12\nM30\n";
                auto job = smallJob(path, ring);
                job.dataModel = SimulationModelKind::TriDexel;
                job.adaptGridToSmallTool = false;
                job.dexelStep = step;
                job.toolDiameter = 2.5;
                job.toolCornerRadius = arc ? 1.25 : 0.;
                job.toolLength = 8;
                job.buildExportMesh = true;
                auto r = runNcMillingJob(job, {});
                CHECK(r.ok && !r.rejectedMoves);
                CHECK(!arc || r.arcChords > 1);
                if (arc && step == 1.) {
                    auto automatic = job;
                    automatic.cutTolerance = .025;
                    const auto result = runNcMillingJob(automatic);
                    CHECK(result.ok && !result.rejectedMoves);
                    // R4 半圆直接扫掠，保留原面裁剪需要的折线不参与材料去除。
                    CHECK(result.arcChords == 0);
                    CHECK(result.analyticArcs == 1);
                    CHECK(result.analyticRoundedLines == 2);
                    CHECK_NEAR(result.precision.toolChord, .002, 1e-12);
                    CHECK(result.effectiveDexelStep < .25);
                }
                const auto& m = r.finalMesh;
                CHECK(m.sources == r.exportMesh.sources);
                CHECK(std::count(m.sources.begin(), m.sources.end(), SurfaceSource::Original) >= 128);
                double low = 100;
                for (std::size_t i = 0; i < m.sources.size(); ++i) {
                    if (m.sources[i] != SurfaceSource::Machined) continue;
                    for (auto v : m.triangles[i]) low = std::min(low, m.vertices[v].z);
                }
                CHECK_NEAR(low, 3.12, arc ? 0.05 : 1e-5);
            }
        }
        // Flat tools on sloping stock. Check the two ledges and the actual
        // moving disk at each intermediate height, including a very steep ramp.
        for (double step : {1., .25}) {
            for (int mode : {0, 1, 2}) {
                const bool bore = mode == 0;
                const double travel = mode == 1 ? 3. : .0676;
                const double low = 1.8, high = bore ? 2.6 : mode == 1 ? 2.4 : 3.;
                {
                    std::ofstream nc(path);
                    nc << "G21 G90 G17\nG0 X-3 Y1.1 Z10\n";
                    if (bore)
                        nc << "G98 G81 X-1 Y1.1 Z2.6 R6 F100\nG98 G81 X-0.2 Y1.1 Z1.8 R6\nG80\n";
                    else
                        nc << "G1 Z1.8 F100\nX-1\nX" << -1+travel << " Z" << high << "\nX4\n";
                    nc << "G0 Z10\nM30\n";
                }
                auto job = smallJob(path, ring);
                job.dataModel = SimulationModelKind::TriDexel;
                job.adaptGridToSmallTool = false;
                job.dexelStep = step;
                job.toolDiameter = 2.5;
                job.includeRapids = false;
                job.buildExportMesh = true;
                auto r = runNcMillingJob(job, {});
                CHECK(r.ok && !r.rejectedMoves);
                auto& mesh = r.finalMesh;
                CHECK(mesh.sources.size() == mesh.triangles.size());
                CHECK(mesh.sources == r.exportMesh.sources);
                CHECK(std::count(mesh.sources.begin(),mesh.sources.end(),SurfaceSource::Original) >= 128);
                double lower = 0, upper = 0;
                int sections = 0;
                using Pt = std::array<double,3>;
                std::map<std::pair<Pt,Pt>,int> edges;
                for (std::size_t i = 0; i < mesh.sources.size(); ++i) {
                    auto f = mesh.triangles[i];
                    auto key = [&](int j) {
                        auto p = mesh.vertices[f[j%3]];
                        return Pt{p.x,p.y,p.z};
                    };
                    for (int j = 0; j < 3; ++j) ++edges[{key(j),key(j+1)}];
                    if (mesh.sources[i] != SurfaceSource::Machined) continue;
                    auto a = mesh.vertices[f[0]], b = mesh.vertices[f[1]], c = mesh.vertices[f[2]];
                    if (a.z == b.z && a.z == c.z) {
                        double area = (b-a).cross(c-a).length()*.5;
                        if (std::abs(a.z-low) < 1e-5) lower += area;
                        else if (std::abs(a.z-high) < 1e-5) upper += area;
                        else CHECK(false);
                    } else {
                        auto p = (a+b+c)/3.;
                        if (p.z <= low+1e-5 || p.z >= high-1e-5) continue;
                        const double x = bore ? -.2 : std::clamp(p.x,-3.,-1+travel*(p.z-low)/(high-low));
                        CHECK_NEAR(std::hypot(p.x-x,p.y-1.1),1.25,.002);
                        ++sections;
                    }
                }
                CHECK(lower > 4.8 && upper > 1.9 && sections > 0);
                for (auto& [edge,count] : edges)
                    CHECK(count == 1 && edges.count({edge.second,edge.first}) == 1);
                if (step == .25) {
                    auto& grid = r.triDexelStock.zGrid;
                    CHECK_NEAR(triTopZ(grid,bore ? -.2 : -1.,1.1), low, 1e-6);
                    CHECK_NEAR(triTopZ(grid,bore ? -1.9 : 3.8,1.1), high, 1e-6);
                }
            }
        }
        // Modal I/J without endpoint words is the full finishing turn at depth.
        // A flat cutter larger than its orbital radius sweeps a solid disk.
        for (double step : {1., .25}) {
            std::ofstream(path) << "G17 G21 G90\nT5 M06\nG0 X1.45 Y1.3 Z8\nG1 Z4.6 F100\n"
                                   "G3 Z4 I-.45 J0\nZ3.4 I-.45 J0\nZ2.8 I-.45 J0\n"
                                   "I-.45 J0\nG0 Z8\nM30\n";
            auto job = smallJob(path, ring);
            job.dataModel = SimulationModelKind::TriDexel;
            job.adaptGridToSmallTool = false;
            job.dexelStep = step;
            job.toolDiameter = 2;
            job.toolLength = 10;
            job.chunkSize = 32;
            job.buildExportMesh = true;
            auto result = runNcMillingJob(job, {});
            CHECK(result.ok && !result.rejectedMoves);
            const auto& mesh = result.exportMesh;
            double area = 0;
            for (std::size_t i = 0; i < mesh.sources.size(); ++i) {
                if (mesh.sources[i] != SurfaceSource::Machined) continue;
                auto t = mesh.triangles[i];
                auto a = mesh.vertices[t[0]], b = mesh.vertices[t[1]], c = mesh.vertices[t[2]];
                if (a.z == b.z && a.z == c.z) {
                    CHECK_NEAR(a.z, 2.8, 1e-5);
                    area += (b - a).cross(c - a).length() * .5;
                } else {
                    for (auto p : {a, b, c})
                        CHECK_NEAR(std::hypot(p.x - 1., p.y - 1.3), 1.45, .001);
                }
            }
            CHECK_NEAR(area, 3.141592653589793 * 1.45 * 1.45, .006);
            auto& grid = result.triDexelStock.zGrid;
            for (int v = 0; v < grid.vCount; ++v)
                for (int u = 0; u < grid.uCount; ++u) {
                    if (std::hypot(grid.uMin + u * grid.du - 1., grid.vMin + v * grid.dv - 1.3) >
                        1.449)
                        continue;
                    const auto& ray = grid.ray(u, v);
                    CHECK(!ray.empty());
                    if (!ray.empty()) CHECK_NEAR(ray.back().end, 2.8, 1e-6);
                }
        }
        // Repeated roughing contours followed by a smaller corner tool.
        // The short entry ramps are removed by the subsequent level cuts.
        {
            std::ofstream nc(path);
            nc << "G17 G21 G90\nT1 M06\nG0 X-2 Y1.25 Z10\n";
            for (int i = 1; i <= 12; ++i) {
                nc << "G1 X-2 Y1.25 Z" << 4. - i * .1
                   << "\nX1.5\nG3 X1.5 Y3.25 I0 J1\nX-2\nY1.25\n";
            }
            nc << "G0 Z10\nT2 M06\nG0 X-3.3 Y1.1\nG1 Z2.2\nX-1.9\nG0 Z10\nM30\n";
            nc.close();
            auto job = smallJob(path, ring);
            job.dataModel = SimulationModelKind::TriDexel;
            job.dexelStep = .25;
            job.tools[1] = {4, 10, 0};
            job.tools[2] = {2, 10, 0};
            job.buildExportMesh = true;
            auto r = runNcMillingJob(job, {});
            CHECK(r.ok && !r.rejectedMoves);
            auto& mesh = r.exportMesh;
            CHECK(std::count(mesh.sources.begin(), mesh.sources.end(), SurfaceSource::Original) >=
                  128);
            CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, -3.3, 1.1), 2.2, 1e-6);
            CHECK_NEAR(triTopZ(r.triDexelStock.zGrid, 0, 1.25), 2.8, 1e-6);
            int deep = 0, shallow = 0;
            for (std::size_t i = 0; i < mesh.sources.size(); ++i) {
                if (mesh.sources[i] != SurfaceSource::Machined) continue;
                auto t = mesh.triangles[i];
                auto a = mesh.vertices[t[0]], b = mesh.vertices[t[1]], c = mesh.vertices[t[2]];
                if (a.z != b.z || b.z != c.z) continue;
                if (std::abs(a.z - 2.2) < 1e-5)
                    ++deep;
                else if (std::abs(a.z - 2.8) < 1e-5)
                    ++shallow;
                else
                    CHECK(false);
            }
            CHECK(deep > 0 && shallow > 0);
        }
#endif
        std::filesystem::remove(ring);
        std::filesystem::remove(path);
    }

    std::error_code ec;
    std::filesystem::remove(stlPath, ec);
    std::filesystem::remove(ncPath, ec);
    std::filesystem::remove(ncMultiPath, ec);
    return camx::test::reportAndExit();
}
