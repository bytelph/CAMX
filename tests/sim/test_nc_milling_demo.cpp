// 全量 NC 仿真 job 集成测试：小型 STL 毛坯 + 小型 NC（快速/下刀/直线/抬刀），
// 验证解析→装料→切削→最终网格与探针几何，以及取消路径。

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Export/mesh_simplify.h"
#include "test_runner.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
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

    std::error_code ec;
    std::filesystem::remove(stlPath, ec);
    std::filesystem::remove(ncPath, ec);
    std::filesystem::remove(ncMultiPath, ec);
    return camx::test::reportAndExit();
}
