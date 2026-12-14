// 全量 NC 仿真 job 集成测试：小型 STL 毛坯 + 小型 NC（快速/下刀/直线/抬刀），
// 验证解析→装料→切削→最终网格与探针几何，以及取消路径。

#include "Sim/Chunk/chunk_mapping.h"
#include "Sim/Demo/nc_milling_demo.h"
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
    const int faces[6][4] = {{0, 2, 1, 3}, {4, 5, 6, 7}, {0, 1, 5, 4},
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

double topZ(const DexelGrid& grid, double x, double y) {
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
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 10.0), 20.0, 1e-9);
        // 槽宽 Φ6：y=30±2 在槽内，±5 在槽外。
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 32.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 25.0), 20.0, 1e-9);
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
            CHECK(b.replaceAll);
            return true;
        };
        cb.cancelled = [] { return false; };
        const NcMillingSummary r = runNcMillingJob(job, cb);
        CHECK(r.ok);
        CHECK(!r.cancelled);
        CHECK(pages >= 1);
        CHECK(r.processedBlocks == 4u);
        // 60 mm 的 G1 只取两个端点会漏切中间；插值后槽底应为 18。
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock.zGrid, 70.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 10.0), 20.0, 1e-9);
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
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 30.0), 18.0, 0.1);
        CHECK_NEAR(topZ(r.stock.zGrid, 50.0, 10.0), 20.0, 1e-9);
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
    return camx::test::reportAndExit();
}
