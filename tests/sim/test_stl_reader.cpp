// STL 读取测试：binary（含以 "solid" 开头的头）与 ASCII 两条路径、包围盒、
// 缺失/截断文件错误。

#include "Sim/Stock/stl_reader.h"
#include "test_runner.h"

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

using namespace camx::sim;

struct P3 {
    float x, y, z;
};

void writeBinaryStl(const std::filesystem::path& path, bool solidHeader) {
    std::vector<P3> tris;
    const float x0 = -10.0f, x1 = 10.0f, y0 = -5.0f, y1 = 5.0f, z0 = -2.0f, z1 = 2.0f;
    auto tri = [&](P3 a, P3 b, P3 c) {
        tris.push_back(a);
        tris.push_back(b);
        tris.push_back(c);
    };
    // 六个面，每面两个三角形（绕向不重要）。
    tri({x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1});
    tri({x0, y0, z1}, {x1, y1, z1}, {x0, y1, z1});
    tri({x0, y0, z0}, {x1, y1, z0}, {x1, y0, z0});
    tri({x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0});
    tri({x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1});
    tri({x0, y0, z0}, {x1, y0, z1}, {x0, y0, z1});
    tri({x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1});
    tri({x0, y1, z0}, {x1, y1, z1}, {x1, y1, z0});
    tri({x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1});
    tri({x0, y0, z0}, {x0, y1, z1}, {x0, y1, z0});
    tri({x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1});
    tri({x1, y0, z0}, {x1, y1, z1}, {x1, y0, z1});

    std::ofstream out(path, std::ios::binary);
    std::vector<char> header(80, 0);
    if (solidHeader) std::memcpy(header.data(), "solid binary-header", 19);
    out.write(header.data(), static_cast<std::streamsize>(header.size()));
    const std::uint32_t count = static_cast<std::uint32_t>(tris.size() / 3);
    out.write(reinterpret_cast<const char*>(&count), 4);
    for (std::size_t i = 0; i + 2 < tris.size(); i += 3) {
        const float normal[3] = {0.0f, 0.0f, 0.0f};
        out.write(reinterpret_cast<const char*>(normal), 12);
        for (int v = 0; v < 3; ++v) {
            const float p[3] = {tris[i + v].x, tris[i + v].y, tris[i + v].z};
            out.write(reinterpret_cast<const char*>(p), 12);
        }
        const std::uint16_t attr = 0;
        out.write(reinterpret_cast<const char*>(&attr), 2);
    }
}

void writeAsciiStl(const std::filesystem::path& path) {
    std::ofstream out(path, std::ios::binary);
    out << "solid tet\n";
    const float v[4][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const int faces[4][3] = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
    for (const auto& f : faces) {
        out << " facet normal 0 0 0\n  outer loop\n";
        for (int k = 0; k < 3; ++k) {
            const int idx = f[k];
            out << "   vertex " << v[idx][0] << " " << v[idx][1] << " " << v[idx][2]
                << "\n";
        }
        out << "  endloop\n endfacet\n";
    }
    out << "endsolid tet\n";
}

} // namespace

int main() {
    const std::filesystem::path dir = std::filesystem::temp_directory_path();
    const std::filesystem::path binPath = dir / "camx_test_stl_box_binary.stl";
    const std::filesystem::path solidPath = dir / "camx_test_stl_box_solidheader.stl";
    const std::filesystem::path asciiPath = dir / "camx_test_stl_tet_ascii.stl";
    const std::filesystem::path truncatedPath = dir / "camx_test_stl_truncated.stl";

    // ---- 1. binary 盒：12 个三角形，包围盒精确 ----
    {
        writeBinaryStl(binPath, false);
        const StlReadResult r = readStlFile(binPath.string());
        CHECK(r.ok);
        CHECK(r.mesh.triangles.size() == 12u);
        CHECK(r.mesh.vertices.size() == 36u);
        const Aabb b = r.mesh.boundingBox();
        CHECK_NEAR(b.min.x, -10.0, 1e-6);
        CHECK_NEAR(b.min.y, -5.0, 1e-6);
        CHECK_NEAR(b.min.z, -2.0, 1e-6);
        CHECK_NEAR(b.max.x, 10.0, 1e-6);
        CHECK_NEAR(b.max.y, 5.0, 1e-6);
        CHECK_NEAR(b.max.z, 2.0, 1e-6);
    }

    // ---- 2. 头以 "solid" 开头的 binary 文件仍按大小识别为 binary ----
    {
        writeBinaryStl(solidPath, true);
        const StlReadResult r = readStlFile(solidPath.string());
        CHECK(r.ok);
        CHECK(r.mesh.triangles.size() == 12u);
    }

    // ---- 3. ASCII 四面体：4 个三角形 ----
    {
        writeAsciiStl(asciiPath);
        const StlReadResult r = readStlFile(asciiPath.string());
        CHECK(r.ok);
        CHECK(r.mesh.triangles.size() == 4u);
        const Aabb b = r.mesh.boundingBox();
        CHECK_NEAR(b.min.x, 0.0, 1e-9);
        CHECK_NEAR(b.max.x, 1.0, 1e-9);
        CHECK_NEAR(b.max.y, 1.0, 1e-9);
        CHECK_NEAR(b.max.z, 1.0, 1e-9);
    }

    // ---- 4. 文件不存在 ----
    {
        const StlReadResult r = readStlFile((dir / "camx_test_stl_missing.stl").string());
        CHECK(!r.ok);
        CHECK(!r.error.empty());
    }

    // ---- 5. 截断的 binary 头 ----
    {
        std::ofstream out(truncatedPath, std::ios::binary);
        const char junk[10] = {0};
        out.write(junk, sizeof(junk));
        out.close();
        const StlReadResult r = readStlFile(truncatedPath.string());
        CHECK(!r.ok);
    }

    std::error_code ec;
    std::filesystem::remove(binPath, ec);
    std::filesystem::remove(solidPath, ec);
    std::filesystem::remove(asciiPath, ec);
    std::filesystem::remove(truncatedPath, ec);
    return camx::test::reportAndExit();
}
