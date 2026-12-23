#include "Sim/Stock/stl_reader.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

namespace camx::sim {

namespace {

float readF32(const unsigned char* p) {
    float v = 0.0f;
    std::memcpy(&v, p, sizeof(v));
    return v;
}

StlReadResult parseBinary(const std::vector<unsigned char>& bytes) {
    StlReadResult result;
    const std::uint32_t count = static_cast<std::uint32_t>(bytes[80]) |
                                (static_cast<std::uint32_t>(bytes[81]) << 8) |
                                (static_cast<std::uint32_t>(bytes[82]) << 16) |
                                (static_cast<std::uint32_t>(bytes[83]) << 24);
    if (count == 0) {
        result.error = "STL 中没有任何三角形";
        return result;
    }

    result.mesh.vertices.reserve(static_cast<std::size_t>(count) * 3u);
    result.mesh.triangles.reserve(count);
    std::size_t skipped = 0;
    for (std::uint32_t t = 0; t < count; ++t) {
        const std::size_t offset = 84u + static_cast<std::size_t>(t) * 50u;
        bool valid = true;
        Vec3 v[3];
        for (int k = 0; k < 3; ++k) {
            const std::size_t p = offset + 12u + static_cast<std::size_t>(k) * 12u;
            v[k] = Vec3{readF32(bytes.data() + p), readF32(bytes.data() + p + 4),
                        readF32(bytes.data() + p + 8)};
            if (!std::isfinite(v[k].x) || !std::isfinite(v[k].y) ||
                !std::isfinite(v[k].z)) {
                valid = false;
            }
        }
        if (!valid) {
            ++skipped;
            continue;
        }
        const std::uint32_t base =
            static_cast<std::uint32_t>(result.mesh.vertices.size());
        result.mesh.vertices.push_back(v[0]);
        result.mesh.vertices.push_back(v[1]);
        result.mesh.vertices.push_back(v[2]);
        result.mesh.triangles.push_back({base, base + 1, base + 2});
    }

    if (result.mesh.triangles.empty()) {
        result.error = "STL 中没有有效三角形";
        return result;
    }
    if (skipped > 0) {
        result.error = "STL 中跳过 " + std::to_string(skipped) + " 个非法三角形";
    }
    result.ok = true;
    return result;
}

StlReadResult parseAscii(const std::string& text) {
    StlReadResult result;
    std::istringstream in(text);
    std::string token;
    std::vector<Vec3> vertices;

    while (in >> token) {
        std::string lower = token;
        std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        if (lower != "vertex") continue;
        double x = 0.0, y = 0.0, z = 0.0;
        if (!(in >> x >> y >> z)) break;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        vertices.push_back(Vec3{x, y, z});
    }

    if (vertices.size() < 3) {
        result.error = "ASCII STL 中没有找到三角形的三个顶点";
        return result;
    }
    if (vertices.size() % 3 != 0) {
        result.error = "ASCII STL 顶点数不是 3 的倍数";
        return result;
    }

    result.mesh.vertices = std::move(vertices);
    result.mesh.triangles.reserve(result.mesh.vertices.size() / 3);
    for (std::size_t i = 0; i + 2 < result.mesh.vertices.size(); i += 3) {
        result.mesh.triangles.push_back(
            {static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(i + 1),
             static_cast<std::uint32_t>(i + 2)});
    }
    result.ok = true;
    return result;
}

} // namespace

StlReadResult readStlFile(const std::filesystem::path& path) {
    StlReadResult result;
    std::ifstream file(path, std::ios::binary);
    const std::string display = path.u8string();
    if (!file) {
        result.error = "无法打开 STL 文件: " + display;
        return result;
    }
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),
                                     std::istreambuf_iterator<char>());
    if (bytes.empty()) {
        result.error = "STL 文件为空: " + display;
        return result;
    }

    if (bytes.size() >= 84u) {
        const std::uint32_t count = static_cast<std::uint32_t>(bytes[80]) |
                                    (static_cast<std::uint32_t>(bytes[81]) << 8) |
                                    (static_cast<std::uint32_t>(bytes[82]) << 16) |
                                    (static_cast<std::uint32_t>(bytes[83]) << 24);
        const std::uint64_t expected = 84u + static_cast<std::uint64_t>(count) * 50u;
        if (count > 0 && expected == bytes.size()) return parseBinary(bytes);
    }

    const std::string text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
    return parseAscii(text);
}

StlReadResult readStlFile(const std::string& path) {
    return readStlFile(std::filesystem::path(path));
}

} // namespace camx::sim
