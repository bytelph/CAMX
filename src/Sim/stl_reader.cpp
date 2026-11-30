#include "Sim/stl_reader.h"

#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <vector>

namespace camx::sim {

namespace {

uint32_t readU32LE(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) |
           (uint32_t(p[3]) << 24);
}

float readF32LE(const uint8_t* p) {
    const uint32_t u = readU32LE(p);
    float f = 0.0f;
    std::memcpy(&f, &u, 4);
    return f;
}

} // namespace

bool readStlBinary(const uint8_t* data, size_t size, TriMesh* out) {
    if (!data || size < 84 || !out) return false;
    const uint32_t n = readU32LE(data + 80);
    if (84 + size_t(n) * 50 > size) return false;

    out->vertices.clear();
    out->triangles.clear();
    out->vertices.reserve(size_t(n) * 3);
    out->triangles.reserve(n);

    const uint8_t* p = data + 84;
    for (uint32_t i = 0; i < n; ++i) {
        p += 12;  // 跳过法向
        const uint32_t base = uint32_t(out->vertices.size());
        for (int k = 0; k < 3; ++k) {
            const float x = readF32LE(p);
            const float y = readF32LE(p + 4);
            const float z = readF32LE(p + 8);
            out->vertices.push_back({double(x), double(y), double(z)});
            p += 12;
        }
        p += 2;  // 属性字节
        out->triangles.push_back({base, base + 1, base + 2});
    }
    return true;
}

bool readStlAscii(const std::string& text, TriMesh* out) {
    if (!out) return false;
    std::istringstream iss(text);
    std::string line;
    std::vector<Vec3> tri;

    out->vertices.clear();
    out->triangles.clear();

    while (std::getline(iss, line)) {
        std::istringstream ls(line);
        std::string tok;
        ls >> tok;
        if (tok == "vertex") {
            double x = 0, y = 0, z = 0;
            ls >> x >> y >> z;
            tri.push_back({x, y, z});
            if (tri.size() == 3) {
                const uint32_t base = uint32_t(out->vertices.size());
                out->vertices.insert(out->vertices.end(), tri.begin(), tri.end());
                out->triangles.push_back({base, base + 1, base + 2});
                tri.clear();
            }
        }
    }
    return !out->triangles.empty();
}

bool readStl(const std::string& path, TriMesh* out, std::string* err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        if (err) *err = "cannot open " + path;
        return false;
    }
    const std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)),
                                   std::istreambuf_iterator<char>());

    // 二进制检测:文件大小与 84 + 50*N 严格匹配
    if (buf.size() >= 84) {
        const uint32_t n = readU32LE(buf.data() + 80);
        if (84 + size_t(n) * 50 == buf.size()) {
            if (readStlBinary(buf.data(), buf.size(), out)) return true;
        }
    }

    // 尝试 ASCII
    const std::string text(buf.begin(), buf.end());
    if (readStlAscii(text, out)) return true;

    if (err) *err = "unrecognized STL format";
    return false;
}

} // namespace camx::sim
