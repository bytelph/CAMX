#include "Sim/Export/mesh_simplify.h"

#include "Sim/Common/geometry_tolerance.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

namespace camx::sim {
namespace {

using CellKey = std::tuple<long long, long long, long long>;

CellKey cellOf(const Vec3& p, double cell) {
    return {static_cast<long long>(std::floor(p.x / cell)),
            static_cast<long long>(std::floor(p.y / cell)),
            static_cast<long long>(std::floor(p.z / cell))};
}

bool finiteVec(const Vec3& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

std::string edgeError(const char* prefix, std::size_t n) {
    return std::string(prefix) + std::to_string(n);
}

} // namespace

MeshWeldResult weldExportMesh(const TriMesh& rawSoup, const MeshSimplifyParams& params) {
    MeshWeldResult out;
    out.inputTriangles = rawSoup.triangles.size();
    if (rawSoup.triangles.empty() || rawSoup.vertices.empty()) {
        out.error = "没有可导出的网格";
        return out;
    }

    double maxAbsCoord = 0.0;
    for (const Vec3& p : rawSoup.vertices) {
        if (!finiteVec(p)) continue;
        maxAbsCoord = std::max({maxAbsCoord, std::fabs(p.x), std::fabs(p.y),
                                std::fabs(p.z)});
    }
    const double weldEps =
        params.weldEpsilonMm > 0.0
            ? params.weldEpsilonMm
            : std::max(GeometryTolerance{}.vertexWeldEpsilon,
                       8.0 * std::numeric_limits<float>::epsilon() * maxAbsCoord);
    const double weldEpsSq = weldEps * weldEps;
    const double minArea = GeometryTolerance{}.degenerateTriangleArea;

    // 空间哈希焊接：格边长 = weldEps，查询 3×3×3 邻格，取索引最小的代表点。
    std::map<CellKey, std::vector<std::uint32_t>> buckets;
    std::vector<int> rawToWeld(rawSoup.vertices.size(), -1);
    std::vector<Vec3> reps;

    auto weldedIndex = [&](std::uint32_t rawIndex) -> int {
        int& slot = rawToWeld[rawIndex];
        if (slot >= 0) return slot;
        const Vec3& p = rawSoup.vertices[rawIndex];
        const CellKey c = cellOf(p, weldEps);
        int best = -1;
        for (long long dz = -1; dz <= 1; ++dz) {
            for (long long dy = -1; dy <= 1; ++dy) {
                for (long long dx = -1; dx <= 1; ++dx) {
                    const auto it = buckets.find(
                        CellKey{std::get<0>(c) + dx, std::get<1>(c) + dy,
                                std::get<2>(c) + dz});
                    if (it == buckets.end()) continue;
                    for (std::uint32_t cand : it->second) {
                        if (best >= 0 && static_cast<int>(cand) >= best) continue;
                        const Vec3 d = reps[cand] - p;
                        if (d.lengthSq() <= weldEpsSq) best = static_cast<int>(cand);
                    }
                }
            }
        }
        if (best >= 0) {
            slot = best;
            return best;
        }
        const int id = static_cast<int>(reps.size());
        reps.push_back(p);
        buckets[c].push_back(static_cast<std::uint32_t>(id));
        slot = id;
        return id;
    };

    // 三角形过滤 + 重复面检测。
    struct DupInfo {
        bool odd = false;
        std::array<std::uint32_t, 3> tri{};
    };
    std::map<std::array<std::uint32_t, 3>, DupInfo> seen;
    std::vector<std::array<std::uint32_t, 3>> kept;
    kept.reserve(rawSoup.triangles.size());
    const std::size_t vCount = rawSoup.vertices.size();

    for (const auto& tri : rawSoup.triangles) {
        if (tri[0] >= vCount || tri[1] >= vCount || tri[2] >= vCount) continue;
        if (!finiteVec(rawSoup.vertices[tri[0]]) ||
            !finiteVec(rawSoup.vertices[tri[1]]) ||
            !finiteVec(rawSoup.vertices[tri[2]])) {
            continue;
        }
        const std::uint32_t a = static_cast<std::uint32_t>(weldedIndex(tri[0]));
        const std::uint32_t b = static_cast<std::uint32_t>(weldedIndex(tri[1]));
        const std::uint32_t c = static_cast<std::uint32_t>(weldedIndex(tri[2]));
        if (a == b || b == c || a == c) continue;

        const Vec3& pa = reps[a];
        const Vec3& pb = reps[b];
        const Vec3& pc = reps[c];
        const Vec3 cr = (pb - pa).cross(pc - pa);
        const double area = 0.5 * cr.length();
        if (!std::isfinite(area) || area <= minArea) continue;

        std::array<std::uint32_t, 3> s{a, b, c};
        std::sort(s.begin(), s.end());
        int rank[3];
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t id = (k == 0) ? a : (k == 1 ? b : c);
            rank[k] = static_cast<int>(std::find(s.begin(), s.end(), id) - s.begin());
        }
        const bool odd = ((rank[0] > rank[1]) + (rank[0] > rank[2]) +
                          (rank[1] > rank[2])) % 2 != 0;

        const auto it = seen.find(s);
        if (it != seen.end()) {
            if (it->second.odd != odd) {
                out.error = "输入网格包含反向重复的面（重叠薄片）";
                out.weldedVertices = 0;
                out.weldedTriangles = 0;
                return out;
            }
            continue; // 同绕向重复：丢弃后者
        }
        seen.emplace(s, DupInfo{odd, {a, b, c}});
        kept.push_back({a, b, c});
    }

    if (kept.empty()) {
        out.ok = false;
        out.error = "没有可导出的网格";
        out.weldedVertices = 0;
        out.weldedTriangles = 0;
        out.openEdges = 0;
        out.nonManifoldEdges = 0;
        return out;
    }

    // 无向边统计。
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> edgeCount;
    for (const auto& t : kept) {
        for (int e = 0; e < 3; ++e) {
            std::uint32_t u = t[e];
            std::uint32_t v = t[(e + 1) % 3];
            if (u > v) std::swap(u, v);
            ++edgeCount[{u, v}];
        }
    }
    std::size_t openEdges = 0;
    std::size_t nonManifoldEdges = 0;
    for (const auto& kv : edgeCount) {
        if (kv.second == 1u) ++openEdges;
        else if (kv.second > 2u) ++nonManifoldEdges;
    }

    // 压缩掉未被保留三角形引用的顶点（按代表点创建顺序保留）。
    std::vector<int> repToCompact(reps.size(), -1);
    for (const auto& t : kept) {
        for (std::uint32_t id : t) repToCompact[id] = 0;
    }
    TriMesh mesh;
    for (std::size_t i = 0; i < reps.size(); ++i) {
        if (repToCompact[i] < 0) continue;
        repToCompact[i] = static_cast<int>(mesh.vertices.size());
        mesh.vertices.push_back(reps[i]);
    }
    mesh.triangles.reserve(kept.size());
    for (const auto& t : kept) {
        mesh.triangles.push_back(
            {static_cast<std::uint32_t>(repToCompact[t[0]]),
             static_cast<std::uint32_t>(repToCompact[t[1]]),
             static_cast<std::uint32_t>(repToCompact[t[2]])});
    }

    out.mesh = std::move(mesh);
    out.weldedVertices = out.mesh.vertices.size();
    out.weldedTriangles = out.mesh.triangles.size();
    out.openEdges = openEdges;
    out.nonManifoldEdges = nonManifoldEdges;
    if (nonManifoldEdges > 0) {
        out.error = edgeError("输入网格非流形：", nonManifoldEdges) + " 条非流形边";
        out.ok = false;
        return out;
    }
    if (openEdges > 0) {
        out.error = edgeError("输入网格不闭合：", openEdges) + " 条开放边";
        out.ok = false;
        return out;
    }
    out.ok = true;
    out.error.clear();
    return out;
}

bool writeBinaryStl(const std::string& path, const TriMesh& mesh, std::string* error) {
    if (error) error->clear();
    if (mesh.triangles.size() > std::numeric_limits<std::uint32_t>::max()) {
        if (error) *error = "三角形数量超过 STL 上限";
        return false;
    }
    const std::size_t vCount = mesh.vertices.size();
    // 预校验全部三角形，避免写出半成品。
    for (const auto& t : mesh.triangles) {
        if (t[0] >= vCount || t[1] >= vCount || t[2] >= vCount) {
            if (error) *error = "网格包含越界顶点索引";
            return false;
        }
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        if (!finiteVec(a) || !finiteVec(b) || !finiteVec(c)) {
            if (error) *error = "网格包含非有限坐标";
            return false;
        }
        const Vec3 cr = (b - a).cross(c - a);
        const double len = cr.length();
        if (!std::isfinite(len) || len <= 0.0) {
            if (error) *error = "网格包含退化三角形";
            return false;
        }
    }

    namespace fs = std::filesystem;
    const std::string tmpPath = path + ".tmp";
    std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) {
        if (error) *error = "无法写入 STL 文件：" + path;
        return false;
    }
    char header[80] = {};
    static constexpr char kTag[] = "CAMX stock mesh";
    std::memcpy(header, kTag, sizeof(kTag) - 1);
    out.write(header, 80);
    const std::uint32_t count = static_cast<std::uint32_t>(mesh.triangles.size());
    out.write(reinterpret_cast<const char*>(&count), sizeof(count));
    for (const auto& t : mesh.triangles) {
        const Vec3& a = mesh.vertices[t[0]];
        const Vec3& b = mesh.vertices[t[1]];
        const Vec3& c = mesh.vertices[t[2]];
        const Vec3 n = (b - a).cross(c - a).normalized();
        float rec[12];
        rec[0] = static_cast<float>(n.x);
        rec[1] = static_cast<float>(n.y);
        rec[2] = static_cast<float>(n.z);
        rec[3] = static_cast<float>(a.x);
        rec[4] = static_cast<float>(a.y);
        rec[5] = static_cast<float>(a.z);
        rec[6] = static_cast<float>(b.x);
        rec[7] = static_cast<float>(b.y);
        rec[8] = static_cast<float>(b.z);
        rec[9] = static_cast<float>(c.x);
        rec[10] = static_cast<float>(c.y);
        rec[11] = static_cast<float>(c.z);
        out.write(reinterpret_cast<const char*>(rec), sizeof(rec));
        const std::uint16_t attr = 0;
        out.write(reinterpret_cast<const char*>(&attr), sizeof(attr));
    }
    out.flush();
    const bool good = out.good();
    out.close();
    if (!good) {
        std::error_code ec;
        fs::remove(tmpPath, ec);
        if (error) *error = "写入 STL 文件失败：" + path;
        return false;
    }
    std::error_code ec;
    fs::rename(tmpPath, path, ec);
    if (ec) {
        std::error_code ec2;
        fs::remove(path, ec2);
        ec.clear();
        fs::rename(tmpPath, path, ec);
    }
    if (ec) {
        std::error_code ec2;
        fs::remove(tmpPath, ec2);
        if (error) *error = "无法保存 STL 文件：" + path;
        return false;
    }
    return true;
}

} // namespace camx::sim
