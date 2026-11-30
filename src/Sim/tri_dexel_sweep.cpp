#include "Sim/tri_dexel_sweep.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace camx::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Dir → 深度轴 + 两网格轴(循环约定:Z→(X,Y)、X→(Y,Z)、Y→(X,Z),同 tri_dexel.cpp)。
void gridAxes(Dir d, int& depthAxis, int& axisA, int& axisB) {
    switch (d) {
        case Dir::Z: depthAxis = 2; axisA = 0; axisB = 1; break;
        case Dir::X: depthAxis = 0; axisA = 1; axisB = 2; break;
        case Dir::Y: depthAxis = 1; axisA = 0; axisB = 2; break;
    }
}

// Möller–Trumbore 射线(局部系 o + d·t,|d|=1)与三角形求交,返回 t(>=0)或 -1(未命中)。
// 双面求交(不背面剔除)。
double rayTriIntersect(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b,
                       const Vec3& c) {
    const double eps = 1e-12;
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 p = d.cross(e2);
    const double det = e1.dot(p);
    if (std::fabs(det) < eps) return -1.0;
    const double inv = 1.0 / det;
    const Vec3 s = o - a;
    const double u = s.dot(p) * inv;
    if (u < -eps || u > 1.0 + eps) return -1.0;
    const Vec3 q = s.cross(e1);
    const double v = d.dot(q) * inv;
    if (v < -eps || u + v > 1.0 + eps) return -1.0;
    const double t = e2.dot(q) * inv;
    return t >= -eps ? (t < 0.0 ? 0.0 : t) : -1.0;
}

} // namespace

Mat4 mat4Identity() {
    Mat4 r;
    for (int i = 0; i < 4; ++i) r(i, i) = 1.0f;
    return r;
}

Mat4 makeModelMatrix(const Posture& p) {
    const Vec3 z = p.direction.normalized();
    const Vec3 ref = (std::fabs(z.z) < 0.9999) ? Vec3{0.0, 0.0, 1.0} : Vec3{0.0, 1.0, 0.0};
    const Vec3 x = z.cross(ref).normalized();
    const Vec3 y = z.cross(x);  // 右手系 (x, y, z)

    Mat4 m = mat4Identity();
    for (int r = 0; r < 3; ++r) {
        m(r, 0) = float(x[r]);
        m(r, 1) = float(y[r]);
        m(r, 2) = float(z[r]);
        m(r, 3) = float(p.position[r]);
    }
    return m;
}

Mat4 invertModelMatrix(const Mat4& m) {
    // 刚体变换:R^T 旋转 + (-R^T·t) 平移。
    Mat4 inv = mat4Identity();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) inv(r, c) = m(c, r);  // 转置
    for (int r = 0; r < 3; ++r) {
        double s = 0.0;
        for (int k = 0; k < 3; ++k) s += double(m(k, r)) * double(m(k, 3));
        inv(r, 3) = float(-s);
    }
    return inv;
}

Vec3 transformPoint(const Mat4& m, const Vec3& p) {
    return {double(m(0, 0)) * p.x + double(m(0, 1)) * p.y + double(m(0, 2)) * p.z +
                double(m(0, 3)),
            double(m(1, 0)) * p.x + double(m(1, 1)) * p.y + double(m(1, 2)) * p.z +
                double(m(1, 3)),
            double(m(2, 0)) * p.x + double(m(2, 1)) * p.y + double(m(2, 2)) * p.z +
                double(m(2, 3))};
}

Vec3 transformDirection(const Mat4& m, const Vec3& d) {
    return {double(m(0, 0)) * d.x + double(m(0, 1)) * d.y + double(m(0, 2)) * d.z,
            double(m(1, 0)) * d.x + double(m(1, 1)) * d.y + double(m(1, 2)) * d.z,
            double(m(2, 0)) * d.x + double(m(2, 1)) * d.y + double(m(2, 2)) * d.z};
}

int discretizeCount(double maxExtent, double unitLength, double k) {
    if (unitLength <= 0.0) return 1;
    const double n = (maxExtent / unitLength) * k;
    return std::max(1, int(std::ceil(n)));
}

std::vector<Posture> discretizePostures(const Posture& last, const Posture& target, int n) {
    std::vector<Posture> out(std::size_t(n) + 1);
    for (int i = 0; i <= n; ++i)
        out[std::size_t(i)] = lerpPosture(last, target, double(i) / double(n));
    return out;
}

std::vector<Mat4> buildModelMatrixSet(const std::vector<Posture>& postures) {
    std::vector<Mat4> out;
    out.reserve(postures.size());
    for (const auto& p : postures) out.push_back(makeModelMatrix(p));
    return out;
}

Aabb toolLocalBounds(const Tool& tool) {
    Aabb b{};
    if (tool.profile.empty()) return b;

    double rMax = 0.0;
    double zMin = std::numeric_limits<double>::infinity();
    double zMax = -std::numeric_limits<double>::infinity();
    for (const auto& seg : tool.profile) {
        rMax = std::max(rMax, std::max(seg.p0.x, seg.p1.x));
        if (seg.isArc()) rMax = std::max(rMax, seg.center.x + seg.radius);
        zMin = std::min(zMin, std::min(seg.p0.y, seg.p1.y));
        zMax = std::max(zMax, std::max(seg.p0.y, seg.p1.y));
        if (seg.isArc()) {
            zMin = std::min(zMin, seg.center.y - seg.radius);
            zMax = std::max(zMax, seg.center.y + seg.radius);
        }
    }
    b.min = {-rMax, -rMax, zMin};
    b.max = {rMax, rMax, zMax};
    return b;
}

Aabb transformBox(const Aabb& box, const Posture& p) {
    const Mat4 m = makeModelMatrix(p);
    Aabb out{};
    bool first = true;
    for (int i = 0; i < 8; ++i) {
        const Vec3 w = transformPoint(m, box.corner(i));
        if (first) {
            out.min = out.max = w;
            first = false;
        } else {
            out.min.x = std::min(out.min.x, w.x);
            out.min.y = std::min(out.min.y, w.y);
            out.min.z = std::min(out.min.z, w.z);
            out.max.x = std::max(out.max.x, w.x);
            out.max.y = std::max(out.max.y, w.y);
            out.max.z = std::max(out.max.z, w.z);
        }
    }
    return out;
}

SweptRange sweepGridRange(const Aabb& sweptBox, const Aabb& modelBox, double unitLength,
                          int N, int axisA, int axisB) {
    SweptRange r;
    if (N <= 0 || unitLength <= 0.0) return r;

    auto clampIdx = [&](double v) { return std::max(0, std::min(int(v), N - 1)); };

    const int minA = clampIdx(std::floor((sweptBox.min[axisA] - modelBox.min[axisA]) / unitLength));
    const int minB = clampIdx(std::floor((sweptBox.min[axisB] - modelBox.min[axisB]) / unitLength));
    const int maxA = clampIdx(std::ceil((sweptBox.max[axisA] - modelBox.min[axisA]) / unitLength));
    const int maxB = clampIdx(std::ceil((sweptBox.max[axisB] - modelBox.min[axisB]) / unitLength));

    r.minA = minA;
    r.minB = minB;
    r.w = maxA >= minA ? maxA - minA + 1 : 0;
    r.h = maxB >= minB ? maxB - minB + 1 : 0;
    return r;
}

Vec3 screenTransform(const Vec3& world, const Aabb& sweptBox, const Aabb& modelBox,
                     const SweptRange& range, int depthAxis, int axisA, int axisB,
                     double unitLength) {
    const double denom = sweptBox.max.x - sweptBox.min.x;  // 式 4-5:分母均为 (sxmax-sxmin)
    const double inv = denom > 1e-30 ? 2.0 / denom : 0.0;

    Vec3 v;
    v[axisA] = (world[axisA] - modelBox.min[axisA] - double(range.minA) * unitLength) * inv - 1.0;
    v[axisB] = (world[axisB] - modelBox.min[axisB] - double(range.minB) * unitLength) * inv - 1.0;
    v[depthAxis] = (world[depthAxis] - sweptBox.min[depthAxis]) * inv - 1.0;
    return v;
}

const FboPool::Slot* FboPool::acquire(int w, int h) {
    const int p = ((w + gradient_ - 1) / gradient_) * gradient_;
    const int q = ((h + gradient_ - 1) / gradient_) * gradient_;

    for (auto& s : slots_) {
        if (s.p == p && s.q == q && !s.inUse) {
            s.inUse = true;
            return &s;
        }
    }

    Slot s;
    s.p = p;
    s.q = q;
    s.handle = nextHandle_++;
    s.inUse = true;
    slots_.push_back(s);
    return &slots_.back();
}

void FboPool::release(const Slot* slot) {
    for (auto& s : slots_) {
        if (&s == slot) {
            s.inUse = false;
            return;
        }
    }
}

SweepSampleSetup prepareSweepSample(const Tool& tool, const Posture& last,
                                    const Posture& target, const TriDexelModel& model,
                                    Dir dir, double k) {
    SweepSampleSetup out;
    const DexelArray& arr = model.array(dir);
    const Aabb modelBox = model.bounds();

    gridAxes(dir, out.depthAxis, out.axisA, out.axisB);
    const int depthAxis = out.depthAxis;
    const int axisA = out.axisA;
    const int axisB = out.axisB;

    const Aabb toolBox = toolLocalBounds(tool);

    // 粗扫掠包围盒(8 个中间位姿)仅用于式 4-2 离散次数。
    Aabb sweptBox{};
    bool first = true;
    for (int s = 0; s <= 8; ++s) {
        const Aabb b = transformBox(toolBox, lerpPosture(last, target, double(s) / 8.0));
        if (first) {
            sweptBox = b;
            first = false;
        } else {
            sweptBox.min.x = std::min(sweptBox.min.x, b.min.x);
            sweptBox.min.y = std::min(sweptBox.min.y, b.min.y);
            sweptBox.min.z = std::min(sweptBox.min.z, b.min.z);
            sweptBox.max.x = std::max(sweptBox.max.x, b.max.x);
            sweptBox.max.y = std::max(sweptBox.max.y, b.max.y);
            sweptBox.max.z = std::max(sweptBox.max.z, b.max.z);
        }
    }

    const Vec3 ext = sweptBox.extent();
    const double maxExtent = std::max({ext.x, ext.y, ext.z});
    const int n = discretizeCount(maxExtent, arr.unitLength, k);

    out.postures = discretizePostures(last, target, n);
    out.matrices = buildModelMatrixSet(out.postures);

    // 用全位姿集重算扫掠体包围盒(精确)。
    first = true;
    Aabb exact{};
    for (const auto& p : out.postures) {
        const Aabb b = transformBox(toolBox, p);
        if (first) {
            exact = b;
            first = false;
        } else {
            exact.min.x = std::min(exact.min.x, b.min.x);
            exact.min.y = std::min(exact.min.y, b.min.y);
            exact.min.z = std::min(exact.min.z, b.min.z);
            exact.max.x = std::max(exact.max.x, b.max.x);
            exact.max.y = std::max(exact.max.y, b.max.y);
            exact.max.z = std::max(exact.max.z, b.max.z);
        }
    }
    out.sweptBox = exact;
    out.range = sweepGridRange(exact, modelBox, arr.unitLength, arr.N, axisA, axisB);
    (void)depthAxis;
    return out;
}

SweptDepth sampleSweptDepthCpu(const Tool& tool, const Posture& last,
                               const Posture& target, const TriDexelModel& model,
                               Dir dir, double k) {
    SweptDepth out;
    out.dir = dir;
    out.modelBox = model.bounds();
    const DexelArray& arr = model.array(dir);
    out.N = arr.N;
    out.unitLength = arr.unitLength;

    const SweepSampleSetup setup = prepareSweepSample(tool, last, target, model, dir, k);
    out.range = setup.range;
    const int w = out.range.w;
    const int h = out.range.h;
    if (w <= 0 || h <= 0) return out;

    const TriMesh toolMesh = generateToolSurfaceMesh(tool);
    out.depth.assign(std::size_t(w) * std::size_t(h), {+1e30f, -1e30f});

    const int depthAxis = setup.depthAxis;
    std::vector<Mat4> invs = setup.matrices;
    for (auto& m : invs) m = invertModelMatrix(m);

    for (int b = 0; b < h; ++b) {
        for (int a = 0; a < w; ++a) {
            const int gi = out.range.minA + a;
            const int gj = out.range.minB + b;
            const Vec3 worldO = arr.rayOrigin(gi, gj);
            Vec3 worldD{};
            worldD[depthAxis] = 1.0;

            double tMin = std::numeric_limits<double>::infinity();
            double tMax = -std::numeric_limits<double>::infinity();

            for (const auto& inv : invs) {
                const Vec3 localO = transformPoint(inv, worldO);
                const Vec3 localD = transformDirection(inv, worldD).normalized();
                for (const auto& tri : toolMesh.triangles) {
                    const double t = rayTriIntersect(localO, localD, toolMesh.vertices[tri[0]],
                                                     toolMesh.vertices[tri[1]],
                                                     toolMesh.vertices[tri[2]]);
                    if (t >= 0.0) {
                        tMin = std::min(tMin, t);
                        tMax = std::max(tMax, t);
                    }
                }
            }

            if (tMax >= tMin) {
                out.depth[std::size_t(a) + std::size_t(b) * w] = {
                    float(worldO[depthAxis] + tMin), float(worldO[depthAxis] + tMax)};
            }
        }
    }
    return out;
}

} // namespace camx::sim
