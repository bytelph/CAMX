#include "Cam/Geometry/planar_ops.h"

#include "Cam/CadAdapter/topology.h"
#include "Cam/Geometry/curve_sampling.h"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <GeomAbs_JoinType.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <set>

namespace camx::cam {

namespace {

std::vector<TopoDS_Wire> shapeWires(const TopoDS_Shape& shape) {
    std::vector<TopoDS_Wire> out;
    TopExp_Explorer explorer(shape, TopAbs_WIRE);
    for (; explorer.More(); explorer.Next())
        out.push_back(TopoDS::Wire(explorer.Current()));
    return out;
}

std::vector<TopoDS_Edge> shapeEdges(const TopoDS_Shape& shape) {
    std::vector<TopoDS_Edge> out;
    TopExp_Explorer explorer(shape, TopAbs_EDGE);
    for (; explorer.More(); explorer.Next())
        out.push_back(TopoDS::Edge(explorer.Current()));
    return out;
}

TopoDS_Wire makeWire(const Frame& frame, const std::vector<Vec2>& points) {
    if (points.size() < 3)
        return {};
    BRepBuilderAPI_MakePolygon polygon;
    for (const auto& p : points) {
        const Vec3 w = frame.toWorld(p);
        polygon.Add(gp_Pnt(w.x, w.y, w.z));
    }
    polygon.Close();
    return polygon.IsDone() ? polygon.Wire() : TopoDS_Wire{};
}

double absArea(const std::vector<Vec2>& loop) {
    return std::abs(polygonSignedArea(loop));
}

} // namespace

double polygonSignedArea(const std::vector<Vec2>& polygon) {
    if (polygon.size() < 3)
        return 0.0;
    double a = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Vec2& p = polygon[i];
        const Vec2& q = polygon[(i + 1) % polygon.size()];
        a += p.cross(q);
    }
    return 0.5 * a;
}

bool pointInPolygon(const Vec2& p, const std::vector<Vec2>& polygon) {
    if (polygon.size() < 3)
        return false;
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const Vec2& pi = polygon[i];
        const Vec2& pj = polygon[j];
        if (((pi.y > p.y) != (pj.y > p.y)) &&
            (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y) + pi.x))
            inside = !inside;
    }
    return inside;
}

double loopsMaterialArea(const std::vector<std::vector<Vec2>>& loops) {
    double total = 0.0;
    for (const auto& group : classifyLoops(loops)) {
        total += absArea(group.outer);
        for (const auto& hole : group.holes)
            total -= absArea(hole);
    }
    return std::max(0.0, total);
}

std::vector<PlanarFaceLoops> classifyLoops(const std::vector<std::vector<Vec2>>& input) {
    std::vector<std::vector<Vec2>> loops;
    for (const auto& loop : input)
        if (loop.size() >= 3)
            loops.push_back(loop);

    std::vector<PlanarFaceLoops> result;
    if (loops.empty())
        return result;
    if (loops.size() == 1) {
        PlanarFaceLoops g;
        g.outer = loops.front();
        result.push_back(std::move(g));
        return result;
    }

    std::vector<std::size_t> order(loops.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return absArea(loops[a]) > absArea(loops[b]);
    });

    const auto inside = [&](std::size_t inner, std::size_t outer) {
        if (inner == outer)
            return false;
        for (const auto& p : loops[inner])
            if (pointInPolygon(p, loops[outer]))
                return true;
        return false;
    };

    std::vector<int> parent(loops.size(), -1);
    std::vector<int> depth(loops.size(), 0);
    for (std::size_t oi = 0; oi < order.size(); ++oi) {
        const std::size_t i = order[oi];
        for (std::size_t oj = 0; oj < oi; ++oj) {
            const std::size_t j = order[oj];
            if (inside(i, j)) {
                parent[i] = static_cast<int>(j);
                depth[i] = depth[j] + 1;
            }
        }
    }

    std::vector<int> groupOf(loops.size(), -1);
    for (std::size_t i = 0; i < loops.size(); ++i) {
        if (depth[i] % 2 != 0)
            continue;
        PlanarFaceLoops group;
        group.outer = loops[i];
        groupOf[i] = static_cast<int>(result.size());
        result.push_back(std::move(group));
    }

    for (std::size_t i = 0; i < loops.size(); ++i) {
        if (depth[i] % 2 == 0)
            continue;
        const int p = parent[i];
        if (p >= 0 && groupOf[static_cast<std::size_t>(p)] >= 0)
            result[static_cast<std::size_t>(groupOf[static_cast<std::size_t>(p)])].holes
                .push_back(loops[i]);
    }
    return result;
}

TopoDS_Face makePlanarFace(const Frame& frame, const std::vector<Vec2>& outer,
                           const std::vector<std::vector<Vec2>>& holes) {
    const TopoDS_Wire outerWire = makeWire(frame, outer);
    if (outerWire.IsNull())
        return {};
    BRepBuilderAPI_MakeFace builder(outerWire, Standard_True);
    if (!builder.IsDone())
        return {};
    for (const auto& hole : holes) {
        const TopoDS_Wire holeWire = makeWire(frame, hole);
        if (!holeWire.IsNull())
            builder.Add(holeWire);
    }
    return builder.IsDone() ? builder.Face() : TopoDS_Face{};
}

TopoDS_Face makePlanarFace(const Frame& frame, const PlanarFaceLoops& loops) {
    return makePlanarFace(frame, loops.outer, loops.holes);
}

std::vector<std::vector<Vec2>> planarShapeToLoops(const TopoDS_Shape& shape,
                                                  const Frame& frame, double maxStep) {
    std::vector<std::vector<Vec2>> out;
    if (shape.IsNull())
        return out;

    // 优先使用 wire（保持环的边顺序）。
    const std::vector<TopoDS_Wire> wires = shapeWires(shape);
    if (!wires.empty()) {
        for (const auto& wire : wires) {
            std::vector<Vec2> polygon;
            bool closed = false;
            if (!wirePolygon2d(wire, frame, maxStep, polygon, closed))
                continue;
            if (polygon.size() >= 2)
                out.push_back(std::move(polygon));
        }
        return out;
    }

    // 只有边：按端点匹配串成环。
    const std::vector<TopoDS_Edge> edges = shapeEdges(shape);
    std::vector<std::vector<Vec3>> sampled;
    sampled.reserve(edges.size());
    for (const auto& edge : edges) {
        std::vector<Vec3> pts = sampleEdge3d(edge, maxStep);
        if (pts.size() >= 2)
            sampled.push_back(std::move(pts));
    }
    std::vector<bool> used(sampled.size(), false);
    const double joinTol = 1e-4;
    for (std::size_t start = 0; start < sampled.size(); ++start) {
        if (used[start])
            continue;
        used[start] = true;
        std::vector<Vec3> chain = sampled[start];
        bool extended = true;
        while (extended) {
            extended = false;
            for (std::size_t k = 0; k < sampled.size(); ++k) {
                if (used[k])
                    continue;
                const Vec3& tail = chain.back();
                if (distance(tail, sampled[k].front()) < joinTol) {
                    chain.insert(chain.end(), sampled[k].begin() + 1, sampled[k].end());
                } else if (distance(tail, sampled[k].back()) < joinTol) {
                    std::vector<Vec3> reversed(sampled[k].rbegin(), sampled[k].rend());
                    chain.insert(chain.end(), reversed.begin() + 1, reversed.end());
                } else {
                    continue;
                }
                used[k] = true;
                extended = true;
                break;
            }
        }
        if (chain.size() >= 3 && distance(chain.front(), chain.back()) < joinTol)
            chain.pop_back();
        if (chain.size() < 2)
            continue;
        out.push_back(projectTo2d(chain, frame));
    }
    return out;
}

bool offsetFaceLoops(const TopoDS_Face& face, const Frame& frame, double delta,
                     std::vector<std::vector<Vec2>>& loops, double maxStep) {
    loops.clear();
    if (face.IsNull())
        return false;
    try {
        BRepOffsetAPI_MakeOffset offset(face, GeomAbs_Arc, Standard_False);
        offset.Perform(delta);
        if (!offset.IsDone())
            return false;
        loops = planarShapeToLoops(offset.Shape(), frame, maxStep);
    } catch (...) {
        return false;
    }
    return !loops.empty();
}

bool shrinkLoops(const Frame& frame, const std::vector<std::vector<Vec2>>& loops, double delta,
                 std::vector<std::vector<Vec2>>& out, double maxStep) {
    if (delta <= 0.0)
        return false;
    const double originalArea = loopsMaterialArea(loops);
    if (originalArea <= 1e-9)
        return false;

    const double signs[2] = {1.0, -1.0};
    for (double sign : signs) {
        std::vector<std::vector<Vec2>> collected;
        double collectedArea = 0.0;
        bool ok = true;
        for (const auto& group : classifyLoops(loops)) {
            const TopoDS_Face face = makePlanarFace(frame, group);
            if (face.IsNull()) {
                ok = false;
                break;
            }
            std::vector<std::vector<Vec2>> result;
            if (!offsetFaceLoops(face, frame, sign * delta, result, maxStep)) {
                ok = false;
                break;
            }
            const double area = loopsMaterialArea(result);
            if (area <= 1e-7 || area >= originalArea) {
                ok = false;
                break;
            }
            collectedArea += area;
            collected.insert(collected.end(), result.begin(), result.end());
        }
        if (ok && !collected.empty() && collectedArea < originalArea) {
            out = std::move(collected);
            return true;
        }
    }
    return false;
}

bool growLoops(const Frame& frame, const std::vector<std::vector<Vec2>>& loops, double delta,
               std::vector<std::vector<Vec2>>& out, double maxStep) {
    if (delta <= 0.0)
        return false;
    const double originalArea = loopsMaterialArea(loops);
    if (originalArea <= 1e-9)
        return false;

    const double signs[2] = {1.0, -1.0};
    for (double sign : signs) {
        std::vector<std::vector<Vec2>> collected;
        double collectedArea = 0.0;
        bool ok = true;
        for (const auto& group : classifyLoops(loops)) {
            const TopoDS_Face face = makePlanarFace(frame, group);
            if (face.IsNull()) {
                ok = false;
                break;
            }
            std::vector<std::vector<Vec2>> result;
            if (!offsetFaceLoops(face, frame, sign * delta, result, maxStep)) {
                ok = false;
                break;
            }
            const double area = loopsMaterialArea(result);
            if (area <= originalArea || area > originalArea * 4.0 + 1e3) {
                ok = false;
                break;
            }
            collectedArea += area;
            collected.insert(collected.end(), result.begin(), result.end());
        }
        if (ok && !collected.empty() && collectedArea > originalArea) {
            out = std::move(collected);
            return true;
        }
    }
    return false;
}

bool booleanPlanarFaces(const TopoDS_Face& a, const TopoDS_Face& b, PlanarBoolean op,
                        TopoDS_Shape& result) {
    result.Nullify();
    if (a.IsNull() || b.IsNull())
        return false;
    try {
        switch (op) {
        case PlanarBoolean::Cut: {
            BRepAlgoAPI_Cut alg(a, b);
            if (!alg.IsDone()) return false;
            result = alg.Shape();
            break;
        }
        case PlanarBoolean::Fuse: {
            BRepAlgoAPI_Fuse alg(a, b);
            if (!alg.IsDone()) return false;
            result = alg.Shape();
            break;
        }
        case PlanarBoolean::Common: {
            BRepAlgoAPI_Common alg(a, b);
            if (!alg.IsDone()) return false;
            result = alg.Shape();
            break;
        }
        }
    } catch (...) {
        return false;
    }
    return !result.IsNull();
}

} // namespace camx::cam
