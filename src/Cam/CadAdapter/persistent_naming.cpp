#include "Cam/CadAdapter/persistent_naming.h"

#include "Cam/CadAdapter/topology.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <vector>

namespace camx::cam {

namespace {

char typeTag(SubShapeType type) {
    switch (type) {
    case SubShapeType::Vertex: return 'v';
    case SubShapeType::Edge: return 'e';
    case SubShapeType::Wire: return 'w';
    case SubShapeType::Face: return 'f';
    case SubShapeType::Shell: return 'h';
    case SubShapeType::Solid: return 's';
    }
    return '?';
}

SubShapeType typeFromTag(char tag) {
    switch (tag) {
    case 'v': return SubShapeType::Vertex;
    case 'e': return SubShapeType::Edge;
    case 'w': return SubShapeType::Wire;
    case 'f': return SubShapeType::Face;
    case 'h': return SubShapeType::Shell;
    case 's': return SubShapeType::Solid;
    }
    return SubShapeType::Face;
}

std::vector<std::string> split(const std::string& text, char sep) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (true) {
        const std::size_t pos = text.find(sep, start);
        if (pos == std::string::npos) {
            parts.push_back(text.substr(start));
            break;
        }
        parts.push_back(text.substr(start, pos - start));
        start = pos + 1;
    }
    return parts;
}

std::string fmt(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.9g", v);
    return buf;
}

} // namespace

ShapeSignature shapeSignature(const TopoDS_Shape& shape, SubShapeType type) {
    ShapeSignature sig;
    sig.type = type;
    if (shape.IsNull())
        return sig;

    GProp_GProps props;
    if (type == SubShapeType::Face || type == SubShapeType::Shell) {
        BRepGProp::SurfaceProperties(shape, props);
        const gp_Pnt c = props.CentreOfMass();
        sig.center = {c.X(), c.Y(), c.Z()};
        sig.measure = props.Mass();
        if (type == SubShapeType::Face) {
            sig.direction = topology::faceNormal(TopoDS::Face(shape));
        }
    } else if (type == SubShapeType::Edge || type == SubShapeType::Wire) {
        BRepGProp::LinearProperties(shape, props);
        const gp_Pnt c = props.CentreOfMass();
        sig.center = {c.X(), c.Y(), c.Z()};
        sig.measure = props.Mass();
        if (type == SubShapeType::Edge) {
            BRepAdaptor_Curve curve(TopoDS::Edge(shape));
            const double u = 0.5 * (curve.FirstParameter() + curve.LastParameter());
            const gp_Pnt p = curve.Value(u);
            sig.direction = Vec3{p.X(), p.Y(), p.Z()} - sig.center;
            if (sig.direction.lengthSquared() < 1e-20)
                sig.direction = {0.0, 0.0, 0.0};
        }
    } else if (type == SubShapeType::Solid) {
        BRepGProp::VolumeProperties(shape, props);
        const gp_Pnt c = props.CentreOfMass();
        sig.center = {c.X(), c.Y(), c.Z()};
        sig.measure = props.Mass();
    } else if (type == SubShapeType::Vertex) {
        const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(shape));
        sig.center = {p.X(), p.Y(), p.Z()};
        sig.measure = 0.0;
    }
    sig.valid = true;
    return sig;
}

std::string encodeSignature(const ShapeSignature& sig) {
    std::ostringstream os;
    os << typeTag(sig.type) << '|' << fmt(sig.measure) << '|' << fmt(sig.center.x) << '|'
       << fmt(sig.center.y) << '|' << fmt(sig.center.z) << '|' << fmt(sig.direction.x) << '|'
       << fmt(sig.direction.y) << '|' << fmt(sig.direction.z);
    return os.str();
}

bool decodeSignature(const GeometryId& id, ShapeSignature& sig) {
    const std::vector<std::string> parts = split(id, '|');
    if (parts.size() < 8 || parts[0].size() != 1)
        return false;
    double values[7] = {};
    for (int i = 0; i < 7; ++i) {
        const std::string& token = parts[static_cast<std::size_t>(i + 1)];
        char* end = nullptr;
        values[i] = std::strtod(token.c_str(), &end);
        if (end != token.c_str() + token.size())
            return false;
    }
    sig = ShapeSignature{};
    sig.type = typeFromTag(parts[0][0]);
    sig.measure = values[0];
    sig.center = {values[1], values[2], values[3]};
    sig.direction = {values[4], values[5], values[6]};
    sig.valid = true;
    return true;
}

bool signaturesMatch(const ShapeSignature& a, const ShapeSignature& b, double tolerance) {
    if (!a.valid || !b.valid || a.type != b.type)
        return false;
    const double measureTol = std::max(0.02 * std::max(std::abs(a.measure), std::abs(b.measure)),
                                       1e-3);
    if (std::abs(a.measure - b.measure) > measureTol)
        return false;
    if (distance(a.center, b.center) > tolerance)
        return false;
    const double la = a.direction.length();
    const double lb = b.direction.length();
    if (la > 1e-9 && lb > 1e-9) {
        const double dot = a.direction.dot(b.direction) / (la * lb);
        if (std::abs(dot) < 0.99)
            return false;
    }
    return true;
}

int resolveReference(const CadModel& model, const GeometryReference& reference,
                     double tolerance) {
    const std::vector<TopoDS_Shape>* list = nullptr;
    switch (reference.type) {
    case SubShapeType::Vertex: list = &model.vertices; break;
    case SubShapeType::Edge: list = &model.edges; break;
    case SubShapeType::Wire: list = &model.wires; break;
    case SubShapeType::Face: list = &model.faces; break;
    case SubShapeType::Shell: list = &model.shells; break;
    case SubShapeType::Solid: list = &model.solids; break;
    }
    if (!list || list->empty())
        return -1;

    if (reference.runtimeIndex >= 0 &&
        reference.runtimeIndex < static_cast<int>(list->size()))
        return reference.runtimeIndex;

    if (reference.geometryId.empty())
        return -1;

    ShapeSignature wanted;
    if (!decodeSignature(reference.geometryId, wanted))
        return -1;

    int best = -1;
    double bestDistance = 1e300;
    for (std::size_t i = 0; i < list->size(); ++i) {
        const ShapeSignature sig = shapeSignature((*list)[i], reference.type);
        if (!signaturesMatch(sig, wanted, tolerance))
            continue;
        const double d = distance(sig.center, wanted.center) +
                         std::abs(sig.measure - wanted.measure);
        if (d < bestDistance) {
            bestDistance = d;
            best = static_cast<int>(i);
        }
    }
    return best;
}

GeometryReference makeFaceReference(const CadModel& model, int faceIndex) {
    GeometryReference ref;
    ref.modelId = model.id;
    ref.type = SubShapeType::Face;
    ref.runtimeIndex = faceIndex;
    if (faceIndex >= 0 && faceIndex < static_cast<int>(model.faces.size()))
        ref.geometryId = encodeSignature(shapeSignature(model.faces[faceIndex],
                                                        SubShapeType::Face));
    return ref;
}

} // namespace camx::cam
