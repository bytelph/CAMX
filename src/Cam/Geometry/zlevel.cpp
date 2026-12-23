#include "Cam/Geometry/zlevel.h"

#include "Cam/Geometry/planar_ops.h"

#include <BRepAlgoAPI_Section.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cmath>

namespace camx::cam {

bool sectionAtZ(const TopoDS_Shape& shape, double z, std::vector<std::vector<Vec2>>& loops,
                double maxStep) {
    loops.clear();
    if (shape.IsNull())
        return false;

    TopoDS_Shape sectionShape;
    try {
        const gp_Pln plane(gp_Pnt(0.0, 0.0, z), gp_Dir(0.0, 0.0, 1.0));
        BRepAlgoAPI_Section section(shape, plane, Standard_False);
        section.Approximation(Standard_True);
        section.Build();
        if (!section.IsDone())
            return false;
        sectionShape = section.Shape();
        if (sectionShape.IsNull())
            return false;
    } catch (...) {
        return false;
    }

    Frame frame;
    frame.origin = {0.0, 0.0, z};
    frame.xAxis = {1.0, 0.0, 0.0};
    frame.yAxis = {0.0, 1.0, 0.0};
    frame.zAxis = {0.0, 0.0, 1.0};

    loops = planarShapeToLoops(sectionShape, frame, maxStep);
    return !loops.empty();
}

std::vector<double> zLevels(double topZ, double bottomZ, double stepdown) {
    std::vector<double> out;
    if (!(topZ > bottomZ) || stepdown <= 1e-9)
        return out;
    const double depth = topZ - bottomZ;
    const int steps = std::max(1, static_cast<int>(std::ceil(depth / stepdown - 1e-9)));
    const double actualStep = depth / static_cast<double>(steps);
    for (int i = 1; i <= steps; ++i)
        out.push_back(topZ - actualStep * static_cast<double>(i));
    return out;
}

} // namespace camx::cam
