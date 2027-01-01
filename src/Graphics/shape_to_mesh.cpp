#include "Graphics/shape_to_mesh.h"

#include <BRepBndLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <cmath>

namespace Mayo {

bool triMeshFromShape(const TopoDS_Shape& shape, camx::sim::TriMesh& out, double deflection)
{
    out = camx::sim::TriMesh{};
    if (shape.IsNull()) return false;

    double defl = deflection;
    if (!(defl > 0.0)) {
        Bnd_Box box;
        BRepBndLib::Add(shape, box);
        defl = 0.1;
        if (!box.IsVoid()) {
            double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
            box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            const double diag = std::sqrt((xmax - xmin) * (xmax - xmin) +
                                          (ymax - ymin) * (ymax - ymin) +
                                          (zmax - zmin) * (zmax - zmin));
            if (diag > 1e-9) defl = diag * 1e-3;
        }
    }

    try {
        BRepMesh_IncrementalMesh mesher(shape, defl, Standard_False, 0.5, Standard_True);
        (void)mesher;
    } catch (const Standard_Failure&) {
        return false;
    }

    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next()) {
        const TopoDS_Face& face = TopoDS::Face(ex.Current());
        TopLoc_Location loc;
        const Handle(Poly_Triangulation)& tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull() || tri->NbTriangles() <= 0) continue;
        const gp_Trsf trsf = loc.Transformation();
        const std::uint32_t base = static_cast<std::uint32_t>(out.vertices.size());
        for (int i = 1; i <= tri->NbNodes(); ++i) {
            const gp_Pnt p = tri->Node(i).Transformed(trsf);
            out.vertices.push_back({p.X(), p.Y(), p.Z()});
        }
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        for (int i = 1; i <= tri->NbTriangles(); ++i) {
            int n1 = 0, n2 = 0, n3 = 0;
            tri->Triangle(i).Get(n1, n2, n3);
            if (reversed) std::swap(n2, n3);
            out.triangles.push_back({base + static_cast<std::uint32_t>(n1 - 1),
                                     base + static_cast<std::uint32_t>(n2 - 1),
                                     base + static_cast<std::uint32_t>(n3 - 1)});
        }
    }
    return !out.triangles.empty();
}

} // namespace Mayo
