#include "Graphics/mesh_to_shape.h"

#include "Graphics/base/occ_handle.h"

#include <BRep_Builder.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Pnt.hxx>

namespace Mayo {

TopoDS_Shape shapeFromTriMesh(const camx::sim::TriMesh& mesh) {
    const int nbNodes = int(mesh.vertices.size());
    const int nbTris = int(mesh.triangles.size());
    if (nbNodes <= 0 || nbTris <= 0)
        return TopoDS_Shape();

    // Poly_Triangulation 第三个参数 = 是否含 UV 节点(此处无)
    OccHandle<Poly_Triangulation> tri = new Poly_Triangulation(nbNodes, nbTris, false);
    for (int i = 0; i < nbNodes; ++i) {
        const auto& v = mesh.vertices[i];
        tri->SetNode(i + 1, gp_Pnt(v.x, v.y, v.z));
    }
    for (int i = 0; i < nbTris; ++i) {
        const auto& t = mesh.triangles[i];
        tri->SetTriangle(i + 1, Poly_Triangle(int(t[0]) + 1, int(t[1]) + 1, int(t[2]) + 1));
    }

    TopoDS_Face face;
    BRep_Builder builder;
    builder.MakeFace(face);
    builder.UpdateFace(face, tri);
    return face;
}

} // namespace Mayo
