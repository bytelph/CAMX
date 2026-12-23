#include "Cam/CadAdapter/cad_model.h"

#include "Cam/CadAdapter/topology.h"

#include <TopAbs_ShapeEnum.hxx>

namespace camx::cam {

void CadModel::rebuildIndexes() {
    vertices = topology::subShapes(shape, TopAbs_VERTEX);
    edges = topology::subShapes(shape, TopAbs_EDGE);
    wires = topology::subShapes(shape, TopAbs_WIRE);
    faces = topology::subShapes(shape, TopAbs_FACE);
    shells = topology::subShapes(shape, TopAbs_SHELL);
    solids = topology::subShapes(shape, TopAbs_SOLID);
}

int CadModel::count(SubShapeType type) const {
    switch (type) {
    case SubShapeType::Vertex: return static_cast<int>(vertices.size());
    case SubShapeType::Edge: return static_cast<int>(edges.size());
    case SubShapeType::Wire: return static_cast<int>(wires.size());
    case SubShapeType::Face: return static_cast<int>(faces.size());
    case SubShapeType::Shell: return static_cast<int>(shells.size());
    case SubShapeType::Solid: return static_cast<int>(solids.size());
    }
    return 0;
}

const TopoDS_Shape& CadModel::subShape(SubShapeType type, int index) const {
    static const TopoDS_Shape empty;
    if (index < 0)
        return empty;
    const std::vector<TopoDS_Shape>* list = nullptr;
    switch (type) {
    case SubShapeType::Vertex: list = &vertices; break;
    case SubShapeType::Edge: list = &edges; break;
    case SubShapeType::Wire: list = &wires; break;
    case SubShapeType::Face: list = &faces; break;
    case SubShapeType::Shell: list = &shells; break;
    case SubShapeType::Solid: list = &solids; break;
    }
    if (!list || index >= static_cast<int>(list->size()))
        return empty;
    return (*list)[static_cast<std::size_t>(index)];
}

} // namespace camx::cam
