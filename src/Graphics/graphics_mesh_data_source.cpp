/****************************************************************************
** Copyright (c) 2016, Fougue SAS <https://www.fougue.pro>
** SPDX-License-Identifier: BSD-2-Clause
****************************************************************************/

#include "graphics_mesh_data_source.h"

#include "base/geom_utils.h"
#include "base/mesh_utils.h"

#include <Precision.hxx>
#include <Standard_Type.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace Mayo {

namespace {

// 位置量化键：用于把 STL 三角面汤中重合的顶点按位置焊接，计算平滑法线。
struct PosKey {
    long long x = 0, y = 0, z = 0;
    bool operator==(const PosKey& o) const { return x == o.x && y == o.y && z == o.z; }
};

struct PosKeyHash {
    std::size_t operator()(const PosKey& k) const {
        std::size_t h = static_cast<std::size_t>(k.x) * 73856093u;
        h ^= static_cast<std::size_t>(k.y) * 19349663u;
        h ^= static_cast<std::size_t>(k.z) * 83492791u;
        return h;
    }
};

PosKey quantize(const gp_XYZ& p, double invTol) {
    return PosKey{static_cast<long long>(std::llround(p.X() * invTol)),
                  static_cast<long long>(std::llround(p.Y() * invTol)),
                  static_cast<long long>(std::llround(p.Z() * invTol))};
}

} // namespace

GraphicsMeshDataSource::GraphicsMeshDataSource(const OccHandle<Poly_Triangulation>& mesh)
    : m_mesh(mesh)
{
    if (!m_mesh.IsNull()) {
        const int lenCoords = m_mesh->NbNodes();
        m_nodeCoords = makeOccHandle<NCollection_HArray2OfReal>(1, lenCoords, 1, 3);

        gp_XYZ lo(1e300, 1e300, 1e300), hi(-1e300, -1e300, -1e300);
        for (int i = 1; i <= lenCoords; ++i) {
            m_nodes.Add(i);
            const gp_XYZ xyz = m_mesh->Node(i).XYZ();
            m_nodeCoords->SetValue(i, 1, xyz.X());
            m_nodeCoords->SetValue(i, 2, xyz.Y());
            m_nodeCoords->SetValue(i, 3, xyz.Z());
            lo.SetX(std::min(lo.X(), xyz.X()));
            lo.SetY(std::min(lo.Y(), xyz.Y()));
            lo.SetZ(std::min(lo.Z(), xyz.Z()));
            hi.SetX(std::max(hi.X(), xyz.X()));
            hi.SetY(std::max(hi.Y(), xyz.Y()));
            hi.SetZ(std::max(hi.Z(), xyz.Z()));
        }

        const NCollection_Array1<Poly_Triangle>& aSeq = MeshUtils::triangles(m_mesh);
        const int lenTriangles = aSeq.Length();
        m_elemNormals = makeOccHandle<NCollection_HArray2OfReal>(1, lenTriangles, 1, 3);
        m_elemNodes = makeOccHandle<NCollection_HArray2OfInteger>(1, lenTriangles, 1, 3);
        m_cornerNormals = makeOccHandle<NCollection_HArray2OfReal>(1, lenTriangles, 1, 9);

        const double diag = (hi - lo).Modulus();
        const double tol = std::max(1e-5, diag * 2e-6);
        const double invTol = 1.0 / tol;

        // 面法线（单位 + 面积加权）以及按位置焊接的邻接表。
        std::vector<gp_Vec> faceNormalUnit(lenTriangles + 1, gp_Vec(0.0, 0.0, 1.0));
        std::vector<gp_Vec> faceNormalWeighted(lenTriangles + 1, gp_Vec(0.0, 0.0, 0.0));
        std::vector<std::array<PosKey, 3>> cornerKeys(lenTriangles + 1);
        std::unordered_map<PosKey, std::vector<int>, PosKeyHash> adjacency;
        adjacency.reserve(static_cast<std::size_t>(lenCoords));

        for (int i = 1; i <= lenTriangles; ++i) {
            m_elements.Add(i);
            const Poly_Triangle& aTri = aSeq(i);

            int V[3];
            aTri.Get(V[0], V[1], V[2]);

            const gp_Pnt p0 = m_mesh->Node(V[0]);
            const gp_Pnt p1 = m_mesh->Node(V[1]);
            const gp_Pnt p2 = m_mesh->Node(V[2]);
            const gp_Vec aV1(p0, p1);
            const gp_Vec aV2(p1, p2);

            gp_Vec aN = aV1.Crossed(aV2);
            const double len = aN.Magnitude();
            if (len > Precision::Confusion())
                aN.Divide(len);
            else
                aN.SetCoord(0.0, 0.0, 1.0);

            for (int j = 0; j < 3; ++j)
                m_elemNodes->SetValue(i, j + 1, V[j]);

            m_elemNormals->SetValue(i, 1, aN.X());
            m_elemNormals->SetValue(i, 2, aN.Y());
            m_elemNormals->SetValue(i, 3, aN.Z());
            faceNormalUnit[static_cast<std::size_t>(i)] = aN;
            faceNormalWeighted[static_cast<std::size_t>(i)] =
                aN * std::max(len, 1e-12);
            cornerKeys[static_cast<std::size_t>(i)] = {
                quantize(p0.XYZ(), invTol), quantize(p1.XYZ(), invTol),
                quantize(p2.XYZ(), invTol)};
            for (int j = 0; j < 3; ++j)
                adjacency[cornerKeys[static_cast<std::size_t>(i)]
                                    [static_cast<std::size_t>(j)]]
                    .push_back(i);
        }

        // 每角点法线：仅平均与自身面法线夹角小于折痕角（约 56°）的相邻面。
        constexpr double kCreaseDot = 0.55;
        for (int i = 1; i <= lenTriangles; ++i) {
            const gp_Vec& nOwn = faceNormalUnit[static_cast<std::size_t>(i)];
            for (int j = 0; j < 3; ++j) {
                const PosKey& key =
                    cornerKeys[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
                gp_Vec sum(0.0, 0.0, 0.0);
                const auto it = adjacency.find(key);
                if (it != adjacency.end()) {
                    for (int nb : it->second) {
                        if (faceNormalUnit[static_cast<std::size_t>(nb)].Dot(nOwn) >=
                            kCreaseDot) {
                            sum += faceNormalWeighted[static_cast<std::size_t>(nb)];
                        }
                    }
                }
                if (sum.Magnitude() <= 1e-12) sum = nOwn;
                else sum.Normalize();
                const int base = j * 3 + 1;
                m_cornerNormals->SetValue(i, base + 0, sum.X());
                m_cornerNormals->SetValue(i, base + 1, sum.Y());
                m_cornerNormals->SetValue(i, base + 2, sum.Z());
            }
        }
    }
}

bool GraphicsMeshDataSource::GetGeom(
        const int ID,
        const bool IsElement,
        NCollection_Array1<double>& Coords,
        int& NbNodes,
        MeshVS_EntityType& Type
    ) const
{
    if (m_mesh.IsNull())
        return false;

    if (IsElement) {
        if (ID >= 1 && ID <= m_elements.Extent()) {
            Type = MeshVS_ET_Face;
            NbNodes = 3;
            for (int i = 1, k = 1; i <= 3; ++i) {
                const int IdxNode = m_elemNodes->Value(ID, i);
                for (int j = 1; j <= 3; ++j, ++k)
                    Coords(k) = m_nodeCoords->Value(IdxNode, j);
            }

            return true;
        }

        return false;
    }
    else {
        if (ID >= 1 && ID <= m_nodes.Extent()) {
            Type = MeshVS_ET_Node;
            NbNodes = 1;

            Coords(1) = m_nodeCoords->Value(ID, 1);
            Coords(2) = m_nodeCoords->Value(ID, 2);
            Coords(3) = m_nodeCoords->Value(ID, 3);
            return true;
        }

        return false;
    }
}

bool GraphicsMeshDataSource::GetGeomType(const int, const bool IsElement, MeshVS_EntityType& Type) const
{
    Type = IsElement ? MeshVS_ET_Face : MeshVS_ET_Node;
    return true;
}

bool GraphicsMeshDataSource::GetNodesByElement(const int ID, NCollection_Array1<int>& theNodeIDs, int& theNbNodes) const
{
    if (m_mesh.IsNull())
        return false;

    if (ID >= 1 && ID <= m_elements.Extent() && theNodeIDs.Length() >= 3) {
        const int aLow = theNodeIDs.Lower();
        theNodeIDs(aLow)     = m_elemNodes->Value(ID, 1);
        theNodeIDs(aLow + 1) = m_elemNodes->Value(ID, 2);
        theNodeIDs(aLow + 2) = m_elemNodes->Value(ID, 3);
        theNbNodes = 3;
        return true;
    }

    return false;
}

bool GraphicsMeshDataSource::GetNormal(const int Id, const int Max, double& nx, double& ny, double& nz) const
{
    if (m_mesh.IsNull())
        return false;

    if (Id >= 1 && Id <= m_elements.Extent() && Max >= 3) {
        nx = m_elemNormals->Value(Id, 1);
        ny = m_elemNormals->Value(Id, 2);
        nz = m_elemNormals->Value(Id, 3);
        return true;
    }

    return false;
}

bool GraphicsMeshDataSource::GetNodeNormal(const int ranknode, const int ElementId,
                                           double& nx, double& ny, double& nz) const
{
    if (m_cornerNormals.IsNull() || ElementId < 1 ||
        ElementId > m_elements.Extent() || ranknode < 1 || ranknode > 3)
        return false;
    const int base = (ranknode - 1) * 3 + 1;
    nx = m_cornerNormals->Value(ElementId, base + 0);
    ny = m_cornerNormals->Value(ElementId, base + 1);
    nz = m_cornerNormals->Value(ElementId, base + 2);
    return true;
}

bool GraphicsMeshDataSource::GetNormalsByElement(
    const int Id, const bool IsNodal, const int MaxNodes,
    Handle(TColStd_HArray1OfReal)& Normals) const
{
    if (m_mesh.IsNull() || Id < 1 || Id > m_elements.Extent() || MaxNodes < 1)
        return false;
    Normals = new TColStd_HArray1OfReal(1, MaxNodes * 3);
    const double fx = m_elemNormals->Value(Id, 1);
    const double fy = m_elemNormals->Value(Id, 2);
    const double fz = m_elemNormals->Value(Id, 3);
    for (int j = 1; j <= MaxNodes; ++j) {
        double nx = fx, ny = fy, nz = fz;
        if (IsNodal && j <= 3 && !m_cornerNormals.IsNull()) {
            const int base = (j - 1) * 3 + 1;
            nx = m_cornerNormals->Value(Id, base + 0);
            ny = m_cornerNormals->Value(Id, base + 1);
            nz = m_cornerNormals->Value(Id, base + 2);
        }
        Normals->SetValue((j - 1) * 3 + 1, nx);
        Normals->SetValue((j - 1) * 3 + 2, ny);
        Normals->SetValue((j - 1) * 3 + 3, nz);
    }
    return true;
}

} // namespace Mayo
