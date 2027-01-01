#include "Gui/GraphicsViewport.h"
#include "Gui/qtopengl_utils.h"

#include "Graphics/base/occ_handle.h"
#include "Graphics/graphics_create_driver.h"
#include "Graphics/graphics_display_modes.h"
#include "Graphics/graphics_scene.h"
#include "Graphics/graphics_shape_reader.h"
#include "Graphics/graphics_shape_writer.h"
#include "Graphics/graphics_utils.h"
#include "Graphics/mesh_to_shape.h"
#include "Graphics/shape_to_mesh.h"
#include "Sim/Stock/stock_cut_split.h"
#include "Sim/Stock/stock_surface_index.h"
#include "Graphics/opengl_utils.h"

#include <AIS_DisplayMode.hxx>
#include <AIS_Line.hxx>
#include <AIS_Shape.hxx>
#include <AIS_TextLabel.hxx>
#include <AIS_Trihedron.hxx>
#include <AIS_ViewCube.hxx>
#include <Aspect_GradientFillMethod.hxx>
#include <Aspect_GridDrawMode.hxx>
#include <Aspect_GridType.hxx>
#include <Aspect_NeutralWindow.hxx>
#include <Aspect_TypeOfDisplayText.hxx>
#include <Aspect_TypeOfLine.hxx>
#include <Aspect_PolygonOffsetMode.hxx>
#include <Aspect_TypeOfTriedronPosition.hxx>
#include <Aspect_TypeOfHighlightMethod.hxx>
#include <Bnd_Box.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Geom_Circle.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Graphic3d_AspectFillArea3d.hxx>
#include <Graphic3d_Camera.hxx>
#include <Graphic3d_CLight.hxx>
#include <Graphic3d_HorizontalTextAlignment.hxx>
#include <Graphic3d_MaterialAspect.hxx>
#include <Graphic3d_NameOfMaterial.hxx>
#include <Graphic3d_RenderingParams.hxx>
#include <Graphic3d_TransformPers.hxx>
#include <Graphic3d_TransModeFlags.hxx>
#include <Graphic3d_TypeOfLightSource.hxx>
#include <Graphic3d_VerticalTextAlignment.hxx>
#include <Graphic3d_ZLayerId.hxx>
#include <Geom_Axis2Placement.hxx>
#include <gp.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <NCollection_Vec2.hxx>
#include <MeshVS_Drawer.hxx>
#include <MeshVS_DrawerAttribute.hxx>
#include <MeshVS_Mesh.hxx>
#include <MeshVS_SelectionModeFlags.hxx>
#include <OpenGl_Context.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Precision.hxx>
#include <Prs3d_DatumAspect.hxx>
#include <Prs3d_Drawer.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <Prs3d_TypeOfHighlight.hxx>
#include <Quantity_Color.hxx>
#include <Select3D_SensitiveEntity.hxx>
#include <Standard_Failure.hxx>
#include <StdSelect_BRepOwner.hxx>
#include <StdSelect_ViewerSelector3d.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <TopLoc_Location.hxx>
#include <V3d_TypeOfOrientation.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>

#include <QEasingCurve>
#include <QFileInfo>
#include <QHoverEvent>
#include <QImage>
#include <QMetaObject>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLFramebufferObject>
#include <QOpenGLFunctions>
#include <QQuickWindow>
#include <QSurfaceFormat>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <exception>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <thread>
#include <utility>
#include <unordered_map>
#include <vector>

namespace {

// Qt Quick 场景图负责 FBO 与 buffer swap，故 OCCT 驱动关闭自有 swap / system buffer
Mayo::OccHandle<Graphic3d_GraphicDriver> createQmlGraphicsDriver()
{
    auto driver = Mayo::makeOccHandle<OpenGl_GraphicDriver>(
        Mayo::GraphicsUtils::AspectDisplayConnection_create(), false /*dontInit*/
    );
    driver->ChangeOptions().buffersNoSwap = true;
    driver->ChangeOptions().buffersOpaqueAlpha = true;
    driver->ChangeOptions().useSystemBuffer = false;

    // 匹配 Qt 默认的 CompatibilityProfile GL 上下文（否则 OCCT 按 Core Profile 处理，
    // 产生 GL_INVALID_ENUM 并导致后续 FBO 包装失败）
    Mayo::QtOpenGlUtils::setCapsFromSurfaceFormat(
        driver->ChangeOptions(), QSurfaceFormat::defaultFormat());

    const static bool isGpuAccel = Mayo::OpenGlUtils::isHardwareAccelerationAvailable();
    driver->ChangeOptions().contextNoAccel = !isGpuAccel;

    return driver;
}

Quantity_Color rgbColor(int r, int g, int b)
{
    return Quantity_Color(r / 255.0, g / 255.0, b / 255.0, Quantity_TOC_RGB);
}

// 列主序 Mat4（m[row + col*4]）→ gp_Trsf（仅旋转 + 平移，无缩放）。
gp_Trsf gpTrsfFromMat4(const camx::sim::Mat4& m)
{
    gp_Trsf trsf;
    // gp_Trsf::SetValues 为 3x4 行主序: a11 a12 a13 a14, a21 a22 a23 a24,
    // a31 a32 a33 a34（平移分量在每行最后一列）。Mat4 为列主序 m[row + col*4]。
    trsf.SetValues(m.m[0], m.m[4], m.m[8], m.m[12],
                   m.m[1], m.m[5], m.m[9], m.m[13],
                   m.m[2], m.m[6], m.m[10], m.m[14]);
    return trsf;
}

bool mat4IsIdentity(const camx::sim::Mat4& m, double eps = 1e-12)
{
    for (int i = 0; i < 16; ++i) {
        const double expect = (i % 5 == 0) ? 1.0 : 0.0;
        if (std::abs(m.m[i] - expect) > eps) return false;
    }
    return true;
}

camx::sim::Aabb transformAabb(const camx::sim::Aabb& box, const camx::sim::Mat4& pose)
{
    if (box.empty()) return box;
    camx::sim::Aabb out;
    out.min = camx::sim::Vec3{1e300, 1e300, 1e300};
    out.max = camx::sim::Vec3{-1e300, -1e300, -1e300};
    for (int i = 0; i < 8; ++i) {
        const camx::sim::Vec3 p = pose.transformPoint(box.corner(i));
        out.min.x = std::min(out.min.x, p.x);
        out.min.y = std::min(out.min.y, p.y);
        out.min.z = std::min(out.min.z, p.z);
        out.max.x = std::max(out.max.x, p.x);
        out.max.y = std::max(out.max.y, p.y);
        out.max.z = std::max(out.max.z, p.z);
    }
    return out;
}

// 轴对齐包围盒的 12 三角面网格(仅用于首帧 FitAll 的临时显示对象)。
camx::sim::TriMesh makeAabbMesh(const camx::sim::Aabb& box)
{
    camx::sim::TriMesh mesh;
    if (box.empty())
        return mesh;
    for (int i = 0; i < 8; ++i) {
        const camx::sim::Vec3 c = box.corner(i);
        mesh.vertices.push_back(c);
    }
    auto quad = [&mesh](int a, int b, int c, int d) {
        mesh.triangles.push_back(
            {static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b),
             static_cast<std::uint32_t>(c)});
        mesh.triangles.push_back(
            {static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(c),
             static_cast<std::uint32_t>(d)});
    };
    quad(0, 2, 3, 1); // -Z
    quad(4, 5, 7, 6); // +Z
    quad(0, 1, 5, 4); // -Y
    quad(2, 6, 7, 3); // +Y
    quad(0, 4, 6, 2); // -X
    quad(1, 3, 7, 5); // +X
    return mesh;
}

// 把 QML 拾取模式映射为 AIS/MeshVS 的选择模式。
// AIS_Shape（实体）：AIS_Shape::SelectionMode(TopAbs_*)（0=体/整形状，4=面，2=边，1=点）。
// MeshVS_Mesh（STL 等网格）：MeshVS_SMF_Mesh/Node/Link/Face（体/点/边/面）。
// 返回 -1 表示该对象不支持该拾取模式（此时不激活任何选择模式）。
int pickSelectionMode(const Mayo::GraphicsObjectPtr& object, GraphicsViewport::PickMode pick)
{
    const auto mesh = Mayo::OccHandle<MeshVS_Mesh>::DownCast(object);
    if (!mesh.IsNull()) {
        switch (pick) {
        case GraphicsViewport::PickBody:  return int(MeshVS_SMF_Mesh);
        case GraphicsViewport::PickFace:  return int(MeshVS_SMF_Face);
        case GraphicsViewport::PickEdge:  return int(MeshVS_SMF_Link);
        case GraphicsViewport::PickPoint: return int(MeshVS_SMF_Node);
        default:                          return -1;
        }
    }

    const auto shape = Mayo::OccHandle<AIS_Shape>::DownCast(object);
    if (!shape.IsNull()) {
        switch (pick) {
        case GraphicsViewport::PickBody:  return AIS_Shape::SelectionMode(TopAbs_SHAPE);
        case GraphicsViewport::PickFace:  return AIS_Shape::SelectionMode(TopAbs_FACE);
        case GraphicsViewport::PickEdge:  return AIS_Shape::SelectionMode(TopAbs_EDGE);
        case GraphicsViewport::PickPoint: return AIS_Shape::SelectionMode(TopAbs_VERTEX);
        default:                          return -1;
        }
    }

    return -1;
}

} // namespace

// ---------------------------------------------------------------------------
// 刀具三维模型生成（刀具库「3D 窗口」预览）
// ---------------------------------------------------------------------------
// 刀具轴线沿 Z、刀尖朝下（-Z）。在 XZ 半平面（x≥0）拼出外轮廓，绕 Z 轴回转成实体。
// 尺寸为毫米，采用与 QML ToolParamsPanel 默认参数一致的示意值。
namespace {

constexpr double kPi = 3.14159265358979323846;

// 直线边（XZ 平面内，y=0）。退化输入（两点重合/非法坐标）会让 OCCT 抛 Standard_Failure；
// 渲染线程无上层捕获会直接 terminate，这里兜底返回空边，由 revolveEdges 统一判定。
TopoDS_Edge lineEdge(double x0, double z0, double x1, double z1)
{
    try {
        return BRepBuilderAPI_MakeEdge(gp_Pnt(x0, 0.0, z0), gp_Pnt(x1, 0.0, z1)).Edge();
    } catch (const Standard_Failure&) {
        return TopoDS_Edge();
    }
}

// 圆弧边（三点定弧，XZ 平面内）。三点共线/退化时 GC_MakeArcOfCircle 抛异常，同样兜底。
TopoDS_Edge arcEdge(const gp_Pnt& p1, const gp_Pnt& p2, const gp_Pnt& p3)
{
    try {
        return BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p1, p2, p3).Value()).Edge();
    } catch (const Standard_Failure&) {
        return TopoDS_Edge();
    }
}

// 把闭合轮廓边拼成 wire → 平面 face → 绕 Z 轴整周回转成实体。
// 任一环节失败（空边、wire/face/revol 构造不完成）都返回空 shape，绝不抛异常上抛渲染线程。
TopoDS_Shape revolveEdges(const std::vector<TopoDS_Edge>& edges)
{
    try {
        if (edges.empty())
            return TopoDS_Shape();

        BRepBuilderAPI_MakeWire wireMaker;
        for (const auto& e : edges) {
            if (e.IsNull())
                return TopoDS_Shape();   // 有退化/失败边 → 轮廓不完整
            wireMaker.Add(e);
        }
        if (!wireMaker.IsDone())
            return TopoDS_Shape();

        BRepBuilderAPI_MakeFace faceMaker(wireMaker.Wire());
        if (!faceMaker.IsDone())
            return TopoDS_Shape();

        BRepPrimAPI_MakeRevol revol(
            faceMaker.Face(),
            gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)),
            2.0 * kPi);
        if (!revol.IsDone())
            return TopoDS_Shape();

        return revol.Shape();
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    }
}

// 刀具预览零件：一个回转体 + 材质 + 平面底色 + 透明度。
struct ToolPart {
    TopoDS_Shape shape;
    Graphic3d_MaterialAspect material;
    Quantity_Color color;     // 平面底色（经 SetColor → InteriorColor，与材质扩散色一致，仅兜底）
    double transparency;
};

// 探头座 STEP 模型（XCAF 文档）：用 XCAFPrs_AISObject 还原 STEP 模型原始的多部件颜色，
// 不像普通刀具/刀柄那样压成单一金属色。
struct ProbeStepModel {
    Mayo::OccHandle<TDocStd_Document> document;   // XCAF 文档（保活供 XCAFPrs_AISObject 读色）
    double zmin = 0.0;   // 整个模型包围盒最低 Z（底部对齐到其下方部件顶面）
    double zmax = 0.0;   // 整个模型包围盒最高 Z（堆叠时计算顶部）
};

// 一个待渲染的探头座 STEP 部件：模型 + 其底部要平移到的高度。
struct ProbeStepPart {
    ProbeStepModel model;
    double zOffset = 0.0;
};

// 金属金色材质：暖金扩散色 + 暖色强高光 + 高光亮度，营造金属光泽。
// 关键点：必须从命名材质（NOM_GOLD，物理材质 Graphic3d_MATERIAL_PHYSIC）构造，再改各颜色分量。
// 直接用默认构造 Graphic3d_MaterialAspect m; 得到的是 ASPECT 类型材质，其 DiffuseColor 会被
// 渲染器忽略（颜色改走 InteriorColor），导致 SetDiffuseColor(金色) 完全无效、渲染成默认灰——
// 这正是之前「金不像金、银像灰」的根因。
// 注意：不能再设自发光（Emissive），自发光会把表面打平成「柠檬黄」，破坏金属质感。
Graphic3d_MaterialAspect metalGold()
{
    Graphic3d_MaterialAspect m(Graphic3d_NOM_GOLD);
    m.SetAmbientColor(Quantity_Color(0.22, 0.14, 0.02, Quantity_TOC_RGB));
    m.SetDiffuseColor(Quantity_Color(0.85, 0.62, 0.06, Quantity_TOC_RGB));
    m.SetSpecularColor(Quantity_Color(1.00, 0.85, 0.40, Quantity_TOC_RGB));
    m.SetEmissiveColor(Quantity_Color(0.00, 0.00, 0.00, Quantity_TOC_RGB));
    m.SetShininess(0.85f);
    return m;
}

// 金属银色材质：中性灰扩散色 + 纯白强高光 + 高光亮度，营造金属光泽；无自发光。
Graphic3d_MaterialAspect metalSilver()
{
    Graphic3d_MaterialAspect m(Graphic3d_NOM_SILVER);
    m.SetAmbientColor(Quantity_Color(0.18, 0.20, 0.23, Quantity_TOC_RGB));
    m.SetDiffuseColor(Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB));
    m.SetSpecularColor(Quantity_Color(1.00, 1.00, 1.00, Quantity_TOC_RGB));
    m.SetEmissiveColor(Quantity_Color(0.00, 0.00, 0.00, Quantity_TOC_RGB));
    m.SetShininess(0.90f);
    return m;
}

// 测球材质：红色塑料/陶瓷质感（探针测球，与 2D 示意图的红球一致）。
Graphic3d_MaterialAspect metalRed()
{
    Graphic3d_MaterialAspect m(Graphic3d_NOM_PLASTIC);
    m.SetAmbientColor(Quantity_Color(0.30, 0.04, 0.04, Quantity_TOC_RGB));
    m.SetDiffuseColor(Quantity_Color(0.78, 0.14, 0.14, Quantity_TOC_RGB));
    m.SetSpecularColor(Quantity_Color(0.90, 0.55, 0.55, Quantity_TOC_RGB));
    m.SetEmissiveColor(Quantity_Color(0.00, 0.00, 0.00, Quantity_TOC_RGB));
    m.SetShininess(0.55f);
    return m;
}

// 金属深灰材质：刀柄专用。深灰扩散色 + 较弱高光（避免过亮反光），整体呈深灰金属。
Graphic3d_MaterialAspect metalDarkGray()
{
    Graphic3d_MaterialAspect m(Graphic3d_NOM_STEEL);
    m.SetAmbientColor(Quantity_Color(0.08, 0.09, 0.10, Quantity_TOC_RGB));
    m.SetDiffuseColor(Quantity_Color(0.30, 0.32, 0.35, Quantity_TOC_RGB));
    m.SetSpecularColor(Quantity_Color(0.45, 0.48, 0.52, Quantity_TOC_RGB));
    m.SetEmissiveColor(Quantity_Color(0.00, 0.00, 0.00, Quantity_TOC_RGB));
    m.SetShininess(0.60f);
    return m;
}

// 从 QML 传入的参数映射（toolParams JS 对象 → QVariantMap）读取数值，缺省/非法时回退默认值。
double paramValue(const QVariantMap& params, const char* key, double def)
{
    bool ok = false;
    const double d = params.value(QString::fromLatin1(key)).toDouble(&ok);
    return ok ? d : def;
}

TopoDS_Shape makeToolShape(const QString& kind)
{
    // 默认尺寸（mm，示意值，与 ToolParamsPanel 默认参数一致）
    const double fluteR = 5.0;    // 刃部半径（D10 → R5）
    const double ballR  = 5.0;    // 球头半径
    const double LC     = 30.0;   // 刃部长度
    const double LT     = 100.0;  // 刀具总长
    const double shankR = 5.0;    // 刀杆半径（DB=0 → 与刃部同径）

    std::vector<TopoDS_Edge> edges;

    if (kind == "ball") {
        // 球头立铣刀：半球刀尖 + 圆柱刃部/刀杆
        edges = {
            lineEdge(0.0, LT, shankR, LT),
            lineEdge(shankR, LT, shankR, 0.0),
            arcEdge(gp_Pnt(shankR, 0.0, 0.0),
                    gp_Pnt(ballR * 0.70710678, 0.0, -ballR * 0.70710678),
                    gp_Pnt(0.0, 0.0, -ballR)),
            lineEdge(0.0, -ballR, 0.0, LT)
        };
    }
    else if (kind == "drill") {
        // 钻头：锥尖 + 圆柱
        const double tipH = shankR * 0.6;   // 顶角约 118°
        edges = {
            lineEdge(0.0, LT, shankR, LT),
            lineEdge(shankR, LT, shankR, 0.0),
            lineEdge(shankR, 0.0, 0.0, -tipH),
            lineEdge(0.0, -tipH, 0.0, LT)
        };
    }
    else if (kind == "taper") {
        // 锥度立铣刀：刀杆 + 锥台刃部
        const double tipR = fluteR * 0.6;
        edges = {
            lineEdge(0.0, LT, shankR, LT),
            lineEdge(shankR, LT, shankR, LC),
            lineEdge(shankR, LC, tipR, 0.0),
            lineEdge(tipR, 0.0, 0.0, 0.0),
            lineEdge(0.0, 0.0, 0.0, LT)
        };
    }
    else if (kind == "holder_param" || kind == "holder_coord") {
        // 刀柄：法兰 + 锥柄（阶梯圆柱）
        const double flangeR = 12.5;   // 法兰半径（D25）
        const double bodyR   = 7.5;    // 刀柄体半径（D15）
        const double flangeH = 6.0;    // 法兰高度
        const double bodyH   = 20.0;   // 刀柄体高度
        const double top = flangeH + bodyH;
        edges = {
            lineEdge(0.0, top, flangeR, top),
            lineEdge(flangeR, top, flangeR, bodyH),
            lineEdge(flangeR, bodyH, bodyR, bodyH),
            lineEdge(bodyR, bodyH, bodyR, 0.0),
            lineEdge(bodyR, 0.0, 0.0, 0.0),
            lineEdge(0.0, 0.0, 0.0, top)
        };
    }
    else if (kind == "probe_ball" || kind == "renishaw") {
        // 测头：探杆 + 球头
        const double stemR = 1.5;
        const double tipR  = 3.0;
        edges = {
            lineEdge(0.0, LT, stemR, LT),
            lineEdge(stemR, LT, stemR, tipR),
            lineEdge(stemR, tipR, tipR, tipR),
            arcEdge(gp_Pnt(tipR, 0.0, tipR),
                    gp_Pnt(tipR * 0.70710678, 0.0, tipR - tipR * 0.70710678),
                    gp_Pnt(0.0, 0.0, 0.0)),
            lineEdge(0.0, 0.0, 0.0, LT)
        };
    }
    else {
        // 平底立铣刀 / 其余类型：圆柱体（通用兜底，保证 3D 窗口始终有模型可显示）
        edges = {
            lineEdge(0.0, LT, shankR, LT),
            lineEdge(shankR, LT, shankR, 0.0),
            lineEdge(shankR, 0.0, 0.0, 0.0),
            lineEdge(0.0, 0.0, 0.0, LT)
        };
    }

    return revolveEdges(edges);
}

// 立铣刀（球头刀 / 平底刀 / 牛鼻刀）：切削部（金色）刀尖几何按圆角半径 R 区分 + 圆柱/锥刃部；
//   R<=0        → 平底；R>=D/2 → 球头（半球）；0<R<D/2 → 牛鼻（平底 + 底棱圆角 R）。
// 刀杆（银色）= 上段圆柱或台阶两段。
// 尺寸由参数 D（直径）/ R（圆角半径）/ LC（刃长）/ LT（总长）/ DB（刀杆直径）决定。
// 非刃部（刀杆）按 mode 区分：0/2 = 笔直单段直杆（DB），1 = 台阶两段（D1/L1 + D2/L2）。
std::vector<ToolPart> makeEndMillParts(const QVariantMap& params)
{
    const double D  = paramValue(params, "D", 10.0);
    const double R  = paramValue(params, "R", 0.0);                        // 圆角半径（牛鼻刀）
    const double LC = paramValue(params, "LC", 30.0);
    const double LT = paramValue(params, "LT", 100.0);
    const double B  = paramValue(params, "B", 0.0);                        // 锥度：刃部顶径 = D + B
    const double DB = paramValue(params, "DB", 0.0);
    const int    mode = static_cast<int>(paramValue(params, "mode", 0.0));
    const double D1 = paramValue(params, "D1", 0.0);
    const double L1 = paramValue(params, "L1", 0.0);
    const double D2 = paramValue(params, "D2", 0.0);
    const double L2 = paramValue(params, "L2", 0.0);

    const double fluteR    = std::max(D / 2.0, 0.1);                       // 刃部底半径 D/2
    const double fluteTopR = std::max((D + B) / 2.0, 0.1);                 // 刃部顶半径 (D+B)/2（B>0 时锥面）
    const double LCt = std::max(LC, 0.5);                                  // 刃长（防退化）
    const double LTt = std::max(LT, LCt + 0.5);                            // 总长（须大于刃长）

    // 刀尖类型：R<=0 平底、R>=D/2 球头、0<R<D/2 牛鼻（圆角半径夹到 [0, D/2]）。
    const double cornerR = std::min(std::max(R, 0.0), fluteR);
    const bool ballTip = (cornerR >= fluteR - 1e-9);
    const bool bullTip = (!ballTip && cornerR > 0.0);

    std::vector<ToolPart> parts;

    // 切削部（金色）：刃部（B>0 时锥面，顶径 D+B；B=0 时圆柱）+ 刀尖。
    if (ballTip) {
        // 球头：底部半球（半径 D/2）
        parts.push_back({ revolveEdges({
                lineEdge(0.0, LCt, fluteTopR, LCt),                        // 顶面（半径 (D+B)/2）
                lineEdge(fluteTopR, LCt, fluteR, 0.0),                     // 侧面（顶 (D+B)/2 → 底 D/2）
                arcEdge(gp_Pnt(fluteR, 0.0, 0.0),
                        gp_Pnt(fluteR * 0.70710678, 0.0, -fluteR * 0.70710678),
                        gp_Pnt(0.0, 0.0, -fluteR)),                        // 底部半球
                lineEdge(0.0, -fluteR, 0.0, LCt)                           // 轴线
            }), metalGold(),
            Quantity_Color(0.85, 0.62, 0.06, Quantity_TOC_RGB), 0.0 });
    } else if (bullTip) {
        // 牛鼻：平底（z=0 为最低点，底径 D-2R）+ 底棱圆角（半径 R）。
        // 圆角在平底之上、圆柱壁与底圆之间：圆心 (r-R, +R)，圆弧从壁底 (r, R) 向上
        // 过渡到平底边 (r-R, 0)，即 1/4 圆弧。侧壁只延伸到 z=+R，平底仍是整刀最低面。
        const double r  = fluteR;                                          // 底半径 D/2
        const double rr = cornerR;                                         // 圆角半径
        parts.push_back({ revolveEdges({
                lineEdge(0.0, LCt, fluteTopR, LCt),                        // 顶面
                lineEdge(fluteTopR, LCt, r, rr),                           // 侧面（下沿到圆角上端 z=+rr）
                arcEdge(gp_Pnt(r, 0.0, rr),
                        gp_Pnt(r - rr * (1.0 - 0.70710678), 0.0, rr * (1.0 - 0.70710678)),
                        gp_Pnt(r - rr, 0.0, 0.0)),                         // 底棱圆角（1/4 圆弧，向上）
                lineEdge(r - rr, 0.0, 0.0, 0.0),                           // 平底（z=0）
                lineEdge(0.0, 0.0, 0.0, LCt)                               // 轴线
            }), metalGold(),
            Quantity_Color(0.85, 0.62, 0.06, Quantity_TOC_RGB), 0.0 });
    } else {
        // 平底
        parts.push_back({ revolveEdges({
                lineEdge(0.0, LCt, fluteTopR, LCt),                        // 顶面（半径 (D+B)/2）
                lineEdge(fluteTopR, LCt, fluteR, 0.0),                     // 侧面（顶 (D+B)/2 → 底 D/2）
                lineEdge(fluteR, 0.0, 0.0, 0.0),                           // 平底
                lineEdge(0.0, 0.0, 0.0, LCt)                              // 轴线
            }), metalGold(),
            Quantity_Color(0.85, 0.62, 0.06, Quantity_TOC_RGB), 0.0 });
    }

    // 非刃部（刀杆，银色）：台阶模式 = 刃部顶 → D1 连接圆 → 主杆段(D2) 三段连续回转；
    // 其余（笔直/坐标化）= 单段直杆（DB，DB=0 时与刃部同径）。
    //
    // 台阶参数语义（自刀尖 z=0 向上量起，均为绝对高度，非段长）：
    //   D  = 刃部直径；D1 = 中间连接圆直径；D2 = 主杆段直径
    //   L1 = D1 圆离刀尖高度；L2 = 主杆段(D2)下端面离刀尖高度
    // 中间连接面（刃部顶 LC → D1 圆 L1 → 主杆段底 L2）用单条连续轮廓回转：
    // 直线边回转后是锥面（两端半径相等时是圆柱面），端面连续不断开。旧版用独立柱体
    // 堆叠会在 L1<L2 时留缝隙，且单「台阶肩」轮廓在 D1==D2 时零长边退化会崩溃。
    if (mode == 1 && D1 > 0.0 && D2 > 0.0) {
        const double r0 = fluteTopR;                           // 刃部顶半径 (D+B)/2（锥度后连接面从这里起）
        const double r1 = std::max(D1 / 2.0, 0.1);             // 中间连接圆半径 D1/2
        const double r2 = std::max(D2 / 2.0, 0.1);             // 主杆段半径 D2/2
        const double zF   = LCt;                               // 刃部顶
        const double z1   = std::max(L1, zF + 0.5);            // D1 圆高度（须高于刃部顶）
        const double z2   = std::max(L2, z1 + 0.5);            // 主杆段下端面（须高于 D1 圆）
        const double zTop = std::max(LTt, z2 + 0.5);           // 主杆段顶（须高于底）

        parts.push_back({ revolveEdges({
                lineEdge(0.0, zF, r0, zF),      // 下端面（刃部顶，与切削部顶面重合）
                lineEdge(r0, zF, r1, z1),       // 下锥面（D → D1）
                lineEdge(r1, z1, r2, z2),       // 上锥面（D1 → D2）
                lineEdge(r2, z2, r2, zTop),     // 主杆段圆柱侧面
                lineEdge(r2, zTop, 0.0, zTop),  // 主杆段顶面
                lineEdge(0.0, zTop, 0.0, zF)    // 轴线
            }), metalSilver(),
            Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB), 0.0 });
    } else {
        const double shankR = DB > 0.0 ? std::max(DB / 2.0, 0.1) : fluteTopR; // 刀杆半径（DB=0 同刃部顶径）
        parts.push_back({ revolveEdges({
                lineEdge(0.0, LCt, shankR, LCt),
                lineEdge(shankR, LCt, shankR, LTt),
                lineEdge(shankR, LTt, 0.0, LTt),
                lineEdge(0.0, LTt, 0.0, LCt)
            }), metalSilver(),
            Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB), 0.0 });
    }

    return parts;
}

// 探针（球头探针 / 雷尼绍探头）：红色测球 + 银色测杆。
// 参数语义（自测球最低点 z=0 向上量，与 ProbeParamsPanel 的台阶模式一致）：
//   D  = 测球直径（红色球，最低点 z=0、球心 z=D/2）
//   D1 = 细杆直径，L1 = 台阶（锥面）下端高度
//   D2 = 粗杆直径，L2 = 台阶（锥面）上端高度（粗杆底面）
//   LT = 总长；DB = 笔直模式杆径（mode=0）
// mode：0=笔直（单径杆）1=台阶（细杆→锥面→粗杆）2=坐标化（暂按笔直绘制）
std::vector<ToolPart> makeProbeParts(const QVariantMap& params)
{
    const double D  = paramValue(params, "D", 3.0);
    const double DB = paramValue(params, "DB", 2.0);
    const double D1 = paramValue(params, "D1", 2.0);
    const double L1 = paramValue(params, "L1", 33.5);
    const double D2 = paramValue(params, "D2", 4.0);
    const double L2 = paramValue(params, "L2", 38.0);
    const double LT = paramValue(params, "LT", 41.5);
    const int    mode = static_cast<int>(paramValue(params, "mode", 1.0));

    const double ballR = std::max(D / 2.0, 0.1);
    const double LTt   = std::max(LT, 2.0 * ballR + 1.0);

    std::vector<ToolPart> parts;

    // 测球（红色整球）：半个圆弧 + 半平面轮廓绕 Z 轴回转成球。
    {
        const double k = ballR * 0.70710678;
        parts.push_back({ revolveEdges({
                arcEdge(gp_Pnt(0.0, 0.0, 0.0),
                        gp_Pnt(k, 0.0, ballR - k),
                        gp_Pnt(ballR, 0.0, ballR)),                 // 下半球（最低点 → 赤道）
                arcEdge(gp_Pnt(ballR, 0.0, ballR),
                        gp_Pnt(k, 0.0, ballR + k),
                        gp_Pnt(0.0, 0.0, 2.0 * ballR)),             // 上半球（赤道 → 顶点）
                lineEdge(0.0, 2.0 * ballR, 0.0, 0.0)                // 轴线
            }), metalRed(),
            Quantity_Color(0.78, 0.14, 0.14, Quantity_TOC_RGB), 0.0 });
    }

    // 测杆（银色）：从测球内部（球心高度）起，避免与测球接缝穿帮。
    const double zStart = ballR;
    if (mode == 1 && D1 > 0.0 && D2 > 0.0 && L1 > zStart && L2 > L1) {
        const double r1 = std::max(D1 / 2.0, 0.1);
        const double r2 = std::max(D2 / 2.0, 0.1);
        const double zTop = std::max(LTt, L2 + 0.5);
        parts.push_back({ revolveEdges({
                lineEdge(0.0, zStart, r1, zStart),      // 下端面（藏在测球内）
                lineEdge(r1, zStart, r1, L1),           // 细杆圆柱
                lineEdge(r1, L1, r2, L2),               // 台阶锥面（细杆 → 粗杆）
                lineEdge(r2, L2, r2, zTop),             // 粗杆圆柱
                lineEdge(r2, zTop, 0.0, zTop),          // 顶面
                lineEdge(0.0, zTop, 0.0, zStart)        // 轴线
            }), metalSilver(),
            Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB), 0.0 });
    } else {
        // 笔直 / 坐标化：单径测杆
        const double r = (DB > 0.0) ? DB / 2.0 : (D1 > 0.0 ? D1 / 2.0 : 1.0);
        const double zTop = std::max(LTt, zStart + 1.0);
        parts.push_back({ revolveEdges({
                lineEdge(0.0, zStart, r, zStart),
                lineEdge(r, zStart, r, zTop),
                lineEdge(r, zTop, 0.0, zTop),
                lineEdge(0.0, zTop, 0.0, zStart)
            }), metalSilver(),
            Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB), 0.0 });
    }

    return parts;
}

// 刀柄零件（参数化段生成，深灰金属）；在 makeToolParts 之前前向声明，供刀具/刀柄统一入口调用。
std::vector<ToolPart> makeHolderParts(const QString& holderKind, const QVariantMap& params);

// 按类型 + 参数生成刀具零件；球头刀/平底刀/牛鼻刀走参数化双色路径（刀尖几何由 R 决定），
// 刀柄走参数化段路径，其余类型沿用单件银色兜底。
std::vector<ToolPart> makeToolParts(const QString& kind, const QVariantMap& params)
{
    if (kind == "ball" || kind == "flat" || kind == "bull")
        return makeEndMillParts(params);

    // 探针（球头探针 / 雷尼绍探头）：红色测球 + 银色测杆，参数驱动（D/D1/L1/D2/L2/LT/DB）。
    if (kind == "probe_ball" || kind == "renishaw")
        return makeProbeParts(params);

    // 刀柄类型统一走参数化段生成（深灰金属），与装配模式一致，避免单独预览时退回旧银色轮廓。
    if (kind == "holder_param" || kind == "holder_coord")
        return makeHolderParts(kind, params);

    const TopoDS_Shape shape = makeToolShape(kind);
    if (shape.IsNull())
        return {};
    return { { shape, metalSilver(),
               Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_RGB), 0.0 } };
}

// 单段刀柄：截锥（上圆半径 rTop、下圆半径 rBot、高 h），几何位于 z∈[0,h]。
// 上圆（z=h，半径 rTop=D/2）在下圆（z=0，半径 rBot=(D-B)/2）之上，即自下而上外扩。
// r>0 时对下圆（z=0）棱边做圆角；圆角失败（R 过大）时退回未圆角截锥。
TopoDS_Shape makeHolderSection(double rTop, double rBot, double h, double r)
{
    TopoDS_Shape solid = revolveEdges({
        lineEdge(0.0, 0.0, rBot, 0.0),   // 下端面（下圆，半径 rBot）
        lineEdge(rBot, 0.0, rTop, h),    // 侧面（下圆 → 上圆，自下而上外扩）
        lineEdge(rTop, h, 0.0, h),       // 上端面（上圆，半径 rTop）
        lineEdge(0.0, h, 0.0, 0.0)       // 轴线
    });
    if (solid.IsNull() || r <= 0.0)
        return solid;

    // 找出下圆棱边：两端点都位于 z=0（上圆在 z=h、回转缝线跨 z=0..h，均不匹配）。
    BRepFilletAPI_MakeFillet fillet(solid);
    bool added = false;
    for (TopExp_Explorer ex(solid, TopAbs_EDGE); ex.More(); ex.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(ex.Current());
        TopExp_Explorer vx(edge, TopAbs_VERTEX);
        if (!vx.More()) continue;
        const double z0 = BRep_Tool::Pnt(TopoDS::Vertex(vx.Current())).Z();
        vx.Next();
        if (!vx.More()) continue;
        const double z1 = BRep_Tool::Pnt(TopoDS::Vertex(vx.Current())).Z();
        if (std::abs(z0) < 1e-6 && std::abs(z1) < 1e-6) {
            fillet.Add(r, edge);
            added = true;
            break;
        }
    }
    if (!added)
        return solid;
    fillet.Build();
    return fillet.IsDone() ? fillet.Shape() : solid;
}

// 刀柄零件：按参数化段（sections）生成，深灰金属。每段为截锥：上圆直径 D、高 L、
// 下圆直径 D-B（下圆比上圆小 B）、下圆棱边圆角 R。段自下而上（#1 最底）依次堆叠。
std::vector<ToolPart> makeHolderParts(const QString& holderKind, const QVariantMap& params)
{
    (void)holderKind;

    QVariantList sections = params.value(QStringLiteral("sections")).toList();
    if (sections.isEmpty()) {
        // 兜底默认：与旧 makeToolShape("holder_param") 轮廓一致（下圆柱 + 上法兰）。
        QVariantMap s1; s1[QStringLiteral("D")] = 15.0; s1[QStringLiteral("L")] = 6.0;
                        s1[QStringLiteral("B")] = 0.0;  s1[QStringLiteral("R")] = 0.0;
        QVariantMap s2; s2[QStringLiteral("D")] = 25.0; s2[QStringLiteral("L")] = 20.0;
                        s2[QStringLiteral("B")] = 3.0;  s2[QStringLiteral("R")] = 2.0;
        sections << s1 << s2;
    }

    const Quantity_Color darkGray(0.30, 0.32, 0.35, Quantity_TOC_RGB);
    std::vector<ToolPart> parts;
    double zBase = 0.0;
    for (const QVariant& sv : sections) {
        const QVariantMap m = sv.toMap();
        const double D = paramValue(m, "D", 15.0);
        const double L = paramValue(m, "L", 10.0);
        const double B = paramValue(m, "B", 0.0);
        const double R = paramValue(m, "R", 0.0);
        const double rTop = std::max(D / 2.0, 0.05);
        const double rBot = std::max((D - B) / 2.0, 0.05);
        const double h    = std::max(L, 0.1);

        TopoDS_Shape solid = makeHolderSection(rTop, rBot, h, std::max(R, 0.0));
        if (solid.IsNull())
            continue;

        gp_Trsf trsf; trsf.SetTranslation(gp_Vec(0.0, 0.0, zBase));
        solid = solid.Moved(TopLoc_Location(trsf));

        parts.push_back({ solid, metalDarkGray(), darkGray, 0.0 });
        zBase += h;
    }
    return parts;
}

// 一组零件的最高 Z 坐标（用于把刀柄平移到刀具正上方）。
double partsMaxZ(const std::vector<ToolPart>& parts)
{
    double mz = -1e300;
    for (const auto& p : parts) {
        Bnd_Box box;
        BRepBndLib::Add(p.shape, box);
        if (box.IsVoid())
            continue;
        double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        mz = std::max(mz, zmax);
    }
    return mz > -1e299 ? mz : 0.0;
}

// 一组零件的最低 Z 坐标（刀具沿 +Z 向上、以刀尖为原点建模时即刀尖位置）。
// 球头刀的球心在 z=0、刀尖在 z=-R，故其 minZ 为负；平底刀为 0。把零件整体上移 -minZ
// 即可让刀尖落在 z=0，再按刀位点平移就能让刀尖（而非刀心/刀体）对齐到刀位点。
double partsMinZ(const std::vector<ToolPart>& parts)
{
    double mz = 1e300;
    for (const auto& p : parts) {
        Bnd_Box box;
        BRepBndLib::Add(p.shape, box);
        if (box.IsVoid())
            continue;
        double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
        box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
        mz = std::min(mz, zmin);
    }
    return mz < 1e299 ? mz : 0.0;
}

} // namespace

// 把「局部 +Z 刀轴」旋转到世界刀轴 (i,j,k) 的旋转变换（绕原点）。刀具零件沿 +Z 向上建模；
// 三轴刀路 (i,j,k)=(0,0,1) 时返回恒等变换（零向量/NaN 兜底为绕 X 轴 180°，避免退化）。
gp_Trsf makeToolAxisRotation(double i, double j, double k)
{
    gp_Trsf rot;
    const gp_Vec axis(i, j, k);
    if (axis.SquareMagnitude() < 1e-18) {
        rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), kPi);
        return rot;
    }
    const gp_Dir to(axis);
    const gp_Dir z(0.0, 0.0, 1.0);
    if (to.IsParallel(z, 1e-9)) {
        // 与 +Z 平行：同向无需旋转；反向（刀轴朝 -Z）绕 X 轴转 180°。
        if (to.Dot(z) < 0.0)
            rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), kPi);
        return rot;
    }
    const gp_Dir rotAxis = z.Crossed(to);
    rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), rotAxis), z.Angle(to));
    return rot;
}

// 刀具放置变换：先沿 -Z 平移 tipOffsetZ（把刀尖对齐到原点），再绕原点把 +Z 刀轴转到 (i,j,k)，
// 最后平移到世界刀位点 (x,y,z)。OCCT 复合变换 T = toWorld * rot * toOrigin，应用顺序为
// toOrigin → rot → toWorld（刀尖仍落在 (x,y,z)，仅朝向随刀轴变化）。
gp_Trsf makeAptToolTrsf(double x, double y, double z, double i, double j, double k,
                        double tipOffsetZ)
{
    gp_Trsf toOrigin;
    toOrigin.SetTranslation(gp_Vec(0.0, 0.0, -tipOffsetZ));
    const gp_Trsf rot = makeToolAxisRotation(i, j, k);
    gp_Trsf toWorld;
    toWorld.SetTranslation(gp_Vec(x, y, z));
    return toWorld * rot * toOrigin;
}

// ---------------------------------------------------------------------------
// Renderer
// ---------------------------------------------------------------------------

class GraphicsViewportRenderer : public QQuickFramebufferObject::Renderer {
public:
    // —— 分页工件（阶段 4）——
    struct SimPageEntry {
        std::shared_ptr<const camx::sim::TriMesh> mesh; // CPU 网格（始终保留）
        camx::sim::Aabb bounds;
        Mayo::GraphicsObjectPtr stock; // 毛坯面显示对象（GPU 驻留）
        Mayo::GraphicsObjectPtr cut;   // 切削面显示对象（GPU 驻留）
        std::uint64_t lastSeenFrame = 0;
    };
    struct MachinePartEntry {
        int id = 0;
        Mayo::GraphicsObjectPtr object;
        bool visible = true;
    };
    static constexpr std::size_t kMaxResidentSimPages = 512; // 页对象数上限

    QOpenGLFramebufferObject* createFramebufferObject(const QSize& size) override
    {
        QOpenGLFramebufferObjectFormat fmt;
        fmt.setAttachment(QOpenGLFramebufferObject::CombinedDepthStencil);
        m_size = size;
        m_fbo = new QOpenGLFramebufferObject(size, fmt);
        return m_fbo;
    }

    ~GraphicsViewportRenderer() override
    {
        // 回收后台读取线程，避免其在本对象析构后继续访问成员
        if (m_importThread.joinable())
            m_importThread.join();
    }

    void synchronize(QQuickFramebufferObject* item) override
    {
        auto* viewport = static_cast<GraphicsViewport*>(item);
        m_viewport = viewport;
        m_input = *viewport->m_input;
        // Qt 鼠标事件是逻辑像素，而 OCCT 视口/FBO 用设备像素（高 DPI 下相差 devicePixelRatio 倍），
        // 这里读取当前 DPR 供 render() 中的坐标换算使用。
        if (viewport->window())
            m_input.devicePixelRatio = viewport->window()->devicePixelRatio();
        viewport->m_input->wheelDelta = 0;   // 消费累计的滚轮增量
        viewport->m_input->importPaths.clear();   // 消费待导入请求
        viewport->m_input->exportPath.clear();   // 消费待导出请求
        viewport->m_input->toolShapeKind.clear();   // 消费待显示刀具模型请求
        viewport->m_input->toolParams.clear();      // 消费待显示刀具模型的参数
        viewport->m_input->holderShapeKind.clear(); // 消费待显示刀柄请求
        viewport->m_input->holderParams.clear();    // 消费待显示刀柄参数
        viewport->m_input->pendingDisplayMode = -1;   // 消费待切换显示模式请求
        viewport->m_input->pendingPickMode = -1;      // 消费待切换拾取模式请求
        viewport->m_input->pendingGridVisible = -1;   // 消费待切换网格显示请求
        viewport->m_input->pendingOriginVisible = -1; // 消费待切换坐标系显示请求
        viewport->m_input->pendingModelShowIds.clear(); // 消费待显示模型请求
        viewport->m_input->pendingModelHideIds.clear(); // 消费待隐藏模型请求
        viewport->m_input->pendingSelectModelId = 0;    // 消费待选中模型请求
        viewport->m_input->toolpathLines.clear();       // 消费待显示刀路请求
        viewport->m_input->pendingClearToolpath = false; // 消费清除刀路请求
        viewport->m_input->aptSegments.clear();          // 消费待显示 APT 刀路请求
        viewport->m_input->applyAptToolpath = false;     // 消费「替换 APT 刀路」请求
        viewport->m_input->pendingClearAptToolpath = false; // 消费清除 APT 刀路请求
        viewport->m_input->hasAptTool = false;           // 消费「叠加 APT 刀具」请求（只建一次，勿每帧重建）
        viewport->m_input->moveAptTool = false;          // 消费「移动 APT 刀具」请求
        viewport->m_input->pendingAptToolVisible = -1;   // 消费「切换 APT 刀具显隐」请求
        viewport->m_input->revealAptToolpath = false;    // 消费「仿真渐进显示 APT 刀路」请求
        viewport->m_input->aptRevealPartial.clear();
        viewport->m_input->pendingClearModels = false;   // 消费清除全部模型请求
        viewport->m_input->pendingStockPick = false;     // 消费进入毛坯拾取模式请求
        viewport->m_input->pendingStockPickCancel = false; // 消费取消毛坯拾取模式请求
        viewport->m_input->pendingStockClear = false;    // 消费清除毛坯包围体请求
        viewport->m_input->hasStockShape = false;        // 消费显示/更新毛坯包围体请求
        viewport->m_input->stockParams.clear();          // 消费毛坯包围体参数
        viewport->m_input->pendingCommitStock = false;   // 消费固化毛坯请求
        viewport->m_input->pendingSelectStock = -1;      // 消费高亮/取消高亮毛坯请求
        viewport->m_input->pendingFacePick = false;      // 消费进入平面拾取模式请求
        viewport->m_input->pendingFacePickCancel = false; // 消费取消平面拾取模式请求
        viewport->m_input->hasMcs = false;               // 消费创建加工坐标系请求
        viewport->m_input->mcsParams.clear();            // 消费加工坐标系参数
        viewport->m_input->pendingSimSmooth = -1;     // 消费待切换毛坯着色模式请求
        viewport->m_input->pendingSimStockHighlight = -1; // 消费毛坯悬停高亮请求
        // 仿真帧已拷贝进 m_input，清空源侧待处理字段（渲染线程在本帧消费）
        viewport->m_input->pendingSimWorkpiece.reset();
        viewport->m_input->pendingSimStockReference.reset();
        viewport->m_input->pendingSimPageSet.reset();
        viewport->m_input->pendingSimPageUpserts.clear();
        viewport->m_input->pendingSimPageRemovals.clear();
        viewport->m_input->pendingSimPageFit = false;
        viewport->m_input->pendingSimToolMesh.reset();
        viewport->m_input->fixture.reset();
        viewport->m_input->contacts.clear();
        viewport->m_input->resetContacts=false;
        viewport->m_input->pendingSimToolPose.reset();
        viewport->m_input->pendingSimSweptVolume.reset();
        viewport->m_input->pendingSimSweptClear = false;
        viewport->m_input->pendingSimFit = false;
        viewport->m_input->pendingSimClear = false;
        viewport->m_input->pendingSimStockPose.reset();
        viewport->m_input->pendingSimStockVisible = -1;
        // 机床部件/刀具待处理字段同样已拷贝进 m_input，清空源侧
        viewport->m_input->pendingMachineParts.reset();
        viewport->m_input->pendingMachineTransforms.reset();
        viewport->m_input->pendingMachineVisibility.reset();
        viewport->m_input->pendingMachineToolMesh.reset();
        viewport->m_input->pendingMachineToolPose.reset();
        viewport->m_input->pendingMachineToolVisible = -1;
        viewport->m_input->pendingMachineStockMesh.reset();
        viewport->m_input->pendingMachineStockPose.reset();
        viewport->m_input->pendingMachineStockVisible = -1;
        viewport->m_input->pendingMachineWorkpieceMesh.reset();
        viewport->m_input->pendingMachineWorkpiecePose.reset();
        viewport->m_input->pendingMachineWorkpieceVisible = -1;
        viewport->m_input->pendingMachineClear = false;
        viewport->m_input->pendingMachineFit = false;
    }

    void render() override
    {
        if (m_initFailed)
            return;

        if (!m_scene)
            this->initOcct();

        if (m_view.IsNull())
            return;

        // 处理「导入模型」请求：把文件路径加入后台导入队列（一次一个，完成后自动续下一个），
        // 这样状态栏进度条（由场景图渲染线程绘制）才能在读取期间持续刷新。
        if (!m_input.importPaths.isEmpty()) {
            for (const QString& path : m_input.importPaths)
                m_importQueue.push_back(path);
            m_input.importPaths.clear();
        }

        // 空闲时启动下一个排队导入（同一时刻只允许一个后台读取）
        if (!m_importBusy && !m_importQueue.empty()) {
            this->startImport(m_importQueue.front());
            m_importQueue.pop_front();
        }

        // 若后台读取已完成，在渲染线程应用解析结果（把模型添加到场景 / 写回状态栏与模型树）
        this->applyImportResultIfReady();

        // 若结果刚应用完且仍有排队文件，安排一次重绘以启动下一个导入。
        // 走 QueuedConnection 把 update() 投递到 GUI 线程事件循环，绝不在渲染线程直接调用 update()。
        if (!m_importBusy && !m_importQueue.empty() && m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport]() { vp->update(); }, Qt::QueuedConnection);

        // 处理「导出模型」请求：在渲染线程把当前几何写入指定文件
        if (!m_input.exportPath.isEmpty()) {
            this->exportFile(m_input.exportPath);
            m_input.exportPath.clear();
        }

        // 处理「切换显示模式」请求（QML 下拉框写入，渲染线程应用后回写生效模式）
        if (m_input.pendingDisplayMode >= 0) {
            this->applyDisplayModeInternal(m_input.pendingDisplayMode);
            m_input.pendingDisplayMode = -1;
        }

        // 处理「切换拾取模式」请求（QML 下拉框写入，渲染线程应用后回写生效模式）
        if (m_input.pendingPickMode >= 0) {
            this->applyPickModeInternal(m_input.pendingPickMode);
            m_input.pendingPickMode = -1;
        }

        // 处理「显示」开关（网格 / 坐标系）请求（QML 写入，渲染线程应用后回写生效状态）
        if (m_input.pendingGridVisible >= 0) {
            this->applyGridVisibility(m_input.pendingGridVisible != 0);
            m_input.pendingGridVisible = -1;
        }
        if (m_input.pendingOriginVisible >= 0) {
            this->applyOriginVisibility(m_input.pendingOriginVisible != 0);
            m_input.pendingOriginVisible = -1;
        }

        // 处理「模型树」请求：显示/隐藏模型、选中模型（QML 写入，渲染线程应用后回写状态）
        for (int id : m_input.pendingModelShowIds)
            this->setModelVisibleInternal(id, true);
        for (int id : m_input.pendingModelHideIds)
            this->setModelVisibleInternal(id, false);
        if (m_input.pendingSelectModelId > 0)
            this->selectModelInternal(m_input.pendingSelectModelId);
        m_input.pendingModelShowIds.clear();
        m_input.pendingModelHideIds.clear();
        m_input.pendingSelectModelId = 0;

        // 打开项目时先清空旧工程的模型与刀路（GUI 端「模型」树同步清空）。
        if (m_input.pendingClearModels) {
            this->clearAllModelsInternal();
            m_input.pendingClearModels = false;
        }

        // 毛坯设置：进入/取消一次性拾取模式、清除包围体、显示/更新包围体。
        if (m_input.pendingStockPick) {
            this->armStockPickInternal();
            m_input.pendingStockPick = false;
        }
        if (m_input.pendingStockPickCancel) {
            this->disarmStockPickInternal();
            m_input.pendingStockPickCancel = false;
        }
        if (m_input.pendingStockClear) {
            this->clearStockInternal();
            m_input.pendingStockClear = false;
        }
        if (m_input.hasStockShape) {
            try {
                this->setStockShapeInternal(m_input.stockParams, m_input.stockShowDims);
            } catch (const Standard_Failure&) {
                // 参数组合产生退化几何（如尺寸 <= 0）时兜底吞掉，保持视口存活。
            }
            m_input.hasStockShape = false;
            m_input.stockParams.clear();
            m_input.stockShowDims = true;
        }
        if (m_input.pendingCommitStock) {
            this->commitStockInternal();
            m_input.pendingCommitStock = false;
        }
        if (m_input.pendingSelectStock >= 0) {
            this->selectStockInternal(m_input.pendingSelectStock);
            m_input.pendingSelectStock = -1;
        }

        // 加工坐标系：进入/取消一次性平面拾取模式、创建三轴显示。
        if (m_input.pendingFacePick) {
            this->armMcsPickInternal();
            m_input.pendingFacePick = false;
        }
        if (m_input.pendingFacePickCancel) {
            this->disarmMcsPickInternal();
            m_input.pendingFacePickCancel = false;
        }
        if (m_input.hasMcs) {
            this->addMcsInternal(m_input.mcsParams);
            m_input.hasMcs = false;
            m_input.mcsParams.clear();
        }

        // 处理「显示刀路」请求（CamController 生成后经 QML 写入）。
        if (m_input.pendingClearToolpath) {
            this->clearToolpathInternal();
            m_input.pendingClearToolpath = false;
        } else if (!m_input.toolpathLines.isEmpty()) {
            this->applyToolpathInternal(m_input.toolpathLines);
            m_input.toolpathLines.clear();
        }

        // 处理「清除 APT 刀路 + 刀具」请求（公开 clearAptToolpath / 打开项目）。
        if (m_input.pendingClearAptToolpath) {
            this->clearAptToolpathInternal();
            this->clearAptToolInternal();
            m_input.pendingClearAptToolpath = false;
        }

        // 处理「替换 APT 刀路」请求（导入 / 仿真渐进显示）：只换刀路对象，不动刀具。
        if (m_input.applyAptToolpath) {
            this->applyAptToolpathInternal(m_input.aptSegments);
            m_input.applyAptToolpath = false;
            m_input.aptSegments.clear();
        }

        // 处理「在 APT 刀路上叠加刀具」请求（CamController 解析 APT 后写入）：生成刀具回转体并
        // 累加到场景（不清除模型/刀路）。
        if (m_input.hasAptTool) {
            this->applyAptToolInternal(m_input.aptToolKind, m_input.aptToolParams,
                                       m_input.aptToolX, m_input.aptToolY, m_input.aptToolZ,
                                       m_input.aptToolI, m_input.aptToolJ, m_input.aptToolK);
            m_input.hasAptTool = false;
            m_input.aptToolKind.clear();
            m_input.aptToolParams.clear();
        }

        // 处理「移动 APT 刀具」请求（仿真每帧）：只更新刀具位置/朝向变换，不重建几何。
        if (m_input.moveAptTool) {
            this->moveAptToolInternal(m_input.moveAptToolX, m_input.moveAptToolY,
                                      m_input.moveAptToolZ,
                                      m_input.moveAptToolI, m_input.moveAptToolJ,
                                      m_input.moveAptToolK);
            m_input.moveAptTool = false;
        }

        // 处理「切换 APT 刀具显隐」请求（仿真按源行驱动：调刀显示 / 退刀隐藏）：只切可见性。
        if (m_input.pendingAptToolVisible >= 0) {
            this->setAptToolVisibleInternal(m_input.pendingAptToolVisible != 0);
            m_input.pendingAptToolVisible = -1;
        }

        // 处理「仿真渐进显示 APT 刀路」请求：逐段切可见性 + 重建当前部分段，不整条重建。
        if (m_input.revealAptToolpath) {
            this->revealAptToolpathInternal(m_input.aptRevealFullCount, m_input.aptRevealPartial);
            m_input.revealAptToolpath = false;
            m_input.aptRevealPartial.clear();
        }

        // 仿真工件显示（独立于导入模型）：清除 → 替换网格 → 首帧 FitAll。
        if (m_input.pendingSimClear) {
            this->clearSimulation();
            m_input.pendingSimClear = false;
        }
        // 毛坯分块悬停高亮开关（普通仿真开 / 机床仿真关）。
        if (m_input.pendingSimStockHighlight >= 0) {
            this->setSimulationStockPickable(m_input.pendingSimStockHighlight != 0);
            m_input.pendingSimStockHighlight = -1;
        }
        // 毛坯着色模式切换:用上一帧网格重新创建显示对象(不改变仿真状态)。
        if (m_input.pendingSimSmooth >= 0) {
            const bool smooth = m_input.pendingSimSmooth != 0;
            m_input.pendingSimSmooth = -1;
            if (smooth != m_simSmoothShading) {
                m_simSmoothShading = smooth;
                if (m_lastSimWorkpiece)
                    this->rebuildWorkpieceShapes(*m_lastSimWorkpiece);
                this->rebuildResidentSimulationPageObjects();
            }
        }
        // 毛坯悬停高亮开关切换:重设已存在毛坯对象的选择模式(不重建几何)。
        if (m_input.pendingSimStockHighlightable >= 0) {
            const bool on = m_input.pendingSimStockHighlightable != 0;
            m_input.pendingSimStockHighlightable = -1;
            if (on != m_simStockHighlightable) {
                m_simStockHighlightable = on;
                this->applySimulationStockHighlightable();
            }
        }
        if (m_input.pendingSimToolVisible >= 0) {
            this->applySimulationToolVisibility(m_input.pendingSimToolVisible != 0);
            m_input.pendingSimToolVisible = -1;
        }
        const bool pagesChanged=bool(m_input.pendingSimPageSet) || !m_input.pendingSimPageUpserts.empty()
                                || !m_input.pendingSimPageRemovals.empty();
        if (m_input.pendingSimToolMesh) {
            this->setSimulationTool(*m_input.pendingSimToolMesh);
            m_input.pendingSimToolMesh.reset();
        }
        if (m_input.pendingSimToolPose) {
            this->setSimulationToolPose(*m_input.pendingSimToolPose);
            m_input.pendingSimToolPose.reset();
        }
        // 处理「显示刀具/装配模型」请求（刀具库 3D 窗口写入）：生成对应回转体并替换当前显示几何。
        if (!m_input.toolShapeKind.isEmpty() || !m_input.holderShapeKind.isEmpty()) {
            try {
                this->displayToolShapeInternal(m_input.toolShapeKind, m_input.toolParams,
                                               m_input.holderShapeKind, m_input.holderParams);
            } catch (const Standard_Failure&) {
                // 参数组合产生退化几何时 OCCT 会抛 Standard_Failure（如 StdFail_NotDone）。
                // 渲染线程（QSGRenderThread）无上层捕获，异常直达 std::terminate/abort。
                // 这里兜底吞掉，保持视口存活，等待下一次参数修改重建。
            }
            m_input.toolShapeKind.clear();
            m_input.toolParams.clear();
            m_input.holderShapeKind.clear();
            m_input.holderParams.clear();
        }
        if (m_input.pendingSimSweptClear) {
            this->clearSimulationSweptVolume();
            m_input.pendingSimSweptClear = false;
        }
        if (m_input.pendingSimSweptVolume) {
            this->setSimulationSweptVolume(*m_input.pendingSimSweptVolume);
            m_input.pendingSimSweptVolume.reset();
        }
        if (m_input.pendingSimStockPose) {
            this->setSimulationPagesPose(*m_input.pendingSimStockPose);
            m_input.pendingSimStockPose.reset();
        }
        if (m_input.pendingSimStockVisible >= 0) {
            this->applySimulationStockVisibility(m_input.pendingSimStockVisible != 0);
            m_input.pendingSimStockVisible = -1;
        }
        if (m_input.pendingSimStockReference) {
            this->setSimulationStockReference(*m_input.pendingSimStockReference);
            m_input.pendingSimStockReference.reset();
        }
        // 分页工件:先应用整体替换,再应用其后的增量(simulationSetPages 会清掉更早
        // 的增量,所以同一帧内「集合之后到达的增量」一定更新,不能被丢弃)。
        if (m_input.pendingSimPageSet) {
            this->applySimulationPageSet(*m_input.pendingSimPageSet,
                                         m_input.pendingSimStockBounds,
                                         m_input.pendingSimPageFit);
            m_input.pendingSimPageSet.reset();
            m_input.pendingSimPageFit = false;
        }
        if (!m_input.pendingSimPageUpserts.empty() ||
            !m_input.pendingSimPageRemovals.empty()) {
            this->applySimulationPageDelta(m_input.pendingSimPageUpserts,
                                           m_input.pendingSimPageRemovals);
            m_input.pendingSimPageUpserts.clear();
            m_input.pendingSimPageRemovals.clear();
        }
        if (m_input.fixture) {
            m_fixtureMesh = std::move(m_input.fixture);
            replaceOverlay(m_fixtureObject, *m_fixtureMesh, true);
        }
        if (m_input.resetContacts || !m_input.contacts.empty() ||
            (!m_contacts.empty() && pagesChanged))
            updateContacts(pagesChanged);
        if (m_input.pendingSimWorkpiece) {
            m_lastSimWorkpiece = m_input.pendingSimWorkpiece; // 供着色模式切换时重建
            this->setSimulationWorkpiece(*m_input.pendingSimWorkpiece,
                                         m_input.pendingSimFit);
            if (m_input.pendingSimFit) {
                m_view->FitAll(0.1, false);
                m_view->ZFitAll();
                m_input.pendingSimFit = false;
            }
            m_input.pendingSimWorkpiece.reset();
        }

        // 机床部件/刀具显示（独立于仿真工件，仅由 pendingMachineClear 清除）
        if (m_input.pendingMachineClear) {
            this->clearMachine();
            m_input.pendingMachineClear = false;
        }
        if (m_input.pendingMachineParts) {
            this->applyMachineParts(*m_input.pendingMachineParts);
            m_input.pendingMachineParts.reset();
        }
        if (m_input.pendingMachineTransforms) {
            this->applyMachinePartTransforms(*m_input.pendingMachineTransforms);
            m_input.pendingMachineTransforms.reset();
        }
        if (m_input.pendingMachineVisibility) {
            this->applyMachineVisibility(*m_input.pendingMachineVisibility);
            m_input.pendingMachineVisibility.reset();
        }
        if (m_input.pendingMachineToolMesh) {
            this->setMachineTool(*m_input.pendingMachineToolMesh);
            m_input.pendingMachineToolMesh.reset();
        }
        if (m_input.pendingMachineToolPose) {
            this->setMachineToolPose(*m_input.pendingMachineToolPose);
            m_input.pendingMachineToolPose.reset();
        }
        if (m_input.pendingMachineToolVisible >= 0) {
            this->applyMachineToolVisibility(m_input.pendingMachineToolVisible != 0);
            m_input.pendingMachineToolVisible = -1;
        }
        if (m_input.pendingMachineStockMesh) {
            this->setMachineStock(*m_input.pendingMachineStockMesh);
            m_input.pendingMachineStockMesh.reset();
        }
        if (m_input.pendingMachineStockPose) {
            this->setMachineStockPose(*m_input.pendingMachineStockPose);
            m_input.pendingMachineStockPose.reset();
        }
        if (m_input.pendingMachineStockVisible >= 0) {
            this->applyMachineStockVisibility(m_input.pendingMachineStockVisible != 0);
            m_input.pendingMachineStockVisible = -1;
        }
        if (m_input.pendingMachineWorkpieceMesh) {
            this->setMachineWorkpiece(*m_input.pendingMachineWorkpieceMesh);
            m_input.pendingMachineWorkpieceMesh.reset();
        }
        if (m_input.pendingMachineWorkpiecePose) {
            this->setMachineWorkpiecePose(*m_input.pendingMachineWorkpiecePose);
            m_input.pendingMachineWorkpiecePose.reset();
        }
        if (m_input.pendingMachineWorkpieceVisible >= 0) {
            this->applyMachineWorkpieceVisibility(
                m_input.pendingMachineWorkpieceVisible != 0);
            m_input.pendingMachineWorkpieceVisible = -1;
        }
        const bool fitAfterResize = m_input.pendingMachineFit;
        m_input.pendingMachineFit = false;

        this->applyNavigation();

        // 每帧按页更新可见性:创建新进入视锥的页对象,换出超出 GPU 预算的不可见页。
        this->updateSimulationPageResidency();

        // Qt 6 的 QQuickFramebufferObject 不会在 render() 前自动绑定 FBO（GL_FRAMEBUFFER_BINDING==0），
        // OCCT 的 initializeGlFramebufferObject 依赖当前已绑定的 FBO，因此这里显式绑定。
        if (m_fbo)
            m_fbo->bind();

        Mayo::QtOpenGlUtils::initializeGlFramebufferObject(m_view);
        // 视图尺寸可能在本次 render 中随 FBO 大小刚更新；FitAll 放在尺寸同步之后，
        // 保证切换视图/分屏后机床与毛坯按新视口比例居中适配。
        if (fitAfterResize) {
            m_view->FitAll(0.1, false);
            m_view->ZFitAll();
            m_view->Invalidate();
        }
        Mayo::QtOpenGlUtils::resetGlStateBeforeOcct(m_view);

        // 视图切换相机动画（Mayo 式：Graphic3d_CameraLerp + OutExpo 缓动），
        // 每帧推进一步并触发连续重绘，保证过渡丝滑。
        if (m_animating)
            this->advanceCameraAnimation();
        m_view->Redraw();

        // 发布相机快照(view-projection + 视口像素尺寸),供 LOD / 视锥裁剪使用。
        this->publishCameraSnapshotToViewport();

        // TEMP 诊断：导入模型后截取一帧，用于定位「着色带边」边线虚线问题。
        // camx_fbo_dump.png = OCCT 实际渲染进 FBO 的画面（即 Qt Quick 采样显示的纹理）；
        // camx_occt_dump.png = 同一 GL 上下文下 OCCT 自己的离屏渲染，用于对比二者是否一致。
        if (m_debugDumpFrame) {
            m_debugDumpFrame = false;
            if (m_fbo) {
                const QImage img = m_fbo->toImage();
                img.save(QStringLiteral("C:/Users/BYTELPH/Desktop/CAMX/build/camx_fbo_dump.png"));
            }
            m_debugDumpOcct = true;
        }
        Mayo::QtOpenGlUtils::resetGlStateAfterOcct(m_view);

        if (m_fbo)
            m_fbo->release();

        m_renderedOnce = true;
    }

private:
    // 当前相机 view-projection / 视口尺寸。渲染线程内用于逐页可见性判断,
    // 同时发布给 GUI 侧(供后续按帧剔除使用)。
    camx::sim::ViewCameraSnapshot buildCameraSnapshot() const
    {
        camx::sim::ViewCameraSnapshot snap;
        if (m_view.IsNull())
            return snap;
        const Handle(Graphic3d_Camera)& camera = m_view->Camera();
        if (camera.IsNull())
            return snap;
        const Graphic3d_Mat4d& viewMatrix = camera->OrientationMatrix();
        const Graphic3d_Mat4d& projMatrix = camera->ProjectionMatrix();
        const Graphic3d_Mat4d vp = projMatrix * viewMatrix;

        snap.valid = true;
        const gp_Pnt eye = camera->Eye();
        snap.eye[0] = eye.X();
        snap.eye[1] = eye.Y();
        snap.eye[2] = eye.Z();
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) snap.vp[r][c] = vp.GetValue(r, c);
        snap.width = m_size.width();
        snap.height = m_size.height();
        return snap;
    }

    void publishCameraSnapshotToViewport()
    {
        if (m_viewport == nullptr || m_view.IsNull())
            return;
        const camx::sim::ViewCameraSnapshot snap = this->buildCameraSnapshot();
        if (snap.valid)
            m_viewport->publishCameraSnapshot(snap);
    }

    void initOcct()
    {
        Mayo::setFunctionCreateGraphicsDriver(&createQmlGraphicsDriver);

        m_scene = std::make_unique<Mayo::GraphicsScene>();
        m_view = m_scene->createV3dView();

        // 用当前（场景图）GL 上下文包装 OCCT 视口
        if (!Mayo::OpenGlUtils::initializeGlWindow(
                m_view,
                static_cast<Aspect_Drawable>(0),
                NCollection_Vec2<int>(m_size.width(), m_size.height()),
                1.0))
        {
            m_initFailed = true;
            return;
        }

        // 3D 视口背景：主视口淡灰色（#f3f3f3），刀具库预览视口纯白。
        // OCCT 把背景色当作线性值、显示时再做 sRGB 编码（会变亮），故灰色按 sRGB→线性反算：
        // sRGB #f3 (243/255=0.9529) → 线性 0.8963。白色线性值即 1.0，无需反算。
        const Quantity_Color bgColor = m_input.previewMode
            ? Quantity_Color(1.0f, 1.0f, 1.0f, Quantity_TOC_RGB)
            : Quantity_Color(0.8963f, 0.8963f, 0.8963f, Quantity_TOC_RGB);
        m_view->SetBackgroundColor(bgColor);
        // OCCT 给每个视图默认一个暗色渐变背景；只调 SetBackgroundColor 改的是「均匀色」，
        // 渐变仍在生效，导致背景实际仍是暗色。这里显式把渐变关掉，让均匀背景色真正显示。
        m_view->SetBgGradientColors(bgColor, bgColor, Aspect_GradientFillMethod_None);

        // 渲染质量：自适应抗锯齿（FXAA），让模型边缘/高光更平滑。
        // 用 FXAA 而非 MSAA（NbMsaaSamples），因视口 FBO 由 Qt Quick 以默认格式（单采样）创建，MSAA 不生效。
        Graphic3d_RenderingParams& renderParams = m_view->ChangeRenderingParams();
        renderParams.IsAntialiasingEnabled = Standard_True;

        // 右上角视图立方体 + 原点坐标轴（参考 Mayo）。预览模式（刀具库 3D 窗口）只显示刀具，
        // 不添加视图立方体与原点坐标轴，避免干扰。
        if (!m_input.previewMode) {
            this->addViewCube();
            this->addOriginTrihedron();
        }

        // 拾取高亮样式（悬停 / 选中均为青色）
        this->configureHighlightStyles();

        m_view->MustBeResized();
        m_view->Invalidate();
    }

    // 配置拾取高亮样式（参考 Mayo：用 COLOR 着色高亮，而非 OCCT 默认的 BOUNDBOX 包络框）。
    // 按拾取对象类型区分：
    //   · 体（整对象，走 Selected/Dynamic）：着色面（青色）+ 原色边（黑，与对象自身边色一致）；
    //   · 面（子形状，走 LocalSelected/LocalDynamic）：显示「面」，青色 —— 着色方式填充面片。
    // OCCT 默认的 LocalDynamic 样式在 Topmost 层且深度独立（无视遮挡画到最前面，把悬停面片
    // 顶到最前遮挡后面的几何）；这里统一改成 UNKNOWN（与对象同层、正常深度），取消「放在最前面」。
    void configureHighlightStyles()
    {
        // 体（整对象）高亮：整对象走 PrsMgr_PresentationManager::Color → Graphic3d_Structure::Highlight
        // 的「均匀重着色」路径 —— 边与面都取高亮样式的 ColorRGBA()（即 SetColor 设置的基本色）。
        // 若只用 SetColor(青)，边会被一起染成青色。参考 Mayo 的做法：用 SetBasicFillAreaAspect 给
        // 「面」单独指定填充材质（OpenGl_Context::SetShadingMaterial 里，存在 BasicFillAreaAspect 时
        // 用它的材质渲染面，不再用 ColorRGBA 重着色面），同时把基本色 SetColor(黑) 让边保持黑色。
        const auto configureBodyStyle = [this](Prs3d_TypeOfHighlight style) {
            const auto& drawer = m_scene->drawerHighlight(style);
            if (drawer.IsNull())
                return;

            // 以默认 shading aspect 为起点构造填充面外观（继承对象自身的材质/光照等设置）
            auto fillArea = Mayo::makeOccHandle<Graphic3d_AspectFillArea3d>();
            const auto& defaultShadingAspect = m_scene->drawerDefault()->ShadingAspect();
            if (!defaultShadingAspect.IsNull() && !defaultShadingAspect->Aspect().IsNull())
                *fillArea = *defaultShadingAspect->Aspect();

            const Quantity_Color cyan(0.0f, 1.0f, 1.0f, Quantity_TOC_RGB);   // 面内部：青色
            fillArea->SetInteriorColor(cyan);
            Graphic3d_MaterialAspect fillMaterial(Graphic3d_NOM_PLASTER);
            fillMaterial.SetColor(cyan);
            fillArea->SetFrontMaterial(fillMaterial);
            fillArea->SetBackMaterial(fillMaterial);

            drawer->SetColor(Quantity_Color(Quantity_NOC_BLACK));   // 边：黑色（EdgeColor()→ColorRGBA）
            drawer->SetDisplayMode(AIS_Shaded);
            drawer->SetBasicFillAreaAspect(fillArea);
            // MeshVS_Mesh 的整块高亮读 ShadingAspect 的 InteriorColor（不支持 BasicFillAreaAspect），
            // 故再挂一份同样的青色 ShadingAspect；AIS_Shape 仍走上面的 BasicFillAreaAspect 路径，
            // 两者均得到青色面，边保持黑色。
            drawer->SetShadingAspect(Mayo::makeOccHandle<Prs3d_ShadingAspect>(fillArea));
        };

        // 面（子形状）高亮：子形状走 StdSelect_BRepOwner::HilightWithColor → StdPrs_ShadedShape 重算
        // 路径，尊重 SetColor / SetDisplayMode / SetZLayer / SetFaceBoundaryDraw，故用原有方式即可。
        const auto configureFaceStyle = [this](Prs3d_TypeOfHighlight style) {
            const auto& drawer = m_scene->drawerHighlight(style);
            if (drawer.IsNull())
                return;
            drawer->SetMethod(Aspect_TOHM_COLOR);
            drawer->SetDisplayMode(AIS_Shaded);
            drawer->SetColor(Quantity_Color(0.0f, 1.0f, 1.0f, Quantity_TOC_RGB));
            drawer->SetZLayer(Graphic3d_ZLayerId_UNKNOWN);
            drawer->SetFaceBoundaryDraw(false);
        };

        // 体（整对象）：着色面（青色）+ 原色边（黑） —— 悬停 Dynamic / 选中 Selected
        configureBodyStyle(Prs3d_TypeOfHighlight_Dynamic);
        configureBodyStyle(Prs3d_TypeOfHighlight_Selected);

        // 面（子形状）：着色面、青色 —— 悬停 LocalDynamic / 选中 LocalSelected
        configureFaceStyle(Prs3d_TypeOfHighlight_LocalDynamic);
        configureFaceStyle(Prs3d_TypeOfHighlight_LocalSelected);
    }

    // 单个已导入模型的登记：id / 显示名 / 几何（供导出）/ XCAF 文档（保活供着色）/ AIS 显示对象。
    struct ModelEntry {
        int id = 0;
        QString name;
        TopoDS_Shape shape;
        Mayo::OccHandle<TDocStd_Document> document;
        std::vector<Mayo::GraphicsObjectPtr> objects;
        bool visible = true;
    };

    // 已创建毛坯条目（「毛坯设置」确定后固化的包围体，挂到「几何体 → 毛坯」树，支持点击高亮）。
    struct StockEntry {
        int id = 0;
        QString name;
        Mayo::GraphicsObjectPtr object;
        bool selected = false;
    };

    // 清除当前所有显示对象（供刀具库预览视口替换几何；主视口导入走 addImportedModel 累加）。
    void clearCurrentObjects()
    {
        for (const auto& object : m_currentObjects) {
            if (!object.IsNull())
                m_scene->eraseObject(object);
        }
        m_currentObjects.clear();
        m_models.clear();
        m_selectedModelId = 0;
        m_nextModelId = 1;
        m_currentShape = TopoDS_Shape();
        m_isMesh = false;
    }

    // 把单个显示对象加入场景并登记（供刀具库预览视口使用）。
    // 加入非交互显示对象（机床部件/仿真毛坯/刀具等）：不激活任何选择模式，
    // 鼠标悬停与点击不会触发 MeshVS 三角面片高亮。
    void addNonSelectableObject(const Mayo::GraphicsObjectPtr& object)
    {
        if (object.IsNull()) return;
        m_scene->addObject(object, Mayo::GraphicsScene::AddObjectDisableSelectionMode);
        m_scene->deactivateObjectSelection(object);
    }

    // 加入仿真毛坯（IPW）显示对象：按 m_simStockHighlightable 决定是否参与拾取。
    //   · 普通仿真视口（true）：激活整块选择模式，鼠标悬停整块高亮（青色）；
    //   · 机床仿真视口（false）：不可拾取、不高亮。
    void addSimulationStockObject(const Mayo::GraphicsObjectPtr& object)
    {
        if (object.IsNull()) return;
        if (!m_simStockHighlightable) {
            addNonSelectableObject(object);
            return;
        }
        m_scene->addObject(object, Mayo::GraphicsScene::AddObjectDisableSelectionMode);
        const int mode = pickSelectionMode(object, GraphicsViewport::PickBody);
        if (mode >= 0)
            m_scene->activateObjectSelection(object, mode);
    }

    // 高亮开关变化后：对已存在的毛坯显示对象重设选择模式（不重建几何，不改变仿真状态）。
    void applySimulationStockHighlightable()
    {
        const auto reapply = [this](const Mayo::GraphicsObjectPtr& object) {
            if (object.IsNull()) return;
            if (m_simStockHighlightable) {
                const int mode = pickSelectionMode(object, GraphicsViewport::PickBody);
                if (mode >= 0)
                    m_scene->activateObjectSelection(object, mode);
            } else {
                m_scene->deactivateObjectSelection(object);
            }
        };
        reapply(m_simWorkpiece);
        reapply(m_simWorkpieceCut);
        for (auto& kv : m_simPages) {
            reapply(kv.second.stock);
            reapply(kv.second.cut);
        }
        m_view->Invalidate();
    }

    void addDisplayObject(const Mayo::GraphicsObjectPtr& object)
    {
        if (object.IsNull())
            return;
        m_scene->addObject(object);
        m_currentObjects.push_back(object);
    }

    // —— 仿真工件/刀具显示（独立于 m_currentObjects，不影响导入/导出/显示模式）——
    // 刀具模板网格只设置一次;位姿每段更新。
    void replaceOverlay(Mayo::GraphicsObjectPtr& obj, const camx::sim::TriMesh& mesh,
                        bool fixture = false)
    {
        if (!obj.IsNull()) m_scene->eraseObject(obj);
        obj = {};
        if (mesh.triangles.empty()) return;
        auto shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) return;
        obj = Mayo::createDisplayObject(shape);
        if (obj.IsNull()) return;
        configureMachineObject(obj, fixture ? Quantity_Color(.32, .41, .52, Quantity_TOC_RGB)
                                            : Quantity_Color(1., .005, .005, Quantity_TOC_RGB), 0.);
        m_scene->setObjectTransformation(obj, gpTrsfFromMat4(m_simPagesPose));
        addNonSelectableObject(obj);
    }

    void updateContacts(bool pagesChanged)
    {
        using namespace camx::sim;
        const bool reset=m_input.resetContacts;
        if (reset) {
            m_contacts.clear();
            m_fixtureMarks={};
            m_stockMarks.clear();
        }
        const auto first=m_contacts.size();
        for (auto& event:m_input.contacts) m_contacts.push_back(std::move(event));
        m_input.contacts.clear();
        m_input.resetContacts=false;
        const double radius=m_input.collisionRadius;
        bool fixtureChanged=reset;
        for (size_t k=first;k<m_contacts.size();++k) {
            const auto& e=*m_contacts[k];
            if (e.fixture>=0 && m_fixtureMesh) {
                appendContactSurface(m_fixtureMarks,*m_fixtureMesh,e,radius*.4);
                fixtureChanged=true;
            }
        }
        if (fixtureChanged) replaceOverlay(m_fixtureOverlay,m_fixtureMarks);
        bool dirty=reset;
        if (pagesChanged) {
            for (auto it=m_stockMarks.begin();it!=m_stockMarks.end();) {
                if (!m_simPages.count(it->first)) {
                    dirty=true;
                    it=m_stockMarks.erase(it);
                } else ++it;
            }
        }
        if (pagesChanged || first!=m_contacts.size()) {
            const Vec3 pad{radius,radius,radius};
            for (const auto& kv:m_simPages) {
                const auto& page=kv.second;
                if (!page.mesh) continue;
                auto& cache=m_stockMarks[kv.first];
                const bool changed=cache.source.lock()!=page.mesh;
                if (changed) {
                    if (!cache.mesh.triangles.empty()) dirty=true;
                    cache.source=page.mesh;
                    cache.mesh={};
                }
                const Aabb bounds{page.bounds.min-pad,page.bounds.max+pad};
                for (size_t k=changed?0:first;k<m_contacts.size();++k) {
                    const auto& e=*m_contacts[k];
                    if (e.fixture>=0 || !std::any_of(e.sweeps.begin(),e.sweeps.end(),
                        [&](const auto& s){return bounds.intersects(s.box);})) continue;
                    appendContactSurface(cache.mesh,*page.mesh,e,radius*.4);
                    dirty=true;
                }
            }
        }
        if (dirty) {
            TriMesh target;
            for (const auto& item:m_stockMarks) {
                const auto& mesh=item.second.mesh;
                const auto base=static_cast<uint32_t>(target.vertices.size());
                target.vertices.insert(target.vertices.end(),mesh.vertices.begin(),mesh.vertices.end());
                for (auto f:mesh.triangles) target.triangles.push_back({base+f[0],base+f[1],base+f[2]});
            }
            replaceOverlay(m_targetOverlay,target);
            if (!m_simPagesVisible && !m_targetOverlay.IsNull()) m_scene->eraseObject(m_targetOverlay);
        }
        m_view->Invalidate();
    }

    // Library revolved profiles and materials, anchored at the SIM tip (Z=0).
    std::vector<Mayo::GraphicsObjectPtr> makeSimulationParts()
    {
        std::vector<Mayo::GraphicsObjectPtr> objects;
        for (const auto& s:m_input.simSections) {
            const double z=s.bottom,h=s.top;
            if (h<=z || s.r0<=0 || s.r1<=0) return {};
            const double c=std::clamp(s.corner,0.,std::min(s.r0,h-z));
            std::vector<TopoDS_Edge> edges{lineEdge(0,h,s.r1,h)};
            if (h>z+c+1e-7) edges.push_back(lineEdge(s.r1,h,s.r0,z+c));
            if (c>1e-7) {
                const double d=c*std::sqrt(.5);
                edges.push_back(arcEdge(gp_Pnt(s.r0,0,z+c),gp_Pnt(s.r0-c+d,0,z+c-d),
                                        gp_Pnt(s.r0-c,0,z)));
            }
            if (s.r0>c+1e-7) edges.push_back(lineEdge(s.r0-c,z,0,z));
            edges.push_back(lineEdge(0,z,0,h));
            auto shape=revolveEdges(edges);
            if (shape.IsNull()) return {};
            Mayo::meshShape(shape);
            auto object=Mayo::createDisplayObject(shape);
            auto ais=Mayo::OccHandle<AIS_Shape>::DownCast(object);
            if (ais.IsNull()) return {};
            const bool cutter=s.part==camx::sim::ToolPart::Cutter;
            const bool holder=s.part==camx::sim::ToolPart::Holder;
            ais->SetMaterial(cutter?metalGold():holder?metalDarkGray():metalSilver());
            ais->SetColor(cutter?Quantity_Color(.85,.62,.06,Quantity_TOC_RGB):
                          holder?Quantity_Color(.23,.26,.30,Quantity_TOC_RGB):
                                 Quantity_Color(.55,.58,.63,Quantity_TOC_RGB));
            ais->SetDisplayMode(AIS_Shaded);
            objects.push_back(object);
        }
        return objects;
    }

    void setSimulationTool(const camx::sim::TriMesh& mesh)
    {
        for (auto& o:m_simParts) m_scene->eraseObject(o);
        m_simParts.clear();
        m_activeTool=m_input.simToolNumber;
        if (!m_simTool.IsNull()) {
            m_scene->eraseObject(m_simTool);
            m_simTool = Mayo::GraphicsObjectPtr();
        }
        if (!m_input.simSections.empty()) {
            auto& cache=m_partCache[m_activeTool];
            if (cache.empty()) {
                try { cache=makeSimulationParts(); }
                catch (const Standard_Failure&) { cache.clear(); }
            }
            if (!cache.empty()) {
                m_simTool=cache.front();
                m_simParts.assign(cache.begin()+1,cache.end());
                applySimulationToolTransform();
                if (m_simToolVisible) for (auto& o:cache) addNonSelectableObject(o);
                m_view->Invalidate();
                return;
            }
        }
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) {
            m_view->Invalidate();
            return;
        }
        m_simTool = Mayo::createDisplayObject(shape);
        if (!m_simTool.IsNull()) {
            configureMachineObject(m_simTool,
                                   Quantity_Color(0.95f, 0.55f, 0.12f, Quantity_TOC_RGB), 0.0);
            applySimulationToolTransform();
            if (m_simToolVisible)
                addNonSelectableObject(m_simTool);
        }
        m_view->Invalidate();
    }

    // 显示/隐藏刀具对象：仅从场景 Add/Erase，不销毁对象，保留其位姿。
    void applySimulationToolVisibility(bool on)
    {
        if (m_simToolVisible == on) return;
        m_simToolVisible = on;
        for (auto& o:m_simParts) {
            if (on) addNonSelectableObject(o);
            else m_scene->eraseObject(o);
        }
        if (!m_simTool.IsNull()) {
            if (on)
                addNonSelectableObject(m_simTool);
            else
                m_scene->eraseObject(m_simTool);
        }
        m_view->Invalidate();
    }

    // 半透明扫掠体:独立 AIS_Shape,Topmost 层(可透过毛坯看到),黄色。
    void setSimulationSweptVolume(const camx::sim::TriMesh& mesh)
    {
        this->clearSimulationSweptVolume();
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) {
            m_view->Invalidate();
            return;
        }
        Mayo::OccHandle<AIS_Shape> ais = new AIS_Shape(shape);
        ais->SetColor(rgbColor(0xFF, 0xD4, 0x00)); // #FFD400 黄色
        ais->SetTransparency(0.78);
        ais->SetDisplayMode(AIS_Shaded);
        ais->SetZLayer(Graphic3d_ZLayerId_Topmost);
        m_simSwept = ais;
        addNonSelectableObject(m_simSwept);
        m_view->Invalidate();
    }

    void clearSimulationSweptVolume()
    {
        if (!m_simSwept.IsNull()) {
            m_scene->eraseObject(m_simSwept);
            m_simSwept = Mayo::GraphicsObjectPtr();
        }
        m_view->Invalidate();
    }

    // 把刀具(刀尖在原点、刀轴 +Z)摆放到位姿:局部 XOY → (刀尖, 刀轴)，
    // 再叠加当前工件装夹世界矩阵（机床模式）。
    void setSimulationToolPose(const camx::sim::ToolPose& pose)
    {
        m_simToolPose = pose;
        m_simToolPoseValid = true;
        if (m_simTool.IsNull()) return;
        applySimulationToolTransform();
        m_view->Invalidate();
    }

    // 仿真毛坯对象加入场景：pickable=true（普通仿真）默认激活整块网格选择模式 0，
    // 鼠标悬停该分块时整块高亮；pickable=false（机床仿真）保持非可选、不触发高亮。
    void addSimulationObject(const Mayo::GraphicsObjectPtr& object, bool pickable)
    {
        if (object.IsNull()) return;
        if (pickable)
            m_scene->addObject(object);
        else
            addNonSelectableObject(object);
    }

    // 切换毛坯分块悬停高亮：对已驻留的仿真毛坯对象激活/停用选择模式 0。
    void setSimulationStockPickable(bool on)
    {
        if (m_simStockPickable == on) return;
        m_simStockPickable = on;
        if (m_simPagesVisible) {
            const auto apply = [this, on](const Mayo::GraphicsObjectPtr& obj) {
                if (obj.IsNull()) return;
                if (on)
                    m_scene->activateObjectSelection(obj, 0);
                else
                    m_scene->deactivateObjectSelection(obj);
            };
            for (auto& kv : m_simPages) {
                apply(kv.second.stock);
                apply(kv.second.cut);
            }
            apply(m_simWorkpiece);
            apply(m_simWorkpieceCut);
        }
        if (!on) m_scene->clearSelection();
        m_view->Invalidate();
    }

    // 创建一个仿真工件显示对象。smooth=true 时用 AIS_Shape + 平滑着色 + 默认材质
    //（与扫掠体同款，带高光）；否则走 MeshVS_Mesh + 哑光材质。
    Mayo::GraphicsObjectPtr createSimulationShape(const camx::sim::TriMesh& mesh,
                                                  const Quantity_Color& color, bool smooth,
                                                  bool pickable = false)
    {
        if (mesh.triangles.empty())
            return Mayo::GraphicsObjectPtr();
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull())
            return Mayo::GraphicsObjectPtr();

        Mayo::GraphicsObjectPtr object;
        if (smooth) {
            auto ais = new AIS_Shape(shape);
            ais->SetColor(color);
            ais->SetDisplayMode(AIS_Shaded);
            ais->Attributes()->SetFaceBoundaryDraw(false);
            object = ais;
        } else {
            object = Mayo::createDisplayObject(shape);
            // 三角网格面(无几何曲面)由 createDisplayObject 转为 MeshVS_Mesh,颜色在
            // drawer 上设置;若为 AIS_Shape 则走 SetColor。
            if (auto meshvs = Mayo::OccHandle<MeshVS_Mesh>::DownCast(object)) {
                meshvs->GetDrawer()->SetColor(MeshVS_DA_InteriorColor, color);
                // 不显示三角边线:IPW 毛坯只呈现实体面,边线会变成一团噪点。
                meshvs->GetDrawer()->SetBoolean(MeshVS_DA_ShowEdges, false);
            } else if (auto ais = Mayo::OccHandle<AIS_Shape>::DownCast(object)) {
                ais->SetColor(color);
                ais->SetDisplayMode(AIS_Shaded);
                ais->Attributes()->SetFaceBoundaryDraw(false);
            }
        }
        if (!object.IsNull())
            addSimulationObject(object, pickable);
        return object;
    }

    void eraseSimulationWorkpiece()
    {
        if (!m_simWorkpiece.IsNull()) {
            m_scene->eraseObject(m_simWorkpiece);
            m_simWorkpiece = Mayo::GraphicsObjectPtr();
        }
        if (!m_simWorkpieceCut.IsNull()) {
            m_scene->eraseObject(m_simWorkpieceCut);
            m_simWorkpieceCut = Mayo::GraphicsObjectPtr();
        }
    }

    // 用原始毛坯 STL 建立/更新毛坯面索引；不受显示网格简化影响。空网格只清除索引。
    void setSimulationStockReference(const camx::sim::TriMesh& mesh)
    {
        m_simStockIndexFromReference = false;
        if (mesh.triangles.empty() || mesh.vertices.empty()) {
            m_simStockIndex.reset();
            return;
        }
        const camx::sim::Aabb bb = mesh.boundingBox();
        const camx::sim::Vec3 ext = bb.extent();
        const double diag = std::sqrt(ext.x * ext.x + ext.y * ext.y + ext.z * ext.z);
        auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
        index->build(mesh, std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2));
        m_simStockIndex = std::move(index);
        m_simStockIndexFromReference = true;
        // 若页面对象已在参考网格到达前建立，按新索引重刷颜色。
        if (!m_simPages.empty()) rebuildResidentSimulationPageObjects();
        if (m_lastSimWorkpiece) rebuildWorkpieceShapes(*m_lastSimWorkpiece);
    }

    void setSimulationWorkpiece(const camx::sim::TriMesh& mesh, bool isInitial)
    {
        if (isInitial) {
            // 切到兼容路径:清掉分页显示对象。
            this->eraseAllSimulationPages();
        }
        // 首帧（未加工毛坯）的包围盒与原始毛坯网格作为「原始毛坯表面」基准，后续帧沿用。
        if (isInitial || !m_simStockBoundsValid) {
            m_simStockBounds = mesh.boundingBox();
            m_simStockBoundsValid = !mesh.vertices.empty() && !mesh.triangles.empty();
        }
        if (((isInitial && !m_simStockIndexFromReference) || !m_simStockIndex) &&
            m_simStockBoundsValid) {
            const camx::sim::Vec3 e = m_simStockBounds.extent();
            const double diag = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
            auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
            index->build(mesh, std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2));
            m_simStockIndex = std::move(index);
        }
        this->rebuildWorkpieceShapes(mesh);
    }

    // 按当前着色模式（哑光 / 光滑）重建工件显示对象，不改变仿真状态。
    void rebuildWorkpieceShapes(const camx::sim::TriMesh& mesh)
    {
        this->eraseSimulationWorkpiece();

        const Quantity_Color stockColor = rgbColor(0x0A, 0xAE, 0xEE); // #0AAEEE 毛坯
        const Quantity_Color cutColor = rgbColor(0x7C, 0x3A, 0xED);   // #7C3AED 紫色切削面

        if (!m_simStockBoundsValid) {
            m_simWorkpiece = createSimulationShape(mesh, stockColor, m_simSmoothShading,
                                                   m_simStockPickable);
            m_view->Invalidate();
            return;
        }

        // 容差取包围盒对角线的 1e-5（至少 1e-6 mm），吸收网格顶点的浮点误差。
        const camx::sim::Vec3 extent{
            m_simStockBounds.max.x - m_simStockBounds.min.x,
            m_simStockBounds.max.y - m_simStockBounds.min.y,
            m_simStockBounds.max.z - m_simStockBounds.min.z};
        const double diag = std::sqrt(extent.x * extent.x + extent.y * extent.y +
                                      extent.z * extent.z);
        const double eps = std::max(1e-6, 1e-5 * diag);

        camx::sim::TriMesh stockMesh = mesh;
        camx::sim::TriMesh cutMesh = mesh;
        const camx::sim::StockCutSplit split =
            camx::sim::splitStockAndCutTris(mesh, m_simStockBounds, eps,
                                            m_simStockIndex.get());
        stockMesh.triangles = split.stock;
        cutMesh.triangles = split.cut;

        m_simWorkpiece = createSimulationShape(stockMesh, stockColor, m_simSmoothShading,
                                               m_simStockPickable);
        m_simWorkpieceCut = createSimulationShape(cutMesh, cutColor, m_simSmoothShading,
                                                  m_simStockPickable);
        m_view->Invalidate();
    }

    // —— 分页工件显示（阶段 4）——
    // 每页一个（最多两个：毛坯面 / 切削面）独立 AIS 对象，由 OCCT 每帧按页包围盒做
    // 视锥剔除；视口按 GPU 预算换出不可见页的显示对象，CPU 网格保留，重新可见时重建。

    void eraseSimulationPageObjects(SimPageEntry& page)
    {
        if (!page.stock.IsNull()) {
            m_scene->eraseObject(page.stock);
            page.stock = Mayo::GraphicsObjectPtr();
        }
        if (!page.cut.IsNull()) {
            m_scene->eraseObject(page.cut);
            page.cut = Mayo::GraphicsObjectPtr();
        }
    }

    void eraseAllSimulationPages()
    {
        for (auto& kv : m_simPages) this->eraseSimulationPageObjects(kv.second);
        m_simPages.clear();
    }

    void ensureSimulationPageObjects(SimPageEntry& page)
    {
        if (!page.stock.IsNull() || !page.cut.IsNull()) return;
        if (!page.mesh || page.mesh->triangles.empty()) return;

        camx::sim::TriMesh stockMesh;
        camx::sim::TriMesh cutMesh;
        if (m_simStockBoundsValid) {
            stockMesh = *page.mesh;
            cutMesh = *page.mesh;
            const camx::sim::StockCutSplit split =
                camx::sim::splitStockAndCutTris(*page.mesh, m_simStockBounds, m_simPageEps,
                                                m_simStockIndex.get());
            stockMesh.triangles = split.stock;
            cutMesh.triangles = split.cut;
        } else {
            stockMesh = *page.mesh;
        }
        page.stock = createSimulationShape(stockMesh, rgbColor(0x0A, 0xAE, 0xEE),
                                           m_simSmoothShading, m_simStockPickable);
        page.cut = createSimulationShape(cutMesh, rgbColor(0x7C, 0x3A, 0xED),
                                         m_simSmoothShading, m_simStockPickable);
        const auto configure = [this](const Mayo::GraphicsObjectPtr& object) {
            if (object.IsNull()) return;
            if (m_simPagesPoseActive)
                m_scene->setObjectTransformation(object, gpTrsfFromMat4(m_simPagesPose));
            if (!m_simPagesVisible) m_scene->eraseObject(object);
        };
        configure(page.stock);
        configure(page.cut);
    }

    // 设置分页毛坯的工件装夹世界矩阵（机床转台/装夹运动）；单位阵恢复普通仿真。
    void setSimulationPagesPose(const camx::sim::Mat4& pose)
    {
        const bool identity = mat4IsIdentity(pose);
        if (identity && !m_simPagesPoseActive) return;
        m_simPagesPose = pose;
        m_simPagesPoseActive = !identity;
        for (auto& obj : {m_fixtureObject, m_targetOverlay, m_fixtureOverlay})
            if (!obj.IsNull()) m_scene->setObjectTransformation(obj, gpTrsfFromMat4(pose));
        const gp_Trsf trsf = gpTrsfFromMat4(pose);
        for (auto& kv : m_simPages) {
            if (!kv.second.stock.IsNull())
                m_scene->setObjectTransformation(kv.second.stock, trsf);
            if (!kv.second.cut.IsNull())
                m_scene->setObjectTransformation(kv.second.cut, trsf);
        }
        // 刀具与毛坯同处工件坐标系，一起随装夹矩阵运动。
        applySimulationToolTransform();
        m_view->Invalidate();
    }

    // 显示/隐藏仿真毛坯页（含兼容路径对象）。
    void applySimulationStockVisibility(bool on)
    {
        if (m_simPagesVisible == on) return;
        m_simPagesVisible = on;
        if (!m_targetOverlay.IsNull()) {
            if (on) addNonSelectableObject(m_targetOverlay);
            else m_scene->eraseObject(m_targetOverlay);
        }
        for (auto& kv : m_simPages) {
            SimPageEntry& page = kv.second;
            for (const Mayo::GraphicsObjectPtr& obj : {page.stock, page.cut}) {
                if (obj.IsNull()) continue;
                if (on)
                    addSimulationObject(obj, m_simStockPickable);
                else
                    m_scene->eraseObject(obj);
            }
        }
        for (const Mayo::GraphicsObjectPtr& obj : {m_simWorkpiece, m_simWorkpieceCut}) {
            if (obj.IsNull()) continue;
            if (on)
                addSimulationObject(obj, m_simStockPickable);
            else
                m_scene->eraseObject(obj);
        }
        m_view->Invalidate();
    }

    // 整体替换页面集合（首帧 / 拖动回放 seek）。stockBounds 来自仿真真值，
    // 用于区分毛坯表面与切削面。
    void applySimulationPageSet(const std::vector<camx::sim::ChunkPageMesh>& pages,
                                const camx::sim::Aabb& stockBounds, bool fit)
    {
        // 切到分页路径：清掉兼容路径的单网格工件。
        this->eraseSimulationWorkpiece();
        m_lastSimWorkpiece.reset();
        this->eraseAllSimulationPages();

        m_simStockBounds = stockBounds;
        m_simStockBoundsValid = true;
        const camx::sim::Vec3 e = stockBounds.extent();
        const double diag = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
        m_simPageEps = std::max(1e-6, 1e-5 * diag);

        // 首次分页集合即原始毛坯表面:合并保存并建索引,供后续区分毛坯面/切削面。
        // 若已通过 simulationSetStockReferenceMesh 提供原始 STL 参考网格，优先用
        // 参考网格建索引（显示分块可能经过近共面简化，不代表真实毛坯表面）。
        if (!m_simStockIndex) {
            camx::sim::TriMesh merged;
            for (const camx::sim::ChunkPageMesh& p : pages) {
                if (!p.mesh || p.mesh->triangles.empty()) continue;
                const std::uint32_t base =
                    static_cast<std::uint32_t>(merged.vertices.size());
                merged.vertices.insert(merged.vertices.end(), p.mesh->vertices.begin(),
                                       p.mesh->vertices.end());
                for (const auto& t : p.mesh->triangles)
                    merged.triangles.push_back(
                        {t[0] + base, t[1] + base, t[2] + base});
            }
            if (!merged.triangles.empty()) {
                auto index = std::make_shared<camx::sim::StockSurfaceIndex>();
                index->build(merged, std::clamp(std::max(diag * 1.5e-4, 0.02), 0.02, 0.2));
                m_simStockIndex = std::move(index);
            }
        }

        for (const camx::sim::ChunkPageMesh& p : pages) {
            if (!p.mesh || p.mesh->triangles.empty()) continue;
            SimPageEntry entry;
            entry.mesh = p.mesh;
            entry.bounds = p.mesh->boundingBox();
            entry.lastSeenFrame = m_simPageFrame;
            m_simPages[p.key] = std::move(entry);
        }
        if (fit) this->fitViewToSimulationPages();
        m_view->Invalidate();
    }

    void applySimulationPageDelta(
        const std::map<camx::sim::ChunkCoord,
                       std::shared_ptr<const camx::sim::TriMesh>>& pages,
        const std::set<camx::sim::ChunkCoord>& removals)
    {
        for (const camx::sim::ChunkCoord& key : removals) {
            auto it = m_simPages.find(key);
            if (it == m_simPages.end()) continue;
            this->eraseSimulationPageObjects(it->second);
            m_simPages.erase(it);
        }
        for (const auto& kv : pages) {
            if (!kv.second) continue;
            auto it = m_simPages.find(kv.first);
            if (it != m_simPages.end()) this->eraseSimulationPageObjects(it->second);
            SimPageEntry entry;
            entry.mesh = kv.second;
            entry.bounds = kv.second->boundingBox();
            entry.lastSeenFrame = m_simPageFrame;
            m_simPages[kv.first] = std::move(entry);
        }
        m_view->Invalidate();
    }

    // 首帧 FitAll：用一个临时包围盒显示对象覆盖所有页的并集，避免为了 FitAll
    // 先把所有页都创建成 AIS 对象（大工件会卡顿）。
    void fitViewToSimulationPages()
    {
        camx::sim::Aabb box{};
        bool any = false;
        for (const auto& kv : m_simPages) {
            const camx::sim::Aabb b = m_simPagesPoseActive
                                          ? transformAabb(kv.second.bounds, m_simPagesPose)
                                          : kv.second.bounds;
            if (b.empty()) continue;
            if (!any) {
                box = b;
                any = true;
                continue;
            }
            box.min.x = std::min(box.min.x, b.min.x);
            box.min.y = std::min(box.min.y, b.min.y);
            box.min.z = std::min(box.min.z, b.min.z);
            box.max.x = std::max(box.max.x, b.max.x);
            box.max.y = std::max(box.max.y, b.max.y);
            box.max.z = std::max(box.max.z, b.max.z);
        }
        if (!any) return;
        Mayo::GraphicsObjectPtr temp =
            createSimulationShape(makeAabbMesh(box), Quantity_NOC_WHITE, false);
        if (temp.IsNull()) return;
        m_view->FitAll(0.1, false);
        m_view->ZFitAll();
        m_scene->eraseObject(temp);
        m_view->Invalidate();
    }

    // 每帧：可见页按需创建显示对象；超出 GPU 驻留预算时按最近可见帧换出不可见页。
    void updateSimulationPageResidency()
    {
        if (m_simPages.empty()) return;
        const camx::sim::ViewCameraSnapshot cam = this->buildCameraSnapshot();
        ++m_simPageFrame;

        std::size_t resident = 0;
        for (auto& kv : m_simPages) {
            SimPageEntry& page = kv.second;
            const camx::sim::Aabb bounds =
                m_simPagesPoseActive ? transformAabb(page.bounds, m_simPagesPose)
                                     : page.bounds;
            if (camx::sim::aabbVisible(cam, bounds)) {
                page.lastSeenFrame = m_simPageFrame;
                this->ensureSimulationPageObjects(page);
            }
            if (!page.stock.IsNull() || !page.cut.IsNull()) ++resident;
        }
        if (resident <= kMaxResidentSimPages) return;

        std::vector<SimPageEntry*> candidates;
        candidates.reserve(m_simPages.size());
        for (auto& kv : m_simPages) {
            SimPageEntry& page = kv.second;
            if ((!page.stock.IsNull() || !page.cut.IsNull()) &&
                page.lastSeenFrame != m_simPageFrame) {
                candidates.push_back(&page);
            }
        }
        std::sort(candidates.begin(), candidates.end(),
                  [](const SimPageEntry* a, const SimPageEntry* b) {
                      return a->lastSeenFrame < b->lastSeenFrame;
                  });
        const std::size_t target = kMaxResidentSimPages * 3 / 4;
        for (SimPageEntry* page : candidates) {
            if (resident <= target) break;
            this->eraseSimulationPageObjects(*page);
            --resident;
        }
    }

    // 着色模式切换：重建当前驻留页的显示对象（不改变仿真状态）。
    void rebuildResidentSimulationPageObjects()
    {
        bool any = false;
        for (auto& kv : m_simPages) {
            SimPageEntry& page = kv.second;
            if (page.stock.IsNull() && page.cut.IsNull()) continue;
            this->eraseSimulationPageObjects(page);
            this->ensureSimulationPageObjects(page);
            any = true;
        }
        if (any) m_view->Invalidate();
    }

    void clearSimulation()
    {
        m_fixtureMesh.reset();
        for (auto& o:m_simParts) m_scene->eraseObject(o);
        m_partCache.clear();
        m_simParts.clear();
        m_contacts.clear();
        m_stockMarks.clear();
        m_fixtureMarks={};
        replaceOverlay(m_fixtureOverlay,{});
        replaceOverlay(m_fixtureObject, {});
        replaceOverlay(m_targetOverlay, {});
        this->clearSimulationSweptVolume();
        this->eraseSimulationWorkpiece();
        this->eraseAllSimulationPages();
        m_lastSimWorkpiece.reset();
        m_simStockBoundsValid = false;
        m_simStockIndex.reset();
        m_simStockIndexFromReference = false;
        m_simPageEps = 1e-6;
        m_simPagesPose = camx::sim::Mat4::identity();
        m_simPagesPoseActive = false;
        m_simPagesVisible = true;
        m_simToolPoseValid = false;
        if (!m_simTool.IsNull()) {
            m_scene->eraseObject(m_simTool);
            m_simTool = Mayo::GraphicsObjectPtr();
        }
        m_view->Invalidate();
    }

    // —— 机床部件/刀具显示（独立于仿真对象与导入模型）——
    // 清掉旧部件对象，按传入顺序重建：空网格保留 null 占位，保持与 transforms/visibility 下标对齐。
    void applyMachineParts(const std::vector<MachinePartMesh>& parts)
    {
        for (auto& entry : m_machineParts) {
            if (!entry.object.IsNull())
                m_scene->eraseObject(entry.object);
        }
        m_machineParts.clear();
        m_machineParts.reserve(parts.size());
        for (const MachinePartMesh& part : parts) {
            MachinePartEntry entry;
            entry.id = part.id;
            entry.visible = part.visible;
            if (!part.mesh.triangles.empty()) {
                const TopoDS_Shape shape = Mayo::shapeFromTriMesh(part.mesh);
                if (!shape.IsNull()) {
                    const Quantity_Color color(part.r, part.g, part.b, Quantity_TOC_RGB);
                    // 三角网格面无非几何曲面，createDisplayObject 会转为 MeshVS_Mesh；
                    // 直接 new AIS_Shape(face) 无有效显示演示（部件不可见）。
                    entry.object = Mayo::createDisplayObject(shape);
                    if (!entry.object.IsNull()) {
                        configureMachineObject(entry.object, color, part.transparency,
                                               part.ambient, part.diffuse, part.specular,
                                               part.shininess, true);
                    }
                    if (!entry.object.IsNull() && entry.visible)
                        addNonSelectableObject(entry.object);
                }
            }
            m_machineParts.push_back(std::move(entry));
        }
        m_view->Invalidate();
    }

    // 给机床部件网格对象设置颜色/透明度与材质（MeshVS 走 drawer，AIS_Shape 走 SetColor）。
    // ambient/diffuse/specular/shininess 为 0..1 强度；smooth=true 时启用平滑法线着色。
    void configureMachineObject(const Mayo::GraphicsObjectPtr& object,
                                const Quantity_Color& color, double transparency,
                                float ambient = 0.25f, float diffuse = 0.80f,
                                float specular = 0.45f, float shininess = 0.45f,
                                bool smooth = false)
    {
        if (auto meshvs = Mayo::OccHandle<MeshVS_Mesh>::DownCast(object)) {
            meshvs->GetDrawer()->SetColor(MeshVS_DA_InteriorColor, color);
            meshvs->GetDrawer()->SetColor(MeshVS_DA_BackInteriorColor, color);
            meshvs->GetDrawer()->SetColor(MeshVS_DA_EdgeColor, Quantity_NOC_BLACK);
            meshvs->GetDrawer()->SetBoolean(MeshVS_DA_ShowEdges, false);
            meshvs->GetDrawer()->SetBoolean(MeshVS_DA_SmoothShading, smooth);
            const auto scaleColor = [](const Quantity_Color& c, float k) {
                const double kd = static_cast<double>(k);
                return Quantity_Color(
                    std::clamp(static_cast<double>(c.Red()) * kd, 0.0, 1.0),
                    std::clamp(static_cast<double>(c.Green()) * kd, 0.0, 1.0),
                    std::clamp(static_cast<double>(c.Blue()) * kd, 0.0, 1.0),
                    Quantity_TOC_RGB);
            };
            Graphic3d_MaterialAspect mat(Graphic3d_NOM_PLASTER);
            mat.SetAmbientColor(scaleColor(color, ambient));
            mat.SetDiffuseColor(scaleColor(color, diffuse));
            const double sp = std::clamp(static_cast<double>(specular), 0.0, 1.0);
            mat.SetSpecularColor(Quantity_Color(sp, sp, sp, Quantity_TOC_RGB));
            mat.SetShininess(static_cast<Standard_ShortReal>(
                std::clamp(static_cast<double>(shininess), 0.0, 1.0)));
            if (transparency > 1e-9)
                mat.SetTransparency(static_cast<Standard_ShortReal>(transparency));
            meshvs->GetDrawer()->SetMaterial(MeshVS_DA_FrontMaterial, mat);
            meshvs->GetDrawer()->SetMaterial(MeshVS_DA_BackMaterial, mat);
            meshvs->GetDrawer()->SetBoolean(MeshVS_DA_ColorReflection, true);
        } else if (auto ais = Mayo::OccHandle<AIS_Shape>::DownCast(object)) {
            ais->SetColor(color);
            ais->SetDisplayMode(AIS_Shaded);
            if (transparency > 1e-9)
                ais->SetTransparency(transparency);
        }
    }

    void applyMachinePartTransforms(const std::vector<camx::sim::Mat4>& worlds)
    {
        const std::size_t n = std::min(worlds.size(), m_machineParts.size());
        for (std::size_t i = 0; i < n; ++i) {
            MachinePartEntry& entry = m_machineParts[i];
            if (entry.object.IsNull())
                continue;
            m_scene->setObjectTransformation(entry.object, gpTrsfFromMat4(worlds[i]));
        }
        m_view->Invalidate();
    }

    void applyMachineVisibility(const std::vector<bool>& visible)
    {
        const std::size_t n = std::min(visible.size(), m_machineParts.size());
        for (std::size_t i = 0; i < n; ++i) {
            MachinePartEntry& entry = m_machineParts[i];
            const bool v = visible[i];
            if (entry.visible == v)
                continue;
            entry.visible = v;
            if (entry.object.IsNull())
                continue;
            if (v)
                addNonSelectableObject(entry.object);
            else
                m_scene->eraseObject(entry.object);
        }
        m_view->Invalidate();
    }

    // 重建独立的机床刀具显示对象（橙色，跟随主轴位姿）。
    void setMachineTool(const camx::sim::TriMesh& mesh)
    {
        if (!m_machineTool.IsNull()) {
            m_scene->eraseObject(m_machineTool);
            m_machineTool = Mayo::GraphicsObjectPtr();
        }
        if (mesh.triangles.empty()) {
            m_view->Invalidate();
            return;
        }
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) {
            m_view->Invalidate();
            return;
        }
        m_machineTool = Mayo::createDisplayObject(shape);
        if (!m_machineTool.IsNull()) {
            configureMachineObject(m_machineTool,
                                   Quantity_Color(0.95f, 0.55f, 0.12f, Quantity_TOC_RGB), 0.0);
            if (m_machineToolVisible)
                addNonSelectableObject(m_machineTool);
        }
        m_view->Invalidate();
    }

    // 把仿真刀具位姿（工件坐标系）与当前工件装夹世界矩阵合成到视口对象。
    void applySimulationToolTransform()
    {
        if (m_simTool.IsNull() || !m_simToolPoseValid) return;
        const camx::sim::ToolPose& pose = m_simToolPose;
        const camx::sim::Mat4 local =
            camx::sim::Mat4::translation(pose.tipPosition) *
            camx::sim::Mat4::rotation(
                camx::sim::Quat::fromTwoVectors({0.0, 0.0, 1.0}, pose.toolAxis.normalized()));
        const camx::sim::Mat4 world =
            m_simPagesPoseActive ? (m_simPagesPose * local) : local;
        m_scene->setObjectTransformation(m_simTool, gpTrsfFromMat4(world));
        for (auto& o:m_simParts) m_scene->setObjectTransformation(o,gpTrsfFromMat4(world));
    }

    // 毛坯(工件坐标系内网格,青蓝色半透明)。
    void setMachineStock(const camx::sim::TriMesh& mesh)
    {
        if (!m_machineStock.IsNull()) {
            m_scene->eraseObject(m_machineStock);
            m_machineStock = Mayo::GraphicsObjectPtr();
        }
        if (mesh.triangles.empty()) {
            m_view->Invalidate();
            return;
        }
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) {
            m_view->Invalidate();
            return;
        }
        m_machineStock = Mayo::createDisplayObject(shape);
        if (!m_machineStock.IsNull()) {
            configureMachineObject(m_machineStock,
                                   Quantity_Color(0.04f, 0.68f, 0.93f, Quantity_TOC_RGB), 0.25);
            if (m_machineStockVisible)
                addNonSelectableObject(m_machineStock);
        }
        m_view->Invalidate();
    }

    void setMachineStockPose(const camx::sim::Mat4& workpieceWorld)
    {
        if (m_machineStock.IsNull())
            return;
        m_scene->setObjectTransformation(m_machineStock, gpTrsfFromMat4(workpieceWorld));
        m_view->Invalidate();
    }

    void applyMachineStockVisibility(bool on)
    {
        if (m_machineStockVisible == on)
            return;
        m_machineStockVisible = on;
        if (!m_machineStock.IsNull()) {
            if (on)
                addNonSelectableObject(m_machineStock);
            else
                m_scene->eraseObject(m_machineStock);
        }
        m_view->Invalidate();
    }

    void setMachineToolPose(const camx::sim::Mat4& spindleWorld)
    {
        if (m_machineTool.IsNull())
            return;
        m_scene->setObjectTransformation(m_machineTool, gpTrsfFromMat4(spindleWorld));
        m_view->Invalidate();
    }

    void applyMachineToolVisibility(bool on)
    {
        if (m_machineToolVisible == on)
            return;
        m_machineToolVisible = on;
        if (!m_machineTool.IsNull()) {
            if (on)
                addNonSelectableObject(m_machineTool);
            else
                m_scene->eraseObject(m_machineTool);
        }
        m_view->Invalidate();
    }

    // 理论工件模型（工件坐标系内网格，仅显示对照，半透明橙黄色）。
    void setMachineWorkpiece(const camx::sim::TriMesh& mesh)
    {
        if (!m_machineWorkpiece.IsNull()) {
            m_scene->eraseObject(m_machineWorkpiece);
            m_machineWorkpiece = Mayo::GraphicsObjectPtr();
        }
        if (mesh.triangles.empty()) {
            m_view->Invalidate();
            return;
        }
        const TopoDS_Shape shape = Mayo::shapeFromTriMesh(mesh);
        if (shape.IsNull()) {
            m_view->Invalidate();
            return;
        }
        m_machineWorkpiece = Mayo::createDisplayObject(shape);
        if (!m_machineWorkpiece.IsNull()) {
            configureMachineObject(m_machineWorkpiece,
                                   Quantity_Color(0.98f, 0.72f, 0.12f, Quantity_TOC_RGB), 0.35);
            if (m_machineWorkpieceVisible)
                addNonSelectableObject(m_machineWorkpiece);
        }
        m_view->Invalidate();
    }

    void setMachineWorkpiecePose(const camx::sim::Mat4& workpieceWorld)
    {
        if (m_machineWorkpiece.IsNull())
            return;
        m_scene->setObjectTransformation(m_machineWorkpiece, gpTrsfFromMat4(workpieceWorld));
        m_view->Invalidate();
    }

    void applyMachineWorkpieceVisibility(bool on)
    {
        if (m_machineWorkpieceVisible == on)
            return;
        m_machineWorkpieceVisible = on;
        if (!m_machineWorkpiece.IsNull()) {
            if (on)
                addNonSelectableObject(m_machineWorkpiece);
            else
                m_scene->eraseObject(m_machineWorkpiece);
        }
        m_view->Invalidate();
    }

    void clearMachine()
    {
        for (auto& entry : m_machineParts) {
            if (!entry.object.IsNull())
                m_scene->eraseObject(entry.object);
        }
        m_machineParts.clear();
        if (!m_machineTool.IsNull()) {
            m_scene->eraseObject(m_machineTool);
            m_machineTool = Mayo::GraphicsObjectPtr();
        }
        if (!m_machineStock.IsNull()) {
            m_scene->eraseObject(m_machineStock);
            m_machineStock = Mayo::GraphicsObjectPtr();
        }
        if (!m_machineWorkpiece.IsNull()) {
            m_scene->eraseObject(m_machineWorkpiece);
            m_machineWorkpiece = Mayo::GraphicsObjectPtr();
        }
        m_view->Invalidate();
    }

    // 替换当前显示的几何为指定 shape：按网格型/实体型创建对应的 AIS 显示对象，
    // 导入模型变化后把三角化网格报给 GUI 线程（WebBridge 镜像）。
    void reportModelMesh(const TopoDS_Shape& shape)
    {
        if (!m_viewport) return;
        auto mesh = std::make_shared<camx::sim::TriMesh>();
        const bool ok = !shape.IsNull() && Mayo::triMeshFromShape(shape, *mesh);
        GraphicsViewport* vp = m_viewport;
        QMetaObject::invokeMethod(vp, [vp, mesh, ok]() {
            if (ok) vp->publishModelMesh(mesh);
            else vp->publishModelCleared();
        }, Qt::QueuedConnection);
    }

    // —— 多模型管理（主视口导入路径） ——

    ModelEntry* findModel(int id)
    {
        for (auto& m : m_models)
            if (m.id == id)
                return &m;
        return nullptr;
    }
    const ModelEntry* findModel(int id) const
    {
        for (const auto& m : m_models)
            if (m.id == id)
                return &m;
        return nullptr;
    }

    // 重建「当前显示对象/形状/类型」：汇总所有可见模型的对象（选中模型对象排最前，使显示
    // 模式/拾取的「首个对象」回显对应选中模型），并取选中模型（缺省最后一个可见模型）的
    // 形状/类型供导出与显示模式回显。
    void rebuildFlatState()
    {
        m_currentObjects.clear();
        const ModelEntry* sel = this->findModel(m_selectedModelId);
        const auto pushObjects = [this](const ModelEntry& e) {
            for (const auto& o : e.objects)
                if (!o.IsNull())
                    m_currentObjects.push_back(o);
        };
        if (sel && sel->visible)
            pushObjects(*sel);
        for (const auto& m : m_models)
            if (m.visible && (!sel || m.id != sel->id))
                pushObjects(m);

        const ModelEntry* target = (sel && sel->visible) ? sel : nullptr;
        if (!target)
            for (auto it = m_models.rbegin(); it != m_models.rend(); ++it)
                if (it->visible) { target = &*it; break; }

        if (target) {
            m_currentShape = target->shape;
            m_isMesh = target->shape.IsNull() ? false : Mayo::isMeshShape(target->shape);
        } else {
            m_currentShape = TopoDS_Shape();
            m_isMesh = false;
        }
        this->reportModelMesh(m_currentShape);
    }

    // 选中某个模型：设为导出目标、重建显示对象列表、重放当前显示/拾取模式并回写 GUI。
    void selectModelInternal(int id)
    {
        if (!this->findModel(id))
            return;
        m_selectedModelId = id;
        this->rebuildFlatState();
        this->applyDisplayModeInternal(m_activeDisplayMode);
        this->applyPickSelectionModes();
        this->reportModelSelected(id);
        m_view->Invalidate();
    }

    // 显示/隐藏某个模型：切换其各显示对象的可见性并重建显示对象列表，回写 GUI。
    void setModelVisibleInternal(int id, bool on)
    {
        ModelEntry* m = this->findModel(id);
        if (!m || m->visible == on)
            return;
        m->visible = on;
        for (const auto& o : m->objects)
            if (!o.IsNull())
                m_scene->setObjectVisible(o, on);
        this->rebuildFlatState();
        this->reportModelVisible(id, on);
        m_view->Invalidate();
    }

    // 添加一个导入的模型到场景（不替换已有模型）：创建显示对象、加入场景、登记条目并选中。
    // 返回 false 表示没有可显示的几何（未添加任何模型）。
    bool addImportedModel(const QString& name, const TopoDS_Shape& shape,
                          const Mayo::OccHandle<TDocStd_Document>& document)
    {
        std::vector<Mayo::GraphicsObjectPtr> objects;
        if (!document.IsNull())
            objects = Mayo::createDisplayObjects(document);
        else
            objects.push_back(Mayo::createDisplayObject(shape));

        std::vector<Mayo::GraphicsObjectPtr> valid;
        for (const auto& o : objects)
            if (!o.IsNull())
                valid.push_back(o);
        if (valid.empty())
            return false;

        ModelEntry entry;
        entry.id = m_nextModelId++;
        entry.name = name;
        entry.shape = shape;
        entry.document = document;
        entry.objects = std::move(valid);
        entry.visible = true;
        m_models.push_back(std::move(entry));

        for (const auto& o : m_models.back().objects)
            m_scene->addObject(o);

        // 先登记模型到 GUI 端「模型」树，再选中——保证 GUI 端按序收到「添加 → 选中」，
        // 避免选中事件先到而条目尚未登记，导致新模型在树里未高亮。
        this->reportModelAdded(m_models.back().id, name);
        // 选中新模型并重放当前显示模式（不再按新模型类型强制回退到默认模式）。
        // selectModelInternal → applyDisplayModeInternal 会逐对象应用当前模式；新导入的
        // 网格/形状对象若与当前模式不匹配，会保留其构造时的默认表示，并由
        // currentDisplayMode 回读首个对象的真实模式回写 GUI。这样连续导入多个模型时，
        // 用户先前选择的显示模式不会被每个后续导入强制重置。
        this->selectModelInternal(m_models.back().id);

        m_view->FitAll(0.1, false);
        m_view->ZFitAll();
        m_view->Invalidate();
        this->reportModelMesh(m_currentShape);
        return true;
    }

    // 生成并显示指定类型的刀具模型（渲染线程）：按 kind + 参数生成切削部/刀杆等多个回转体，
    // 分别着色（切削部金色、刀杆银色）并设半透明，替换当前显示几何。
    void displayToolShapeInternal(const QString& kind, const QVariantMap& params,
                                  const QString& holderKind, const QVariantMap& holderParams)
    {
        // 刀具为空（仅刀柄装配）时不生成刀具形状，避免兜底圆柱。
        std::vector<ToolPart> parts;
        if (!kind.isEmpty())
            parts = makeToolParts(kind, params);

        // 装配模式：刀柄平移到刀具正上方（同轴），与刀具一起显示。
        if (!holderKind.isEmpty()) {
            std::vector<ToolPart> holderParts = makeHolderParts(holderKind, holderParams);
            if (!holderParts.empty()) {
                // 无刀具时 partsMaxZ 回退 0 → 刀柄留在原点。
                const double toolTop = partsMaxZ(parts);
                gp_Trsf trsf;
                trsf.SetTranslation(gp_Vec(0.0, 0.0, toolTop));
                for (auto& p : holderParts)
                    p.shape = p.shape.Moved(TopLoc_Location(trsf));
                parts.insert(parts.end(), holderParts.begin(), holderParts.end());
            }
        }

        // 探针：若指定了探头座（probeHead），把其 STEP 模型加载并平移到测杆顶部相接；
        // 若还指定了探头接口刀柄（probeHolder），再把它接到探头座顶部。这两个 STEP 模型
        // 走 XCAFPrs_AISObject 渲染，还原其原始多部件颜色（不压成单一金属色）。
        std::vector<ProbeStepPart> stepParts;
        if (kind == "probe_ball") {
            const QString head = params.value(QStringLiteral("probeHead")).toString().trimmed();
            if (!head.isEmpty()) {
                const ProbeStepModel headModel =
                    this->loadProbeStep(QStringLiteral("probe_head"), head);
                if (!headModel.document.IsNull()) {
                    stepParts.push_back({ headModel, partsMaxZ(parts) });
                }
            }

            const QString holder = params.value(QStringLiteral("probeHolder")).toString().trimmed();
            if (!holder.isEmpty()) {
                const ProbeStepModel holderModel =
                    this->loadProbeStep(QStringLiteral("holder_interface"), holder);
                if (!holderModel.document.IsNull()) {
                    // 刀柄要接到「测杆 + 探头座」的最顶部：探头座顶 = 测杆顶 + 探头座高。
                    double headTop = partsMaxZ(parts);
                    for (const auto& sp : stepParts)
                        headTop = std::max(headTop, sp.model.zmax - sp.model.zmin + sp.zOffset);
                    stepParts.push_back({ holderModel, headTop });
                }
            }
        }

        if (parts.empty() && stepParts.empty())
            return;
        this->setToolParts(parts, stepParts);
    }

    // 加载探头座库下的 STEP 模型（probe_head_lib/<subdir>/<name>.stp，按「子目录/文件名」缓存）。
    // 走 XCAF 读取以保留模型原始多部件颜色；同时计算整个模型包围盒的 zmin/zmax，供调用方
    // 底部对齐 + 堆叠定位。模型原点可能不在其底面，故 zmin 用于把底部贴住其下方部件顶面。
    ProbeStepModel loadProbeStep(const QString& subdir, const QString& name)
    {
        const QString cacheKey = subdir + QStringLiteral("/") + name;
        const auto it = m_probeHeadCache.find(cacheKey);
        if (it != m_probeHeadCache.end())
            return it->second;

        QString dir;
#ifdef CAMX_LIBRARY_DIR
        dir = QStringLiteral(CAMX_LIBRARY_DIR) + QStringLiteral("/probe_head_lib/") + subdir;
#else
        dir = QCoreApplication::applicationDirPath() + QStringLiteral("/library/probe_head_lib/") + subdir;
#endif
        const QString path = dir + QStringLiteral("/") + name + QStringLiteral(".stp");
        std::string error;
        ProbeStepModel model;
        try {
            TopoDS_Shape wholeShape;
            model.document = Mayo::ShapeReader::readXcafDocument(
                path.toUtf8().toStdString(), Mayo::ShapeFormat::Step, &wholeShape, &error);
            if (!model.document.IsNull()) {
                Mayo::meshDocument(model.document);
                // 包围盒按整个模型（含子部件各自定位）计算 zmin/zmax。
                Bnd_Box box;
                BRepBndLib::Add(wholeShape, box);
                if (!box.IsVoid()) {
                    double xmin = 0, ymin = 0, zmin = 0, xmax = 0, ymax = 0, zmax = 0;
                    box.Get(xmin, ymin, zmin, xmax, ymax, zmax);
                    model.zmin = zmin;
                    model.zmax = zmax;
                }
            }
        }
        catch (const Standard_Failure&) {
            // 渲染线程无上层捕获，异常直达 std::terminate/abort；这里兜底吞掉，回退为不显示该部件。
            model.document = Mayo::OccHandle<TDocStd_Document>();
        }
        catch (const std::exception&) {
            model.document = Mayo::OccHandle<TDocStd_Document>();
        }
        catch (...) {
            model.document = Mayo::OccHandle<TDocStd_Document>();
        }
        if (model.document.IsNull()) {
            qWarning("Probe step load failed: %s (%s)", qUtf8Printable(path), error.c_str());
            m_probeHeadCache[cacheKey] = model;
            return model;
        }

        m_probeHeadCache[cacheKey] = model;
        return model;
    }

    // 用多个零件替换当前显示几何：每个零件独立材质，统一着色带边显示（不透明）。
    // stepParts 是探头的 STEP 模型，按原始颜色渲染并按 zOffset 底部对齐堆叠。
    void setToolParts(const std::vector<ToolPart>& parts, const std::vector<ProbeStepPart>& stepParts)
    {
        this->clearCurrentObjects();
        m_currentShape = TopoDS_Shape();   // 刀具预览为程序化几何，不参与导出
        m_isMesh = false;

        for (const auto& part : parts)
            this->addColoredPart(part);
        for (const auto& sp : stepParts)
            this->addColoredStepPart(sp);
        if (m_currentObjects.empty())
            return;

        this->applyDisplayModeInternal(int(Mayo::DisplayMode::ShapeShaded));
        this->applyPickSelectionModes();

        m_view->FitAll(0.1, false);
        m_view->ZFitAll();
        m_view->Invalidate();
        this->reportModelMesh(m_currentShape);
    }

    // 把一个探头座 STEP 模型（XCAF 文档）按原始颜色渲染：创建 XCAFPrs_AISObject 还原
    // 多部件颜色，并整体平移到 zOffset（底部对齐其下方部件顶面）。
    void addColoredStepPart(const ProbeStepPart& sp)
    {
        if (sp.model.document.IsNull())
            return;
        const std::vector<Mayo::GraphicsObjectPtr> objects =
            Mayo::createDisplayObjects(sp.model.document);
        if (objects.empty())
            return;

        gp_Trsf trsf;
        trsf.SetTranslation(gp_Vec(0.0, 0.0, sp.zOffset - sp.model.zmin));
        for (const auto& object : objects) {
            if (object.IsNull())
                continue;
            object->SetLocalTransformation(trsf);
            this->addDisplayObject(object);
        }
    }

    // 把一个刀具零件网格化、设金属材质，返回 AIS 对象（不加入任何集合，供 addColoredPart /
    // APT 刀路叠加刀具复用）。
    Mayo::GraphicsObjectPtr makeColoredPartObject(const ToolPart& part)
    {
        TopoDS_Shape shape = part.shape;
        if (shape.IsNull())
            return {};
        if (!Mayo::isMeshShape(shape))
            Mayo::meshShape(shape);

        const Mayo::GraphicsObjectPtr object = Mayo::createDisplayObject(shape);
        if (object.IsNull())
            return {};
        const auto aisShape = Mayo::OccHandle<AIS_Shape>::DownCast(object);
        if (!aisShape.IsNull()) {
            aisShape->SetMaterial(part.material);
            // InteriorColor 与材质扩散色保持一致，仅作兜底（若材质被当作 ASPECT 类型，
            // 渲染颜色取 InteriorColor 而非 DiffuseColor）；正常情况由物理材质的
            // diffuse + specular + shininess 呈现金属光泽。
            aisShape->SetColor(part.color);
            aisShape->SetTransparency(part.transparency);
        }
        return object;
    }

    // 把一个刀具零件网格化、设金属材质后加入场景（不透明，边线由显示模式统一绘制）。
    void addColoredPart(const ToolPart& part)
    {
        const Mayo::GraphicsObjectPtr object = this->makeColoredPartObject(part);
        if (!object.IsNull())
            this->addDisplayObject(object);
    }

    // 在渲染线程应用显示模式（int → Mayo::DisplayMode，按对象类型过滤不适用项），
    // 并把生效后的模式/类型写回 GUI 线程（即使选择不适用也会回写，让下拉框回弹）。
    void applyDisplayModeInternal(int mode)
    {
        if (m_currentObjects.empty())
            return;
        if (mode < 0 || mode > int(Mayo::DisplayMode::MeshShrink))
            return;

        const Mayo::DisplayMode dm = Mayo::DisplayMode(mode);

        // 逐对象应用显示模式：Mayo::applyDisplayMode 内部按对象类型过滤不适用项
        // （形状对象忽略网格模式、网格对象忽略形状模式）。多模型场景可能同时含
        // 形状与网格对象，不能用单一 m_isMesh 标志一刀切 —— 否则当选中模型与
        // 其余模型类型不一致时，另一类模型就永远切不动显示模式。
        for (const auto& object : m_currentObjects)
            Mayo::applyDisplayMode(object, dm);

        // 生效模式按首个对象（选中模型）读取；同类型对象模式同步，读取一个即可。
        const int effective = int(Mayo::currentDisplayMode(m_currentObjects.front()));
        m_activeDisplayMode = effective;
        this->reportDisplayMode(effective);
        this->reportIsMesh(m_isMesh);
    }

    // 在渲染线程切换拾取模式（无 / 体 / 面 / 边 / 点）：更新本渲染器的拾取模式，
    // 重新激活各显示对象的对应选择模式，并把生效模式写回 GUI 线程供下拉框回显。
    void applyPickModeInternal(int mode)
    {
        if (mode < 0 || mode > int(GraphicsViewport::PickPoint))
            return;
        m_pickMode = mode;
        this->applyPickSelectionModes();
        this->reportPickMode(m_pickMode);
    }

    // 清空所有模型对象当前激活的选择模式，再按 m_pickMode 激活对应模式（体/面/边/点）。
    // 同时清掉已固定的选中项，避免切换模式后残留上一种模式的高亮。
    void applyPickSelectionModes()
    {
        if (m_currentObjects.empty())
            return;

        for (const auto& object : m_currentObjects)
            m_scene->deactivateObjectSelection(object);
        m_scene->clearSelection();

        const GraphicsViewport::PickMode pick = GraphicsViewport::PickMode(m_pickMode);
        if (pick == GraphicsViewport::PickNone)
            return;

        for (const auto& object : m_currentObjects) {
            const int selMode = pickSelectionMode(object, pick);
            if (selMode >= 0)
                m_scene->activateObjectSelection(object, selMode);
        }
    }

    // 把生效的拾取模式跨线程写回 GUI 线程，供拾取下拉框回显
    void reportPickMode(int mode)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, mode]() {
                vp->updatePickMode(mode);
            }, Qt::QueuedConnection);
    }

    // 启动后台线程读取模型文件（不阻塞渲染线程）。解析完成后由 applyImportResultIfReady()
    // 在渲染线程应用结果。支持 STEP/IGES/BRep/STL/OBJ/PLY/VRML（按扩展名自动识别）。
    void startImport(const QString& path)
    {
        // 同一时刻只允许一个导入
        {
            std::lock_guard<std::mutex> lock(m_importMutex);
            if (m_importBusy)
                return;
            m_importBusy = true;
            m_importReady = false;
        }

        // 一次性捕获工作线程所需数据（m_viewport 在渲染线程写入，拷贝出来避免数据竞争）
        GraphicsViewport* viewport = m_viewport;
        // OCCT 7.8 的窄字符文件 API 在 Windows 下期望 UTF-8（内部经 _wfopen 转 UTF-16），
        // 故用 toUtf8()；用 toLocal8Bit()（GBK）会导致含中文的路径被误判为无效 UTF-8 而打不开文件。
        const std::string utf8Path = path.toUtf8().toStdString();
        const QString fileName = QFileInfo(path).fileName();

        // 上一轮导入线程（若尚未回收）先回收
        if (m_importThread.joinable())
            m_importThread.join();

        m_importThread = std::thread([this, viewport, utf8Path, fileName]() {
            TopoDS_Shape shape;
            Mayo::OccHandle<TDocStd_Document> document;
            std::string error;
            try {
                const Mayo::ShapeFormat format = Mayo::shapeFormatFromFileName(utf8Path);
                // 进度回调运行在后台线程：经 QueuedConnection 写回 GUI 线程更新进度条
                const auto reportProgress = [viewport](double p) {
                    if (viewport)
                        QMetaObject::invokeMethod(viewport, [vp = viewport, p]() {
                            vp->setImportProgress(p);
                        }, Qt::QueuedConnection);
                };

                // STEP/IGES 走 XCAF 读取以保留模型原始颜色；其余格式走裸几何读取。
                if (format == Mayo::ShapeFormat::Step || format == Mayo::ShapeFormat::Iges) {
                    document = Mayo::ShapeReader::readXcafDocument(
                        utf8Path, format, &shape, &error, reportProgress);
                }
                else {
                    shape = Mayo::ShapeReader::read(utf8Path, format, &error, reportProgress);
                }

                // 预三角化（对齐 Mayo）：显示对象关闭自动三角化、按三角化计算等值线，
                // 这里在后台线程先算好三角剖分，避免渲染线程阻塞，并让「着色带边」的
                // 边线/轮廓线由连续三角化计算而非原始曲面上的破碎线段（虚线）。
                // 网格型（STL/OBJ/PLY）自带三角化，跳过（其面没有底层曲面，无需也不应重算）。
                if (document.IsNull()) {
                    if (!shape.IsNull() && !Mayo::isMeshShape(shape))
                        Mayo::meshShape(shape);
                }
                else {
                    Mayo::meshDocument(document);
                }
            }
            catch (const std::exception& e) {
                error = e.what();
            }
            catch (...) {
                error = "未知异常";
            }

            {
                std::lock_guard<std::mutex> lock(m_importMutex);
                m_importedShape = shape;
                m_importedDocument = document;
                m_importedError = std::move(error);
                m_importedFileName = fileName;
                m_importReady = true;
            }

            // 请求一次重绘，让渲染线程在下一次 render() 中应用结果
            if (viewport)
                QMetaObject::invokeMethod(viewport, [vp = viewport]() {
                    vp->update();
                }, Qt::QueuedConnection);
        });
    }

    // 渲染线程每帧调用：若后台读取已完成，应用结果并回写状态栏。
    void applyImportResultIfReady()
    {
        TopoDS_Shape shape;
        Mayo::OccHandle<TDocStd_Document> document;
        std::string error;
        QString fileName;
        {
            std::lock_guard<std::mutex> lock(m_importMutex);
            if (!m_importReady)
                return;
            shape = m_importedShape;
            document = m_importedDocument;
            error = m_importedError;
            fileName = m_importedFileName;
            m_importedShape = TopoDS_Shape();   // 释放句柄
            m_importedDocument = Mayo::OccHandle<TDocStd_Document>();
            m_importedError.clear();
            m_importedFileName.clear();
            m_importReady = false;
            m_importBusy = false;
        }

        // 结束后隐藏进度条（成功/失败都先归 -1；结果文字随后由 reportImportStatus 给出）
        this->reportProgress(-1.0);

        if (document.IsNull() && shape.IsNull()) {
            const QString msg = QStringLiteral("导入失败：%1（%2）")
                .arg(fileName, QString::fromStdString(error));
            qWarning("Model import failed: %s (%s)", qUtf8Printable(fileName), error.c_str());
            this->reportImportStatus(msg);
            return;
        }

        if (!this->addImportedModel(fileName, shape, document)) {
            const QString msg = QStringLiteral("导入失败：%1（未生成可显示几何）").arg(fileName);
            qWarning("Model import failed (no display geometry): %s", qUtf8Printable(fileName));
            this->reportImportStatus(msg);
            return;
        }
        this->reportImportStatus(QStringLiteral("已导入：%1").arg(fileName));
    }

    // 导出当前几何到指定文件（渲染线程内执行），并把结果写回状态栏。
    void exportFile(const QString& path)
    {
        const QString fileName = QFileInfo(path).fileName();
        if (m_currentShape.IsNull()) {
            this->reportExportStatus(QStringLiteral("导出失败：没有可导出的模型"));
            return;
        }

        std::string error;
        const bool ok = Mayo::ShapeWriter::write(
            m_currentShape, path.toUtf8().constData(), &error);
        if (!ok) {
            const QString msg = QStringLiteral("导出失败：%1（%2）")
                .arg(fileName, QString::fromStdString(error));
            qWarning("Model export failed: %s (%s)", qUtf8Printable(path), error.c_str());
            this->reportExportStatus(msg);
            return;
        }
        this->reportExportStatus(QStringLiteral("已导出：%1").arg(fileName));
    }

    // 把导入结果消息跨线程写回 GUI 线程（经 QueuedConnection，避免在渲染线程直接改 QML 属性）
    void reportImportStatus(const QString& msg)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, msg]() {
                vp->setImportStatus(msg);
            }, Qt::QueuedConnection);
    }

    // 把导出结果消息跨线程写回 GUI 线程
    void reportExportStatus(const QString& msg)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, msg]() {
                vp->setExportStatus(msg);
            }, Qt::QueuedConnection);
    }

    // 把导入进度（-1 = 隐藏，0..1 = 进行中）跨线程写回 GUI 线程，供状态栏进度条显示
    void reportProgress(qreal p)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, p]() {
                vp->setImportProgress(p);
            }, Qt::QueuedConnection);
    }

    // 把生效的显示模式跨线程写回 GUI 线程，供显示模式下拉框回显
    void reportDisplayMode(int mode)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, mode]() {
                vp->updateDisplayMode(mode);
            }, Qt::QueuedConnection);
    }

    // 把当前模型类型（网格/实体）跨线程写回 GUI 线程
    void reportIsMesh(bool mesh)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, mesh]() {
                vp->updateIsMeshModel(mesh);
            }, Qt::QueuedConnection);
    }

    // 把「模型已添加/可见性变化/选中变化」跨线程写回 GUI 线程，供「模型」树刷新
    void reportModelAdded(int id, const QString& name)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, id, name]() {
                vp->addModelEntry(id, name);
            }, Qt::QueuedConnection);
    }
    void reportModelVisible(int id, bool visible)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, id, visible]() {
                vp->updateModelVisible(id, visible);
            }, Qt::QueuedConnection);
    }
    void reportModelSelected(int id)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, id]() {
                vp->updateModelSelected(id);
            }, Qt::QueuedConnection);
    }

    // —— CAM 毛坯设置：一次性拾取模型 → 计算包围盒 → 写回 GUI ——

    // 拾取 owner 对应的模型 id（按 owner->Selectable() 与模型显示对象指针比对）。
    int modelIdForOwner(const Mayo::GraphicsOwnerPtr& owner)
    {
        if (owner.IsNull())
            return 0;
        const auto selectable = Mayo::OccHandle<AIS_InteractiveObject>::DownCast(owner->Selectable());
        if (selectable.IsNull())
            return 0;
        for (const auto& m : m_models) {
            for (const auto& o : m.objects) {
                if (!o.IsNull() && o.get() == selectable.get())
                    return m.id;
            }
        }
        return 0;
    }

    void reportStockBounds(const QVariantMap& bounds)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, bounds]() {
                vp->updateStockBounds(bounds);
            }, Qt::QueuedConnection);
    }

    void reportStockCommitted(int id, const QString& name)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, id, name]() {
                vp->addStockEntry(id, name);
            }, Qt::QueuedConnection);
    }

    // 进入一次性拾取模式：临时把拾取模式切到「体」选择，保存原模式，拾取结束后恢复。
    void armStockPickInternal()
    {
        m_stockPickArmed = true;
        m_stockPrevPickMode = m_pickMode;
        m_stockPickNeedsRestore = true;
        m_pickMode = int(GraphicsViewport::PickBody);
        this->applyPickSelectionModes();
        this->reportPickMode(m_pickMode);
        m_view->Invalidate();
    }

    void disarmStockPickInternal()
    {
        m_stockPickArmed = false;
        if (m_stockPickNeedsRestore) {
            m_stockPickNeedsRestore = false;
            m_pickMode = m_stockPrevPickMode;
            this->applyPickSelectionModes();
            this->reportPickMode(m_pickMode);
            m_view->Invalidate();
        }
    }

    // 拾取完成：把 owner 对应模型的包围盒写回 GUI 并解除拾取模式。返回是否命中模型。
    bool finishStockPick(const Mayo::GraphicsOwnerPtr& owner)
    {
        const int id = this->modelIdForOwner(owner);
        this->disarmStockPickInternal();
        if (id == 0)
            return false;
        const ModelEntry* model = this->findModel(id);
        if (!model || model->shape.IsNull())
            return false;
        Bnd_Box box;
        // 用 AddOptimal 按真实曲面（useTriangulation=false）求最小包围盒：
        //  - BRepBndLib::Add 的三角化模式（默认）用内接网格，曲面处偏小；
        //  - BRepBndLib::Add 的精确模式用未裁剪曲面的 UV 包围盒，B 样条面会明显偏大。
        // useShapeTolerance=true 把面公差计入，避免包围盒与模型表面恰好共面。
        BRepBndLib::AddOptimal(model->shape, box, Standard_False, Standard_True);
        if (box.IsVoid()) {
            // 网格型（STL/OBJ/PLY）只有三角化、无底层曲面，AddOptimal 返回空盒，回退到三角化包围盒。
            BRepBndLib::Add(model->shape, box, Standard_True);
        }
        if (box.IsVoid())
            return false;
        const gp_Pnt lo = box.CornerMin();
        const gp_Pnt hi = box.CornerMax();
        QVariantMap bounds;
        bounds[QStringLiteral("minX")] = lo.X();
        bounds[QStringLiteral("minY")] = lo.Y();
        bounds[QStringLiteral("minZ")] = lo.Z();
        bounds[QStringLiteral("maxX")] = hi.X();
        bounds[QStringLiteral("maxY")] = hi.Y();
        bounds[QStringLiteral("maxZ")] = hi.Z();
        this->reportStockBounds(bounds);
        m_view->Invalidate();
        return true;
    }

    // —— CAM 加工坐标系（三面法）：一次性拾取模型平面 → 取法向与拾取点 → 创建三轴显示 ——

    // 进入一次性「拾取平面」模式：临时把拾取模式切到「面」选择，保存原模式，拾取结束后恢复。
    void armMcsPickInternal()
    {
        if (m_mcsPickArmed)
            return;
        m_mcsPickArmed = true;
        m_mcsPickPrevPickMode = m_pickMode;
        m_mcsPickNeedsRestore = true;
        m_pickMode = int(GraphicsViewport::PickFace);
        this->applyPickSelectionModes();
        this->reportPickMode(m_pickMode);
        m_view->Invalidate();
    }

    void disarmMcsPickInternal()
    {
        m_mcsPickArmed = false;
        if (m_mcsPickNeedsRestore) {
            m_mcsPickNeedsRestore = false;
            m_pickMode = m_mcsPickPrevPickMode;
            this->applyPickSelectionModes();
            this->reportPickMode(m_pickMode);
            m_view->Invalidate();
        }
    }

    void reportFacePicked(const QVariantMap& face)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, face]() {
                vp->updateFacePicked(face);
            }, Qt::QueuedConnection);
    }

    // 拾取完成：从被选中的面取平面法向（按面朝向取外法向）与拾取点，写回 GUI 并解除拾取模式。
    // 只接受实体模型的平面面（BRep 平面）；非平面 / 网格面写回明确错误。
    bool finishMcsPick(const Mayo::GraphicsOwnerPtr& owner, int px, int py)
    {
        this->disarmMcsPickInternal();

        QVariantMap result;
        result[QStringLiteral("ok")] = false;
        const auto fail = [this, &result](const QString& msg) {
            result[QStringLiteral("error")] = msg;
            this->reportFacePicked(result);
            m_view->Invalidate();
            return false;
        };

        // 取主选择器的拾取结果：实体 owner（StdSelect_BRepOwner 携带被选中的子形状）。
        Mayo::GraphicsOwnerPtr pickOwner = owner;
        const auto& selector = m_scene->mainSelector();
        if (!selector.IsNull()) {
            selector->Pick(px, py, m_view);
            if (selector->NbPicked() > 0) {
                const auto entity = selector->PickedEntity(1);
                if (!entity.IsNull()) {
                    const auto pickOwnerH = entity->OwnerId();
                    if (!pickOwnerH.IsNull())
                        pickOwner = pickOwnerH;
                }
            }
        }

        const auto brepOwner = Mayo::OccHandle<StdSelect_BRepOwner>::DownCast(pickOwner);
        if (brepOwner.IsNull() || !brepOwner->HasShape())
            return fail(QStringLiteral("未拾取到实体平面（请点击实体模型的平面）"));
        const TopoDS_Shape shape = brepOwner->Shape();
        if (shape.ShapeType() != TopAbs_FACE)
            return fail(QStringLiteral("请拾取模型的平面"));

        const TopoDS_Face face = TopoDS::Face(shape);
        try {
            BRepAdaptor_Surface surf(face);
            if (surf.GetType() != GeomAbs_Plane)
                return fail(QStringLiteral("所选面不是平面，请选择平面"));
            // BRepAdaptor_Surface::Plane() 已包含面自身的 TopLoc_Location（装配/导入定位
            // 都体现在其中），得到的即世界坐标平面；只需再叠加显示对象自身的局部变换
            //（通常为单位变换）。不能再乘一次面定位，否则定位变换会被重复施加。
            gp_Pln worldPln = surf.Plane();
            if (!pickOwner.IsNull() && pickOwner->HasLocation()) {
                const gp_Trsf selTrsf = pickOwner->Location().Transformation();
                if (selTrsf.Form() != gp_Identity)
                    worldPln = worldPln.Transformed(selTrsf);
            }
            gp_Dir normal = worldPln.Axis().Direction();
            // 面的朝向决定法向指向外侧还是内侧（实体外表面通常为 FORWARD/REVERSED 之一）。
            if (face.Orientation() == TopAbs_REVERSED)
                normal.Reverse();
            // 用世界平面上的锚点作为代表点：保证点与法向出自同一坐标系，
            // 不依赖拾取射线返回点所在的坐标系。
            const gp_Pnt planePoint = worldPln.Location();
            result[QStringLiteral("ok")] = true;
            result[QStringLiteral("normal")] =
                QVariantList{ normal.X(), normal.Y(), normal.Z() };
            result[QStringLiteral("point")] =
                QVariantList{ planePoint.X(), planePoint.Y(), planePoint.Z() };
        } catch (const Standard_Failure&) {
            return fail(QStringLiteral("读取平面失败"));
        }
        this->reportFacePicked(result);
        m_view->Invalidate();
        return true;
    }

    // 在渲染线程创建并显示一个加工坐标系（AIS_Trihedron）。
    // 样式与原点坐标系完全一致：着色圆柱轴、无箭头、X 红 / Y 绿 / Z 蓝、
    // ZoomPers 固定像素尺寸（50 逻辑像素，不随视图缩放）、置顶不被模型遮挡；
    // 轴标签为 XM / YM / ZM（区别原点坐标系的 X / Y / Z）。
    // mcs = { origin:[x,y,z], xAxis:[x,y,z], zAxis:[x,y,z] }。
    void addMcsInternal(const QVariantMap& mcs)
    {
        if (!m_scene)
            return;
        const auto readVec = [](const QVariant& value, double& x, double& y, double& z) {
            const QVariantList l = value.toList();
            if (l.size() < 3)
                return false;
            x = l.at(0).toDouble();
            y = l.at(1).toDouble();
            z = l.at(2).toDouble();
            return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
        };
        const QVariantList o = mcs.value(QStringLiteral("origin")).toList();
        if (o.size() < 3)
            return;
        double xAx = 1, xAy = 0, xAz = 0, zAx = 0, zAy = 0, zAz = 1;
        if (!readVec(mcs.value(QStringLiteral("xAxis")), xAx, xAy, xAz) ||
            !readVec(mcs.value(QStringLiteral("zAxis")), zAx, zAy, zAz))
            return;
        try {
            const double dpr = m_input.devicePixelRatio > 0.0 ? m_input.devicePixelRatio : 1.0;
            const gp_Pnt origin(o.at(0).toDouble(), o.at(1).toDouble(), o.at(2).toDouble());
            const gp_Dir xDir(xAx, xAy, xAz);
            const gp_Dir zDir(zAx, zAy, zAz);
            if (std::abs(xDir.Dot(zDir)) > 1e-3)
                return;
            // ZoomPers 的 worldView = Orientation * T(anchor) * S(scale)，对象的局部变换再右乘在其后，
            // 因此坐标系的放置原点必须留在局部零点，否则会被 S(scale) 二次缩放偏移
            // （显示位置变成 anchor + scale*origin）。轴向由 zDir/xDir 决定，位置完全交给 anchor。
            const gp_Ax2 ax(gp_Pnt(0.0, 0.0, 0.0), zDir, xDir);
            auto tri = Mayo::makeOccHandle<AIS_Trihedron>(
                Mayo::makeOccHandle<Geom_Axis2Placement>(ax));
            // 样式对齐原点坐标系（addOriginTrihedron）：着色、无箭头、像素固定尺寸、置顶。
            tri->SetDatumDisplayMode(Prs3d_DM_Shaded);
            tri->SetDrawArrows(false);
            tri->SetTransformPersistence(
                new Graphic3d_TransformPers(Graphic3d_TMF_ZoomPers, origin));
            tri->SetSize(50.0 * dpr);
            tri->SetZLayer(Graphic3d_ZLayerId_Topmost);

            // 轴标签：XM / YM / ZM。
            tri->SetLabel(Prs3d_DatumParts_XAxis, TCollection_ExtendedString("XM"));
            tri->SetLabel(Prs3d_DatumParts_YAxis, TCollection_ExtendedString("YM"));
            tri->SetLabel(Prs3d_DatumParts_ZAxis, TCollection_ExtendedString("ZM"));

            // 三轴配色与原点坐标系 / 视图立方体一致：X 红 / Y 绿 / Z 蓝。
            const Prs3d_DatumParts axisParts[3] = {
                Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis
            };
            const Quantity_Color axisColors[3] = {
                Quantity_Color(Quantity_NOC_RED2),
                Quantity_Color(Quantity_NOC_GREEN2),
                Quantity_Color(Quantity_NOC_BLUE2)
            };
            tri->Attributes()->SetOwnDatumAspects();
            const auto& datum = tri->Attributes()->DatumAspect();
            if (!datum.IsNull()) {
                datum->SetAttribute(Prs3d_DatumAttribute_ShadingTubeRadiusPercent, 0.02);
                for (int i = 0; i < 3; ++i) {
                    const auto& axisShading = datum->ShadingAspect(axisParts[i]);
                    if (!axisShading.IsNull())
                        axisShading->SetColor(axisColors[i]);
                    const auto& axisLine = datum->LineAspect(axisParts[i]);
                    if (!axisLine.IsNull()) {
                        axisLine->SetColor(axisColors[i]);
                        axisLine->SetWidth(2.0);
                    }
                }
            }
            this->addNonSelectableObject(tri);
            m_mcsObjects.push_back(tri);
            m_view->Invalidate();
        } catch (const Standard_Failure&) {
            // 退化参数（法向共线等）时忽略，保持视口存活。
        }
    }

    // 设置毛坯包围体外观：半透明浅蓝 + 黑色边界线；高亮时改为更实、琥珀色 + 加粗边线。
    void applyStockAppearance(const Mayo::GraphicsObjectPtr& obj, bool selected)
    {
        if (obj.IsNull())
            return;
        if (selected) {
            obj->SetColor(Quantity_Color(0.95f, 0.62f, 0.18f, Quantity_TOC_RGB));
            obj->SetTransparency(0.15);
        } else {
            obj->SetColor(Quantity_Color(0.42f, 0.60f, 0.80f, Quantity_TOC_RGB));
            obj->SetTransparency(0.5);
        }
        // SetColor / SetTransparency 会重置 FaceBoundary；重新断言带边显示（边界线）。
        obj->Attributes()->SetFaceBoundaryDraw(true);
        const auto edgeAspect = Mayo::makeOccHandle<Prs3d_LineAspect>(
            Quantity_NOC_BLACK, Aspect_TOL_SOLID, selected ? 2.0 : 1.0);
        obj->Attributes()->SetFaceBoundaryAspect(edgeAspect);
    }

    // 生成毛坯包围体实体（不含尺寸标注）：mode 0=包围块（中心 cx,cy,cz + 尺寸 sx,sy,sz），
    // mode 1=包围圆柱体（中心 + 直径 d + 高度 h，轴沿 Z）。
    Mayo::GraphicsObjectPtr makeStockSolid(const QVariantMap& p)
    {
        const int mode = p.value(QStringLiteral("mode")).toInt();
        const double cx = p.value(QStringLiteral("cx")).toDouble();
        const double cy = p.value(QStringLiteral("cy")).toDouble();
        const double cz = p.value(QStringLiteral("cz")).toDouble();

        TopoDS_Shape solid;
        if (mode == 1) {
            const double d = p.value(QStringLiteral("d")).toDouble();
            const double h = p.value(QStringLiteral("h")).toDouble();
            if (!std::isfinite(d) || !std::isfinite(h) || d <= 0.0 || h <= 0.0)
                return {};
            try {
                gp_Ax2 axis(gp_Pnt(cx, cy, cz - h / 2.0), gp_Dir(0.0, 0.0, 1.0));
                solid = BRepPrimAPI_MakeCylinder(axis, d / 2.0, h).Solid();
            } catch (const Standard_Failure&) { return {}; }
        } else {
            const double sx = p.value(QStringLiteral("sx")).toDouble();
            const double sy = p.value(QStringLiteral("sy")).toDouble();
            const double sz = p.value(QStringLiteral("sz")).toDouble();
            if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz) ||
                sx <= 0.0 || sy <= 0.0 || sz <= 0.0)
                return {};
            try {
                gp_Pnt corner(cx - sx / 2.0, cy - sy / 2.0, cz - sz / 2.0);
                solid = BRepPrimAPI_MakeBox(corner, sx, sy, sz).Solid();
            } catch (const Standard_Failure&) { return {}; }
        }
        if (solid.IsNull())
            return {};

        // 用 makeOccHandle 持有句柄（引用计数 1）再传给 applyStockAppearance；
        // 若传裸指针 new AIS_Shape(solid)，applyStockAppearance 的 const GraphicsObjectPtr&
        // 形参会构造一个临时句柄（计数 0→1），函数返回时析构到 0 直接 delete，返回的就是悬垂指针，
        // 后续 addObject→GetDefModes 读取已释放的 myDrawer 崩溃。
        auto ais = Mayo::makeOccHandle<AIS_Shape>(solid);
        ais->SetDisplayMode(AIS_Shaded);
        this->applyStockAppearance(ais, false);
        return ais;
    }

    // 尺寸标注虚线：AIS_Line（虚线线型，深蓝灰，置于最上层避免被模型/毛坯遮挡）。
    Mayo::GraphicsObjectPtr makeDimLine(const gp_Pnt& a, const gp_Pnt& b)
    {
        if (a.Distance(b) < Precision::Confusion())
            return {};
        try {
            auto line = new AIS_Line(new Geom_CartesianPoint(a), new Geom_CartesianPoint(b));
            const auto aspect = Mayo::makeOccHandle<Prs3d_LineAspect>(
                Quantity_Color(0.10f, 0.30f, 0.45f, Quantity_TOC_RGB), Aspect_TOL_DASH, 1.2);
            line->Attributes()->SetLineAspect(aspect);
            line->SetZLayer(Graphic3d_ZLayerId_Topmost);
            return line;
        } catch (const Standard_Failure&) { return {}; }
    }

    // 尺寸数字标注：置于尺寸线中点，水平居中、深蓝。
    Mayo::GraphicsObjectPtr makeDimText(const gp_Pnt& pos, const QString& text)
    {
        try {
            auto label = new AIS_TextLabel();
            label->SetText(TCollection_ExtendedString(text.toUtf8().constData(), true));
            label->SetPosition(pos);
            label->SetHJustification(Graphic3d_HTA_CENTER);
            label->SetVJustification(Graphic3d_VTA_BOTTOM);
            label->SetColor(Quantity_Color(0.10f, 0.30f, 0.45f, Quantity_TOC_RGB));
            label->SetHeight(14.0);
            label->SetZLayer(Graphic3d_ZLayerId_Topmost);
            return label;
        } catch (const Standard_Failure&) { return {}; }
    }

    // 生成毛坯尺寸标注（具有测量意义）：包围圆柱体在顶面画直径虚线（Ød 居中）+ 右侧高度虚线；
    // 包围块在顶面前角画 X/Y/Z 三根虚线尺寸。全部置于顶层层、随 3D 锚点投影。
    void makeStockDimensions(const QVariantMap& p, std::vector<Mayo::GraphicsObjectPtr>& out)
    {
        const double cx = p.value(QStringLiteral("cx")).toDouble();
        const double cy = p.value(QStringLiteral("cy")).toDouble();
        const double cz = p.value(QStringLiteral("cz")).toDouble();
        const int mode = p.value(QStringLiteral("mode")).toInt();

        const auto push = [&out](Mayo::GraphicsObjectPtr o) {
            if (!o.IsNull())
                out.push_back(o);
        };

        if (mode == 1) {
            const double d = p.value(QStringLiteral("d")).toDouble();
            const double h = p.value(QStringLiteral("h")).toDouble();
            if (!std::isfinite(d) || !std::isfinite(h) || d <= 0.0 || h <= 0.0)
                return;
            const double zTop = cz + h / 2.0 + 8.0;
            push(makeDimLine(gp_Pnt(cx - d / 2.0, cy, zTop), gp_Pnt(cx + d / 2.0, cy, zTop)));
            push(makeDimText(gp_Pnt(cx, cy, zTop), QStringLiteral("Ø%1").arg(d, 0, 'f', 1)));
            const double xSide = cx + d / 2.0 + 8.0;
            push(makeDimLine(gp_Pnt(xSide, cy, cz - h / 2.0), gp_Pnt(xSide, cy, cz + h / 2.0)));
            push(makeDimText(gp_Pnt(xSide, cy, cz), QString::number(h, 'f', 1)));
        } else {
            const double sx = p.value(QStringLiteral("sx")).toDouble();
            const double sy = p.value(QStringLiteral("sy")).toDouble();
            const double sz = p.value(QStringLiteral("sz")).toDouble();
            if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz) ||
                sx <= 0.0 || sy <= 0.0 || sz <= 0.0)
                return;
            const double x0 = cx - sx / 2.0, x1 = cx + sx / 2.0;
            const double y0 = cy - sy / 2.0, y1 = cy + sy / 2.0;
            const double z0 = cz - sz / 2.0, z1 = cz + sz / 2.0;
            const double zT = z1 + 8.0;
            push(makeDimLine(gp_Pnt(x0, y1, zT), gp_Pnt(x1, y1, zT)));
            push(makeDimText(gp_Pnt(cx, y1, zT), QString::number(sx, 'f', 1)));
            push(makeDimLine(gp_Pnt(x1, y0, zT), gp_Pnt(x1, y1, zT)));
            push(makeDimText(gp_Pnt(x1, cy, zT), QString::number(sy, 'f', 1)));
            push(makeDimLine(gp_Pnt(x1, y1, z0), gp_Pnt(x1, y1, z1)));
            push(makeDimText(gp_Pnt(x1, y1, cz), QString::number(sz, 'f', 1)));
        }
    }

    void clearStockInternal()
    {
        if (!m_scene)
            return;
        if (!m_stockShape.IsNull()) {
            m_scene->eraseObject(m_stockShape);
            m_stockShape = Mayo::GraphicsObjectPtr();
        }
        for (const auto& o : m_stockDimensions) {
            if (!o.IsNull())
                m_scene->eraseObject(o);
        }
        m_stockDimensions.clear();
        m_view->Invalidate();
    }

    void setStockShapeInternal(const QVariantMap& p, bool showDims)
    {
        if (!m_scene)
            return;
        this->clearStockInternal();
        Mayo::GraphicsObjectPtr solid = this->makeStockSolid(p);
        if (solid.IsNull())
            return;
        addNonSelectableObject(solid);
        m_stockShape = solid;

        if (showDims)
            this->makeStockDimensions(p, m_stockDimensions);
        for (const auto& o : m_stockDimensions)
            addNonSelectableObject(o);
        m_view->Invalidate();
    }

    // 把当前预览毛坯固化为一个「已创建毛坯」：登记到 m_createdStocks 并回写 GUI 树，清空预览。
    void commitStockInternal()
    {
        if (m_stockShape.IsNull())
            return;
        const int id = m_nextStockId++;
        const QString name = QStringLiteral("毛坯 %1").arg(id);
        StockEntry entry;
        entry.id = id;
        entry.name = name;
        entry.object = m_stockShape;
        entry.selected = false;
        m_createdStocks.push_back(entry);
        m_stockShape = Mayo::GraphicsObjectPtr();
        m_stockDimensions.clear();
        this->reportStockCommitted(id, name);
        m_view->Invalidate();
    }

    // 高亮某个已创建毛坯（树节点点击）；id 为 0 或无效时取消所有高亮。
    void selectStockInternal(int id)
    {
        m_selectedStockId = id;
        for (auto& entry : m_createdStocks) {
            const bool sel = (entry.id == id);
            if (entry.selected != sel) {
                entry.selected = sel;
                this->applyStockAppearance(entry.object, sel);
            }
        }
        m_view->Invalidate();
    }

    // 清除全部模型与刀路（打开项目时替换几何），并清空 GUI 端「模型」树。
    void clearAllModelsInternal()
    {
        if (!m_scene)
            return;
        for (auto& model : m_models) {
            for (const auto& object : model.objects) {
                if (!object.IsNull())
                    m_scene->eraseObject(object);
            }
        }
        m_models.clear();
        this->clearToolpathInternal();
        this->clearAptToolpathInternal();
        this->clearAptToolInternal();
        this->clearStockInternal();
        for (auto& entry : m_createdStocks) {
            if (!entry.object.IsNull())
                m_scene->eraseObject(entry.object);
        }
        m_createdStocks.clear();
        m_nextStockId = 1;
        m_selectedStockId = 0;
        m_selectedModelId = 0;
        m_nextModelId = 1;
        this->rebuildFlatState();
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport]() {
                vp->resetModelEntries();
                vp->resetStockEntries();
            }, Qt::QueuedConnection);
        m_view->Invalidate();
    }

    // 把折线刀路转换成 AIS 线框对象：cutting 与 rapid 分成两个对象、两种颜色。
    Mayo::GraphicsObjectPtr makeToolpathObject(const QVariantList& polylines, bool rapid,
                                               const Quantity_Color& color, double width)
    {
        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound);
        bool any = false;

        for (const QVariant& value : polylines) {
            const QVariantMap line = value.toMap();
            if (line.value(QStringLiteral("rapid")).toBool() != rapid)
                continue;
            const QVariantList points = line.value(QStringLiteral("points")).toList();
            gp_Pnt previous;
            bool hasPrevious = false;
            for (const QVariant& pointValue : points) {
                const QVariantList coords = pointValue.toList();
                if (coords.size() < 3)
                    continue;
                const double x = coords.at(0).toDouble();
                const double y = coords.at(1).toDouble();
                const double z = coords.at(2).toDouble();
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
                    continue;
                const gp_Pnt point(x, y, z);
                if (hasPrevious && previous.Distance(point) > 1e-9) {
                    try {
                        builder.Add(compound, BRepBuilderAPI_MakeEdge(previous, point).Edge());
                        any = true;
                    } catch (const Standard_Failure&) {
                        // 退化点（NaN/重合）时跳过该段，保持视口存活。
                    }
                }
                previous = point;
                hasPrevious = true;
            }
        }

        if (!any)
            return {};

        auto object = Mayo::makeOccHandle<AIS_Shape>(compound);
        object->SetDisplayMode(AIS_WireFrame);
        object->SetColor(color);
        // 线框边走 Drawer 的 WireAspect（不是 LineAspect），须把 Wire/Line 都设成同一线型/线宽。
        // 给线 aspect 加「线深度偏移」（Aspect_POM_Line）：与模型表面共面的刀路（如面铣顶面）略微
        // 拉向相机避免 z-fighting；同时仍留在默认深度层参与正常深度测试，走到模型背面的刀路会被
        // 模型遮挡（不再放 Topmost 独立深度层贯穿到最前）。
        const auto lineAspect = Mayo::makeOccHandle<Prs3d_LineAspect>(color, Aspect_TOL_SOLID, width);
        lineAspect->Aspect()->SetPolygonOffsets(Aspect_POM_Line, 1.0f, 1.0f);
        object->Attributes()->SetWireAspect(lineAspect);
        object->Attributes()->SetLineAspect(lineAspect);
        return object;
    }

    void clearToolpathInternal()
    {
        if (!m_scene)
            return;
        for (const auto& object : m_toolpathObjects) {
            if (!object.IsNull())
                m_scene->eraseObject(object);
        }
        m_toolpathObjects.clear();
        if (m_view)
            m_view->Invalidate();
    }

    void applyToolpathInternal(const QVariantList& polylines)
    {
        if (!m_scene)
            return;
        this->clearToolpathInternal();
        if (polylines.isEmpty())
            return;

        // 切削段蓝色、快速移动浅灰；线宽略粗以便在模型上可直接辨认。
        const auto cutting = this->makeToolpathObject(
            polylines, false, Quantity_Color(0.18, 0.43, 0.82, Quantity_TOC_RGB), 2.2);
        const auto rapid = this->makeToolpathObject(
            polylines, true, Quantity_Color(0.63, 0.66, 0.70, Quantity_TOC_RGB), 1.0);

        for (const auto& object : {cutting, rapid}) {
            if (object.IsNull())
                continue;
            m_scene->addObject(object, Mayo::GraphicsScene::AddObjectDisableSelectionMode);
            m_toolpathObjects.push_back(object);
        }
        m_view->Invalidate();
    }

    // 把单个 APT/CLS 刀路段转换成一个 AIS_Shape 线框对象：直线为直边，圆弧保留真圆弧
    // （GC_MakeArcOfCircle 由起/中/终三点构造，避免在视口侧复刻内核 arcBasis 的基向量约定）。
    // 一段一个对象：仿真渐进显示时逐段切可见性即可，不必每帧整条重建。
    Mayo::GraphicsObjectPtr makeAptSegmentObject(const QVariantMap& seg)
    {
        const auto pointOf = [](const QVariantMap& m, const QString& key) -> std::optional<gp_Pnt> {
            const QVariantList c = m.value(key).toList();
            if (c.size() < 3)
                return std::nullopt;
            const double x = c.at(0).toDouble();
            const double y = c.at(1).toDouble();
            const double z = c.at(2).toDouble();
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
                return std::nullopt;
            return gp_Pnt(x, y, z);
        };

        const QString kind = seg.value(QStringLiteral("kind")).toString();

        // 默认亮青色（切削）；颜色来自 CamController 按运动类型生成的 motionDisplayColor。
        Quantity_Color color(0.0, 1.0, 1.0, Quantity_TOC_RGB);
        const QVariantList rgb = seg.value(QStringLiteral("color")).toList();
        if (rgb.size() >= 3) {
            const double r = rgb.at(0).toDouble();
            const double g = rgb.at(1).toDouble();
            const double b = rgb.at(2).toDouble();
            if (std::isfinite(r) && std::isfinite(g) && std::isfinite(b))
                color = Quantity_Color(r, g, b, Quantity_TOC_RGB);
        }

        TopoDS_Edge edge;
        try {
            if (kind == QLatin1String("arc")) {
                const auto s = pointOf(seg, QStringLiteral("start"));
                const auto m = pointOf(seg, QStringLiteral("mid"));
                const auto e = pointOf(seg, QStringLiteral("end"));
                if (!s || !m || !e)
                    return {};
                GC_MakeArcOfCircle arcMaker(*s, *m, *e);
                if (!arcMaker.IsDone())
                    return {};
                edge = BRepBuilderAPI_MakeEdge(arcMaker.Value()).Edge();
            } else {
                const auto s = pointOf(seg, QStringLiteral("start"));
                const auto e = pointOf(seg, QStringLiteral("end"));
                if (!s || !e || s->Distance(*e) <= 1e-9)
                    return {};
                edge = BRepBuilderAPI_MakeEdge(*s, *e).Edge();
            }
        } catch (const Standard_Failure&) {
            // 退化几何（三点共线/重合）跳过该段，保持视口存活（见 occ-render-thread-exception）。
            return {};
        }
        if (edge.IsNull())
            return {};

        BRep_Builder builder;
        TopoDS_Compound compound;
        builder.MakeCompound(compound);
        builder.Add(compound, edge);

        auto object = Mayo::makeOccHandle<AIS_Shape>(compound);
        object->SetDisplayMode(AIS_WireFrame);
        object->SetColor(color);
        // 过渡刀路（快速/接近）用虚线，其余实线；线宽加粗以便在模型上直接辨认。
        // 注意：AIS_Shape 线框边的线型/线宽走 Drawer 的 WireAspect（SetColor 会把颜色同步进
        // Wire/Line 两个 aspect，但只设 LineAspect 时线框仍用默认实线 + 1px 宽，虚线/加粗不生效）。
        // 这里把 Wire/Line 两个 aspect 都设成同一线型/线宽，确保生效。
        const bool dashed = seg.value(QStringLiteral("dashed")).toBool();
        const Aspect_TypeOfLine lineType = dashed ? Aspect_TOL_DASH : Aspect_TOL_SOLID;
        const auto lineAspect = Mayo::makeOccHandle<Prs3d_LineAspect>(color, lineType, 4.0);
        // 给线 aspect 加「线深度偏移」（Aspect_POM_Line）：与模型表面共面的刀路略微拉向相机避免
        // z-fighting；同时仍留在默认深度层参与正常深度测试，走到模型背面的刀路会被模型遮挡
        // （不再放 Topmost 独立深度层贯穿到最前）。
        lineAspect->Aspect()->SetPolygonOffsets(Aspect_POM_Line, 1.0f, 1.0f);
        object->Attributes()->SetWireAspect(lineAspect);
        object->Attributes()->SetLineAspect(lineAspect);
        return object;
    }

    void clearAptToolpathInternal()
    {
        if (!m_scene)
            return;
        for (const auto& object : m_aptSegmentObjects) {
            if (!object.IsNull())
                m_scene->eraseObject(object);
        }
        m_aptSegmentObjects.clear();
        if (!m_aptPartialObject.IsNull()) {
            m_scene->eraseObject(m_aptPartialObject);
            m_aptPartialObject = {};
        }
        m_aptRevealedCount = 0;
        if (m_view)
            m_view->Invalidate();
    }

    // 导入 / 非仿真：逐段建对象并全部显示（每段一个对象，供仿真渐进显示复用）。
    void applyAptToolpathInternal(const QVariantList& segments)
    {
        if (!m_scene)
            return;
        this->clearAptToolpathInternal();
        if (segments.isEmpty())
            return;

        for (const QVariant& value : segments) {
            const QVariantMap seg = value.toMap();
            const auto object = this->makeAptSegmentObject(seg);
            if (object.IsNull())
                continue;
            m_scene->addObject(object, Mayo::GraphicsScene::AddObjectDisableSelectionMode);
            m_aptSegmentObjects.push_back(object);
        }
        m_aptRevealedCount = static_cast<int>(m_aptSegmentObjects.size());   // 导入/恢复完整刀路：全部可见
        m_view->Invalidate();
    }

    // 仿真渐进显示：只显示前 fullCount 段（逐段切可见性，已建好的对象直接 Display/Erase，
    // 不重建几何）；当前段按刀具位置画一个部分段对象，每帧只重建这一条边。
    // 增量切换：只 Display/Erase 与上一帧相比发生变化的那几段，避免每帧对全部 N 段逐个
    // Display/Erase（这是仿真卡顿的主要来源之一）。
    void revealAptToolpathInternal(int fullCount, const QVariantMap& partial)
    {
        if (!m_scene)
            return;
        const int n = static_cast<int>(m_aptSegmentObjects.size());
        const int target = std::clamp(fullCount, 0, n);

        if (target > m_aptRevealedCount) {
            for (int i = m_aptRevealedCount; i < target; ++i)
                m_scene->setObjectVisible(m_aptSegmentObjects[i], true);
        } else if (target < m_aptRevealedCount) {
            for (int i = target; i < m_aptRevealedCount; ++i)
                m_scene->setObjectVisible(m_aptSegmentObjects[i], false);
        }
        m_aptRevealedCount = target;

        if (!m_aptPartialObject.IsNull()) {
            m_scene->eraseObject(m_aptPartialObject);
            m_aptPartialObject = {};
        }
        if (!partial.isEmpty()) {
            m_aptPartialObject = this->makeAptSegmentObject(partial);
            if (!m_aptPartialObject.IsNull())
                m_scene->addObject(m_aptPartialObject,
                                   Mayo::GraphicsScene::AddObjectDisableSelectionMode);
        }
        m_view->Invalidate();
    }

    void clearAptToolInternal()
    {
        if (!m_scene)
            return;
        for (const auto& object : m_aptToolObjects) {
            if (!object.IsNull())
                m_scene->eraseObject(object);
        }
        m_aptToolObjects.clear();
        if (m_view)
            m_view->Invalidate();
    }

    // 在 APT 刀路起点叠加显示刀具模型：按 kind/params 生成刀具零件（makeToolParts），整体平移
    // 到刀尖位置 (x,y,z)（刀具几何以刀尖为 z=0、沿 +Z 向上），累加到场景而不清除模型/刀路。
    // 空 kind 仅清除上一次叠加的刀具。
    void applyAptToolInternal(const QString& kind, const QVariantMap& params,
                              double x, double y, double z,
                              double i, double j, double k)
    {
        if (!m_scene)
            return;
        this->clearAptToolInternal();
        if (kind.isEmpty())
            return;

        std::vector<ToolPart> parts;
        try {
            parts = makeToolParts(kind, params);
        } catch (const Standard_Failure&) {
            // 参数组合产生退化几何时跳过，保持视口存活（见 occ-render-thread-exception）。
            return;
        }
        if (parts.empty())
            return;

        // 刀尖点对齐：刀具零件以刀尖为原点沿 +Z 向上建模，但球头刀的球心在 z=0、刀尖在 -R
        // （partsMinZ 为负）。整体上移 -minZ 让刀尖落在 z=0，再绕原点把 +Z 刀轴转到 (i,j,k)、
        // 最后平移到刀位点，保证刀尖（而非刀心/刀体）落在 GOTO 上且刀轴随刀路朝向；
        // 仿真每帧用同样的变换移动（见 moveAptToolInternal）。
        m_aptToolTipOffsetZ = partsMinZ(parts);
        const gp_Trsf trsf = makeAptToolTrsf(x, y, z, i, j, k, m_aptToolTipOffsetZ);
        for (auto& part : parts) {
            if (part.shape.IsNull())
                continue;
            // 刀具几何以刀尖为原点沿 +Z 向上；这里在原点建模，再用 AIS 上下文的位置变换摆放，
            // 以便仿真每帧用 setObjectTransformation 便宜地移动同一批对象（不重建几何）。
            const auto object = this->makeColoredPartObject(part);
            if (object.IsNull())
                continue;
            object->SetDisplayMode(AIS_Shaded);
            m_scene->addObject(object, Mayo::GraphicsScene::AddObjectDisableSelectionMode);
            m_scene->setObjectTransformation(object, trsf);
            m_aptToolObjects.push_back(object);
        }
        m_view->Invalidate();
    }

    // 移动 APT 刀具（仿真每帧）：只更新刀具对象的位置/朝向变换，不重建几何。
    void moveAptToolInternal(double x, double y, double z,
                             double i, double j, double k)
    {
        if (!m_scene || m_aptToolObjects.empty())
            return;
        // 与 applyAptToolInternal 相同的刀尖偏移 + 刀轴旋转：让刀尖（而非刀心）落在刀位点 (x,y,z)、
        // 刀轴朝向 (i,j,k)（三轴刀路 (i,j,k) 恒为 +Z，退化为原来的纯平移）。
        const gp_Trsf trsf = makeAptToolTrsf(x, y, z, i, j, k, m_aptToolTipOffsetZ);
        for (const auto& object : m_aptToolObjects) {
            if (object.IsNull())
                continue;
            m_scene->setObjectTransformation(object, trsf);
        }
        m_view->Invalidate();
    }

    // 显示/隐藏 APT 刀具（仿真按源行驱动）：只切换刀具对象可见性，不重建几何、不清除对象。
    void setAptToolVisibleInternal(bool on)
    {
        if (!m_scene)
            return;
        for (const auto& object : m_aptToolObjects) {
            if (object.IsNull())
                continue;
            m_scene->setObjectVisible(object, on);
        }
        if (m_view)
            m_view->Invalidate();
    }

    // 在渲染线程应用网格显示状态：激活/停用 V3d_Viewer 的矩形网格（铺在 XY 平面）。
    void applyGridVisibility(bool on)
    {
        if (m_scene) {
            const auto& viewer = m_scene->v3dViewer();
            if (!viewer.IsNull()) {
                if (on) {
                    // 先设值再激活，避免依赖 V3d_Viewer 默认网格参数。
                    viewer->SetRectangularGridValues(0.0, 0.0, 10.0, 10.0, 0.0);
                    viewer->SetRectangularGridGraphicValues(1000.0, 1000.0, 0.0);
                    viewer->ActivateGrid(Aspect_GT_Rectangular, Aspect_GDM_Lines);
                }
                else {
                    viewer->DeactivateGrid();
                }
            }
        }
        if (!m_view.IsNull())
            m_view->Invalidate();
        this->reportGridVisible(on);
    }

    // 在渲染线程应用原点坐标系显示状态：显示/隐藏原点 AIS_Trihedron。
    void applyOriginVisibility(bool on)
    {
        if (m_scene && !m_originTrihedron.IsNull())
            m_scene->setObjectVisible(m_originTrihedron, on);
        if (!m_view.IsNull())
            m_view->Invalidate();
        this->reportOriginVisible(on);
    }

    // 把生效的网格显示状态跨线程写回 GUI 线程，供「显示」工具栏「网格」开关回显
    void reportGridVisible(bool on)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, on]() {
                vp->updateGridVisible(on);
            }, Qt::QueuedConnection);
    }

    // 把生效的原点坐标系显示状态跨线程写回 GUI 线程
    void reportOriginVisible(bool on)
    {
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, on]() {
                vp->updateOriginVisible(on);
            }, Qt::QueuedConnection);
    }

    // 在视口右上角显示视图立方体（含 XYZ 坐标轴），点击切换视角（参考 Mayo 的 AIS_ViewCube）
    void addViewCube()
    {
        const double dpr = m_input.devicePixelRatio > 0.0 ? m_input.devicePixelRatio : 1.0;

        m_viewCube = Mayo::makeOccHandle<AIS_ViewCube>();
        m_viewCube->SetSize(46. * dpr);
        m_viewCube->SetFontHeight(10. * dpr);
        // 视角切换由我们在 tryPickViewCube() 中依据 AIS_ViewCubeOwner 手动完成，
        // 关掉 cube 在检测/高亮时自动转动相机的行为（参考 Mayo：手动拾取时需关闭自动动画）。
        m_viewCube->SetAutoStartAnimation(false);

        // 外观对齐 Mayo：浅灰立方体（GRAY75），隐藏 X/Y/Z 轴字母标签（轴颜色本身已标识轴向）
        m_viewCube->SetBoxColor(Quantity_Color(Quantity_NOC_GRAY75));
        m_viewCube->SetAxesLabels("", "", "");

        // 三轴配色（对齐 Mayo）：X 红 / Y 绿 / Z 蓝，用 OCCT 命名色 RED2/GREEN2/BLUE2。
        const Prs3d_DatumParts axisParts[3] = {
            Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis
        };
        const Prs3d_DatumParts arrowParts[3] = {
            Prs3d_DatumParts_XArrow, Prs3d_DatumParts_YArrow, Prs3d_DatumParts_ZArrow
        };
        const Quantity_Color axisColors[3] = {
            Quantity_Color(Quantity_NOC_RED2),
            Quantity_Color(Quantity_NOC_GREEN2),
            Quantity_Color(Quantity_NOC_BLUE2)
        };
        // AIS_ViewCube 默认没有自有 DatumAspect（Attributes()->DatumAspect() 为空句柄），
        // 直接 ->LineAspect()/->ShadingAspect() 会空指针崩溃。必须先复制出自有 datum 外观再着色。
        m_viewCube->Attributes()->SetOwnDatumAspects();
        const auto& datum = m_viewCube->Attributes()->DatumAspect();
        if (!datum.IsNull()) {
            for (int i = 0; i < 3; ++i) {
                // 轴本体：优先 ShadingAspect（Mayo 用着色圆柱），同时补 LineAspect 兼容线状轴
                const auto& axisShading = datum->ShadingAspect(axisParts[i]);
                if (!axisShading.IsNull())
                    axisShading->SetColor(axisColors[i]);

                const auto& axisLine = datum->LineAspect(axisParts[i]);
                if (!axisLine.IsNull())
                    axisLine->SetColor(axisColors[i]);

                // 箭头锥体
                const auto& arrowShading = datum->ShadingAspect(arrowParts[i]);
                if (!arrowShading.IsNull())
                    arrowShading->SetColor(axisColors[i]);
            }
        }

        // 固定在右上角（TriedronPers 模式），离上边/右边各留出 90 逻辑像素间距（按 DPR 换算，同 Mayo）
        m_viewCube->SetTransformPersistence(
            new Graphic3d_TransformPers(
                Graphic3d_TMF_TriedronPers,
                Aspect_TOTP_RIGHT_UPPER,
                Graphic3d_Vec2i(int(90 * dpr), int(90 * dpr))));

        m_scene->addObject(m_viewCube);
    }

    // 在原点建立坐标系：X 红 / Y 绿 / Z 蓝的三轴，着色（3D 圆柱）显示、无箭头、
    // 大小固定不随视图缩放（ZoomPers 变换持久化），并置于最顶层不被模型遮挡，标识工件基准坐标系。
    void addOriginTrihedron()
    {
        const double dpr = m_input.devicePixelRatio > 0.0 ? m_input.devicePixelRatio : 1.0;

        m_originTrihedron = Mayo::makeOccHandle<AIS_Trihedron>(
            Mayo::makeOccHandle<Geom_Axis2Placement>(gp::XOY()));
        // 着色模式：轴线渲染为带光照的实心圆柱，比线框更粗、更有立体/透视感。
        m_originTrihedron->SetDatumDisplayMode(Prs3d_DM_Shaded);
        m_originTrihedron->SetDrawArrows(false);
        // 大小不随视图缩放：ZoomPers 变换持久化，把三轴锚定在世界原点，长度单位按像素（同 Mayo）。
        m_originTrihedron->SetTransformPersistence(
            new Graphic3d_TransformPers(Graphic3d_TMF_ZoomPers, gp_Pnt(0., 0., 0.)));
        m_originTrihedron->SetSize(50.0 * dpr);   // 像素单位，按 DPR 换算保持逻辑尺寸一致
        // 置顶 Z 层：使用独立深度的 Topmost 覆盖层，使原点坐标轴始终可见、不被模型遮挡。
        m_originTrihedron->SetZLayer(Graphic3d_ZLayerId_Topmost);

        // 三轴配色（对齐视图立方体 / Mayo）：X 红 / Y 绿 / Z 蓝，用 OCCT 命名色 RED2/GREEN2/BLUE2。
        const Prs3d_DatumParts axisParts[3] = {
            Prs3d_DatumParts_XAxis, Prs3d_DatumParts_YAxis, Prs3d_DatumParts_ZAxis
        };
        const Quantity_Color axisColors[3] = {
            Quantity_Color(Quantity_NOC_RED2),
            Quantity_Color(Quantity_NOC_GREEN2),
            Quantity_Color(Quantity_NOC_BLUE2)
        };
        // AIS_Trihedron 默认没有自有 DatumAspect，需先 SetOwnDatumAspects 再按轴着色（否则空指针崩溃）。
        m_originTrihedron->Attributes()->SetOwnDatumAspects();
        const auto& datum = m_originTrihedron->Attributes()->DatumAspect();
        if (!datum.IsNull()) {
            // 轴线圆柱半径为轴长的比例（0.02 = 2%，与 OCCT 默认一致）。
            datum->SetAttribute(Prs3d_DatumAttribute_ShadingTubeRadiusPercent, 0.02);
            for (int i = 0; i < 3; ++i) {
                // 着色模式下轴线为圆柱，用 ShadingAspect 上色（带光照，呈现立体感）。
                const auto& axisShading = datum->ShadingAspect(axisParts[i]);
                if (!axisShading.IsNull())
                    axisShading->SetColor(axisColors[i]);
                // 线框 LineAspect 也一并着色/加宽，避免显示模式回退为线框时出现默认样式。
                const auto& axisLine = datum->LineAspect(axisParts[i]);
                if (!axisLine.IsNull()) {
                    axisLine->SetColor(axisColors[i]);
                    axisLine->SetWidth(2.0);
                }
            }
        }

        m_scene->addObject(m_originTrihedron);
    }

    // 拾取右上角视图立方体：命中则切换到对应视角并返回 true
    bool tryPickViewCube(int px, int py)
    {
        if (!m_viewCube)
            return false;

        m_scene->highlightAt(px, py, m_view);
        const Mayo::GraphicsOwnerPtr owner = m_scene->currentHighlightedOwner();
        m_scene->clearSelection();  // 清除检测/高亮，避免残留

        const auto cubeOwner = Mayo::OccHandle<AIS_ViewCubeOwner>::DownCast(owner);
        if (!cubeOwner)
            return false;

        // 参考 Mayo 的 V3dViewCameraAnimation：先记录起始相机，再应用目标视角得到终点相机，
        // 然后恢复起始相机；随后的过渡由 advanceCameraAnimation() 每帧用
        // Graphic3d_CameraLerp + OutExpo 缓动插值完成（而不是瞬时的 SetProj）。
        const bool wasImmediateUpdate = m_view->SetImmediateUpdate(false);
        m_animStartCamera = Mayo::makeOccHandle<Graphic3d_Camera>();
        m_animStartCamera->Copy(m_view->Camera());
        m_view->SetProj(cubeOwner->MainOrientation());
        m_view->FitAll(0.1, false);
        m_view->ZFitAll();
        m_animEndCamera = Mayo::makeOccHandle<Graphic3d_Camera>();
        m_animEndCamera->Copy(m_view->Camera());
        m_view->Camera()->Copy(m_animStartCamera);   // 恢复起始相机，等待逐帧插值
        m_view->SetImmediateUpdate(wasImmediateUpdate);

        m_animating = true;
        // 关键：立即把渲染线程自己的进度副本归零。否则本次 render 同帧就会跑 advanceCameraAnimation()，
        // 而此时 GUI 线程的 startCameraAnimation()（QueuedConnection）还没执行，m_input.cameraAnimProgress
        // 仍是上一次动画 finished 留下的 1.0 —— 导致首帧直接插值到终点相机，表现为“无过渡直接跳转”。
        m_input.cameraAnimProgress = 0.0;
        // 通知 GUI 线程启动 QVariantAnimation 以驱动逐帧重绘。必须走 QueuedConnection 把调用
        // 排队到 GUI 线程事件循环，绝不能在渲染线程里直接调用 m_viewport->update()（那会造成卡死）。
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport]() { vp->startCameraAnimation(); }, Qt::QueuedConnection);
        return true;
    }

    // 悬停拾取：命中视图立方体则高亮对应部位；命中模型则把鼠标处的 3D 世界坐标发回 GUI 线程
    // 更新状态栏；空白处清空坐标。坐标经 QueuedConnection 写回，避免在渲染线程直接改 GUI 状态。
    void hoverAt(int px, int py)
    {
        m_scene->highlightAt(px, py, m_view);
        const Mayo::GraphicsOwnerPtr owner = m_scene->currentHighlightedOwner();
        const auto cubeOwner = Mayo::OccHandle<AIS_ViewCubeOwner>::DownCast(owner);

        QString coord;
        if (!cubeOwner) {
            // 参考 Mayo：用主选择器做一次「静默拾取」，拿到鼠标处模型表面上的真实 3D 点。
            // 命中模型时用 PickedPoint(1)（表面实际坐标）；否则退回 V3dView_to3dPosition
            // 的视图中心平面投影。这样状态栏显示的 XYZ 才是模型表面真实坐标，而非中心平面投影。
            const auto& selector = m_scene->mainSelector();
            selector->Pick(px, py, m_view);
            const gp_Pnt p = selector->NbPicked() > 0
                ? selector->PickedPoint(1)
                : Mayo::GraphicsUtils::V3dView_to3dPosition(m_view, px, py);

            if (!owner.IsNull())
                coord = QString("X: %1    Y: %2    Z: %3")
                            .arg(p.X(), 0, 'f', 3)
                            .arg(p.Y(), 0, 'f', 3)
                            .arg(p.Z(), 0, 'f', 3);
            // 非视图立方体：无拾取模式时清除 MoveTo 触发的动态高亮（模型/坐标轴悬停不高亮）。
            // 拾取模式下保留动态高亮（橙色），作为「鼠标拾上去高亮」的提示，不在此清除。
            // 悬停在视图立方体上时不调用 clearSelection —— 保留检测状态，让 AIS_ViewCube
            // 自动高亮鼠标指向的那个面/方向（AIS_ViewCubeOwner 对应具体朝向）。
            if (m_pickMode == int(GraphicsViewport::PickNone))
                m_scene->clearSelection();
        }
        // 悬停在视图立方体或空白处时 coord 为空 —— 不显示坐标

        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport, coord]() {
                vp->setCursorCoordinates(coord);
            }, Qt::QueuedConnection);
    }

    // 左键点击拾取（拾取模式下）：把当前检测到的模型对象固定为选中（持久红色高亮）。
    // 点击空白处则取消固定选中；点击视图立方体由 tryPickViewCube 拦截，不走这里。
    void pickAt(int px, int py)
    {
        m_scene->highlightAt(px, py, m_view);
        const Mayo::GraphicsOwnerPtr owner = m_scene->currentHighlightedOwner();
        const auto cubeOwner = Mayo::OccHandle<AIS_ViewCubeOwner>::DownCast(owner);
        if (cubeOwner)
            return;   // 视图立方体：由 tryPickViewCube 处理，不参与模型拾取

        // 毛坯拾取模式：点击模型 → 计算其包围盒写回 GUI，并解除拾取模式。
        if (m_stockPickArmed) {
            this->finishStockPick(owner);
            return;
        }

        // 加工坐标系平面拾取模式：点击模型面 → 取平面法向与拾取点写回 GUI，并解除拾取模式。
        if (m_mcsPickArmed) {
            this->finishMcsPick(owner, px, py);
            return;
        }

        if (owner.IsNull()) {
            // 空白处：取消固定选中（悬停动态高亮由后续 hoverAt 更新）
            m_scene->clearSelection();
            return;
        }

        // 把当前检测到的 owner 设为选中（替换之前的选中，实现「点击固定高亮」）。
        // 场景选择模式为 Single 时等价于 SelectDetected(AIS_SelectionScheme_Replace)。
        m_scene->select();
    }

    // 视图切换相机动画：每帧推进一次（Mayo 的 V3dViewCameraAnimation::updateCurrentTime 逻辑）。
    // 进度来自 GUI 线程 QVariantAnimation 写入的 m_input.cameraAnimProgress（已含 OutExpo 缓动），
    // 这里只负责用 Graphic3d_CameraLerp 在起止相机间插值并每帧 ZFitAll。
    // 帧节奏完全由 GUI 线程的动画定时器驱动，渲染线程不再自行调度下一帧（那会导致卡死）。
    void advanceCameraAnimation()
    {
        if (!m_animating)
            return;

        const double t = std::clamp(m_input.cameraAnimProgress, 0.0, 1.0);

        const Graphic3d_CameraLerp lerp(m_animStartCamera, m_animEndCamera);
        Mayo::OccHandle<Graphic3d_Camera> camera = m_view->Camera();
        const bool prevImmediateUpdate = m_view->SetImmediateUpdate(false);
        lerp.Interpolate(t, camera);
        m_view->SetCamera(camera);
        m_view->ZFitAll();
        m_view->SetImmediateUpdate(prevImmediateUpdate);

        if (t >= 1.0)
            m_animating = false;
    }

    // 中键框选放大：复用视图立方体的相机插值机制，把「直接 WindowFit」改为从当前相机
    // 平滑过渡到框选矩形对应的相机（起止相机在渲染线程算好，进度由 GUI 线程动画驱动）。
    void animateZoomWindow(int x0, int y0, int x1, int y1)
    {
        const bool wasImmediateUpdate = m_view->SetImmediateUpdate(false);
        m_animStartCamera = Mayo::makeOccHandle<Graphic3d_Camera>();
        m_animStartCamera->Copy(m_view->Camera());
        m_view->WindowFit(x0, y0, x1, y1);
        m_view->ZFitAll();
        m_animEndCamera = Mayo::makeOccHandle<Graphic3d_Camera>();
        m_animEndCamera->Copy(m_view->Camera());
        m_view->Camera()->Copy(m_animStartCamera);   // 恢复起始相机，等待逐帧插值
        m_view->SetImmediateUpdate(wasImmediateUpdate);

        m_animating = true;
        // 同 tryPickViewCube：立即把渲染线程自己的进度副本归零，避免同帧误用上一次动画的 1.0。
        m_input.cameraAnimProgress = 0.0;
        // 通知 GUI 线程启动 QVariantAnimation 驱动逐帧重绘（必须 QueuedConnection，避免渲染线程卡死）。
        if (m_viewport)
            QMetaObject::invokeMethod(m_viewport, [vp = m_viewport]() { vp->startCameraAnimation(); }, Qt::QueuedConnection);
    }

    void applyNavigation()
    {
        const bool left = m_input.buttons.testFlag(Qt::LeftButton);
        const bool right = m_input.buttons.testFlag(Qt::RightButton);
        const bool middle = m_input.buttons.testFlag(Qt::MiddleButton);

        // Qt 鼠标事件使用逻辑像素，而 OCCT 视口/FBO 使用设备像素（高 DPI 下相差 devicePixelRatio 倍）。
        // 必须先按 DPR 换算，否则拾取/旋转/平移坐标整体偏移，点击视图立方体将无法命中。
        const qreal dpr = m_input.devicePixelRatio > 0.0 ? m_input.devicePixelRatio : 1.0;
        const int px = qRound(m_input.pos.x() * dpr);
        const int py = qRound(m_input.pos.y() * dpr);

        const bool prevLeft = m_prevButtons.testFlag(Qt::LeftButton);
        const bool prevRight = m_prevButtons.testFlag(Qt::RightButton);
        const bool prevMiddle = m_prevButtons.testFlag(Qt::MiddleButton);

        // 左键按下：先尝试拾取右上角视图立方体（点击切换视角）。拾取模式下左键不再独占为「拾取」，
        // 而是与旋转共存（不限旋转）：原地点击 = 拾取，按住拖动超过阈值 = 旋转。
        // V3d_View::Convert/StartRotation/Rotation 的像素输入都采用“左上角为原点”（与 Qt 一致），
        // 因此这里直接传 py，不做 y 翻转（y 翻转会导致视图立方体永远命中不了）。
        const bool pickMode = m_pickMode != int(GraphicsViewport::PickNone);
        if (left && !prevLeft) {
            m_viewCubeHit = this->tryPickViewCube(px, py);
            m_pickPressPos = m_input.pos;   // 记录按下位置（逻辑像素），用于点击/拖动判定
            m_pickDragRotating = false;
            if (!m_viewCubeHit && !pickMode)
                m_view->StartRotation(px, py);
        }
        else if (left && prevLeft) {
            if (!m_viewCubeHit) {
                if (!pickMode) {
                    m_view->Rotation(px, py);
                }
                else if (m_pickDragRotating) {
                    m_view->Rotation(px, py);   // 已判定为拖动：继续旋转
                }
                else if ((m_input.pos - m_pickPressPos).manhattanLength() >= 4.0) {
                    m_pickDragRotating = true;  // 移动超过阈值：进入拖动旋转
                    m_view->StartRotation(px, py);
                    m_view->Rotation(px, py);
                }
            }
        }
        else if (!left && prevLeft) {
            // 左键松开：拾取模式下若未发生拖动（原地点击），执行固定高亮拾取。
            // 毛坯拾取模式（m_stockPickArmed）/ 加工坐标系平面拾取模式（m_mcsPickArmed）下
            // 即使当前拾取模式为「无」也执行拾取。
            if (!m_viewCubeHit && (pickMode || m_stockPickArmed || m_mcsPickArmed) && !m_pickDragRotating)
                this->pickAt(px, py);
        }

        // 右键：平移。V3d_View::Pan 的 y 差量采用“向上为正”（与 Qt 的向下为正相反），
        // 故这里对 dy 取反；dx 不需要取反。
        if (right && prevRight) {
            const int dx = qRound((m_input.pos.x() - m_prevPos.x()) * dpr);
            const int dy = qRound((m_input.pos.y() - m_prevPos.y()) * dpr);
            m_view->Pan(dx, -dy);
        }

        // 中键（滚轮按键）：框选放大。按下记录起点，拖动松开后对框选矩形 WindowFit 放大。
        // WindowFit 与 Convert 一样采用「左上角为原点」的像素坐标（与 Qt 一致），故直接传设备像素。
        if (middle && !prevMiddle) {
            m_middlePressPosPx = QPoint(px, py);
        }
        else if (!middle && prevMiddle) {
            const int x0 = std::min(m_middlePressPosPx.x(), px);
            const int y0 = std::min(m_middlePressPosPx.y(), py);
            const int x1 = std::max(m_middlePressPosPx.x(), px);
            const int y1 = std::max(m_middlePressPosPx.y(), py);
            // 忽略过小的框选（原地中键点击不应缩放）
            if (x1 - x0 >= 4 && y1 - y0 >= 4)
                this->animateZoomWindow(x0, y0, x1, y1);
        }

        // 滚轮：缩放
        if (m_input.wheelDelta != 0) {
            const double factor = std::exp(double(m_input.wheelDelta) / 240.0);
            m_view->SetZoom(factor);
        }

        // 悬停：未按键时高亮命中的视图立方体部位（拾取提示）。
        // 悬停事件由 hoverEnterEvent/hoverMoveEvent 更新（无按键移动走的是 hover 事件而非 mouseMoveEvent）。
        // 只在鼠标位置变化时拾取一次，避免每帧反复 MoveTo/ClearDetected ——
        // 每帧重复拾取会污染 OCCT 的检测/选择状态，渲染阶段会崩溃。
        if (m_renderedOnce && !left && !right && !middle) {
            if (m_input.hoverActive) {
                if (m_input.pos != m_lastHoverPos) {
                    m_lastHoverPos = m_input.pos;
                    this->hoverAt(px, py);
                }
            }
            else {
                // 鼠标已离开视口：清除残留的高亮（坐标文本在 GUI 线程的 hoverLeaveEvent 中清空）。
                // 拾取模式下保留已固定的选中（红色），只清除悬停高亮（橙色）。
                if (m_pickMode == int(GraphicsViewport::PickNone))
                    m_scene->clearSelection();
                else
                    m_scene->clearDetected();
            }
        }

        m_prevButtons = m_input.buttons;
        m_prevPos = m_input.pos;
    }

    // 后台模型读取线程及其结果交接（互斥保护）。读取在后台线程执行，渲染线程在
    // applyImportResultIfReady() 中取走结果并应用到 AIS 场景。
    std::thread m_importThread;
    std::mutex m_importMutex;
    bool m_importBusy = false;
    bool m_importReady = false;
    TopoDS_Shape m_importedShape;
    Mayo::OccHandle<TDocStd_Document> m_importedDocument;   // STEP/IGES 导入的 XCAF 文档（带颜色）
    std::string m_importedError;
    QString m_importedFileName;
    std::deque<QString> m_importQueue;               // 待导入文件队列（渲染线程按序逐个后台读取）

    std::unique_ptr<Mayo::GraphicsScene> m_scene;
    Mayo::OccHandle<V3d_View> m_view;
    TopoDS_Shape m_currentShape;                                // 选中模型的原始几何（供导出）
    std::vector<Mayo::GraphicsObjectPtr> m_currentObjects;      // 所有可见模型的 AIS 显示对象汇总（AIS_Shape / MeshVS_Mesh / XCAFPrs_AISObject）
    std::vector<Mayo::GraphicsObjectPtr> m_toolpathObjects;     // 当前显示的 CAM 刀路对象（切削 / 快速各一个）
    std::vector<Mayo::GraphicsObjectPtr> m_aptSegmentObjects;   // 当前显示的 APT/CLS 刀路段对象（每段一个 AIS_Shape 线框，仿真渐进显示按段切可见性）
    Mayo::GraphicsObjectPtr m_aptPartialObject;                 // 仿真渐进显示：当前段画到刀具位置的部分段对象（每帧重建这一段）
    int m_aptRevealedCount = 0;                                 // 渐进显示：已切为可见的段数（增量切换用，避免每帧对全部段 Display/Erase）
    std::vector<Mayo::GraphicsObjectPtr> m_aptToolObjects;      // 当前叠加显示的 APT 刀具对象（切削部/刀杆各一个；由 clearAptToolInternal / 打开项目清除）
    double m_aptToolTipOffsetZ = 0.0;                           // 刀具零件最低点（刀尖）的 Z 偏移：刀具以刀尖为原点建模时各零件 minZ 可能为负（球头刀心在 z=0），移动/摆放时用 z - offset 把刀尖对齐到刀位点
    std::vector<ModelEntry> m_models;               // 已导入模型列表（渲染线程侧权威数据）
    int m_nextModelId = 1;                          // 模型自增 id
    int m_selectedModelId = 0;                      // 选中模型 id（0 = 无）
    int m_activeDisplayMode = int(Mayo::DisplayMode::ShapeShadedWithEdges);   // 当前生效显示模式（跨模型重放）
    // 探头座 STEP 模型缓存（按模型名 → XCAF 文档 + 包围盒 zmin/zmax）。探头座在刀具库
    // 3D 预览中反复使用，首次加载后缓存，避免每次切节点都重新解析 STEP 文件（渲染线程阻塞）。
    // 存 XCAF 文档而非单个 shape，是为了用 XCAFPrs_AISObject 还原模型原始的多部件颜色。
    std::map<QString, ProbeStepModel> m_probeHeadCache;

    std::map<camx::sim::ChunkCoord, SimPageEntry> m_simPages;
    std::uint64_t m_simPageFrame = 0;
    double m_simPageEps = 1e-6;

    Mayo::GraphicsObjectPtr m_simWorkpiece;                     // 仿真工件（独立于导入模型）
    Mayo::GraphicsObjectPtr m_simWorkpieceCut;                  // 仿真工件切削表面（异色）
    bool m_simStockPickable = false;                            // 毛坯分块悬停高亮（普通仿真）
    Mayo::GraphicsObjectPtr m_fixtureObject, m_targetOverlay;
    std::shared_ptr<const camx::sim::TriMesh> m_fixtureMesh;
    int m_activeTool=0;
    std::vector<Mayo::GraphicsObjectPtr> m_simParts;
    std::map<int,std::vector<Mayo::GraphicsObjectPtr>> m_partCache;
    std::vector<std::shared_ptr<const camx::sim::CollisionEvent>> m_contacts;
    Mayo::GraphicsObjectPtr m_fixtureOverlay;
    camx::sim::TriMesh m_fixtureMarks;
    struct PageMarks {
        std::weak_ptr<const camx::sim::TriMesh> source;
        camx::sim::TriMesh mesh;
    };
    std::map<camx::sim::ChunkCoord,PageMarks> m_stockMarks;
    Mayo::GraphicsObjectPtr m_simTool;                          // 仿真刀具（独立于导入模型）
    bool m_simToolVisible = true;                               // 仿真刀具是否显示（偏好，不随场景清除）
    Mayo::GraphicsObjectPtr m_simSwept;                         // 扫掠体（半透明透视）
    camx::sim::Aabb m_simStockBounds{};                         // 首帧毛坯包围盒（区分原始表面）
    bool m_simStockBoundsValid = false;
    std::shared_ptr<const camx::sim::StockSurfaceIndex> m_simStockIndex;   // 原始毛坯曲面索引（异形毛坯着色）
    bool m_simStockIndexFromReference = false;                  // 索引来自原始毛坯 STL 参考网格
    std::shared_ptr<const camx::sim::TriMesh> m_lastSimWorkpiece; // 最近一帧网格（切着色模式用）
    bool m_simSmoothShading = false;                              // 当前毛坯着色模式（默认哑光）
    bool m_simStockHighlightable = false;                          // 当前毛坯是否可悬停高亮（渲染线程侧）
    std::vector<MachinePartEntry> m_machineParts;                 // 机床部件（独立于仿真对象）
    Mayo::GraphicsObjectPtr m_machineTool;                        // 机床刀具（独立于仿真刀具）
    bool m_machineToolVisible = true;                             // 机床刀具是否显示
    Mayo::GraphicsObjectPtr m_machineStock;                       // 机床仿真毛坯
    bool m_machineStockVisible = true;                            // 毛坯是否显示（偏好）
    Mayo::GraphicsObjectPtr m_stockShape;                         // CAM 毛坯包围体（半透明盒/圆柱，独立于模型与仿真）
    std::vector<Mayo::GraphicsObjectPtr> m_stockDimensions;       // 毛坯尺寸标注（虚线 + 数字，编辑预览时叠加）
    std::vector<StockEntry> m_createdStocks;                      // 已创建毛坯（确定后固化，树节点点击高亮）
    int m_nextStockId = 1;                                        // 下一个已创建毛坯 id
    int m_selectedStockId = 0;                                    // 当前高亮的已创建毛坯 id（0 = 无）
    bool m_stockPickArmed = false;                                // 一次性「拾取模型」模式是否就绪
    bool m_stockPickNeedsRestore = false;                         // 拾取结束是否需恢复原拾取模式（临时切到体选择）
    int m_stockPrevPickMode = int(GraphicsViewport::PickFace);    // 拾取前保存的原拾取模式
    bool m_mcsPickArmed = false;                                  // 一次性「拾取平面」模式是否就绪（加工坐标系）
    bool m_mcsPickNeedsRestore = false;                           // 拾取结束是否需恢复原拾取模式（临时切到面选择）
    int m_mcsPickPrevPickMode = int(GraphicsViewport::PickFace);  // 拾取前保存的原拾取模式
    std::vector<Mayo::GraphicsObjectPtr> m_mcsObjects;            // 已创建的加工坐标系三轴（AIS_Trihedron）
    Mayo::GraphicsObjectPtr m_machineWorkpiece;                   // 理论工件模型（仅显示）
    bool m_machineWorkpieceVisible = true;
    camx::sim::Mat4 m_simPagesPose = camx::sim::Mat4::identity(); // 分页毛坯/刀具工件装夹矩阵
    bool m_simPagesPoseActive = false;
    bool m_simPagesVisible = true;
    camx::sim::ToolPose m_simToolPose{};
    bool m_simToolPoseValid = false;
    bool m_isMesh = false;                          // 选中模型是否为网格型
    Mayo::OccHandle<AIS_ViewCube> m_viewCube;
    Mayo::OccHandle<AIS_Trihedron> m_originTrihedron;
    QSize m_size;
    bool m_initFailed = false;
    bool m_viewCubeHit = false;
    bool m_pickDragRotating = false;    // 拾取模式下左键拖动是否已超过阈值进入旋转
    QPointF m_pickPressPos;             // 拾取模式下左键按下位置（逻辑像素），用于点击/拖动判定
    bool m_renderedOnce = false;
    int m_pickMode = int(GraphicsViewport::PickFace);   // 当前拾取模式（0..4，对应 PickMode 枚举，默认面）

    // 视图切换相机动画（Mayo 式平滑过渡）：起止相机在渲染线程计算，进度由 GUI 线程动画驱动。
    GraphicsViewport* m_viewport = nullptr;                         // 用于经 QueuedConnection 触发 GUI 线程动画
    Mayo::OccHandle<Graphic3d_Camera> m_animStartCamera;
    Mayo::OccHandle<Graphic3d_Camera> m_animEndCamera;
    bool m_animating = false;

    // Qt 场景图持有该 FBO 的所有权（createFramebufferObject 返回值），此处仅保存指针用于在
    // render() 中显式绑定（Qt 6 不会自动绑定，GL_FRAMEBUFFER_BINDING==0 会导致 OCCT FBO 包装失败）。
    QOpenGLFramebufferObject* m_fbo = nullptr;
    bool m_debugDumpFrame = false;   // TEMP 诊断：导入模型后截取一帧 FBO 渲染
    bool m_debugDumpOcct = false;    // TEMP 诊断：FBO 截图后再补一张 OCCT 离屏渲染用于对比

    GraphicsViewport::Input m_input;
    Qt::MouseButtons m_prevButtons;
    QPointF m_prevPos;
    QPointF m_lastHoverPos{-1., -1.};  // 无效哨兵，确保首次进入时执行一次拾取
    QPoint m_middlePressPosPx;         // 中键框选按下位置（设备像素，左上角原点）
};

// ---------------------------------------------------------------------------
// GraphicsViewport (QML item)
// ---------------------------------------------------------------------------

GraphicsViewport::GraphicsViewport(QQuickItem* parent)
    : QQuickFramebufferObject(parent),
      m_input(std::make_unique<Input>())
{
    setFlag(ItemHasContents, true);
    setAcceptedMouseButtons(Qt::AllButtons);
    setAcceptHoverEvents(true);
    // OCCT 以 OpenGL 约定渲染（原点在左下角），而 Qt Quick 场景图按左上角采样 FBO 纹理，
    // 必须垂直镜像，否则画面上下颠倒（模型、AIS_ViewCube 的 Y 标签等都会反）。
    setMirrorVertically(true);

    // 相机过渡动画（Mayo 式 QtAnimationBackend 的等价实现）：QVariantAnimation 运行在 GUI 线程，
    // 用 OutExpo 缓动把 0→1 的进度写入 m_input.cameraAnimProgress，每个 valueChanged 触发一次
    // update() 请求重绘。渲染线程在 render()/advanceCameraAnimation() 中按该进度插值相机，
    // 这样帧节奏由 GUI 线程事件循环驱动，彻底避免在渲染线程里直接 update() 造成的卡死。
    m_cameraAnim.setDuration(1000);  // 与 Mayo 默认一致（1 秒）
    m_cameraAnim.setStartValue(0.0);
    m_cameraAnim.setEndValue(1.0);
    m_cameraAnim.setEasingCurve(QEasingCurve(QEasingCurve::OutExpo));
    QObject::connect(&m_cameraAnim, &QVariantAnimation::valueChanged, this, [this](const QVariant& value) {
        m_input->cameraAnimProgress = value.toDouble();
        update();
    });
    // 动画结束时把进度补足到 1.0，保证最终相机精确停在目标视角（最后一次 valueChanged 可能略小于 1）
    QObject::connect(&m_cameraAnim, &QVariantAnimation::finished, this, [this]() {
        m_input->cameraAnimProgress = 1.0;
        update();
    });
}

GraphicsViewport::~GraphicsViewport() = default;

QQuickFramebufferObject::Renderer* GraphicsViewport::createRenderer() const
{
    return new GraphicsViewportRenderer;
}

void GraphicsViewport::startCameraAnimation()
{
    // GUI 线程：重启相机过渡动画（渲染线程拾取到视图立方体后经 QueuedConnection 触发）。
    // 动画立即把进度归零并重新计时，随后每个 valueChanged 更新进度并请求重绘。
    m_cameraAnim.stop();
    m_input->cameraAnimProgress = 0.0;
    m_cameraAnim.start();
}

void GraphicsViewport::requestRender()
{
    update();
}

void GraphicsViewport::geometryChange(const QRectF& newGeometry, const QRectF& oldGeometry)
{
    QQuickFramebufferObject::geometryChange(newGeometry, oldGeometry);
    // 分屏/单视图切换会改变视口尺寸；主动请求重绘，避免 FBO 内容为空或停留在旧画面。
    update();
}

void GraphicsViewport::itemChange(ItemChange change, const ItemChangeData& value)
{
    QQuickFramebufferObject::itemChange(change, value);
    if (change == ItemVisibleHasChanged && value.boolValue)
        update();
}

void GraphicsViewport::setRubberBand(const QPointF& a, const QPointF& b)
{
    const qreal x = std::min(a.x(), b.x());
    const qreal y = std::min(a.y(), b.y());
    const qreal w = std::abs(a.x() - b.x());
    const qreal h = std::abs(a.y() - b.y());

    if (m_rubberBandX != x || m_rubberBandY != y
        || m_rubberBandWidth != w || m_rubberBandHeight != h) {
        m_rubberBandX = x;
        m_rubberBandY = y;
        m_rubberBandWidth = w;
        m_rubberBandHeight = h;
        emit rubberBandChanged();
    }
    setRubberBandVisible(true);
}

void GraphicsViewport::setRubberBandVisible(bool visible)
{
    if (m_rubberBandVisible == visible)
        return;
    m_rubberBandVisible = visible;
    emit rubberBandVisibleChanged();
}

void GraphicsViewport::setCursorCoordinates(const QString& coords)
{
    if (m_cursorCoordinates == coords)
        return;
    m_cursorCoordinates = coords;
    emit cursorCoordinatesChanged();
}

void GraphicsViewport::setImportStatus(const QString& status)
{
    if (m_importStatus == status)
        return;
    m_importStatus = status;
    emit importStatusChanged();
}

void GraphicsViewport::setExportStatus(const QString& status)
{
    if (m_exportStatus == status)
        return;
    m_exportStatus = status;
    emit exportStatusChanged();
}

void GraphicsViewport::setImportProgress(qreal progress)
{
    if (m_importProgress == progress)
        return;
    m_importProgress = progress;
    emit importProgressChanged();
}

void GraphicsViewport::updateDisplayMode(int mode)
{
    if (m_displayMode == mode)
        return;
    m_displayMode = mode;
    emit displayModeChanged();
}

void GraphicsViewport::updateIsMeshModel(bool mesh)
{
    if (m_isMeshModel == mesh)
        return;
    m_isMeshModel = mesh;
    emit isMeshModelChanged();
}

void GraphicsViewport::updatePickMode(int mode)
{
    if (m_pickMode == mode)
        return;
    m_pickMode = mode;
    emit pickModeChanged();
}

void GraphicsViewport::updateGridVisible(bool on)
{
    if (m_gridVisible == on)
        return;
    m_gridVisible = on;
    emit gridVisibleChanged();
}

void GraphicsViewport::updateOriginVisible(bool on)
{
    if (m_originVisible == on)
        return;
    m_originVisible = on;
    emit originVisibleChanged();
}

void GraphicsViewport::setDisplayMode(int mode)
{
    // QML 下拉框请求切换：写入待处理值并触发渲染线程应用。
    m_input->pendingDisplayMode = mode;
    update();
}

void GraphicsViewport::setPickMode(int mode)
{
    // QML 拾取下拉框请求切换：写入待处理值并触发渲染线程应用。
    m_input->pendingPickMode = mode;
    update();
}

void GraphicsViewport::setGridVisible(bool on)
{
    // QML「显示」工具栏「网格」开关：写入待处理值并触发渲染线程应用。
    m_input->pendingGridVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::setOriginVisible(bool on)
{
    // QML「显示」工具栏「坐标系」开关：写入待处理值并触发渲染线程应用。
    m_input->pendingOriginVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::setSimulationSmoothShading(bool on)
{
    // 仿真毛坯着色模式：只改写渲染线程的显示对象，不改变仿真数据。
    if (m_simSmoothShading == on) return;
    m_simSmoothShading = on;
    m_input->pendingSimSmooth = on ? 1 : 0;
    emit simulationSmoothShadingChanged();
    update();
}

void GraphicsViewport::setSimulationStockHighlightable(bool on)
{
    // 仿真毛坯悬停高亮开关：普通仿真视口 true、机床仿真视口 false。
    // 只改变渲染线程侧的选择模式，不重建几何、不改变仿真数据。
    if (m_simStockHighlightable == on) return;
    m_simStockHighlightable = on;
    m_input->pendingSimStockHighlightable = on ? 1 : 0;
    emit simulationStockHighlightableChanged();
    update();
}

void GraphicsViewport::setSimulationStockHighlight(bool on)
{
    if (m_simStockHighlight == on) return;
    m_simStockHighlight = on;
    m_input->pendingSimStockHighlight = on ? 1 : 0;
    emit simulationStockHighlightChanged();
    update();
}

void GraphicsViewport::simulationBegin(const camx::sim::TriMesh& initialMesh)
{
    if (m_feed) m_feed->onSimulationBegin(initialMesh);
    // 兼容路径：清掉待处理的分页数据，避免两条显示路径同时生效。
    m_input->pendingSimPageSet.reset();
    m_input->pendingSimPageUpserts.clear();
    m_input->pendingSimPageRemovals.clear();
    m_input->pendingSimWorkpiece = std::make_shared<camx::sim::TriMesh>(initialMesh);
    m_input->pendingSimFit = true;
    m_input->pendingSimClear = false;
    update();
}

void GraphicsViewport::simulationShowWorkpiece(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onSimulationShowWorkpiece(mesh);
    m_input->pendingSimPageSet.reset();
    m_input->pendingSimPageUpserts.clear();
    m_input->pendingSimPageRemovals.clear();
    m_input->pendingSimWorkpiece = std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::simulationSetStockReferenceMesh(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onSimulationSetStockReferenceMesh(mesh);
    m_input->pendingSimStockReference =
        std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::simulationSetPages(const camx::sim::Aabb& stockBounds,
                                          std::vector<camx::sim::ChunkPageMesh> pages,
                                          bool fit)
{
    if (m_feed) m_feed->onSimulationSetPages(stockBounds, pages, fit);
    m_input->pendingSimPageSet =
        std::make_shared<const std::vector<camx::sim::ChunkPageMesh>>(std::move(pages));
    m_input->pendingSimStockBounds = stockBounds;
    m_input->pendingSimPageFit = fit;
    m_input->pendingSimPageUpserts.clear();
    m_input->pendingSimPageRemovals.clear();
    // 分页与兼容路径互斥。
    m_input->pendingSimWorkpiece.reset();
    m_input->pendingSimFit = false;
    update();
}

void GraphicsViewport::simulationShowPages(std::vector<camx::sim::ChunkPageMesh> pages)
{
    if (m_feed) m_feed->onSimulationShowPages(pages);
    for (camx::sim::ChunkPageMesh& page : pages) {
        if (!page.mesh) continue;
        m_input->pendingSimPageRemovals.erase(page.key);
        m_input->pendingSimPageUpserts[page.key] = std::move(page.mesh);
    }
    update();
}

void GraphicsViewport::simulationRemovePages(std::vector<camx::sim::ChunkCoord> keys)
{
    if (m_feed) m_feed->onSimulationRemovePages(keys);
    for (const camx::sim::ChunkCoord& key : keys) {
        m_input->pendingSimPageUpserts.erase(key);
        m_input->pendingSimPageRemovals.insert(key);
    }
    update();
}

camx::sim::ViewCameraSnapshot GraphicsViewport::cameraSnapshot() const
{
    std::lock_guard<std::mutex> lock(m_cameraMutex);
    return m_cameraSnapshot;
}

void GraphicsViewport::publishCameraSnapshot(const camx::sim::ViewCameraSnapshot& snapshot)
{
    std::lock_guard<std::mutex> lock(m_cameraMutex);
    m_cameraSnapshot = snapshot;
}

void GraphicsViewport::simulationSetFixture(std::shared_ptr<const camx::sim::TriMesh> mesh)
{
    m_input->fixture = std::move(mesh);
    update();
}

void GraphicsViewport::simulationCollision(const camx::sim::CollisionEvent& event, double radius)
{
    if (radius<=0) {
        m_input->contacts.clear();
        m_input->resetContacts=true;
    } else {
        m_input->contacts.push_back(std::make_shared<camx::sim::CollisionEvent>(event));
        m_input->collisionRadius=radius;
    }
    update();
}

void GraphicsViewport::simulationSetToolMesh(const camx::sim::TriMesh& mesh,int number,
                                             const std::vector<camx::sim::ToolSection>& parts)
{
    m_input->simToolNumber=number;
    m_input->simSections=parts;
    if (m_feed) m_feed->onSimulationSetToolMesh(mesh);
    m_input->pendingSimToolMesh = std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::simulationShowTool(const camx::sim::ToolPose& pose)
{
    if (m_feed) m_feed->onSimulationShowTool(pose);
    m_input->pendingSimToolPose = std::make_shared<camx::sim::ToolPose>(pose);
    update();
}

void GraphicsViewport::simulationSetToolVisible(bool on)
{
    if (m_feed) m_feed->onSimulationSetToolVisible(on);
    m_input->pendingSimToolVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::simulationSetSweptVolume(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onSimulationSetSweptVolume(mesh);
    m_input->pendingSimSweptVolume = std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::simulationClearSweptVolume()
{
    if (m_feed) m_feed->onSimulationClearSweptVolume();
    m_input->pendingSimSweptClear = true;
    m_input->pendingSimSweptVolume.reset();
    update();
}

void GraphicsViewport::simulationClear()
{
    if (m_feed) m_feed->onSimulationClear();
    m_input->pendingSimClear = true;
    m_input->fixture.reset();
    m_input->contacts.clear();
    m_input->resetContacts=true;
    m_input->pendingSimWorkpiece.reset();
    m_input->pendingSimStockReference.reset();
    m_input->pendingSimPageSet.reset();
    m_input->pendingSimPageUpserts.clear();
    m_input->pendingSimPageRemovals.clear();
    m_input->pendingSimPageFit = false;
    m_input->pendingSimStockPose.reset();
    m_input->pendingSimStockVisible = -1;
    update();
}

void GraphicsViewport::simulationSetStockPose(const camx::sim::Mat4& workpieceWorld)
{
    if (m_feed) m_feed->onSimulationSetStockPose(workpieceWorld);
    m_input->pendingSimStockPose = std::make_shared<camx::sim::Mat4>(workpieceWorld);
    update();
}

void GraphicsViewport::simulationSetStockVisible(bool on)
{
    if (m_feed) m_feed->onSimulationSetStockVisible(on);
    m_input->pendingSimStockVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::machineSetParts(std::vector<MachinePartMesh> parts)
{
    if (m_feed) m_feed->onMachineSetParts(parts);
    m_input->pendingMachineParts =
        std::make_shared<std::vector<MachinePartMesh>>(std::move(parts));
    update();
}

void GraphicsViewport::machineSetPartTransforms(const std::vector<camx::sim::Mat4>& worlds)
{
    if (m_feed) m_feed->onMachineSetPartTransforms(worlds);
    m_input->pendingMachineTransforms =
        std::make_shared<std::vector<camx::sim::Mat4>>(worlds);
    update();
}

void GraphicsViewport::machineSetVisibility(const std::vector<bool>& visible)
{
    if (m_feed) m_feed->onMachineSetVisibility(visible);
    m_input->pendingMachineVisibility =
        std::make_shared<std::vector<bool>>(visible);
    update();
}

void GraphicsViewport::machineSetToolMesh(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onMachineSetToolMesh(mesh);
    m_input->pendingMachineToolMesh = std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::machineSetToolPose(const camx::sim::Mat4& spindleWorld)
{
    if (m_feed) m_feed->onMachineSetToolPose(spindleWorld);
    m_input->pendingMachineToolPose =
        std::make_shared<camx::sim::Mat4>(spindleWorld);
    update();
}

void GraphicsViewport::machineSetToolVisible(bool on)
{
    if (m_feed) m_feed->onMachineSetToolVisible(on);
    m_input->pendingMachineToolVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::machineSetStockMesh(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onMachineSetStockMesh(mesh);
    m_input->pendingMachineStockMesh = std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::machineSetStockPose(const camx::sim::Mat4& workpieceWorld)
{
    if (m_feed) m_feed->onMachineSetStockPose(workpieceWorld);
    m_input->pendingMachineStockPose = std::make_shared<camx::sim::Mat4>(workpieceWorld);
    update();
}

void GraphicsViewport::machineSetStockVisible(bool on)
{
    if (m_feed) m_feed->onMachineSetStockVisible(on);
    m_input->pendingMachineStockVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::machineSetWorkpieceMesh(const camx::sim::TriMesh& mesh)
{
    if (m_feed) m_feed->onMachineSetWorkpieceMesh(mesh);
    m_input->pendingMachineWorkpieceMesh =
        std::make_shared<camx::sim::TriMesh>(mesh);
    update();
}

void GraphicsViewport::machineSetWorkpiecePose(const camx::sim::Mat4& workpieceWorld)
{
    if (m_feed) m_feed->onMachineSetWorkpiecePose(workpieceWorld);
    m_input->pendingMachineWorkpiecePose =
        std::make_shared<camx::sim::Mat4>(workpieceWorld);
    update();
}

void GraphicsViewport::machineSetWorkpieceVisible(bool on)
{
    if (m_feed) m_feed->onMachineSetWorkpieceVisible(on);
    m_input->pendingMachineWorkpieceVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::machineClear()
{
    if (m_feed) m_feed->onMachineClear();
    m_input->pendingMachineClear = true;
    m_input->pendingMachineParts.reset();
    m_input->pendingMachineTransforms.reset();
    m_input->pendingMachineVisibility.reset();
    m_input->pendingMachineToolMesh.reset();
    m_input->pendingMachineToolPose.reset();
    m_input->pendingMachineToolVisible = -1;
    m_input->pendingMachineStockMesh.reset();
    m_input->pendingMachineStockPose.reset();
    m_input->pendingMachineStockVisible = -1;
    m_input->pendingMachineWorkpieceMesh.reset();
    m_input->pendingMachineWorkpiecePose.reset();
    m_input->pendingMachineWorkpieceVisible = -1;
    m_input->pendingMachineFit = false;
    update();
}

void GraphicsViewport::machineFitAll()
{
    m_input->pendingMachineFit = true;
    update();
}

void GraphicsViewport::setPreviewMode(bool on)
{
    // 预览模式（刀具库 3D 窗口）：一次性配置，写入 Input 供渲染线程在 initOcct() 读取。
    if (m_input->previewMode == on)
        return;
    m_input->previewMode = on;
    emit previewModeChanged();
    update();
}

void GraphicsViewport::importFile(const QUrl& url)
{
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setImportStatus(QStringLiteral("导入失败：无法从 %1 获取本地文件路径").arg(url.toString()));
        return;
    }
    // 支持多模型导入：把路径追加到待导入列表，由渲染线程按序逐个后台读取。
    // 仅首个文件时立即显示进度（后续文件由渲染线程队列续跑时再更新状态）。
    if (m_input->importPaths.isEmpty())
        setImportStatus(QStringLiteral("正在导入：%1 …").arg(QFileInfo(path).fileName()));
    setImportProgress(0.0);   // 立即显示进度条（0），随后渲染线程在读取期间持续更新
    m_input->importPaths.append(path);
    update();   // 触发渲染线程在 synchronize() 中读取并解析
}

void GraphicsViewport::addModelEntry(int id, const QString& name)
{
    for (const QVariant& v : m_models) {
        if (v.toMap().value(QStringLiteral("id")).toInt() == id)
            return;   // 已登记
    }
    QVariantMap m;
    m[QStringLiteral("id")] = id;
    m[QStringLiteral("name")] = name;
    m[QStringLiteral("visible")] = true;
    m[QStringLiteral("selected")] = false;
    m_models.append(m);
    emit modelsChanged();
}

void GraphicsViewport::updateModelVisible(int id, bool visible)
{
    for (int i = 0; i < m_models.size(); ++i) {
        QVariantMap m = m_models.at(i).toMap();
        if (m.value(QStringLiteral("id")).toInt() == id) {
            if (m.value(QStringLiteral("visible")).toBool() == visible)
                return;
            m[QStringLiteral("visible")] = visible;
            m_models[i] = m;
            emit modelsChanged();
            return;
        }
    }
}

void GraphicsViewport::updateModelSelected(int id)
{
    if (m_selectedModelId == id)
        return;
    m_selectedModelId = id;
    bool changed = false;
    for (int i = 0; i < m_models.size(); ++i) {
        QVariantMap m = m_models.at(i).toMap();
        const bool sel = (m.value(QStringLiteral("id")).toInt() == id);
        if (m.value(QStringLiteral("selected")).toBool() != sel) {
            m[QStringLiteral("selected")] = sel;
            m_models[i] = m;
            changed = true;
        }
    }
    if (changed)
        emit modelsChanged();
    emit selectedModelIdChanged();
}

void GraphicsViewport::resetModelEntries()
{
    if (m_models.isEmpty() && m_selectedModelId == 0)
        return;
    m_models.clear();
    m_selectedModelId = 0;
    emit modelsChanged();
    emit selectedModelIdChanged();
}

void GraphicsViewport::setModelVisible(int id, bool on)
{
    // QML「模型」树眼睛开关：写入待处理值并触发渲染线程应用。
    if (on)
        m_input->pendingModelShowIds.append(id);
    else
        m_input->pendingModelHideIds.append(id);
    update();
}

void GraphicsViewport::selectModel(int id)
{
    // QML「模型」树点击：写入待选中 id 并触发渲染线程应用（设为导出目标并适配视图）。
    m_input->pendingSelectModelId = id;
    update();
}

void GraphicsViewport::displayToolpath(const QVariantList& polylines)
{
    // CAM 刀路显示：替换上一次的刀路对象；空列表等价于清除。
    m_input->toolpathLines = polylines;
    m_input->pendingClearToolpath = polylines.isEmpty();
    update();
}

void GraphicsViewport::clearToolpath()
{
    m_input->toolpathLines.clear();
    m_input->pendingClearToolpath = true;
    update();
}

void GraphicsViewport::displayAptToolpath(const QVariantList& segments)
{
    // APT/CLS 刀路显示：替换上一次的 APT 刀路对象（只换刀路，不动刀具）；空列表=仅清刀路。
    // 仿真渐进显示也走这里（每帧传已走过的段），因此不能顺带清刀具。
    m_input->aptSegments = segments;
    m_input->applyAptToolpath = true;
    update();
}

void GraphicsViewport::clearAptToolpath()
{
    m_input->aptSegments.clear();
    m_input->pendingClearAptToolpath = true;
    update();
}

void GraphicsViewport::displayAptTool(const QString& kind, const QVariantMap& params,
                                      double x, double y, double z,
                                      double i, double j, double k)
{
    // APT 刀路叠加刀具：写入刀具类型/参数/刀尖位置/刀轴朝向，渲染线程在 applyAptToolInternal
    // 中生成并累加到场景（不清除模型与刀路）。空 kind 仅清除上一次叠加的刀具。
    m_input->aptToolKind = kind;
    m_input->aptToolParams = params;
    m_input->aptToolX = x;
    m_input->aptToolY = y;
    m_input->aptToolZ = z;
    m_input->aptToolI = i;
    m_input->aptToolJ = j;
    m_input->aptToolK = k;
    m_input->hasAptTool = true;
    update();
}

void GraphicsViewport::moveAptTool(double x, double y, double z,
                                   double i, double j, double k)
{
    // 仿真每帧移动刀具：只更新位置/朝向变换，不重建几何。
    m_input->moveAptToolX = x;
    m_input->moveAptToolY = y;
    m_input->moveAptToolZ = z;
    m_input->moveAptToolI = i;
    m_input->moveAptToolJ = j;
    m_input->moveAptToolK = k;
    m_input->moveAptTool = true;
    update();
}

void GraphicsViewport::setAptToolVisible(bool on)
{
    // 仿真按源行驱动刀具显隐：只切刀具对象可见性，不重建几何、不改变位置。
    m_input->pendingAptToolVisible = on ? 1 : 0;
    update();
}

void GraphicsViewport::revealAptToolpath(int fullCount, const QVariantMap& partial)
{
    // 仿真渐进显示：只显示前 fullCount 段（逐段切可见性），当前段画到刀具位置。
    // 分段对象在导入时已建好，这里每帧只做可见性切换 + 重建一段，避免整条刀路每帧重建卡顿。
    m_input->aptRevealFullCount = fullCount;
    m_input->aptRevealPartial = partial;
    m_input->revealAptToolpath = true;
    update();
}

void GraphicsViewport::clearModels()
{
    // 打开项目时先清空旧工程的全部模型（渲染线程同时清空「模型」树与刀路）。
    m_input->pendingClearModels = true;
    update();
}

void GraphicsViewport::startStockPick()
{
    // 毛坯设置：进入一次性「拾取模型」模式，渲染线程在下次点击模型时计算包围盒写回。
    m_input->pendingStockPick = true;
    update();
}

void GraphicsViewport::cancelStockPick()
{
    m_input->pendingStockPickCancel = true;
    update();
}

void GraphicsViewport::setStockShape(const QVariantMap& params, bool showDims)
{
    m_input->stockParams = params;
    m_input->stockShowDims = showDims;
    m_input->hasStockShape = true;
    update();
}

void GraphicsViewport::clearStock()
{
    m_input->pendingStockClear = true;
    update();
}

void GraphicsViewport::commitStock()
{
    // 毛坯设置「确定」：把当前预览毛坯固化为已创建毛坯（渲染线程登记并回写树节点）。
    m_input->pendingCommitStock = true;
    update();
}

void GraphicsViewport::selectStock(int id)
{
    // 「毛坯」树节点点击：高亮对应毛坯（0 = 取消高亮）。
    m_input->pendingSelectStock = id;
    update();
}

void GraphicsViewport::startFacePick()
{
    // 加工坐标系三面法：进入一次性「拾取平面」模式，下次点击模型平面时经 facePicked 写回。
    m_input->pendingFacePick = true;
    update();
}

void GraphicsViewport::cancelFacePick()
{
    m_input->pendingFacePickCancel = true;
    update();
}

void GraphicsViewport::addMcs(const QVariantMap& mcs)
{
    // 加工坐标系「确定」：创建三轴显示（渲染线程），保留在视口中。
    m_input->mcsParams = mcs;
    m_input->hasMcs = true;
    update();
}

void GraphicsViewport::updateFacePicked(const QVariantMap& face)
{
    emit facePicked(face);
}

void GraphicsViewport::updateStockBounds(const QVariantMap& bounds)
{
    if (m_stockBounds == bounds)
        return;
    m_stockBounds = bounds;
    emit stockBoundsChanged();
}

void GraphicsViewport::addStockEntry(int id, const QString& name)
{
    QVariantMap entry;
    entry[QStringLiteral("id")] = id;
    entry[QStringLiteral("name")] = name;
    m_stocks.append(entry);
    emit stocksChanged();
}

void GraphicsViewport::resetStockEntries()
{
    if (m_stocks.isEmpty())
        return;
    m_stocks.clear();
    emit stocksChanged();
}

void GraphicsViewport::exportFile(const QUrl& url)
{
    const QString path = url.toLocalFile();
    if (path.isEmpty()) {
        setExportStatus(QStringLiteral("导出失败：无法从 %1 获取本地文件路径").arg(url.toString()));
        return;
    }
    setExportStatus(QStringLiteral("正在导出：%1 …").arg(QFileInfo(path).fileName()));
    m_input->exportPath = path;
    update();   // 触发渲染线程在 synchronize() 中读取并写文件
}

void GraphicsViewport::displayToolShape(const QString& kind, const QVariantMap& params)
{
    // 刀具库「3D 窗口」请求显示单个刀具/刀柄模型：写入待处理类型与参数并触发渲染线程生成。
    // 同时清空刀柄字段，避免上一次装配请求的残留刀柄被带入。
    m_input->toolShapeKind = kind;
    m_input->toolParams = params;
    m_input->holderShapeKind.clear();
    m_input->holderParams.clear();
    update();
}

void GraphicsViewport::displayToolAssembly(const QString& toolKind, const QVariantMap& toolParams,
                                           const QString& holderKind, const QVariantMap& holderParams)
{
    // 刀具库「装配信息」页请求显示刀具 + 刀柄装配：写入双方类型/参数并触发渲染线程生成。
    m_input->toolShapeKind = toolKind;
    m_input->toolParams = toolParams;
    m_input->holderShapeKind = holderKind;
    m_input->holderParams = holderParams;
    update();
}

void GraphicsViewport::mousePressEvent(QMouseEvent* event)
{
    m_input->buttons = event->buttons();
    m_input->pos = event->position();
    // 中键按下：开始框选放大（记录起点，先隐藏橡皮筋，待拖动后显示）
    if (event->button() == Qt::MiddleButton) {
        m_middleDragging = true;
        m_middlePressPos = event->position();
        setRubberBandVisible(false);
    }
    update();
    event->accept();
}

void GraphicsViewport::mouseMoveEvent(QMouseEvent* event)
{
    m_input->buttons = event->buttons();
    m_input->pos = event->position();
    // 中键拖动：更新框选橡皮筋矩形
    if (m_middleDragging && (event->buttons() & Qt::MiddleButton))
        setRubberBand(m_middlePressPos, event->position());
    update();
    event->accept();
}

void GraphicsViewport::mouseReleaseEvent(QMouseEvent* event)
{
    m_input->buttons = event->buttons();
    m_input->pos = event->position();
    // 中键松开：结束框选放大，隐藏橡皮筋（缩放由渲染线程在下一帧执行 WindowFit）
    if (event->button() == Qt::MiddleButton) {
        m_middleDragging = false;
        setRubberBandVisible(false);
    }
    update();
    event->accept();
}

void GraphicsViewport::wheelEvent(QWheelEvent* event)
{
    m_input->wheelDelta += event->angleDelta().y();
    update();
    event->accept();
}

void GraphicsViewport::hoverEnterEvent(QHoverEvent* event)
{
    m_input->hoverActive = true;
    m_input->pos = event->position();
    update();
}

void GraphicsViewport::hoverMoveEvent(QHoverEvent* event)
{
    m_input->hoverActive = true;
    m_input->pos = event->position();
    update();
}

void GraphicsViewport::hoverLeaveEvent(QHoverEvent* event)
{
    m_input->hoverActive = false;
    setCursorCoordinates("");   // 鼠标离开视口：清空状态栏坐标
    update();
}

void GraphicsViewport::setFeed(ViewportFeed* feed)
{
    m_feed = feed;
}

void GraphicsViewport::publishModelMesh(const std::shared_ptr<const camx::sim::TriMesh>& mesh)
{
    if (m_feed) m_feed->onModelMeshChanged(mesh);
}

void GraphicsViewport::publishModelCleared()
{
    if (m_feed) m_feed->onModelCleared();
}
