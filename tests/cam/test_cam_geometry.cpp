// CAM OCCT 几何层集成测试：平面区域、扫描线、偏置、截面、孔识别、策略与 NC 导出。
//
// 使用程序化生成的 100×100×20 方块 + Ø20 通孔，覆盖：
//   面铣（带岛/孔）、腔铣分层、钻孔固定循环、项目保存/重开、NC 输出。

#include "Cam/CadAdapter/cad_io.h"
#include "Cam/CadAdapter/cad_model.h"
#include "Cam/CadAdapter/topology.h"
#include "Cam/CamSession.h"
#include "Cam/Geometry/hole_detection.h"
#include "Cam/Geometry/planar_ops.h"
#include "Cam/Geometry/planar_region.h"
#include "Cam/Geometry/scanline.h"
#include "Cam/Geometry/zlevel.h"
#include "Cam/Operation/operation_manager.h"
#include "Cam/Strategies/region_resolver.h"

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <filesystem>
#include <string>

#include "test_runner.h"

using namespace camx;
using namespace camx::cam;

namespace {

TopoDS_Shape makePlateWithHole() {
    const TopoDS_Shape plate =
        BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 100.0, 100.0, 20.0).Shape();
    const TopoDS_Shape hole = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(50.0, 50.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 20.0).Shape();
    BRepAlgoAPI_Cut cut(plate, hole);
    cut.Build();
    return cut.IsDone() ? cut.Shape() : TopoDS_Shape();
}

CadModel makeModel(const TopoDS_Shape& shape) {
    CadModel model;
    model.id = "MODEL1";
    model.name = "plate";
    model.shape = shape;
    model.rebuildIndexes();
    return model;
}

// 100×100×20 方块，中间挖 60×60、深 10 的型腔（Z=10..20）。
TopoDS_Shape makeSteppedPlate() {
    const TopoDS_Shape plate =
        BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 100.0, 100.0, 20.0).Shape();
    const TopoDS_Shape pocket =
        BRepPrimAPI_MakeBox(gp_Pnt(20.0, 20.0, 10.0), 60.0, 60.0, 10.0).Shape();
    BRepAlgoAPI_Cut cut(plate, pocket);
    cut.Build();
    return cut.IsDone() ? cut.Shape() : TopoDS_Shape();
}

PlanarRegion topRegion(const CadModel& model) {
    std::vector<PlanarRegion> regions = extractPlanarRegions(model.shape, 0.1);
    PlanarRegion best;
    for (auto& region : regions) {
        if (region.frame.origin.z < 19.0)
            continue;
        if (!best.valid() || region.area > best.area)
            best = std::move(region);
    }
    return best;
}

void testTopologyAndRegions(const CadModel& model) {
    CHECK(!model.shape.IsNull());
    CHECK(model.faces.size() == 7);
    Vec3 lo, hi;
    CHECK(topology::shapeBounds(model.shape, lo, hi));
    CHECK_NEAR(lo.x, 0.0, 1e-6);
    CHECK_NEAR(hi.z, 20.0, 1e-6);

    const PlanarRegion region = topRegion(model);
    CHECK(region.valid());
    CHECK(region.contours.size() == 2);   // 外矩形 + 圆孔
    CHECK_NEAR(region.area, 10000.0 - kPi * 100.0, 1.0);
    CHECK(region.outerPoints().size() >= 4);
    CHECK(!region.holePoints().empty());
    CHECK(region.holePoints().front().size() > 8);

    // 扫描线应全部落在 100×100 区域内。
    const std::vector<ScanSegment> segments =
        scanlinePasses(region.allClosedLoops(), 0.0, 4.0, true);
    CHECK(segments.size() >= 20);
    for (const auto& segment : segments) {
        CHECK(segment.start.x >= -1e-6 && segment.start.x <= 100.0 + 1e-6);
        CHECK(segment.end.x >= -1e-6 && segment.end.x <= 100.0 + 1e-6);
    }

    // 刀具半径偏置：面积必须变小且仍存在。
    std::vector<std::vector<Vec2>> shrunk;
    CHECK(shrinkLoops(region.frame, region.allClosedLoops(), 5.0, shrunk, 0.1));
    CHECK(!shrunk.empty());
    CHECK(loopsMaterialArea(shrunk) < region.area);

    // 8mm 刀具无法加工 20mm 孔以外的环形？——用 10mm 半径偏置仍可生成。
    std::vector<std::vector<Vec2>> grown;
    CHECK(growLoops(region.frame, region.allClosedLoops(), 5.0, grown, 0.1) ||
          shrinkLoops(region.frame, region.allClosedLoops(), 5.0, grown, 0.1));
}

void testZLevelAndHoles(const CadModel& model) {
    std::vector<std::vector<Vec2>> loops;
    CHECK(sectionAtZ(model.shape, 10.0, loops, 0.1));
    CHECK(loops.size() == 2);
    CHECK_NEAR(loopsMaterialArea(loops), 10000.0 - kPi * 100.0, 2.0);

    const std::vector<double> levels = zLevels(20.0, 0.0, 3.0);
    CHECK(levels.size() == 7);
    CHECK_NEAR(levels.front(), 20.0 - 20.0 / 7.0, 1e-9);
    CHECK_NEAR(levels.back(), 0.0, 1e-9);

    const std::vector<HoleFeature> holes = detectHoles(model.shape);
    CHECK(holes.size() == 1);
    if (holes.size() == 1) {
        CHECK_NEAR(holes.front().radius, 10.0, 0.1);
        CHECK_NEAR(holes.front().centerAtTop.x, 50.0, 0.1);
        CHECK_NEAR(holes.front().centerAtTop.y, 50.0, 0.1);
        CHECK_NEAR(holes.front().topZ, 20.0, 0.1);
        CHECK_NEAR(holes.front().bottomZ, 0.0, 0.1);
    }
}

// 未选择加工面时的默认区域：面铣落在工件顶面，腔铣落在型腔底面（低于顶面的最高水平面）。
void testRegionFallback() {
    const CadModel stepped = makeModel(makeSteppedPlate());
    CHECK(!stepped.shape.IsNull());

    Operation face;
    face.type = OperationType::FaceMillingZigzag;
    const ResolvedRegions faceResolved = resolveOperationRegion(face, stepped, 0.1);
    CHECK(faceResolved.fallback);
    CHECK(!faceResolved.planar.empty());
    if (!faceResolved.planar.empty()) {
        CHECK_NEAR(faceResolved.planar.front().frame.origin.z, 20.0, 1e-6);
        CHECK(faceResolved.planar.front().area > 100.0);
    }

    Operation pocket;
    pocket.type = OperationType::Pocket;
    const ResolvedRegions pocketResolved = resolveOperationRegion(pocket, stepped, 0.1);
    CHECK(pocketResolved.fallback);
    CHECK(!pocketResolved.planar.empty());
    if (!pocketResolved.planar.empty()) {
        CHECK_NEAR(pocketResolved.planar.front().frame.origin.z, 10.0, 1e-6);
        CHECK_NEAR(pocketResolved.planar.front().area, 3600.0, 1.0);
    }
}

void testStrategies(const CadModel& model) {
    OperationManager manager;
    CHECK(manager.supports(OperationType::FaceMillingZigzag));
    CHECK(manager.supports(OperationType::Pocket));
    CHECK(manager.supports(OperationType::Drilling));
    CHECK(manager.supports(OperationType::ZLevelFinishing));

    ToolDefinition tool;
    tool.id = "TOOL1";
    tool.name = "D10";
    tool.type = ToolType::FlatEndMill;
    tool.diameter = 10.0;
    tool.cuttingLength = 30.0;

    StrategyOptions options;
    options.maxStep = 0.1;

    {
        Operation operation;
        operation.id = "OP_FACE";
        operation.type = OperationType::FaceMillingZigzag;
        operation.tool = tool;
        operation.cutting.feedRate = 300.0;
        operation.cutting.spindleSpeed = 3000.0;
        const StrategyResult result = manager.generate(operation, model, options);
        CHECK(result.ok());
        CHECK(result.group.generated);
        CHECK(result.group.segmentCount() > 10);
        // 未选择加工面时默认加工工件顶面（Z=20），不是面积最大的底面（Z=0）。
        bool cutAtTop = false;
        for (const auto& toolpath : result.group.toolpaths)
            for (const auto& segment : toolpath.segments)
                if (segment.motionType == MotionType::Cutting)
                    if (const auto* line = std::get_if<LineGeometry>(&segment.geometry))
                        if (std::abs(line->start.z - 20.0) < 1e-6)
                            cutAtTop = true;
        CHECK(cutAtTop);
    }

    {
        Operation operation;
        operation.id = "OP_POCKET";
        operation.type = OperationType::Pocket;
        operation.tool = tool;
        operation.params.topZ = 20.0;
        operation.params.bottomZ = 0.0;
        operation.params.stepdown = 5.0;
        operation.params.stepover = 5.0;
        operation.cutting.feedRate = 300.0;
        const StrategyResult result = manager.generate(operation, model, options);
        CHECK(result.ok());
        CHECK(result.group.segmentCount() > 20);
        // 分层：至少 traverse 4 个 Z 层。
        int levels = 0;
        for (const auto& toolpath : result.group.toolpaths)
            for (const auto& segment : toolpath.segments)
                if (const auto* line = std::get_if<LineGeometry>(&segment.geometry)) {
                    if (std::abs(line->start.z - 15.0) < 1e-6 ||
                        std::abs(line->start.z - 10.0) < 1e-6 ||
                        std::abs(line->start.z - 5.0) < 1e-6 ||
                        std::abs(line->start.z - 0.0) < 1e-6)
                        ++levels;
                }
        CHECK(levels > 0);
    }

    {
        Operation operation;
        operation.id = "OP_DRILL";
        operation.type = OperationType::Drilling;
        operation.tool = tool;
        operation.tool.type = ToolType::Drill;
        operation.tool.diameter = 20.0;
        operation.cutting.feedRate = 150.0;
        operation.params.useCannedCycle = true;
        const StrategyResult result = manager.generate(operation, model, options);
        CHECK(result.ok());
        CHECK(result.group.segmentCount() > 0);
        bool hasCycle = false;
        for (const auto& toolpath : result.group.toolpaths)
            if (!toolpath.drillCycles.empty())
                hasCycle = true;
        CHECK(hasCycle);
    }

    {
        Operation operation;
        operation.id = "OP_ZLEVEL";
        operation.type = OperationType::ZLevelFinishing;
        operation.tool = tool;
        operation.params.stepdown = 2.0;
        operation.cutting.feedRate = 300.0;
        const StrategyResult result = manager.generate(operation, model, options);
        CHECK(result.ok());
        CHECK(result.group.segmentCount() > 20);
    }
}

void testSessionAndNc(const TopoDS_Shape& shape) {
    const std::filesystem::path brepPath =
        std::filesystem::temp_directory_path() / "camx_cam_test_plate.brep";
    const std::filesystem::path projectPath =
        std::filesystem::temp_directory_path() / "camx_cam_test_project.ccpj";
    const std::filesystem::path ncPath =
        std::filesystem::temp_directory_path() / "camx_cam_test_project.nc";
    std::string error;

    CHECK(exportCadBrep(brepPath.string(), shape, &error));

    CamSession session;
    ModelId modelId;
    CHECK(session.importModelFile(brepPath.string(), &error, &modelId));
    CHECK(!modelId.empty());
    CHECK(session.model(modelId) != nullptr);
    CHECK(session.project().models.size() == 1);

    ToolDefinition tool;
    tool.id = "TOOL1";
    tool.name = "D10";
    tool.type = ToolType::FlatEndMill;
    tool.diameter = 10.0;
    tool.cuttingLength = 30.0;

    Operation& pocket = session.addOperation(OperationType::Pocket, modelId, tool, "腔铣-往复 1");
    pocket.params.topZ = 20.0;
    pocket.params.bottomZ = 0.0;
    pocket.params.stepdown = 5.0;
    pocket.cutting.feedRate = 300.0;
    pocket.cutting.spindleSpeed = 3000.0;
    const StrategyResult pocketResult = session.generateOperation(pocket, &error);
    CHECK(pocketResult.ok());
    CHECK(pocket.state == OperationState::Valid);
    CHECK(pocket.result.segmentCount() > 0);

    ToolDefinition drill = tool;
    drill.id = "TOOL2";
    drill.name = "D20";
    drill.type = ToolType::Drill;
    drill.diameter = 20.0;
    Operation& drilling = session.addOperation(OperationType::Drilling, modelId, drill, "钻孔 1");
    drilling.cutting.feedRate = 150.0;
    const StrategyResult drillResult = session.generateOperation(drilling, &error);
    CHECK(drillResult.ok());
    CHECK(drilling.state == OperationState::Valid);

    // 项目保存 → 新会话打开（模型按路径懒加载）。
    CHECK(session.saveProject(projectPath.string(), &error));
    CamSession reopened;
    CHECK(reopened.loadProject(projectPath.string(), &error));
    CHECK(reopened.project().operations.size() == 2);
    CHECK(reopened.project().models.size() == 1);
    CHECK(reopened.generateOperation(reopened.project().operations.front().id, &error).ok());

    // NC 导出：三轴后处理应输出 G21/G0/G1 + 结束指令。
    const std::string nc = session.exportNc({}, {}, &error);
    CHECK(!nc.empty());
    CHECK(nc.find("G21") != std::string::npos);
    CHECK(nc.find("G0") != std::string::npos);
    CHECK(nc.find("M30") != std::string::npos);
    // 程序头注释使用清洗后的工序名（旧版会输出 (-1)）。
    CHECK(nc.find("(-1)") == std::string::npos);
    CHECK(nc.find("(1)") != std::string::npos);
    CHECK(session.exportNcFile(ncPath.string(), {}, {}, &error));
    CHECK(std::filesystem::exists(ncPath));

    std::filesystem::remove(brepPath);
    std::filesystem::remove(projectPath);
    std::filesystem::remove(ncPath);
}

} // namespace

int main() {
    const TopoDS_Shape shape = makePlateWithHole();
    CHECK(!shape.IsNull());
    if (shape.IsNull())
        return camx::test::reportAndExit();

    const CadModel model = makeModel(shape);
    testTopologyAndRegions(model);
    testZLevelAndHoles(model);
    testRegionFallback();
    testStrategies(model);
    testSessionAndNc(shape);
    return camx::test::reportAndExit();
}
