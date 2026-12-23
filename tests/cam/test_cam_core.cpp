// CAM 核心（无 OCCT/Qt）单元测试：数学、CL 刀路、采样、三轴运动学、后处理、项目序列化。

#include "Cam/Core/cam_math.h"
#include "Cam/Kinematics/three_axis.h"
#include "Cam/Postprocessor/postprocessor.h"
#include "Cam/Project/project.h"
#include "Cam/Toolpath/sampling.h"
#include "Cam/Toolpath/toolpath.h"

#include <filesystem>
#include <fstream>
#include <string>

#include "test_runner.h"

using namespace camx;
using namespace camx::cam;

namespace {

void testMath() {
    const Vec3 a{1.0, 2.0, 3.0};
    const Vec3 b{4.0, -5.0, 6.0};
    CHECK_NEAR(a.dot(b), 4.0 - 10.0 + 18.0, 1e-12);
    CHECK_NEAR(a.cross(b).x, 2.0 * 6.0 - 3.0 * (-5.0), 1e-12);
    CHECK_NEAR((Vec3{3.0, 4.0, 0.0}.length()), 5.0, 1e-12);
    CHECK_NEAR((Vec3{3.0, 0.0, 0.0}.normalized().x), 1.0, 1e-12);

    const Quat q = Quat::fromAxisAngle(Vec3{0.0, 0.0, 1.0}, kPi * 0.5);
    const Vec3 rotated = q.rotate(Vec3{1.0, 0.0, 0.0});
    CHECK_NEAR(rotated.x, 0.0, 1e-12);
    CHECK_NEAR(rotated.y, 1.0, 1e-12);

    Frame frame;
    frame.origin = {1.0, 2.0, 3.0};
    frame.xAxis = {1.0, 0.0, 0.0};
    frame.yAxis = {0.0, 1.0, 0.0};
    frame.zAxis = {0.0, 0.0, 1.0};
    const Vec3 world = frame.toWorld(Vec2{2.0, -1.0}, 5.0);
    CHECK_NEAR(world.x, 3.0, 1e-12);
    CHECK_NEAR(world.y, 1.0, 1e-12);
    CHECK_NEAR(world.z, 8.0, 1e-12);
    const Vec3 planar = frame.toLocal(Vec3{3.0, 1.0, 8.0});
    CHECK_NEAR(planar.x, 2.0, 1e-12);
    CHECK_NEAR(planar.y, -1.0, 1e-12);
}

void testToolpathBuilderAndSampling() {
    ToolpathBuilder builder("OP1", "TOOL1");
    builder.addLine({0.0, 0.0, 10.0}, {0.0, 0.0, 0.0}, MotionType::Rapid, 0.0, false);
    builder.addLine({0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, MotionType::Cutting, 300.0, true);
    builder.addArc({10.0, 5.0, 0.0}, {0.0, 0.0, 1.0}, 5.0, -kPi * 0.5, kPi * 0.5,
                   MotionType::Cutting, 300.0, true);
    Toolpath path = builder.finish(10000.0);

    CHECK(path.segments.size() == 3);
    CHECK(path.segments[1].isCutting);
    CHECK_NEAR(path.totalLength, 10.0 + 10.0 + kPi * 5.0 * 0.5, 1e-6);
    const ValidationResult validation = validateToolpath(path);
    CHECK(validation.ok());

    SamplingOptions options;
    options.maxStepLength = 2.0;
    options.angleTolerance = kPi / 180.0 * 10.0;
    options.chordTolerance = 0.001;
    const std::vector<SampledPose> samples = sampleToolpath(path, options);
    CHECK(samples.size() > 10);
    CHECK_NEAR(samples.front().pose.tcpPosition.z, 10.0, 1e-12);
    // 最后一段圆弧终点应在 (15, 5, 0)。
    CHECK_NEAR(samples.back().pose.tcpPosition.x, 15.0, 1e-6);
    CHECK_NEAR(samples.back().pose.tcpPosition.y, 5.0, 1e-6);

    // 圆弧长度保留为解析几何，采样只用于后处理/显示。
    CHECK(std::holds_alternative<ArcGeometry>(path.segments[2].geometry));
}

void testThreeAxisKinematicsAndPost() {
    const MachineDefinition machine = MachineDefinition::threeAxisMill();
    ThreeAxisKinematics kinematics(machine);

    ToolPose pose;
    pose.tcpPosition = {1.0, 2.0, -3.0};
    pose.toolAxis = {0.0, 0.0, 1.0};
    const IKResult ik = kinematics.inverse(pose, {});
    CHECK(ik.reachable);
    CHECK(ik.candidates.size() == 1);
    if (!ik.candidates.empty()) {
        CHECK_NEAR(ik.candidates.front().get("X"), 1.0, 1e-12);
        CHECK_NEAR(ik.candidates.front().get("Z"), -3.0, 1e-12);
    }

    ToolPose tilted = pose;
    tilted.toolAxis = {0.0, 0.3, 0.954};
    CHECK(!kinematics.inverse(tilted, {}).reachable);

    ToolpathBuilder builder("OP1", "TOOL1");
    builder.addLine({0.0, 0.0, 10.0}, {0.0, 0.0, 0.0}, MotionType::Rapid, 0.0, false);
    builder.addLine({0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, MotionType::Cutting, 300.0, true);
    const Toolpath path = builder.finish(10000.0);

    PostContext context;
    context.machine = machine;
    const std::string nc = postProcessThreeAxis(path, context);
    CHECK(nc.find("G21") != std::string::npos);
    CHECK(nc.find("G0") != std::string::npos || nc.find("G00") != std::string::npos);
    CHECK(nc.find("G1") != std::string::npos || nc.find("G01") != std::string::npos);
    CHECK(nc.find("M30") != std::string::npos);
}

void testProjectRoundtrip() {
    CamProject project;
    project.name = "测试项目";
    project.workpiece.partModelId = "MODEL1";
    project.workpiece.hasStockBox = true;
    project.workpiece.stockMin = {0.0, 0.0, 0.0};
    project.workpiece.stockMax = {100.0, 80.0, 20.0};

    Operation operation;
    operation.id = "OP1";
    operation.name = "面铣";
    operation.type = OperationType::FaceMillingZigzag;
    operation.tool.id = "TOOL1";
    operation.tool.diameter = 10.0;
    operation.cutting.feedRate = 300.0;
    operation.cutting.spindleSpeed = 3000.0;

    ToolpathBuilder builder(operation.id, operation.tool.id);
    builder.addLine({0.0, 0.0, 20.0}, {0.0, 0.0, 0.0}, MotionType::Rapid, 0.0, false);
    builder.addArc({0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 5.0, 0.0, kPi,
                   MotionType::Cutting, 300.0, true);
    operation.result.toolpaths.push_back(builder.finish());
    operation.result.generated = true;
    operation.result.operationId = operation.id;
    operation.state = OperationState::Valid;
    project.operations.push_back(operation);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "camx_cam_roundtrip.ccpj";
    std::string error;
    CHECK(saveProjectFile(path.string(), project, &error));

    CamProject loaded;
    CHECK(loadProjectFile(path.string(), loaded, &error));
    CHECK(loaded.name == project.name);
    CHECK(loaded.models.empty() == project.models.empty());
    CHECK(loaded.operations.size() == 1);
    if (loaded.operations.size() == 1) {
        const Operation& op = loaded.operations.front();
        CHECK(op.id == "OP1");
        CHECK(op.type == OperationType::FaceMillingZigzag);
        CHECK_NEAR(op.tool.diameter, 10.0, 1e-12);
        CHECK_NEAR(op.cutting.feedRate, 300.0, 1e-12);
        CHECK(op.result.generated);
        CHECK(op.result.toolpaths.size() == 1);
        if (!op.result.toolpaths.empty()) {
            const Toolpath& toolpath = op.result.toolpaths.front();
            CHECK(toolpath.segments.size() == 2);
            CHECK(std::holds_alternative<ArcGeometry>(toolpath.segments[1].geometry));
            if (std::holds_alternative<ArcGeometry>(toolpath.segments[1].geometry)) {
                const ArcGeometry& arc = std::get<ArcGeometry>(toolpath.segments[1].geometry);
                CHECK_NEAR(arc.radius, 5.0, 1e-12);
                CHECK_NEAR(arc.sweepAngle, kPi, 1e-9);
            }
        }
    }

    std::filesystem::remove(path);
}

void testToolpathJson() {
    ToolpathBuilder builder("OP9", "T9");
    builder.addHelix({0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 3.0, 1.0, 0.0, kPi * 2.0,
                     MotionType::Cutting, 200.0, true);
    const Toolpath path = builder.finish();
    const std::string json = toJson(path);
    Toolpath restored;
    std::string error;
    CHECK(fromJson(json, restored, &error));
    CHECK(restored.segments.size() == 1);
    CHECK(std::holds_alternative<HelixGeometry>(restored.segments.front().geometry));
    if (std::holds_alternative<HelixGeometry>(restored.segments.front().geometry)) {
        const HelixGeometry& helix = std::get<HelixGeometry>(restored.segments.front().geometry);
        CHECK_NEAR(helix.pitch, 1.0, 1e-12);
        CHECK_NEAR(helix.sweepAngle, kPi * 2.0, 1e-9);
    }
}

} // namespace

int main() {
    testMath();
    testToolpathBuilderAndSampling();
    testThreeAxisKinematicsAndPost();
    testProjectRoundtrip();
    testToolpathJson();
    return camx::test::reportAndExit();
}
