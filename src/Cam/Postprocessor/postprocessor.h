#pragma once

// NC 后处理（方案 §11）。
//
// 转换链：CL Toolpath → Machine Kinematics → Machine Axis Motion → Controller Post → NC。
// 后处理只接收运动学转换后的机床轴运动；不得把工件坐标系 CL 点直接写成 NC XYZABC。

#include "Cam/Core/cam_error.h"
#include "Cam/Kinematics/machine.h"
#include "Cam/Toolpath/toolpath.h"

#include <optional>
#include <string>
#include <vector>

namespace camx::cam {

struct PostContext {
    MachineDefinition machine;
    std::string controllerName = "generic_fanuc";
    std::string programName = "CAMX";
    std::string outputPath;
    int programNumber = 1;
};

// 单个机床运动块（可能对应 CL 直线/圆弧/循环占位段）。
struct MachineMotion {
    MachineAxisPosition axes;
    MotionType motionType = MotionType::Cutting;
    double feedRate = 0.0;
    double spindleSpeed = 0.0;
    int cycleIndex = -1;
    std::optional<ArcGeometry> arc;   // 仅 3 轴 XY 平面圆弧保留，其余线性化
};

struct MachineMotionProgram {
    MachineDefinition machine;
    std::vector<MachineMotion> motions;
    std::vector<DrillCycle> cycles;
    double estimatedTime = 0.0;
};

class IPostprocessor {
public:
    virtual ~IPostprocessor() = default;

    virtual std::string name() const = 0;
    virtual ValidationResult validate(const PostContext& context) const = 0;
    virtual std::string generate(const MachineMotionProgram& motion,
                                 const PostContext& context) = 0;
};

struct PostOptions {
    bool useCannedCycles = true;
    bool includeLineNumbers = false;
    int lineNumberStart = 10;
    int lineNumberStep = 10;
    bool outputCoolant = true;
    bool outputToolChange = true;
    bool useInches = false;
    int decimals = 4;
    double rapidFeed = 10000.0;
    std::string coolantOn = "M8";
    std::string coolantOff = "M9";
};

// 通用 Fanuc 风格三轴后处理器（G0/G1/G2/G3、G81/G83、G54、M6、M3/M5）。
class GenericFanucPost final : public IPostprocessor {
public:
    explicit GenericFanucPost(PostOptions options = {});

    std::string name() const override { return "generic_fanuc"; }
    ValidationResult validate(const PostContext& context) const override;
    std::string generate(const MachineMotionProgram& motion,
                         const PostContext& context) override;

private:
    PostOptions m_options;
};

// 把 CL 刀路采样并通过运动学映射为机床轴运动。
// workCoordinate：工件坐标系 → 世界坐标（通常单位阵）。三轴实现支持 XY 圆弧。
MachineMotionProgram buildMachineMotionProgram(const Toolpath& path,
                                               const IKinematicsSolver& solver,
                                               const Mat4& workCoordinate = Mat4::identity(),
                                               const SamplingOptions& sampling = {},
                                               double spindleSpeed = 0.0);

// 便捷：三轴后处理整条刀路。
std::string postProcessThreeAxis(const Toolpath& path, const PostContext& context,
                                 const PostOptions& options = {});

} // namespace camx::cam
