#pragma once

// 统一 CL 刀路数据结构（方案 §5）。
//
// 关键约束：
//   * CL 刀路在工作坐标系，不绑定机床轴；
//   * 每个刀位包含 TCP、刀轴与完整姿态（ToolPose），支持三轴到五轴；
//   * 区分 Rapid/Cutting/Approach/Retract/Linking/LeadIn/LeadOut/Dwell/Indexing/RotarySync；
//   * 解析直线/圆弧/螺旋线尽量保留，离散轨迹用 DiscreteGeometry。

#include "Cam/Core/cam_error.h"
#include "Cam/Core/cam_math.h"
#include "Cam/Core/cam_types.h"

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace camx::cam {

// 刀具参考点统一定义为刀尖点（TCP = tool tip / tool center point）。
// toolAxis 必须与 orientation 一致（orientation 把刀具局部 +Z 旋到 toolAxis）。
struct ToolPose {
    Vec3 tcpPosition{0.0, 0.0, 0.0};
    Vec3 toolAxis{0.0, 0.0, 1.0};
    Quat orientation = Quat::identity();

    double feedRate = 0.0;      // mm/min
    double spindleSpeed = 0.0;  // rpm

    bool isFinite() const {
        return tcpPosition.isFinite() && toolAxis.isFinite() &&
               std::isfinite(orientation.w) && std::isfinite(orientation.x) &&
               std::isfinite(orientation.y) && std::isfinite(orientation.z);
    }
};

enum class MotionType {
    Rapid,
    Cutting,      // 切削（含 first cut / cut）
    Engage,       // 进刀（NX CLS 6 / 37）
    StepOver,     // 步进（NX CLS 36）
    Approach,     // 接近 / 穿越 / 离开（NX CLS 211）
    Retract,
    Linking,
    LeadIn,
    LeadOut,
    Dwell,
    Indexing,
    RotarySync
};

inline const char* motionTypeName(MotionType t) {
    switch (t) {
    case MotionType::Rapid: return "rapid";
    case MotionType::Cutting: return "cutting";
    case MotionType::Engage: return "engage";
    case MotionType::StepOver: return "stepover";
    case MotionType::Approach: return "approach";
    case MotionType::Retract: return "retract";
    case MotionType::Linking: return "linking";
    case MotionType::LeadIn: return "lead_in";
    case MotionType::LeadOut: return "lead_out";
    case MotionType::Dwell: return "dwell";
    case MotionType::Indexing: return "indexing";
    case MotionType::RotarySync: return "rotary_sync";
    }
    return "cutting";
}

inline bool isCuttingMotion(MotionType t) {
    return t == MotionType::Cutting || t == MotionType::Engage || t == MotionType::StepOver ||
           t == MotionType::LeadIn || t == MotionType::LeadOut || t == MotionType::Approach ||
           t == MotionType::Retract || t == MotionType::RotarySync;
}

struct LineGeometry {
    Vec3 start;
    Vec3 end;
};

struct ArcGeometry {
    Vec3 center;
    Vec3 normal{0.0, 0.0, 1.0};
    double radius = 0.0;
    double startAngle = 0.0;   // rad
    double sweepAngle = 0.0;   // rad，正值为绕 normal 逆时针
};

struct HelixGeometry {
    Vec3 center;
    Vec3 axis{0.0, 0.0, 1.0};
    double radius = 0.0;
    double pitch = 0.0;        // mm / 转
    double startAngle = 0.0;   // rad
    double sweepAngle = 0.0;   // rad
};

struct DiscreteGeometry {
    std::vector<ToolPose> samples;
};

struct BSplineGeometry {
    int degree = 0;
    std::vector<double> knots;
    std::vector<double> weights;
    std::vector<Vec3> controlPoints;
};

using SegmentGeometry =
    std::variant<LineGeometry, ArcGeometry, HelixGeometry, DiscreteGeometry, BSplineGeometry>;

// 固定循环（钻孔/攻丝）。段仍保留几何用于显示/校验，后处理可选择用循环输出。
enum class DrillCycleType { Drill, Peck, Dwell, Tap };

inline const char* drillCycleTypeName(DrillCycleType t) {
    switch (t) {
    case DrillCycleType::Drill: return "drill";
    case DrillCycleType::Peck: return "peck";
    case DrillCycleType::Dwell: return "dwell";
    case DrillCycleType::Tap: return "tap";
    }
    return "drill";
}

struct DrillCycle {
    DrillCycleType type = DrillCycleType::Drill;
    Vec3 position;          // 孔口 XY（Z 为 R 平面或孔口）
    Vec3 axis{0.0, 0.0, -1.0};
    double rPlane = 0.0;    // 退刀/安全平面 Z
    double depth = 0.0;     // 孔底 Z（绝对）
    double peck = 0.0;      // 每次啄钻深度 mm，0 = 不啄钻
    double dwell = 0.0;     // 孔底暂停 s
    double feed = 0.0;      // mm/min
};

struct ToolpathSegment {
    std::uint64_t id = 0;
    SegmentGeometry geometry;
    MotionType motionType = MotionType::Cutting;
    double feedRate = 0.0;
    bool isCutting = false;
    int cycleIndex = -1;   // >=0 表示该段是一次固定循环的占位段（后处理用）
    Vec3 toolAxis{0.0, 0.0, 1.0};   // 该段终点刀位（GOTO）的刀轴 ijk；三轴恒为 +Z。
                                     // 段起点刀轴 = 上一段的 toolAxis（首段见 AptToolpath::startToolAxis）。
};

struct Toolpath {
    std::string id;
    std::string name;       // 刀路名称（如 TOOL PATH/ 名称）
    OperationId operationId;
    ToolId toolId;

    std::vector<ToolpathSegment> segments;
    std::vector<DrillCycle> drillCycles;

    double totalLength = 0.0;   // mm
    double estimatedTime = 0.0; // min

    bool isValid = false;
    std::vector<std::string> validationMessages;
};

struct ToolpathGroup {
    OperationId operationId;
    std::vector<Toolpath> toolpaths;
    std::uint64_t inputRevision = 0;
    std::uint64_t outputRevision = 0;
    bool generated = false;

    std::size_t segmentCount() const {
        std::size_t n = 0;
        for (const auto& t : toolpaths) n += t.segments.size();
        return n;
    }
};

// —— 几何辅助 ——
void arcBasis(const Vec3& normal, Vec3& u, Vec3& v);
Vec3 arcPoint(const ArcGeometry& a, double angle);
Vec3 helixPoint(const HelixGeometry& h, double angle);

Vec3 segmentStart(const SegmentGeometry& g);
Vec3 segmentEnd(const SegmentGeometry& g);
double segmentLength(const SegmentGeometry& g);
bool segmentIsFinite(const SegmentGeometry& g);

// —— 刀路构造器 ——
class ToolpathBuilder {
public:
    ToolpathBuilder(OperationId operationId, ToolId toolId, std::string toolpathId = {});

    std::uint64_t addLine(const Vec3& start, const Vec3& end, MotionType motion,
                          double feedRate = 0.0, bool cutting = false);
    std::uint64_t addArc(const Vec3& center, const Vec3& normal, double radius,
                         double startAngle, double sweepAngle, MotionType motion,
                         double feedRate = 0.0, bool cutting = false);
    std::uint64_t addHelix(const Vec3& center, const Vec3& axis, double radius,
                           double pitch, double startAngle, double sweepAngle,
                           MotionType motion, double feedRate = 0.0, bool cutting = false);
    std::uint64_t addPolyline(const std::vector<Vec3>& points, MotionType motion,
                              double feedRate = 0.0, bool cutting = false,
                              const Quat& orientation = Quat::identity());
    std::uint64_t addDiscrete(const std::vector<ToolPose>& poses, MotionType motion,
                              double feedRate = 0.0, bool cutting = false);
    std::uint64_t addBSpline(int degree, std::vector<double> knots, std::vector<double> weights,
                             std::vector<Vec3> controlPoints, MotionType motion,
                             double feedRate = 0.0, bool cutting = false);

    int addCycle(const DrillCycle& cycle);
    // 给最近一个 cycle 增加一个占位段（几何为孔底/孔口直线，用于显示与校验）。
    void addCycleSegment(int cycleIndex, const Vec3& start, const Vec3& end,
                         MotionType motion, double feedRate);

    std::uint64_t nextId() const { return m_nextId; }
    Toolpath& path() { return m_path; }
    const Toolpath& path() const { return m_path; }

    // 汇总长度/时间、执行基础校验并返回最终刀路。
    Toolpath finish(double rapidFeed = 10000.0);

private:
    Toolpath m_path;
    std::uint64_t m_nextId = 1;
};

// —— 校验与统计 ——
ValidationResult validateToolpath(const Toolpath& path);
void recomputeToolpathStats(Toolpath& path, double rapidFeed = 10000.0);

// 采样：把解析几何按弦高/姿态误差离散为刀位点（方案 §9.1）。
struct SampledPose {
    ToolPose pose;
    MotionType motion = MotionType::Cutting;
    double feedRate = 0.0;
    bool isCutting = false;
};

struct SamplingOptions {
    double chordTolerance = 0.01;    // mm
    double angleTolerance = 0.5 * kPi / 180.0; // rad（圆弧/姿态）
    double maxStepLength = 5.0;      // mm
    std::size_t maxSamplesPerSegment = 10000;
};

std::vector<SampledPose> sampleSegment(const ToolpathSegment& segment,
                                       const SamplingOptions& options,
                                       const Quat& orientation = Quat::identity());
std::vector<SampledPose> sampleToolpath(const Toolpath& path, const SamplingOptions& options);

// BSpline 求值（de Boor）。
Vec3 evaluateBSpline(const BSplineGeometry& spline, double u);

} // namespace camx::cam
