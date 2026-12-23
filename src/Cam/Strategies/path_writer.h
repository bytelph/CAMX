#pragma once

// 策略共用的 CL 刀路写出器：维护当前位置、进给/快速运动类型，
// 并在结束时统一做平滑、统计、校验与 ToolpathGroup 包装。

#include "Cam/Strategies/strategy.h"
#include "Cam/Toolpath/path_utils.h"

#include <utility>

namespace camx::cam {

class PathWriter {
public:
    PathWriter(const Operation& operation, const StrategyOptions& options)
        : m_builder(operation.id, operation.tool.id, operation.id + "_TP"),
          m_feed(operation.cutting.feedRate > 0.0 ? operation.cutting.feedRate : 300.0),
          m_rapid(options.rapidFeed) {}

    bool started() const { return m_started; }
    const Vec3& current() const { return m_current; }
    ToolpathBuilder& builder() { return m_builder; }
    double feed() const { return m_feed; }

    void rapidTo(const Vec3& p) { move(p, MotionType::Rapid, m_rapid, false); }
    void cutTo(const Vec3& p) { move(p, MotionType::Cutting, m_feed, true); }
    void approachTo(const Vec3& p) { move(p, MotionType::Approach, m_feed, true); }
    void leadInTo(const Vec3& p) { move(p, MotionType::LeadIn, m_feed, true); }
    void leadOutTo(const Vec3& p) { move(p, MotionType::LeadOut, m_feed, true); }
    void retractTo(const Vec3& p) { move(p, MotionType::Retract, m_rapid, false); }
    void linkTo(const Vec3& p) { move(p, MotionType::Linking, m_feed, false); }

    void retractToSafe(double safeZ) {
        if (m_started)
            rapidTo({m_current.x, m_current.y, safeZ});
    }

    // 用于直接向 builder 写入固定循环占位段后同步逻辑位置。
    void forcePosition(const Vec3& p) {
        m_current = p;
        m_started = true;
    }

private:
    void move(const Vec3& p, MotionType type, double feedRate, bool cutting) {
        if (!m_started) {
            m_current = p;
            m_started = true;
            return;
        }
        if (distance(m_current, p) < 1e-7)
            return;
        m_builder.addLine(m_current, p, type, feedRate, cutting);
        m_current = p;
    }

    ToolpathBuilder m_builder;
    double m_feed = 300.0;
    double m_rapid = 10000.0;
    Vec3 m_current;
    bool m_started = false;
};

inline void appendValidation(ValidationResult& dst, const ValidationResult& src) {
    dst.messages.insert(dst.messages.end(), src.messages.begin(), src.messages.end());
}

inline StrategyResult finalizeToolpath(const Operation& operation,
                                       const StrategyOptions& options, PathWriter& writer,
                                       ValidationResult validation) {
    StrategyResult result;
    result.validation = std::move(validation);
    if (!writer.started()) {
        result.validation.error(ErrorCode::PathEmpty, "没有生成任何刀路");
        return result;
    }

    Toolpath path = writer.builder().finish(options.rapidFeed);
    smoothToolpath(path);
    recomputeToolpathStats(path, options.rapidFeed);
    if (path.segments.empty()) {
        result.validation.error(ErrorCode::PathEmpty, "刀路为空或全部为退化段");
        return result;
    }

    appendValidation(result.validation, validateToolpath(path));
    path.isValid = validateToolpath(path).ok();

    result.group.operationId = operation.id;
    result.group.inputRevision = operation.inputRevision;
    result.group.outputRevision = operation.inputRevision;
    result.group.generated = true;
    result.group.toolpaths.push_back(std::move(path));
    return result;
}

} // namespace camx::cam
