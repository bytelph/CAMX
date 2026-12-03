#include "Sim/Tool/tool_factory.h"

#include "Sim/Common/mat4.h" // kPi

#include <cmath>

namespace camx::sim {

ToolProfile makeFlatEndProfile(double diameter, double length) {
    const double r = diameter * 0.5;
    ToolProfile p;
    p.segments.push_back(ProfileSegment::line(0, 0.0, 0.0, r, 0.0));      // 底面
    p.segments.push_back(ProfileSegment::line(1, r, 0.0, r, length));      // 侧面
    p.segments.push_back(ProfileSegment::line(2, r, length, 0.0, length)); // 顶面
    return p;
}

ToolProfile makeBallEndProfile(double diameter, double length) {
    const double r = diameter * 0.5;
    ToolProfile p;
    // 半球:圆心 (0,r)、半径 r,从 -90°(刀尖 (0,0)) 到 0°(赤道 (r,r))。
    p.segments.push_back(ProfileSegment::arc(0, 0.0, r, r, -0.5 * kPi, 0.0));
    p.segments.push_back(ProfileSegment::line(1, r, r, r, length));        // 侧面
    p.segments.push_back(ProfileSegment::line(2, r, length, 0.0, length)); // 顶面
    return p;
}

ToolProfile makeCornerRadiusProfile(double diameter, double cornerRadius, double length) {
    const double r = diameter * 0.5;
    const double rb = r - cornerRadius; // 底平面半径
    ToolProfile p;
    p.segments.push_back(ProfileSegment::line(0, 0.0, 0.0, rb, 0.0));                 // 底面
    p.segments.push_back(ProfileSegment::arc(1, rb, cornerRadius, cornerRadius,
                                             -0.5 * kPi, 0.0));                       // 圆角
    p.segments.push_back(ProfileSegment::line(2, r, cornerRadius, r, length));         // 侧面
    p.segments.push_back(ProfileSegment::line(3, r, length, 0.0, length));             // 顶面
    return p;
}

ToolProfile makeTaperProfile(double tipDiameter, double taperAngleDeg, double fluteLength,
                             double length) {
    const double a = taperAngleDeg * kPi / 180.0;
    const double r0 = tipDiameter * 0.5;
    const double r1 = r0 + fluteLength * std::tan(a);
    ToolProfile p;
    p.segments.push_back(ProfileSegment::line(0, 0.0, 0.0, r0, 0.0));         // 底面
    p.segments.push_back(ProfileSegment::line(1, r0, 0.0, r1, fluteLength));   // 锥面
    p.segments.push_back(ProfileSegment::line(2, r1, fluteLength, r1, length)); // 侧面
    p.segments.push_back(ProfileSegment::line(3, r1, length, 0.0, length));    // 顶面
    return p;
}

ToolProfile makeTaperCornerProfile(double flatDiameter, double cornerRadius,
                                   double taperAngleDeg, double fluteLength, double length) {
    const double a = taperAngleDeg * kPi / 180.0;
    const double rFlat = flatDiameter * 0.5;
    const double z0 = cornerRadius * (1.0 - std::sin(a));       // 圆角与锥面相切点高度
    const double r0 = rFlat + cornerRadius * std::cos(a);       // 相切点半径
    const double r1 = r0 + (fluteLength - z0) * std::tan(a);    // 锥面顶端半径
    ToolProfile p;
    p.segments.push_back(ProfileSegment::line(0, 0.0, 0.0, rFlat, 0.0));                 // 底面
    p.segments.push_back(ProfileSegment::arc(1, rFlat, cornerRadius, cornerRadius,
                                             -0.5 * kPi, -a));                           // 圆角
    p.segments.push_back(ProfileSegment::line(2, r0, z0, r1, fluteLength));              // 锥面
    p.segments.push_back(ProfileSegment::line(3, r1, fluteLength, r1, length));           // 侧面
    p.segments.push_back(ProfileSegment::line(4, r1, length, 0.0, length));              // 顶面
    return p;
}

} // namespace camx::sim
