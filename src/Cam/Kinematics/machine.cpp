#include "Cam/Kinematics/machine.h"

#include <algorithm>
#include <cmath>

namespace camx::cam {

MachineDefinition MachineDefinition::threeAxisMill() {
    MachineDefinition m;
    m.id = "MILL3";
    m.name = "三轴立式加工中心";
    m.type = MachineType::ThreeAxis;
    m.rapidFeed = 10000.0;

    MachineAxis x;
    x.name = "X";
    x.kind = AxisKind::Linear;
    x.axisDirection = {1, 0, 0};
    m.axes.push_back(x);

    MachineAxis y;
    y.name = "Y";
    y.kind = AxisKind::Linear;
    y.axisDirection = {0, 1, 0};
    m.axes.push_back(y);

    MachineAxis z;
    z.name = "Z";
    z.kind = AxisKind::Linear;
    z.axisDirection = {0, 0, 1};
    m.axes.push_back(z);
    return m;
}

bool axisValuesWithinLimits(const MachineDefinition& machine, const MachineAxisPosition& pos,
                            std::string* diagnostic) {
    for (const auto& axis : machine.axes) {
        const double v = pos.get(axis.name, 0.0);
        if (v < axis.minimum - 1e-9 || v > axis.maximum + 1e-9) {
            if (diagnostic) {
                *diagnostic = "轴 " + axis.name + " 超出限位 [" +
                              std::to_string(axis.minimum) + ", " +
                              std::to_string(axis.maximum) + "]：" + std::to_string(v);
            }
            return false;
        }
    }
    return true;
}

namespace {
double shortestAngleDelta(double a, double b) {
    double d = a - b;
    while (d > kPi) d -= kTwoPi;
    while (d < -kPi) d += kTwoPi;
    return d;
}
} // namespace

SolutionSelection selectContinuousSolution(const MachineDefinition& machine,
                                           const IKResult& ik,
                                           const MachineAxisPosition& previous,
                                           const SolutionSelectionOptions& options) {
    SolutionSelection best;
    best.cost = 1e300;
    std::string firstReason;

    for (auto candidate : ik.candidates) {
        // 旋转轴按 2π 等价类取最接近上一解的值。
        for (const auto& axis : machine.axes) {
            if (axis.kind != AxisKind::Rotary)
                continue;
            const double v = candidate.get(axis.name, 0.0);
            const double prev = previous.get(axis.name, 0.0);
            double bestV = v;
            double bestDelta = 1e300;
            for (int k = -4; k <= 4; ++k) {
                const double vv = v + k * kTwoPi;
                if (vv < axis.minimum - 1e-9 || vv > axis.maximum + 1e-9)
                    continue;
                const double d = std::abs(vv - prev);
                if (d < bestDelta) {
                    bestDelta = d;
                    bestV = vv;
                }
            }
            candidate.set(axis.name, bestV);
        }

        std::string diag;
        if (!axisValuesWithinLimits(machine, candidate, &diag)) {
            if (firstReason.empty())
                firstReason = diag;
            continue;
        }

        double cost = 0.0;
        for (const auto& axis : machine.axes) {
            const double v = candidate.get(axis.name, 0.0);
            const double prev = previous.get(axis.name, 0.0);
            const double delta = axis.kind == AxisKind::Rotary ? shortestAngleDelta(v, prev)
                                                               : (v - prev);
            cost += options.continuityWeight * std::abs(delta);
            cost += options.travelWeight * std::abs(v);
        }
        if (cost < best.cost) {
            best.cost = cost;
            best.position = candidate;
            best.valid = true;
        }
    }

    if (!best.valid) {
        best.reason = firstReason.empty() ? "没有可执行的逆解候选" : firstReason;
    }
    return best;
}

} // namespace camx::cam
