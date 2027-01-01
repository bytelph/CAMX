#include "Sim/NC/nc_program.h"

#include "Sim/NC/nc_words.h"
#include "Nc/standard_gcode_dialect.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace camx::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

bool isIntegral(double v) { return std::fabs(v - std::round(v)) < 1e-9; }

bool axisValue(const std::vector<nc::Word>& words, char letter, double& out) {
    for (const nc::Word& w : words) {
        if (w.letter == letter && w.hasValue) {
            out = w.value;
            return true;
        }
    }
    return false;
}

} // namespace

NcProgram parseNcText(const std::string& text, std::size_t maxLines) {
    NcProgram program;
    program.ok = true;

    Vec3 current{0.0, 0.0, 0.0};
    bool havePosition = false;
    bool incremental = false;
    bool inch = false;
    int plane = 17;
    int modalMotion = -1; // 0=G0, 1=G1, 2=G2, 3=G3
    int activeTool = 1;
    bool spindleStopped = false;
    int pendingTool = 1;

    std::istringstream in(text);
    std::string line;
    std::uint32_t lineNo = 0;

    while (std::getline(in, line)) {
        ++lineNo;
        if (maxLines > 0 && static_cast<std::size_t>(lineNo) > maxLines) break;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::vector<nc::Word> words = nc::tokenizeLine(line);
        if (words.empty()) continue;

        int motion = -1;
        bool machineCoordinates = false;
        bool hasX = false, hasY = false, hasZ = false;
        bool hasI = false, hasJ = false;
        double x = 0.0, y = 0.0, z = 0.0, i = 0.0, j = 0.0;
        int lineTool = -1;
        bool lineM06 = false;

        for (const nc::Word& w : words) {
            if (w.letter == 'G' && w.hasValue) {
                const double g = w.value;
                // Reuse the standard dialect's modal cycle expansion, including
                // the initial plane established before the first G81.
                if (g == 81) {
                    std::size_t end = 0;
                    if (maxLines) {
                        for (std::size_t i = 0; i < maxLines; ++i) {
                            end = text.find('\n', end);
                            if (end == std::string::npos) break;
                            ++end;
                        }
                    }
                    const auto parsed = camx::nc::StandardGcodeDialect{}.parse(
                        maxLines ? text.substr(0, end) : text, {});
                    return ncProgramFromNc(parsed, maxLines);
                }
                if (isIntegral(g) && g >= 0.0 && g <= 3.0) {
                    motion = static_cast<int>(std::lround(g));
                } else if (isIntegral(g) && std::lround(g) == 90) {
                    incremental = false;
                } else if (isIntegral(g) && std::lround(g) == 91) {
                    incremental = true;
                } else if (isIntegral(g) && std::lround(g) == 20) {
                    inch = true;
                } else if (isIntegral(g) && std::lround(g) == 21) {
                    inch = false;
                } else if (isIntegral(g) && std::lround(g) == 17) {
                    plane = 17;
                } else if (isIntegral(g) && std::lround(g) == 18) {
                    plane = 18;
                } else if (isIntegral(g) && std::lround(g) == 19) {
                    plane = 19;
                } else if (isIntegral(g) && std::lround(g) == 53) {
                    machineCoordinates = true;
                }
            } else if (w.letter == 'A' || w.letter == 'C') {
                if (w.hasValue && std::fabs(w.value) > 1e-9) program.hasRotaryMotion = true;
            } else if (w.letter == 'T' && w.hasValue) {
                const long id = std::lround(w.value);
                if (id >= 1) lineTool = static_cast<int>(id);
            } else if (w.letter == 'M' && w.hasValue) {
                const auto m = std::lround(w.value);
                if (m == 6) lineM06 = true;
                if (m == 3 || m == 4 || m == 5) spindleStopped = m == 5;
            }
        }

        if (motion >= 0) modalMotion = motion;
        if (lineTool >= 1) pendingTool = lineTool;
        if (lineM06) activeTool = pendingTool;

        hasX = axisValue(words, 'X', x);
        hasY = axisValue(words, 'Y', y);
        hasZ = axisValue(words, 'Z', z);
        hasI = axisValue(words, 'I', i);
        hasJ = axisValue(words, 'J', j);
        const bool hasCoord = hasX || hasY || hasZ;

        if (machineCoordinates) {
            // G53 机器坐标:不更新工件坐标,也不产生运动段。
            continue;
        }
        if (!hasCoord && !((modalMotion == 2 || modalMotion == 3) && (hasI || hasJ))) continue;

        const double scale = inch ? 25.4 : 1.0;
        Vec3 next = current;
        if (hasX) next.x = incremental ? current.x + x * scale : x * scale;
        if (hasY) next.y = incremental ? current.y + y * scale : y * scale;
        if (hasZ) next.z = incremental ? current.z + z * scale : z * scale;

        const Vec3 start = current;
        current = next;

        if (modalMotion < 0) {
            ++program.skippedBlocks;
            continue;
        }
        if (!havePosition) {
            // 首个工件坐标运动块只确定起点(前面通常是 G53 回零/换刀)。
            havePosition = true;
            continue;
        }

        if (modalMotion == 2 || modalMotion == 3) {
            if (plane != 17 || (!hasI && !hasJ)) {
                ++program.unsupportedArcBlocks;
                continue;
            }
            NcMove move;
            move.kind = NcMoveKind::Arc;
            move.start = start;
            move.end = next;
            move.arcCenter = Vec3{start.x + i * scale, start.y + j * scale, start.z};
            move.clockwise = (modalMotion == 2);
            move.helical = std::fabs(next.z - start.z) > 1e-12;
            move.line = lineNo;
            move.tool = activeTool;
            move.spindleStopped = spindleStopped;
            program.moves.push_back(move);
        } else {
            const Vec3 delta = next - start;
            if (delta.lengthSq() <= 1e-24) continue; // 零长度块
            NcMove move;
            move.kind = (modalMotion == 0) ? NcMoveKind::Rapid : NcMoveKind::Linear;
            move.start = start;
            move.end = next;
            move.line = lineNo;
            move.tool = activeTool;
            move.spindleStopped = spindleStopped;
            program.moves.push_back(move);
        }
    }

    return program;
}

NcProgram parseNcFile(const std::string& path, std::size_t maxLines) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        NcProgram program;
        program.ok = false;
        program.error = "无法打开 NC 文件: " + path;
        return program;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    NcProgram program = parseNcText(buffer.str(), maxLines);
    if (!program.ok) program.error = "无法读取 NC 文件: " + path;
    return program;
}

NcProgram ncProgramFromNc(const camx::nc::Program& program, std::size_t maxLines) {
    NcProgram out;
    out.ok = program.ok;
    out.error = program.error;
    out.skippedBlocks = program.skipped;
    out.unsupportedArcBlocks = program.unsupported;
    if (!program.ok) return out;

    Vec3 current{0.0, 0.0, 0.0};
    bool havePosition = false;

    for (const camx::nc::Block& block : program.blocks) {
        if (maxLines > 0 && block.line > maxLines) break;

        // 旋转轴(A/B/C)任一非零即标记为旋转运动(三轴 Z-MAP 路径不支持)。
        for (int k = 3; k < 6; ++k) {
            if (block.hasWord[k] && std::fabs(block.word[k]) > 1e-9)
                out.hasRotaryMotion = true;
        }
        // G53 / 海德汉 M91:机床坐标块不更新工件坐标,也不生成运动段。
        if (block.machineCoords) continue;

        const bool hasX = block.hasWord[0];
        const bool hasY = block.hasWord[1];
        const bool hasZ = block.hasWord[2];
        if (!hasX && !hasY && !hasZ && block.kind != camx::nc::MoveKind::Arc) continue;

        Vec3 next = current;
        if (hasX) next.x = block.incremental ? current.x + block.word[0] : block.word[0];
        if (hasY) next.y = block.incremental ? current.y + block.word[1] : block.word[1];
        if (hasZ) next.z = block.incremental ? current.z + block.word[2] : block.word[2];

        const Vec3 start = current;
        current = next;
        if (!havePosition) {
            // 首个工件坐标运动块只确定起点。
            havePosition = true;
            continue;
        }

        if (block.kind == camx::nc::MoveKind::Arc) {
            if (block.plane != camx::nc::Plane::XY || (!block.hasI && !block.hasJ)) {
                ++out.unsupportedArcBlocks;
                continue;
            }
            NcMove move;
            move.kind = NcMoveKind::Arc;
            move.start = start;
            move.end = next;
            move.arcCenter = Vec3{start.x + block.i, start.y + block.j, start.z};
            move.clockwise = block.clockwise;
            move.helical = std::fabs(next.z - start.z) > 1e-12;
            move.line = block.line;
            move.tool = block.tool;
            move.feed = block.feed;
            move.spindleStopped = block.spindleStopped;
            out.moves.push_back(move);
        } else {
            const Vec3 delta = next - start;
            if (delta.lengthSq() <= 1e-24) continue; // 零长度块
            NcMove move;
            move.kind = (block.kind == camx::nc::MoveKind::Rapid) ? NcMoveKind::Rapid
                                                                   : NcMoveKind::Linear;
            move.start = start;
            move.end = next;
            move.line = block.line;
            move.tool = block.tool;
            move.feed = block.feed;
            move.spindleStopped = block.spindleStopped;
            out.moves.push_back(move);
        }
    }
    return out;
}

static double arcSegments(const NcMove& move, const ArcFlattenOptions& options, double& sweep) {
    if (move.kind != NcMoveKind::Arc) return 1;

    const double cx = move.arcCenter.x;
    const double cy = move.arcCenter.y;
    const double dx = move.end.x - move.start.x;
    const double dy = move.end.y - move.start.y;
    const double r0 = std::hypot(move.start.x - cx, move.start.y - cy);
    const double r1 = std::hypot(move.end.x - cx, move.end.y - cy);
    if (r0 <= 1e-12 || r1 <= 1e-12) return 1;

    const double a0 = std::atan2(move.start.y - cy, move.start.x - cx);
    const double a1 = std::atan2(move.end.y - cy, move.end.x - cx);
    sweep = 0.0;
    if (std::hypot(dx, dy) <= 1e-9) {
        sweep = move.clockwise ? -2.0 * kPi : 2.0 * kPi;
    } else if (move.clockwise) {
        sweep = a1 - a0;
        while (sweep >= 0.0) sweep -= 2.0 * kPi;
    } else {
        sweep = a1 - a0;
        while (sweep <= 0.0) sweep += 2.0 * kPi;
    }

    const double rMax = std::max(r0, r1);
    double n = 1;
    if (options.maxAngleRad > 0)
        n = std::max(n, std::ceil(std::fabs(sweep) / options.maxAngleRad));
    if (options.sagittaTolerance > 0 && options.sagittaTolerance < rMax) {
        const double halfAngle = std::acos(
            std::clamp(1.0 - options.sagittaTolerance / rMax, -1.0, 1.0));
        if (halfAngle > 1e-12)
            n = std::max(n, std::ceil(std::fabs(sweep) / (2.0 * halfAngle)));
    }
    return n;
}

double requiredArcSegments(const NcMove& move, const ArcFlattenOptions& options) {
    double sweep = 0;
    return arcSegments(move, options, sweep);
}

std::vector<Vec3> flattenArc(const NcMove& move, const ArcFlattenOptions& options) {
    double sweep = 0;
    const int segments = static_cast<int>(std::min(arcSegments(move, options, sweep),
                                                   double(std::max(1, options.maxSegments))));
    if (segments == 1) return {move.start, move.end};
    const double cx = move.arcCenter.x, cy = move.arcCenter.y;
    const double r0 = std::hypot(move.start.x - cx, move.start.y - cy);
    const double r1 = std::hypot(move.end.x - cx, move.end.y - cy);
    const double a0 = std::atan2(move.start.y - cy, move.start.x - cx);

    std::vector<Vec3> points;
    points.reserve(static_cast<std::size_t>(segments) + 1);
    for (int n = 0; n <= segments; ++n) {
        if (n == 0) {
            points.push_back(move.start);
            continue;
        }
        if (n == segments) {
            points.push_back(move.end);
            break;
        }
        const double t = static_cast<double>(n) / static_cast<double>(segments);
        const double angle = a0 + sweep * t;
        const double radius = r0 + (r1 - r0) * t;
        points.push_back(Vec3{cx + radius * std::cos(angle), cy + radius * std::sin(angle),
                              move.start.z + (move.end.z - move.start.z) * t});
    }
    return points;
}

} // namespace camx::sim
