#pragma once

#include "Sim/NC/tool_pose.h"
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace camx::sim {

struct ZMapModel;
struct TriDexelModel;
struct NcMove;

enum class ToolPart { Cutter, Shank, Holder };
enum class CollisionKind { StockAssembly, Fixture, StockRapid };

// Closed frustum in tip coordinates. Adjacent sections may share end planes.
struct ToolSection {
    ToolPart part;
    double bottom, top, r0, r1;
    double corner = 0;
};

struct CollisionOptions {
    bool enabled = false;
    double tolerance = 0.005;                           // mm, penetration threshold
    double angularError = 0.025;                        // max displacement from middle orientation
    std::map<int, std::vector<ToolSection>> assemblies; // non-cutting sections
    std::vector<std::shared_ptr<const TriMesh>> fixtures; // workpiece coordinates
    double shankLength = 50, shankDiameter = 0, holderLength = 60, holderDiameter = 45;
    std::size_t maxPoints = 128;
    bool firstOnly = false;
};

struct CollisionSweep {
    ToolPose start;
    Vec3 delta;
    ToolSection section;
    Aabb box;
};

struct CollisionEvent {
    CollisionKind kind;
    ToolPart part;
    int fixture = -1, tool = 1;
    std::uint32_t line = 0;
    int step = 0;
    double fraction = 0;
    ToolPose pose;
    std::uint64_t stockVersion = 0;
    std::vector<CollisionSweep> sweeps;
    std::size_t contacts = 0;
    std::vector<Vec3> points;      // contact samples in workpiece coordinates
    std::vector<Vec3> localPoints; // corresponding tool surface in tip coordinates
};

void appendContactSurface(TriMesh& out, const TriMesh& target, const CollisionEvent& event,
                          double resolution);

struct CollisionReport {
    std::vector<CollisionEvent> events;
    std::size_t segments = 0, rejectedBoxes = 0, testedRays = 0, testedTriangles = 0;
    bool incomplete = false;
    std::string warning;
};

std::vector<ToolSection> assemblySections(const CollisionOptions&, int tool, double diameter,
                                          double length);
TriMesh assemblyMesh(const TriMesh& cutter, const std::vector<ToolSection>& sections);

class CollisionDetector {
  public:
    CollisionDetector(const CollisionOptions&, CollisionReport&, const ZMapModel&);
    CollisionDetector(const CollisionOptions&, CollisionReport&, const TriDexelModel&);
    ~CollisionDetector();
    void check(const ToolPose& a, const ToolPose& b, double diameter, double length, double corner,
               int tool, std::uint32_t line, int step, bool cutting);
    void checkMove(const NcMove&, double diameter, double length, double corner, int step);
    // Call after cutting. An older material bound stays conservative until refreshed.
    void invalidate(const Aabb& changed);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace camx::sim
