#include "Sim/Collision/collision.h"
#include "Sim/Demo/nc_milling_demo.h"
#include "Sim/Machine/machine_cutting.h"
#include "Sim/Stock/mesh_stock.h"
#include "Sim/Render/stock_display_mesh.h"
#include "Sim/ZMap/zmap_model.h"
#include "Sim/NC/nc_program.h"
#include "Sim/Machine/machine_trajectory.h"
#include "Sim/Render/collision_overlay.h"
#include <chrono>
#include "test_runner.h"
#include <filesystem>
#include <fstream>

using namespace camx::sim;

static ToolPose pose(double x, double z) { return makeToolPose({x, 5, z}, {0, 0, 1}); }

static bool has(const CollisionReport& r, CollisionKind kind, ToolPart part) {
    for (const auto& e : r.events)
        if (e.kind == kind && e.part == part && !e.points.empty() && !e.localPoints.empty())
            return true;
    return false;
}

template <class Model> static void verify(const Model& m) {
    CollisionOptions cfg;
    cfg.enabled = true;
    cfg.shankLength = 2;
    cfg.holderDiameter = 8;
    cfg.holderLength = 5;
    const auto version = m.version;
    CollisionReport rapid;
    CollisionDetector detector(cfg, rapid, m);
    detector.check(pose(-3, 9), pose(13, 9), 2, 3, 0, 1, 11, 1, false);
    CHECK(has(rapid, CollisionKind::StockRapid, ToolPart::Cutter));
    CHECK(rapid.events.size() == 1);
    if (rapid.events.size() == 1) {
        TriMesh red;
        appendContactSurface(red, makeBoxStockMesh({{0, 0, 0}, {10, 10, 10}}), rapid.events[0], .1);
        CHECK(!red.triangles.empty());
        auto b = red.boundingBox();
        CHECK(b.min.x < .1 && b.max.x > 9.9);
        CHECK(b.min.y > 3.8 && b.max.y < 6.2);
        CHECK(rapid.events.front().fraction < .2);
    }
    CHECK(m.version == version);
    CollisionReport feed;
    CollisionDetector cut(cfg, feed, m);
    cut.check(pose(-3, 9), pose(13, 9), 2, 3, 0, 1, 12, 2, true);
    CHECK(feed.events.empty());
    cut.check(pose(5, 12), pose(5, 6), 2, 3, 0, 1, 13, 3, true);
    CHECK(feed.events.empty()); // equal-diameter shank follows the cutter
    cut.check(pose(5, 12), pose(5, 3), 2, 3, 0, 1, 14, 4, true);
    CHECK(has(feed, CollisionKind::StockAssembly, ToolPart::Holder));
    CHECK(!has(feed, CollisionKind::StockAssembly, ToolPart::Shank));
    cfg.shankDiameter = 4;
    CollisionReport wide;
    CollisionDetector(cfg, wide, m).check(pose(5, 12), pose(5, 6), 2, 3, 0, 1, 9, 1, true);
    CHECK(has(wide, CollisionKind::StockAssembly, ToolPart::Shank));
    cfg.fixtures.push_back(
        std::make_shared<TriMesh>(makeBoxStockMesh({{4.99, 3, 15}, {5.01, 7, 25}})));
    CollisionReport fixture;
    CollisionDetector(cfg, fixture, m).check(pose(-5, 15), pose(15, 15), 2, 3, 0, 1, 8, 1, false);
    for (auto part : {ToolPart::Cutter, ToolPart::Shank, ToolPart::Holder})
        CHECK(has(fixture, CollisionKind::Fixture, part));
    CHECK(fixture.events.size() == 3);
    CHECK(fixture.testedRays == 0);
    CHECK(m.version == version);
}

int main() {
    {
        auto program = parseMachineNcText("T2 M6\nG0 Z8\nM5\nG1 X10\nM3\nG1 Z1\n");
        auto tr = buildTrajectoryFromNc(MachineDefinition::presetXyz(), program, {});
        CHECK(tr.ok && tr.samples.size() > 1);
        for (const auto& s : tr.samples) {
            if (!s.sourceBlock) continue;
            CHECK(s.tool == 2);
            CHECK(s.line == 2 || s.line == 4 || s.line == 6);
            CHECK(s.cutting == (s.line == 6));
        }
    }
    const Aabb bounds{{0, 0, 0}, {10, 10, 10}};
    auto mesh = makeBoxStockMesh(bounds);
    const auto z = makeBoxZMapStock(bounds, .5);
    verify(z);
    {
        CollisionOptions opts;
        opts.enabled = true;
        opts.assemblies[3] = {{ToolPart::Shank, 2, 4, 1, 2}, {ToolPart::Holder, 4, 7, 2, 4}};
        CollisionReport report;
        CollisionDetector detector(opts, report, z);
        detector.check(pose(2, 10), pose(7, 10), 2, 2, 0, 3, 1, 1, false);
        CHECK(report.events.empty()); // tangency
        detector.check(pose(-1.5, 6.5), pose(-1.5, 6.5), 2, 2, 0, 3, 2, 2, true);
        CHECK(has(report, CollisionKind::StockAssembly, ToolPart::Shank));
        CHECK(!has(report, CollisionKind::StockAssembly, ToolPart::Holder));
        auto shell = makeBoxStockMesh({{1, 1, 15}, {9, 9, 30}});
        opts.fixtures.push_back(std::make_shared<TriMesh>(shell));
        CollisionReport inside;
        CollisionDetector(opts, inside, z).check(pose(5, 17), pose(5, 17), 2, 3, 1, 1, 3, 3, true);
        CHECK(has(inside, CollisionKind::Fixture, ToolPart::Cutter));
        shell.triangles.pop_back();
        opts.fixtures[0] = std::make_shared<TriMesh>(shell);
        CollisionReport open;
        CollisionDetector(opts, open, z).check(pose(5, 17), pose(5, 17), 2, 3, 1, 1, 3, 3, true);
        CHECK(open.incomplete);
    }
    verify(makeStockFromMesh(mesh, .5).model);
    CollisionOptions cfg;
    cfg.enabled = true;
    cfg.shankLength = 4;
    cfg.holderLength = 3;
    cfg.holderDiameter = 2;
    cfg.fixtures.push_back(
        std::make_shared<TriMesh>(makeBoxStockMesh({{4.9, 4.9, 28}, {5.1, 5.1, 28.2}})));
    CollisionReport swing;
    CollisionDetector(cfg, swing, z)
        .check(makeToolPose({5, 5, 20}, {1, 0, 1}), makeToolPose({5, 5, 20}, {-1, 0, 1}), 2, 3, 0,
               1, 7, 1, true);
    CHECK(has(swing, CollisionKind::Fixture, ToolPart::Holder));

    auto dir = std::filesystem::temp_directory_path();
    auto nc = dir / "camx_collision.nc", stock = dir / "camx_collision.stl";
    {
        std::ofstream f(nc);
        f << "G21 G90 G17\nG0 X-3 Y5 Z9\nG0 X13\nM5\nG1 X-3 F500\nM3\nG1 X13\nG0 X-3\n";
        std::ofstream stl(stock);
        stl << "solid box\n";
        for (auto t : mesh.triangles) {
            stl << " facet normal 0 0 0\n outer loop\n";
            for (auto i : t) {
                const auto& p = mesh.vertices[i];
                stl << " vertex " << p.x << " " << p.y << " " << p.z << "\n";
            }
            stl << " endloop\n endfacet\n";
        }
        stl << "endsolid box\n";
    }
    for (auto mode : {SimulationModelKind::ZMap, SimulationModelKind::TriDexel}) {
        NcMillingJob job;
        job.ncPath = nc.string();
        job.blankStlPath = stock.string();
        job.toolDiameter = 2;
        job.toolLength = 3;
        job.dexelStep = .5;
        job.collision = cfg;
        job.dataModel = mode;
        job.finalOnlyBatch = true;
        job.retainStock = true;
        auto r = runNcMillingJob(job);
        CHECK(r.ok);
        CHECK(r.collisions.events.size() == 2);
        if (r.collisions.events.size() >= 2) {
            CHECK(r.collisions.events[0].line == 3);
            CHECK(r.collisions.events[1].line == 5);
            CHECK(r.collisions.events[0].stockVersion == r.collisions.events[1].stockVersion);
        }
        MachineCuttingJob machine;
        machine.stockMesh = std::make_shared<TriMesh>(mesh);
        machine.dataModel = mode;
        machine.collision = cfg;
        machine.segments.push_back({pose(-3, 9), pose(13, 9), {2, 3, 0}, false, 2, 38});
        auto result = runMachineCuttingJob(machine);
        CHECK(result.ok);
        CHECK(result.appliedSegments == 0);
        CHECK(result.collisions.events.size() == 1);
        if (!result.collisions.events.empty()) CHECK(result.collisions.events[0].line == 38);
    }
    std::filesystem::remove(nc);
    std::filesystem::remove(stock);
    return camx::test::reportAndExit();
}
