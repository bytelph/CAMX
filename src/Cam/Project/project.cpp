#include "Cam/Project/project.h"

#include "Cam/Core/cam_version.h"
#include "Cam/Project/json.h"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <type_traits>

namespace camx::cam {

namespace {

Json jVec3(const Vec3& v) {
    Json a = Json::makeArray();
    a.push_back(Json::makeNumber(v.x));
    a.push_back(Json::makeNumber(v.y));
    a.push_back(Json::makeNumber(v.z));
    return a;
}

Vec3 pVec3(const Json& j, const Vec3& fallback = {}) {
    if (!j.isArray() || j.arrayValue.size() < 3)
        return fallback;
    return {j.arrayValue[0].numberValue, j.arrayValue[1].numberValue,
            j.arrayValue[2].numberValue};
}

Json jQuat(const Quat& q) {
    Json a = Json::makeArray();
    a.push_back(Json::makeNumber(q.w));
    a.push_back(Json::makeNumber(q.x));
    a.push_back(Json::makeNumber(q.y));
    a.push_back(Json::makeNumber(q.z));
    return a;
}

Quat pQuat(const Json& j, const Quat& fallback = Quat::identity()) {
    if (!j.isArray() || j.arrayValue.size() < 4)
        return fallback;
    return Quat{j.arrayValue[0].numberValue, j.arrayValue[1].numberValue,
                j.arrayValue[2].numberValue, j.arrayValue[3].numberValue}
        .normalized();
}

Json jFrame(const Frame& f) {
    Json o = Json::makeObject();
    o["origin"] = jVec3(f.origin);
    o["xAxis"] = jVec3(f.xAxis);
    o["yAxis"] = jVec3(f.yAxis);
    o["zAxis"] = jVec3(f.zAxis);
    return o;
}

Frame pFrame(const Json& j) {
    Frame f;
    f.origin = pVec3(j.at("origin"));
    f.xAxis = pVec3(j.at("xAxis"), {1, 0, 0});
    f.yAxis = pVec3(j.at("yAxis"), {0, 1, 0});
    f.zAxis = pVec3(j.at("zAxis"), {0, 0, 1});
    f.orthonormalize();
    return f;
}

Json jRef(const GeometryReference& r) {
    Json o = Json::makeObject();
    o["modelId"] = Json::makeString(r.modelId);
    o["geometryId"] = Json::makeString(r.geometryId);
    o["type"] = Json::makeString(subShapeTypeName(r.type));
    o["runtimeIndex"] = Json::makeNumber(-1);   // 持久化时恒为 -1
    return o;
}

GeometryReference pRef(const Json& j) {
    GeometryReference r;
    r.modelId = j.string("modelId");
    r.geometryId = j.string("geometryId");
    const std::string type = j.string("type", "face");
    if (type == "vertex") r.type = SubShapeType::Vertex;
    else if (type == "edge") r.type = SubShapeType::Edge;
    else if (type == "wire") r.type = SubShapeType::Wire;
    else if (type == "shell") r.type = SubShapeType::Shell;
    else if (type == "solid") r.type = SubShapeType::Solid;
    else r.type = SubShapeType::Face;
    r.runtimeIndex = -1;
    return r;
}

Json jSelection(const GeometrySelection& s) {
    Json o = Json::makeObject();
    Json sel = Json::makeArray();
    for (const auto& r : s.selected) sel.push_back(jRef(r));
    Json exc = Json::makeArray();
    for (const auto& r : s.excluded) exc.push_back(jRef(r));
    o["selected"] = sel;
    o["excluded"] = exc;
    return o;
}

GeometrySelection pSelection(const Json& j) {
    GeometrySelection s;
    const Json& sel = j.at("selected");
    if (sel.isArray())
        for (const auto& v : sel.arrayValue) s.selected.push_back(pRef(v));
    const Json& exc = j.at("excluded");
    if (exc.isArray())
        for (const auto& v : exc.arrayValue) s.excluded.push_back(pRef(v));
    return s;
}

Json jTool(const ToolDefinition& t) {
    Json o = Json::makeObject();
    o["id"] = Json::makeString(t.id);
    o["name"] = Json::makeString(t.name);
    o["type"] = Json::makeString(toolTypeName(t.type));
    o["diameter"] = Json::makeNumber(t.diameter);
    o["cornerRadius"] = Json::makeNumber(t.cornerRadius);
    o["taperAngle"] = Json::makeNumber(t.taperAngle);
    o["cuttingLength"] = Json::makeNumber(t.cuttingLength);
    o["fluteLength"] = Json::makeNumber(t.fluteLength);
    o["overallLength"] = Json::makeNumber(t.overallLength);
    o["shankDiameter"] = Json::makeNumber(t.shankDiameter);
    o["fluteCount"] = Json::makeNumber(t.fluteCount);
    o["maxSpindleSpeed"] = Json::makeNumber(t.maxSpindleSpeed);
    return o;
}

ToolDefinition pTool(const Json& j) {
    ToolDefinition t;
    t.id = j.string("id");
    t.name = j.string("name");
    t.type = toolTypeFromName(j.string("type"), ToolType::FlatEndMill);
    t.diameter = j.number("diameter");
    t.cornerRadius = j.number("cornerRadius");
    t.taperAngle = j.number("taperAngle");
    t.cuttingLength = j.number("cuttingLength");
    t.fluteLength = j.number("fluteLength");
    t.overallLength = j.number("overallLength");
    t.shankDiameter = j.number("shankDiameter");
    t.fluteCount = j.integer("fluteCount");
    t.maxSpindleSpeed = j.number("maxSpindleSpeed");
    return t;
}

Json jCutting(const CuttingParameters& c) {
    Json o = Json::makeObject();
    o["cuttingSpeed"] = Json::makeNumber(c.cuttingSpeed);
    o["spindleSpeed"] = Json::makeNumber(c.spindleSpeed);
    o["feedRate"] = Json::makeNumber(c.feedRate);
    o["feedPerTooth"] = Json::makeNumber(c.feedPerTooth);
    o["axialDepth"] = Json::makeNumber(c.axialDepth);
    o["radialWidth"] = Json::makeNumber(c.radialWidth);
    o["stockAllowanceXY"] = Json::makeNumber(c.stockAllowanceXY);
    o["stockAllowanceZ"] = Json::makeNumber(c.stockAllowanceZ);
    o["tolerance"] = Json::makeNumber(c.tolerance);
    o["safeDistance"] = Json::makeNumber(c.safeDistance);
    o["climbMilling"] = Json::makeBool(c.climbMilling);
    return o;
}

CuttingParameters pCutting(const Json& j) {
    CuttingParameters c;
    c.cuttingSpeed = j.number("cuttingSpeed");
    c.spindleSpeed = j.number("spindleSpeed");
    c.feedRate = j.number("feedRate");
    c.feedPerTooth = j.number("feedPerTooth");
    c.axialDepth = j.number("axialDepth");
    c.radialWidth = j.number("radialWidth");
    c.stockAllowanceXY = j.number("stockAllowanceXY");
    c.stockAllowanceZ = j.number("stockAllowanceZ");
    c.tolerance = j.number("tolerance", 0.01);
    c.safeDistance = j.number("safeDistance", 5.0);
    c.climbMilling = j.boolean("climbMilling", true);
    return c;
}

Json jParams(const OperationParameters& p) {
    Json o = Json::makeObject();
    o["pattern"] = Json::makeNumber(static_cast<int>(p.pattern));
    o["stepover"] = Json::makeNumber(p.stepover);
    o["stepdown"] = Json::makeNumber(p.stepdown);
    o["stockAllowanceXY"] = Json::makeNumber(p.stockAllowanceXY);
    o["stockAllowanceZ"] = Json::makeNumber(p.stockAllowanceZ);
    o["cutAngle"] = Json::makeNumber(p.cutAngle);
    o["topZ"] = Json::makeNumber(p.topZ);
    o["bottomZ"] = Json::makeNumber(p.bottomZ);
    o["useRegionLevels"] = Json::makeBool(p.useRegionLevels);
    o["climbMilling"] = Json::makeBool(p.climbMilling);
    o["includeHoles"] = Json::makeBool(p.includeHoles);
    o["keepArcs"] = Json::makeBool(p.keepArcs);
    o["leadInLength"] = Json::makeNumber(p.leadInLength);
    o["leadInRadius"] = Json::makeNumber(p.leadInRadius);
    o["leadOutLength"] = Json::makeNumber(p.leadOutLength);
    o["safeZ"] = Json::makeNumber(p.safeZ);
    o["clearanceZ"] = Json::makeNumber(p.clearanceZ);
    o["peckDepth"] = Json::makeNumber(p.peckDepth);
    o["dwell"] = Json::makeNumber(p.dwell);
    o["useCannedCycle"] = Json::makeBool(p.useCannedCycle);
    o["drillTipAngle"] = Json::makeNumber(p.drillTipAngle);
    o["zTolerance"] = Json::makeNumber(p.zTolerance);
    o["onlyClosedContours"] = Json::makeBool(p.onlyClosedContours);
    o["maxFeedRate"] = Json::makeNumber(p.maxFeedRate);
    return o;
}

OperationParameters pParams(const Json& j, OperationType type) {
    OperationParameters p = defaultOperationParameters(type);
    p.pattern = static_cast<MillingPattern>(j.integer("pattern", static_cast<int>(p.pattern)));
    p.stepover = j.number("stepover", p.stepover);
    p.stepdown = j.number("stepdown", p.stepdown);
    p.stockAllowanceXY = j.number("stockAllowanceXY", p.stockAllowanceXY);
    p.stockAllowanceZ = j.number("stockAllowanceZ", p.stockAllowanceZ);
    p.cutAngle = j.number("cutAngle", p.cutAngle);
    p.topZ = j.number("topZ", p.topZ);
    p.bottomZ = j.number("bottomZ", p.bottomZ);
    p.useRegionLevels = j.boolean("useRegionLevels", p.useRegionLevels);
    p.climbMilling = j.boolean("climbMilling", p.climbMilling);
    p.includeHoles = j.boolean("includeHoles", p.includeHoles);
    p.keepArcs = j.boolean("keepArcs", p.keepArcs);
    p.leadInLength = j.number("leadInLength", p.leadInLength);
    p.leadInRadius = j.number("leadInRadius", p.leadInRadius);
    p.leadOutLength = j.number("leadOutLength", p.leadOutLength);
    p.safeZ = j.number("safeZ", p.safeZ);
    p.clearanceZ = j.number("clearanceZ", p.clearanceZ);
    p.peckDepth = j.number("peckDepth", p.peckDepth);
    p.dwell = j.number("dwell", p.dwell);
    p.useCannedCycle = j.boolean("useCannedCycle", p.useCannedCycle);
    p.drillTipAngle = j.number("drillTipAngle", p.drillTipAngle);
    p.zTolerance = j.number("zTolerance", p.zTolerance);
    p.onlyClosedContours = j.boolean("onlyClosedContours", p.onlyClosedContours);
    p.maxFeedRate = j.number("maxFeedRate", p.maxFeedRate);
    return p;
}

Json jRegion(const MachiningRegion& r) {
    Json o = Json::makeObject();
    o["id"] = Json::makeString(r.id);
    o["type"] = Json::makeString(regionTypeName(r.type));
    o["topLevel"] = Json::makeNumber(r.topLevel);
    o["bottomLevel"] = Json::makeNumber(r.bottomLevel);
    o["isClosed"] = Json::makeBool(r.isClosed);
    o["frame"] = jFrame(r.localCoordinateSystem);
    o["floors"] = jSelection(r.floors);
    o["walls"] = jSelection(r.walls);
    o["boundaries"] = jSelection(r.boundaries);
    o["driveGeometry"] = jSelection(r.driveGeometry);
    return o;
}

MachiningRegion pRegion(const Json& j) {
    MachiningRegion r;
    r.id = j.string("id", "R1");
    const std::string t = j.string("type", "custom");
    if (t == "planar") r.type = RegionType::Planar;
    else if (t == "pocket") r.type = RegionType::Pocket;
    else if (t == "floor") r.type = RegionType::Floor;
    else if (t == "wall") r.type = RegionType::Wall;
    else if (t == "profile") r.type = RegionType::Profile;
    else if (t == "surface") r.type = RegionType::Surface;
    else if (t == "slot") r.type = RegionType::Slot;
    else if (t == "hole") r.type = RegionType::Hole;
    else if (t == "rotary") r.type = RegionType::Rotary;
    else if (t == "tube") r.type = RegionType::Tube;
    else if (t == "impeller") r.type = RegionType::Impeller;
    else r.type = RegionType::Custom;
    r.topLevel = j.number("topLevel");
    r.bottomLevel = j.number("bottomLevel");
    r.isClosed = j.boolean("isClosed");
    r.localCoordinateSystem = pFrame(j.at("frame"));
    r.floors = pSelection(j.at("floors"));
    r.walls = pSelection(j.at("walls"));
    r.boundaries = pSelection(j.at("boundaries"));
    r.driveGeometry = pSelection(j.at("driveGeometry"));
    return r;
}

Json jPose(const ToolPose& p) {
    Json o = Json::makeObject();
    o["position"] = jVec3(p.tcpPosition);
    o["axis"] = jVec3(p.toolAxis);
    o["orientation"] = jQuat(p.orientation);
    o["feed"] = Json::makeNumber(p.feedRate);
    o["spindle"] = Json::makeNumber(p.spindleSpeed);
    return o;
}

ToolPose pPose(const Json& j) {
    ToolPose p;
    p.tcpPosition = pVec3(j.at("position"));
    p.toolAxis = pVec3(j.at("axis"), {0, 0, 1});
    p.orientation = pQuat(j.at("orientation"));
    p.feedRate = j.number("feed");
    p.spindleSpeed = j.number("spindle");
    return p;
}

Json jGeometry(const SegmentGeometry& g) {
    Json o = Json::makeObject();
    std::visit(
        [&o](const auto& s) {
            using T = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<T, LineGeometry>) {
                o["kind"] = Json::makeString("line");
                o["start"] = jVec3(s.start);
                o["end"] = jVec3(s.end);
            } else if constexpr (std::is_same_v<T, ArcGeometry>) {
                o["kind"] = Json::makeString("arc");
                o["center"] = jVec3(s.center);
                o["normal"] = jVec3(s.normal);
                o["radius"] = Json::makeNumber(s.radius);
                o["startAngle"] = Json::makeNumber(s.startAngle);
                o["sweepAngle"] = Json::makeNumber(s.sweepAngle);
            } else if constexpr (std::is_same_v<T, HelixGeometry>) {
                o["kind"] = Json::makeString("helix");
                o["center"] = jVec3(s.center);
                o["axis"] = jVec3(s.axis);
                o["radius"] = Json::makeNumber(s.radius);
                o["pitch"] = Json::makeNumber(s.pitch);
                o["startAngle"] = Json::makeNumber(s.startAngle);
                o["sweepAngle"] = Json::makeNumber(s.sweepAngle);
            } else if constexpr (std::is_same_v<T, DiscreteGeometry>) {
                o["kind"] = Json::makeString("discrete");
                Json samples = Json::makeArray();
                for (const auto& p : s.samples) samples.push_back(jPose(p));
                o["samples"] = samples;
            } else {
                o["kind"] = Json::makeString("bspline");
                o["degree"] = Json::makeNumber(s.degree);
                Json knots = Json::makeArray();
                for (double k : s.knots) knots.push_back(Json::makeNumber(k));
                Json weights = Json::makeArray();
                for (double w : s.weights) weights.push_back(Json::makeNumber(w));
                Json cps = Json::makeArray();
                for (const auto& p : s.controlPoints) cps.push_back(jVec3(p));
                o["knots"] = knots;
                o["weights"] = weights;
                o["controlPoints"] = cps;
            }
        },
        g);
    return o;
}

SegmentGeometry pGeometry(const Json& j) {
    const std::string kind = j.string("kind", "line");
    if (kind == "arc") {
        ArcGeometry a;
        a.center = pVec3(j.at("center"));
        a.normal = pVec3(j.at("normal"), {0, 0, 1});
        a.radius = j.number("radius");
        a.startAngle = j.number("startAngle");
        a.sweepAngle = j.number("sweepAngle");
        return a;
    }
    if (kind == "helix") {
        HelixGeometry h;
        h.center = pVec3(j.at("center"));
        h.axis = pVec3(j.at("axis"), {0, 0, 1});
        h.radius = j.number("radius");
        h.pitch = j.number("pitch");
        h.startAngle = j.number("startAngle");
        h.sweepAngle = j.number("sweepAngle");
        return h;
    }
    if (kind == "discrete") {
        DiscreteGeometry d;
        const Json& arr = j.at("samples");
        if (arr.isArray())
            for (const auto& v : arr.arrayValue) d.samples.push_back(pPose(v));
        return d;
    }
    if (kind == "bspline") {
        BSplineGeometry b;
        b.degree = j.integer("degree");
        const Json& knots = j.at("knots");
        if (knots.isArray())
            for (const auto& v : knots.arrayValue) b.knots.push_back(v.numberValue);
        const Json& weights = j.at("weights");
        if (weights.isArray())
            for (const auto& v : weights.arrayValue) b.weights.push_back(v.numberValue);
        const Json& cps = j.at("controlPoints");
        if (cps.isArray())
            for (const auto& v : cps.arrayValue) b.controlPoints.push_back(pVec3(v));
        return b;
    }
    LineGeometry l;
    l.start = pVec3(j.at("start"));
    l.end = pVec3(j.at("end"));
    return l;
}

Json jToolpath(const Toolpath& t) {
    Json o = Json::makeObject();
    o["id"] = Json::makeString(t.id);
    o["operationId"] = Json::makeString(t.operationId);
    o["toolId"] = Json::makeString(t.toolId);
    o["totalLength"] = Json::makeNumber(t.totalLength);
    o["estimatedTime"] = Json::makeNumber(t.estimatedTime);
    o["isValid"] = Json::makeBool(t.isValid);
    Json msgs = Json::makeArray();
    for (const auto& m : t.validationMessages) msgs.push_back(Json::makeString(m));
    o["messages"] = msgs;

    Json segs = Json::makeArray();
    for (const auto& s : t.segments) {
        Json os = Json::makeObject();
        os["id"] = Json::makeNumber(static_cast<double>(s.id));
        os["motion"] = Json::makeString(motionTypeName(s.motionType));
        os["feed"] = Json::makeNumber(s.feedRate);
        os["cutting"] = Json::makeBool(s.isCutting);
        os["cycleIndex"] = Json::makeNumber(s.cycleIndex);
        os["geometry"] = jGeometry(s.geometry);
        segs.push_back(os);
    }
    o["segments"] = segs;

    Json cycles = Json::makeArray();
    for (const auto& c : t.drillCycles) {
        Json oc = Json::makeObject();
        oc["type"] = Json::makeString(drillCycleTypeName(c.type));
        oc["position"] = jVec3(c.position);
        oc["axis"] = jVec3(c.axis);
        oc["rPlane"] = Json::makeNumber(c.rPlane);
        oc["depth"] = Json::makeNumber(c.depth);
        oc["peck"] = Json::makeNumber(c.peck);
        oc["dwell"] = Json::makeNumber(c.dwell);
        oc["feed"] = Json::makeNumber(c.feed);
        cycles.push_back(oc);
    }
    o["cycles"] = cycles;
    return o;
}

Toolpath pToolpath(const Json& j) {
    Toolpath t;
    t.id = j.string("id", "TP1");
    t.operationId = j.string("operationId");
    t.toolId = j.string("toolId");
    t.totalLength = j.number("totalLength");
    t.estimatedTime = j.number("estimatedTime");
    t.isValid = j.boolean("isValid");
    const Json& msgs = j.at("messages");
    if (msgs.isArray())
        for (const auto& m : msgs.arrayValue) t.validationMessages.push_back(m.stringValue);

    const Json& segs = j.at("segments");
    if (segs.isArray()) {
        for (const auto& v : segs.arrayValue) {
            ToolpathSegment s;
            s.id = static_cast<std::uint64_t>(v.number("id"));
            s.motionType = MotionType::Cutting;
            const std::string m = v.string("motion", "cutting");
            if (m == "rapid") s.motionType = MotionType::Rapid;
            else if (m == "approach") s.motionType = MotionType::Approach;
            else if (m == "engage") s.motionType = MotionType::Engage;
            else if (m == "stepover") s.motionType = MotionType::StepOver;
            else if (m == "retract") s.motionType = MotionType::Retract;
            else if (m == "linking") s.motionType = MotionType::Linking;
            else if (m == "lead_in") s.motionType = MotionType::LeadIn;
            else if (m == "lead_out") s.motionType = MotionType::LeadOut;
            else if (m == "dwell") s.motionType = MotionType::Dwell;
            else if (m == "indexing") s.motionType = MotionType::Indexing;
            else if (m == "rotary_sync") s.motionType = MotionType::RotarySync;
            s.feedRate = v.number("feed");
            s.isCutting = v.boolean("cutting");
            s.cycleIndex = v.integer("cycleIndex", -1);
            s.geometry = pGeometry(v.at("geometry"));
            t.segments.push_back(std::move(s));
        }
    }

    const Json& cycles = j.at("cycles");
    if (cycles.isArray()) {
        for (const auto& v : cycles.arrayValue) {
            DrillCycle c;
            const std::string type = v.string("type", "drill");
            if (type == "peck") c.type = DrillCycleType::Peck;
            else if (type == "dwell") c.type = DrillCycleType::Dwell;
            else if (type == "tap") c.type = DrillCycleType::Tap;
            else c.type = DrillCycleType::Drill;
            c.position = pVec3(v.at("position"));
            c.axis = pVec3(v.at("axis"), {0, 0, -1});
            c.rPlane = v.number("rPlane");
            c.depth = v.number("depth");
            c.peck = v.number("peck");
            c.dwell = v.number("dwell");
            c.feed = v.number("feed");
            t.drillCycles.push_back(c);
        }
    }
    return t;
}

Json jGroup(const ToolpathGroup& g) {
    Json o = Json::makeObject();
    o["operationId"] = Json::makeString(g.operationId);
    o["inputRevision"] = Json::makeNumber(static_cast<double>(g.inputRevision));
    o["outputRevision"] = Json::makeNumber(static_cast<double>(g.outputRevision));
    o["generated"] = Json::makeBool(g.generated);
    Json paths = Json::makeArray();
    for (const auto& t : g.toolpaths) paths.push_back(jToolpath(t));
    o["toolpaths"] = paths;
    return o;
}

ToolpathGroup pGroup(const Json& j) {
    ToolpathGroup g;
    g.operationId = j.string("operationId");
    g.inputRevision =
        static_cast<std::uint64_t>(j.number("inputRevision"));
    g.outputRevision =
        static_cast<std::uint64_t>(j.number("outputRevision"));
    g.generated = j.boolean("generated");
    const Json& paths = j.at("toolpaths");
    if (paths.isArray())
        for (const auto& v : paths.arrayValue) g.toolpaths.push_back(pToolpath(v));
    return g;
}

Json jMachine(const MachineDefinition& m) {
    Json o = Json::makeObject();
    o["id"] = Json::makeString(m.id);
    o["name"] = Json::makeString(m.name);
    o["type"] = Json::makeString(machineTypeName(m.type));
    o["workOffset"] = jFrame(m.workOffset);
    o["rotaryPivot"] = jVec3(m.rotaryPivot);
    o["rapidFeed"] = Json::makeNumber(m.rapidFeed);
    Json axes = Json::makeArray();
    for (const auto& a : m.axes) {
        Json oa = Json::makeObject();
        oa["name"] = Json::makeString(a.name);
        oa["kind"] = Json::makeString(a.kind == AxisKind::Rotary ? "rotary" : "linear");
        oa["direction"] = jVec3(a.axisDirection);
        oa["pivot"] = jVec3(a.pivotPoint);
        oa["min"] = Json::makeNumber(a.minimum);
        oa["max"] = Json::makeNumber(a.maximum);
        oa["maxVelocity"] = Json::makeNumber(a.maxVelocity);
        oa["maxAcceleration"] = Json::makeNumber(a.maxAcceleration);
        axes.push_back(oa);
    }
    o["axes"] = axes;
    return o;
}

MachineDefinition pMachine(const Json& j) {
    MachineDefinition m = MachineDefinition::threeAxisMill();
    m.id = j.string("id", m.id);
    m.name = j.string("name", m.name);
    const std::string type = j.string("type", "three_axis");
    if (type == "four_axis") m.type = MachineType::FourAxis;
    else if (type == "table_table_ac") m.type = MachineType::TableTableAC;
    else if (type == "table_table_bc") m.type = MachineType::TableTableBC;
    else if (type == "head_table") m.type = MachineType::HeadTable;
    else if (type == "custom") m.type = MachineType::Custom;
    else m.type = MachineType::ThreeAxis;
    m.workOffset = pFrame(j.at("workOffset"));
    m.rotaryPivot = pVec3(j.at("rotaryPivot"));
    m.rapidFeed = j.number("rapidFeed", m.rapidFeed);
    const Json& axes = j.at("axes");
    if (axes.isArray() && !axes.arrayValue.empty()) {
        m.axes.clear();
        for (const auto& v : axes.arrayValue) {
            MachineAxis a;
            a.name = v.string("name", "X");
            a.kind = v.string("kind", "linear") == "rotary" ? AxisKind::Rotary
                                                            : AxisKind::Linear;
            a.axisDirection = pVec3(v.at("direction"), {0, 0, 1});
            a.pivotPoint = pVec3(v.at("pivot"));
            a.minimum = v.number("min", -1e9);
            a.maximum = v.number("max", 1e9);
            a.maxVelocity = v.number("maxVelocity");
            a.maxAcceleration = v.number("maxAcceleration");
            m.axes.push_back(a);
        }
    }
    return m;
}

Json jOperation(const Operation& op) {
    Json o = Json::makeObject();
    o["id"] = Json::makeString(op.id);
    o["name"] = Json::makeString(op.name);
    o["type"] = Json::makeString(operationTypeName(op.type));
    o["enabled"] = Json::makeBool(op.enabled);
    o["tool"] = jTool(op.tool);
    Json asmO = Json::makeObject();
    asmO["toolId"] = Json::makeString(op.assembly.toolId);
    asmO["gaugeLength"] = Json::makeNumber(op.assembly.gaugeLength);
    asmO["totalLength"] = Json::makeNumber(op.assembly.totalLength);
    asmO["holderKind"] = Json::makeString(op.assembly.holderKind);
    o["assembly"] = asmO;
    o["cutting"] = jCutting(op.cutting);
    o["params"] = jParams(op.params);
    Json regions = Json::makeArray();
    for (const auto& r : op.regions) regions.push_back(jRegion(r));
    o["regions"] = regions;
    o["inputRevision"] = Json::makeNumber(static_cast<double>(op.inputRevision));
    o["outputRevision"] = Json::makeNumber(static_cast<double>(op.outputRevision));
    o["state"] = Json::makeString(operationStateName(op.state));
    o["statusMessage"] = Json::makeString(op.statusMessage);
    o["result"] = jGroup(op.result);
    return o;
}

Operation pOperation(const Json& j) {
    Operation op;
    op.id = j.string("id", makeOperationId());
    op.name = j.string("name");
    op.type = operationTypeFromName(j.string("type"), OperationType::FaceMillingZigzag);
    op.enabled = j.boolean("enabled", true);
    op.tool = pTool(j.at("tool"));
    const Json& asmJ = j.at("assembly");
    op.assembly.toolId = asmJ.string("toolId");
    op.assembly.gaugeLength = asmJ.number("gaugeLength");
    op.assembly.totalLength = asmJ.number("totalLength");
    op.assembly.holderKind = asmJ.string("holderKind");
    op.cutting = pCutting(j.at("cutting"));
    op.params = pParams(j.at("params"), op.type);
    const Json& regions = j.at("regions");
    if (regions.isArray())
        for (const auto& v : regions.arrayValue) op.regions.push_back(pRegion(v));
    op.inputRevision = static_cast<std::uint64_t>(j.number("inputRevision", 1));
    op.outputRevision = static_cast<std::uint64_t>(j.number("outputRevision", 0));
    const std::string state = j.string("state", "new");
    if (state == "valid") op.state = OperationState::Valid;
    else if (state == "failed") op.state = OperationState::Failed;
    else if (state == "out_of_date") op.state = OperationState::OutOfDate;
    else if (state == "computing") op.state = OperationState::Computing;
    else if (state == "cancelled") op.state = OperationState::Cancelled;
    else op.state = OperationState::New;
    op.statusMessage = j.string("statusMessage");
    op.result = pGroup(j.at("result"));
    return op;
}

} // namespace

std::string toJson(const CamProject& project) {
    Json root = Json::makeObject();
    root["format"] = Json::makeString(project.format);
    root["camDataVersion"] = Json::makeNumber(kCamDataVersion);
    root["id"] = Json::makeString(project.id);
    root["name"] = Json::makeString(project.name);
    root["description"] = Json::makeString(project.description);
    root["revision"] = Json::makeNumber(static_cast<double>(project.revision));

    Json models = Json::makeArray();
    for (const auto& m : project.models) {
        Json o = Json::makeObject();
        o["id"] = Json::makeString(m.id);
        o["name"] = Json::makeString(m.name);
        o["sourceFile"] = Json::makeString(m.sourceFile);
        o["geometryVersion"] = Json::makeNumber(static_cast<double>(m.geometryVersion));
        models.push_back(o);
    }
    root["models"] = models;

    Json wp = Json::makeObject();
    wp["partModelId"] = Json::makeString(project.workpiece.partModelId);
    wp["stockModelId"] = Json::makeString(project.workpiece.stockModelId);
    wp["hasStockBox"] = Json::makeBool(project.workpiece.hasStockBox);
    wp["stockMin"] = jVec3(project.workpiece.stockMin);
    wp["stockMax"] = jVec3(project.workpiece.stockMax);
    root["workpiece"] = wp;

    Json setups = Json::makeArray();
    for (const auto& s : project.setups) {
        Json o = Json::makeObject();
        o["id"] = Json::makeString(s.id);
        o["name"] = Json::makeString(s.name);
        o["modelId"] = Json::makeString(s.modelId);
        o["orientation"] = Json::makeString(s.orientation);
        o["wcsId"] = Json::makeString(s.wcs.setupId);
        o["wcsName"] = Json::makeString(s.wcs.name);
        o["frame"] = jFrame(s.wcs.frame);
        setups.push_back(o);
    }
    root["setups"] = setups;

    root["machine"] = jMachine(project.machine);
    root["postName"] = Json::makeString(project.postName);

    Json ops = Json::makeArray();
    for (const auto& op : project.operations) ops.push_back(jOperation(op));
    root["operations"] = ops;
    return root.dump(2);
}

bool fromJson(const std::string& text, CamProject& project, std::string* error) {
    Json root;
    if (!Json::parse(text, root, error))
        return false;
    if (!root.isObject()) {
        if (error) *error = "项目 JSON 根节点不是对象";
        return false;
    }

    CamProject p;
    p.format = root.string("format", "CAMX-CAM");
    p.dataVersion = static_cast<std::uint32_t>(root.number("camDataVersion"));
    if (p.format != "CAMX-CAM") {
        if (error) *error = "不是 CAMX CAM 项目（format=" + p.format + "）";
        return false;
    }
    if (p.dataVersion > kCamDataVersion) {
        if (error)
            *error = "项目数据版本高于当前内核（" + std::to_string(p.dataVersion) +
                     " > " + std::to_string(kCamDataVersion) + "），请升级 CAMX";
        return false;
    }
    p.id = root.string("id", "PROJECT1");
    p.name = root.string("name", "未命名项目");
    p.description = root.string("description");
    p.revision = static_cast<std::uint64_t>(root.number("revision", 1));

    const Json& models = root.at("models");
    if (models.isArray()) {
        for (const auto& v : models.arrayValue) {
            CadModelRecord m;
            m.id = v.string("id");
            m.name = v.string("name");
            m.sourceFile = v.string("sourceFile");
            m.geometryVersion = static_cast<std::uint64_t>(v.number("geometryVersion"));
            p.models.push_back(std::move(m));
        }
    }

    const Json& wp = root.at("workpiece");
    p.workpiece.partModelId = wp.string("partModelId");
    p.workpiece.stockModelId = wp.string("stockModelId");
    p.workpiece.hasStockBox = wp.boolean("hasStockBox");
    p.workpiece.stockMin = pVec3(wp.at("stockMin"));
    p.workpiece.stockMax = pVec3(wp.at("stockMax"));

    const Json& setups = root.at("setups");
    if (setups.isArray()) {
        for (const auto& v : setups.arrayValue) {
            SetupRecord s;
            s.id = v.string("id");
            s.name = v.string("name", "Setup 1");
            s.modelId = v.string("modelId");
            s.orientation = v.string("orientation");
            s.wcs.setupId = v.string("wcsId");
            s.wcs.name = v.string("wcsName", "G54");
            s.wcs.frame = pFrame(v.at("frame"));
            p.setups.push_back(std::move(s));
        }
    }

    p.machine = pMachine(root.at("machine"));
    p.postName = root.string("postName", "generic_fanuc");

    const Json& ops = root.at("operations");
    if (ops.isArray())
        for (const auto& v : ops.arrayValue) p.operations.push_back(pOperation(v));

    project = std::move(p);
    return true;
}

bool saveProjectFile(const std::string& path, const CamProject& project, std::string* error) {
    // u8path 让 MSVC 按 UTF-8 解释路径,中文项目路径才能正常写入。
    std::ofstream f(std::filesystem::u8path(path), std::ios::binary | std::ios::trunc);
    if (!f) {
        if (error) *error = "无法写入文件：" + path;
        return false;
    }
    f << toJson(project);
    if (!f) {
        if (error) *error = "写入项目失败：" + path;
        return false;
    }
    return true;
}

bool loadProjectFile(const std::string& path, CamProject& project, std::string* error) {
    std::ifstream f(std::filesystem::u8path(path), std::ios::binary);
    if (!f) {
        if (error) *error = "无法打开文件：" + path;
        return false;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    return fromJson(ss.str(), project, error);
}

std::string toJson(const Toolpath& path) {
    return jToolpath(path).dump(2);
}

bool fromJson(const std::string& text, Toolpath& path, std::string* error) {
    Json j;
    if (!Json::parse(text, j, error))
        return false;
    path = pToolpath(j);
    return true;
}

std::string toJson(const Operation& operation) {
    return jOperation(operation).dump(2);
}

bool fromJson(const std::string& text, Operation& operation, std::string* error) {
    Json j;
    if (!Json::parse(text, j, error))
        return false;
    operation = pOperation(j);
    return true;
}

} // namespace camx::cam
