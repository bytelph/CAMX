// 机床定义模型 / 极简 XML / STL 路径重载测试（Task 1）。

#include "Sim/Machine/machine_definition.h"
#include "Sim/Machine/qmch_importer.h"
#include "Sim/Machine/xml_lite.h"
#include "Sim/Stock/stl_reader.h"
#include "test_runner.h"

#include <filesystem>
#include <fstream>

static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
}

static std::filesystem::path writeTempFile(const std::string& name, const std::string& text) {
    auto dir = std::filesystem::temp_directory_path() / "camx_machine_test";
    std::filesystem::create_directories(dir);
    auto p = dir / name;
    std::ofstream(p, std::ios::binary) << text;
    return p;
}

// 真实机床库文件缺失时打印跳过信息并返回 false(不视为失败)。
static bool libraryFilePresent(const std::filesystem::path& p, const char* label) {
    std::error_code ec;
    if (std::filesystem::exists(p, ec)) return true;
    std::printf("SKIP: library/machine missing %s\n", label);
    return false;
}

int main() {
    using namespace camx::sim;
    // xml_lite
    {
        auto r = xml::parseXml("<a x=\"1\"><b/>hello &amp; bye</a>");
        CHECK(r.ok); CHECK(r.root.name == "a");
        const std::string* x = xml::attribute(r.root, "x");
        CHECK(x && *x == "1");
        CHECK(r.root.children.size() == 1 && r.root.children[0].name == "b");
        CHECK(xml::attribute(r.root.children[0], "y") == nullptr);
        CHECK(!xml::parseXml("<a><b></a>").ok);
        CHECK(!xml::parseXml("not xml").ok);
    }
    // AxisLink 解析
    {
        AxisLink l;
        CHECK(parseAxisLink("-Z", "Z", l));
        CHECK(l.axisLetter == 'Z' && l.axisSign == -1 && l.axisDir.z == -1.0);
        CHECK(l.reg == AxisRegister::Z);
        CHECK(parseAxisLink("Y", "B", l));
        CHECK(l.axisLetter == 'Y' && l.axisSign == 1 && l.axisDir.y == 1.0);
        CHECK(l.reg == AxisRegister::B);
        CHECK(parseAxisLink("X", "Spindle", l) && l.reg == AxisRegister::None);
        CHECK(!parseAxisLink("Q", "X", l));
    }
    // 预设与校验
    {
        for (MachineDefinition d : {MachineDefinition::presetXyz(), MachineDefinition::presetXyzC(),
                                    MachineDefinition::presetXyzAC(), MachineDefinition::presetXyzBC()}) {
            CHECK(validateMachine(d).ok());
            CHECK(d.findWorkpieceAttach() >= 0);
        }
        MachineDefinition d = MachineDefinition::presetXyz();
        CHECK(d.findByRegister(AxisRegister::X) >= 0);
        CHECK(d.findByRegister(AxisRegister::A) < 0);
        // 重复寄存器只是 warning
        MachineComponent dup = d.components[d.findByRegister(AxisRegister::X)];
        dup.name = "X2"; dup.parent = 0; d.components.push_back(dup);
        MachineValidation v = validateMachine(d);
        CHECK(v.ok());
        bool dupWarn = false; for (auto& i : v.issues) dupWarn |= (!i.isError && !i.message.empty());
        CHECK(dupWarn);
        // 环是 error
        MachineDefinition cyc = MachineDefinition::presetXyz();
        int i0 = cyc.findByRegister(AxisRegister::X);
        cyc.components[i0].parent = cyc.findByRegister(AxisRegister::Z);
        CHECK(validateMachine(cyc).hasErrors());
    }
    // 中文文件名 STL 用 filesystem::path 重载
    {
        const auto stlPath = sourcePath("library/machine/Composite_StarSR20/主轴.stl");
        if (libraryFilePresent(stlPath, "Composite_StarSR20/主轴.stl")) {
            StlReadResult r = readStlFile(stlPath);
            CHECK(r.ok);
            CHECK(!r.mesh.triangles.empty());
        }
    }
    // 真实 Hermle42
    {
        const auto qmchPath =
            sourcePath("library/machine/Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch");
        if (libraryFilePresent(qmchPath, "Mill_5Axis_AC_Hermle42/Mill_5Axis_AC_Hermle42.qmch")) {
            auto r = importQmch(qmchPath);
            CHECK(r.ok); CHECK(r.error.empty());
            CHECK(r.definition.name == "Mill_5Axis_AC_Hermle42");
            CHECK(r.definition.machineType == "Mill");
            // 关键运动学部件 10 个 + 自动补全的外壳/门/标识（Hermle 库额外引用的 STL）。
            CHECK(r.definition.components.size() > 10);
            CHECK(r.componentMeshes.size() == r.definition.components.size());
            int extraEnclosureParts = 0;
            for (std::size_t k = 10; k < r.definition.components.size(); ++k) {
                const MachineComponent& c = r.definition.components[k];
                if (c.type == MachineComponentType::Enclosure ||
                    c.type == MachineComponentType::Door) {
                    ++extraEnclosureParts;
                    CHECK(c.parent >= 0);
                    if (c.parent != 0) {
                        CHECK(r.definition.components[static_cast<std::size_t>(c.parent)].type ==
                              MachineComponentType::Door);
                    }
                }
                CHECK(!r.componentMeshes[k].triangles.empty());
            }
            CHECK(extraEnclosureParts >= 10);
            int ia = r.definition.findByRegister(AxisRegister::A);
            int ic = r.definition.findByRegister(AxisRegister::C);
            CHECK(ia >= 0 && ic >= 0);
            CHECK(r.definition.components[ia].link.axisDir.x == 1.0);
            CHECK(r.definition.components[ia].link.axisLetter == 'X');
            CHECK(r.definition.components[ia].link.finiteLimits());
            CHECK(r.definition.components[ia].link.minValue == -90.0);
            CHECK(r.definition.components[ia].link.maxValue == 90.0);
            CHECK(r.definition.components[ic].parent == ia);
            CHECK(r.definition.components[ic].link.axisDir.z == 1.0);
            int iatt = r.definition.findWorkpieceAttach();
            CHECK(r.definition.components[iatt].type == MachineComponentType::Attach);
            CHECK(r.definition.components[iatt].parent == ic);
            int ibase = 0;
            CHECK(!r.componentMeshes[ibase].triangles.empty());
            // 基座含 base + a_cover 两个 STL：三角形数 2540 + 3926
            CHECK(r.componentMeshes[ibase].triangles.size() == 2540u + 3926u);
        }
    }
    // 真实 DMU80P（B 旋转 45° 与 Spindle -45°、门归类）
    {
        const auto qmchPath =
            sourcePath("library/machine/Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch");
        if (libraryFilePresent(qmchPath, "Mill_5Axis_BC_DMU80P/Mill_5Axis_BC_DMU80P.qmch")) {
            auto r = importQmch(qmchPath);
            CHECK(r.ok);
            CHECK(r.definition.components.size() == 14);
            bool sawEnclosure = false;
            int doorN = 0;
            for (auto& c : r.definition.components) {
                if (c.type == MachineComponentType::Enclosure) sawEnclosure = true;
                if (c.type == MachineComponentType::Door) ++doorN;
                if (c.name == "B") { CHECK_NEAR(c.rotationDeg.x, 45.0, 1e-9); CHECK(c.link.reg == AxisRegister::B); }
                if (c.name == "Spindle") { CHECK_NEAR(c.rotationDeg.x, -45.0, 1e-9); }
            }
            CHECK(sawEnclosure); CHECK(doorN == 3); // Tool Changer Door / Side Door / Front Door
        }
    }
    // Mikron 三轴
    {
        const auto qmchPath =
            sourcePath("library/machine/Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch");
        if (libraryFilePresent(qmchPath, "Mill_3Axis_MikronHEM800/Mill_3Axis_MikronHEM800.qmch")) {
            auto r = importQmch(qmchPath);
            CHECK(r.ok);
            CHECK(r.definition.findByRegister(AxisRegister::X) >= 0);
            CHECK(r.definition.findByRegister(AxisRegister::Y) >= 0);
            CHECK(r.definition.findByRegister(AxisRegister::Z) >= 0);
        }
    }
    // 车床：中文 STL、-Z/-Y 有符号轴、重复 Register 仅 warning
    {
        const auto qmchPath =
            sourcePath("library/machine/Composite_StarSR20/Composite_StarSR20.qmch");
        if (libraryFilePresent(qmchPath, "Composite_StarSR20/Composite_StarSR20.qmch")) {
            auto r = importQmch(qmchPath);
            CHECK(r.ok);
            CHECK(!r.warnings.empty());
            bool sawNegZ = false;
            for (auto& c : r.definition.components)
                if (c.link.reg == AxisRegister::Z && c.link.axisSign == -1) sawNegZ = true;
            CHECK(sawNegZ);
            bool hasChineseMesh = false;
            for (auto& m : r.componentMeshes) hasChineseMesh |= !m.triangles.empty();
            CHECK(hasChineseMesh);
        }
    }
    // 错误路径
    {
        CHECK(!importQmch(sourcePath("library/machine/no_such.qmch")).ok);
        CHECK(!importQmch(writeTempFile("bad.qmch", "<QJMachine><Component"))
                   .ok);
        auto cyc = writeTempFile("cycle.qmch",
            "<QJMachine Name=\"c\" MachineType=\"Mill\">"
            "<Component Name=\"A\" Type=\"base\"><Attach>B</Attach></Component>"
            "<Component Name=\"B\" Type=\"base\"><Attach>A</Attach></Component>"
            "</QJMachine>");
        CHECK(!importQmch(cyc).ok);
        // 单个缺失 STL（且全部 STL 缺失）→ 失败
        auto miss = writeTempFile("miss.qmch",
            "<QJMachine Name=\"m\" MachineType=\"Mill\">"
            "<Component Name=\"Base\" Type=\"base\"><Attach/>"
            "<STL><File>missing.stl</File></STL></Component></QJMachine>");
        CHECK(!importQmch(miss).ok);
    }
    return camx::test::reportAndExit();
}
