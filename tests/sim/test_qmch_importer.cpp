// 机床定义模型 / 极简 XML / STL 路径重载测试（Task 1）。

#include "Sim/Machine/machine_definition.h"
#include "Sim/Machine/xml_lite.h"
#include "Sim/Stock/stl_reader.h"
#include "test_runner.h"

#include <filesystem>

static std::filesystem::path sourcePath(const char* rel) {
    return std::filesystem::path(std::filesystem::u8path(CAMX_SOURCE_DIR)) /
           std::filesystem::u8path(rel);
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
        StlReadResult r = readStlFile(sourcePath("library/machine/Composite_StarSR20/主轴.stl"));
        CHECK(r.ok);
        CHECK(!r.mesh.triangles.empty());
    }
    return camx::test::reportAndExit();
}
