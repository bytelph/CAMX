#include "Sim/Machine/qmch_importer.h"

#include "Sim/Machine/xml_lite.h"
#include "Sim/Stock/stl_reader.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace camx::sim {

namespace {

std::string trim(const std::string& s) {
    std::size_t a = 0;
    std::size_t b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

std::string toLowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return s;
}

const xml::Node* findChild(const xml::Node& node, const std::string& name) {
    for (const xml::Node& child : node.children) {
        if (child.name == name) return &child;
    }
    return nullptr;
}

std::string attrString(const xml::Node& node, const std::string& name,
                       const std::string& def = std::string()) {
    const std::string* v = xml::attribute(node, name);
    return v ? *v : def;
}

double attrDouble(const xml::Node& node, const std::string& name, double def) {
    const std::string* v = xml::attribute(node, name);
    if (!v) return def;
    const std::string t = trim(*v);
    if (t.empty()) return def;
    char* end = nullptr;
    const double parsed = std::strtod(t.c_str(), &end);
    if (end == t.c_str() || *end != '\0') return def;
    return parsed;
}

// ModelMatrix 列向量: MatrixXAxis/MatrixYAxis/MatrixZAxis/MatrixOrigin;
// 缺失元素按单位矩阵默认值处理。
Mat4 parseModelMatrix(const xml::Node& node) {
    Mat4 m = Mat4::identity();
    auto assignColumn = [&](const char* elem, int col) {
        const xml::Node* n = findChild(node, elem);
        if (!n) return;
        m.m[col * 4 + 0] = attrDouble(*n, "X", 0.0);
        m.m[col * 4 + 1] = attrDouble(*n, "Y", 0.0);
        m.m[col * 4 + 2] = attrDouble(*n, "Z", 0.0);
    };
    assignColumn("MatrixXAxis", 0);
    assignColumn("MatrixYAxis", 1);
    assignColumn("MatrixZAxis", 2);
    assignColumn("MatrixOrigin", 3);
    return m;
}

// 第一遍 Type 映射: parseComponentType, Other 时按名称规则归类。
MachineComponentType classifyType(const std::string& rawType, const std::string& name,
                                  std::vector<std::string>& warnings) {
    MachineComponentType type = parseComponentType(rawType);
    if (type != MachineComponentType::Other) return type;

    const std::string t = toLowerAscii(trim(rawType));
    if (!t.empty() && t != "other") {
        warnings.push_back("部件 \"" + name + "\" 类型 \"" + trim(rawType) +
                           "\" 未知，按 Other 处理");
    }
    const std::string lowerName = toLowerAscii(name);
    if (lowerName.find("enclosure") != std::string::npos ||
        name.find("外壳") != std::string::npos) {
        return MachineComponentType::Enclosure;
    }
    if (lowerName.find("door") != std::string::npos || name.find("门") != std::string::npos) {
        return MachineComponentType::Door;
    }
    return MachineComponentType::Other;
}

} // namespace

QmchImportResult importQmch(const std::filesystem::path& qmchPath) {
    QmchImportResult result;

    std::ifstream in(qmchPath, std::ios::binary);
    if (!in) {
        result.error = "无法打开 .qmch 文件: " + qmchPath.u8string();
        return result;
    }
    const std::string text((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());

    xml::ParseResult parsed = xml::parseXml(text);
    if (!parsed.ok) {
        result.error = "解析 .qmch XML 失败: " + parsed.error;
        return result;
    }
    const xml::Node& root = parsed.root;
    if (root.name != "QJMachine") {
        result.error = "XML 根元素不是 QJMachine: <" + root.name + ">";
        return result;
    }

    MachineDefinition& def = result.definition;
    def.name = attrString(root, "Name");
    def.machineType = attrString(root, "MachineType");
    def.sourcePath = qmchPath.u8string();

    // 收集 Component 节点并按文档顺序建立部件与名字映射。
    std::vector<const xml::Node*> compNodes;
    std::unordered_map<std::string, int> nameToIndex;
    for (const xml::Node& child : root.children) {
        if (child.name != "Component") continue;
        const int index = static_cast<int>(compNodes.size());
        compNodes.push_back(&child);

        MachineComponent comp;
        comp.name = attrString(child, "Name");
        comp.subsystem = attrString(child, "Subsystem");
        def.components.push_back(comp);
        nameToIndex.emplace(comp.name, index);
    }
    const int n = static_cast<int>(def.components.size());
    result.componentMeshes.resize(static_cast<std::size_t>(n));

    const std::filesystem::path qmchDir = qmchPath.parent_path();
    int stlEntries = 0;
    int stlLoaded = 0;
    std::set<std::string> referencedStlNames;
    Mat4 baseAssemblyMatrix = Mat4::identity();
    bool hasBaseAssemblyMatrix = false;
    int baseComponentIndex = -1;

    for (int i = 0; i < n; ++i) {
        const xml::Node& node = *compNodes[static_cast<std::size_t>(i)];
        MachineComponent& comp = def.components[static_cast<std::size_t>(i)];

        // Attach → 父部件名(空为根)。
        const xml::Node* attachNode = findChild(node, "Attach");
        const std::string parentName = attachNode ? trim(attachNode->text) : std::string();
        if (!parentName.empty()) {
            auto it = nameToIndex.find(parentName);
            if (it == nameToIndex.end()) {
                result.ok = false;
                result.error = "部件 \"" + comp.name + "\" 的 Attach 父部件 \"" +
                               parentName + "\" 不存在";
                return result;
            }
            comp.parent = it->second;
        }

        // Position / Rotation(缺省 0)。
        if (const xml::Node* pos = findChild(node, "Position")) {
            comp.position = Vec3{attrDouble(*pos, "X", 0.0), attrDouble(*pos, "Y", 0.0),
                                 attrDouble(*pos, "Z", 0.0)};
        }
        if (const xml::Node* rot = findChild(node, "Rotation")) {
            comp.rotationDeg = Vec3{attrDouble(*rot, "I", 0.0), attrDouble(*rot, "J", 0.0),
                                    attrDouble(*rot, "K", 0.0)};
        }

        // Type(第一遍)。
        comp.type = classifyType(attrString(node, "Type"), comp.name, result.warnings);

        // Draw / Appearance。
        if (toLowerAscii(trim(attrString(node, "Draw"))) == "translucent") {
            comp.draw = DrawStyle::Translucent;
        }
        if (const xml::Node* app = findChild(node, "Appearance")) {
            comp.appearance.r =
                static_cast<float>(attrDouble(*app, "R", comp.appearance.r * 255.0) / 255.0);
            comp.appearance.g =
                static_cast<float>(attrDouble(*app, "G", comp.appearance.g * 255.0) / 255.0);
            comp.appearance.b =
                static_cast<float>(attrDouble(*app, "B", comp.appearance.b * 255.0) / 255.0);
        }

        // Link: 非法 Axis → warning 并视为 None。
        if (const xml::Node* linkNode = findChild(node, "Link")) {
            AxisLink link;
            std::string linkError;
            if (!parseAxisLink(attrString(*linkNode, "Axis"),
                               attrString(*linkNode, "Register"), link, &linkError)) {
                result.warnings.push_back("部件 \"" + comp.name + "\" 的 Link 无效(" +
                                          linkError + ")，按 None 处理");
                link = AxisLink{};
            }
            link.initValue = attrDouble(*linkNode, "InitValue", link.initValue);
            link.maxVelocity = attrDouble(*linkNode, "MaxLinearVelocity", link.maxVelocity);
            link.minValue = attrDouble(*linkNode, "TlMin", link.minValue);
            link.maxValue = attrDouble(*linkNode, "TlMax", link.maxValue);
            comp.link = link;
        }

        // STL 列表: 读入并预变换合并。
        for (const xml::Node& stlNode : node.children) {
            if (stlNode.name != "STL") continue;
            ++stlEntries;

            const xml::Node* fileNode = findChild(stlNode, "File");
            const std::string fileText = fileNode ? trim(fileNode->text) : std::string();
            if (fileText.empty()) {
                result.warnings.push_back("部件 \"" + comp.name + "\" 的 STL 条目缺少 File，已跳过");
                continue;
            }
            const std::string refLower =
                toLowerAscii(std::filesystem::u8path(fileText).filename().u8string());
            referencedStlNames.insert(refLower);

            Mat4 model = Mat4::identity();
            if (const xml::Node* mm = findChild(stlNode, "ModelMatrix")) {
                model = parseModelMatrix(*mm);
            }
            if (toLowerAscii(trim(comp.name)) == "base" && baseComponentIndex < 0)
                baseComponentIndex = i;
            if (!hasBaseAssemblyMatrix && baseComponentIndex == i) {
                baseAssemblyMatrix = model;
                hasBaseAssemblyMatrix = true;
            }
            const std::filesystem::path stlPath =
                qmchDir / std::filesystem::u8path(fileText);
            StlReadResult stl = readStlFile(stlPath);
            if (!stl.ok) {
                result.warnings.push_back("无法读取 STL \"" + fileText + "\": " + stl.error);
                continue;
            }
            ++stlLoaded;

            // 预变换并合并进部件显示网格。
            TriMesh& dst = result.componentMeshes[static_cast<std::size_t>(i)];
            const std::uint32_t base = static_cast<std::uint32_t>(dst.vertices.size());
            dst.vertices.reserve(dst.vertices.size() + stl.mesh.vertices.size());
            for (const Vec3& v : stl.mesh.vertices) {
                dst.vertices.push_back(model.transformPoint(v));
            }
            dst.triangles.reserve(dst.triangles.size() + stl.mesh.triangles.size());
            for (const auto& tri : stl.mesh.triangles) {
                dst.triangles.push_back({tri[0] + base, tri[1] + base, tri[2] + base});
            }

            // 保留原始 STL 列表用于诊断。
            MachineMesh mesh;
            mesh.relativePath = fileText;
            mesh.modelMatrix = model;
            mesh.visible = true;
            mesh.mesh = stl.mesh;
            comp.meshes.push_back(std::move(mesh));
        }
    }

    // Type 第二遍: 父链中已有 Enclosure/Door 且 reg==None 的部件归为 Door(保留 link)。
    for (int i = 0; i < n; ++i) {
        MachineComponent& comp = def.components[static_cast<std::size_t>(i)];
        if (comp.type == MachineComponentType::Door ||
            comp.type == MachineComponentType::Enclosure) {
            continue;
        }
        if (comp.link.reg != AxisRegister::None) continue;
        int cur = comp.parent;
        int guard = 0;
        while (cur >= 0 && cur < n && guard++ <= n) {
            const MachineComponentType pt =
                def.components[static_cast<std::size_t>(cur)].type;
            if (pt == MachineComponentType::Enclosure || pt == MachineComponentType::Door) {
                comp.type = MachineComponentType::Door;
                break;
            }
            cur = def.components[static_cast<std::size_t>(cur)].parent;
        }
    }

    // 补全未被 .qmch 引用的外壳/门/标识 STL（如 Hermle C42 库只登记了运动学关键
    // 部件，其余外壳/门/标识与基座 STL 处于同一装配坐标系，装配变换即基座 STL 的
    // ModelMatrix）。作为静态 Enclosure/Door 部件加入，参与显示与「隐藏外壳/门」。
    if (hasBaseAssemblyMatrix) {
        std::vector<std::filesystem::path> candidates;
        std::error_code dirEc;
        for (const auto& entry :
             std::filesystem::directory_iterator(qmchDir, dirEc)) {
            if (!entry.is_regular_file()) continue;
            const std::string name = entry.path().filename().u8string();
            const std::string lower = toLowerAscii(name);
            if (lower.size() <= 4 || lower.substr(lower.size() - 4) != ".stl") continue;
            if (referencedStlNames.find(lower) != referencedStlNames.end()) continue;
            const bool enclosureRelated =
                lower.find("enclosure") != std::string::npos ||
                lower.find("door") != std::string::npos ||
                lower.find("logo") != std::string::npos ||
                lower.find("name") != std::string::npos;
            if (!enclosureRelated) continue;
            candidates.push_back(entry.path());
        }
        std::sort(candidates.begin(), candidates.end(),
                  [](const std::filesystem::path& a, const std::filesystem::path& b) {
                      return a.filename().u8string() < b.filename().u8string();
                  });
        for (const std::filesystem::path& stlPath : candidates) {
            StlReadResult stl = readStlFile(stlPath);
            if (!stl.ok || stl.mesh.triangles.empty()) {
                result.warnings.push_back("无法读取补充外壳 STL \"" +
                                          stlPath.filename().u8string() + "\": " +
                                          stl.error);
                continue;
            }
            MachineComponent extra;
            extra.name = stlPath.stem().u8string();
            const std::string lower = toLowerAscii(extra.name);
            const bool isDoor = lower.find("door") != std::string::npos;
            extra.type = isDoor ? MachineComponentType::Door
                                : MachineComponentType::Enclosure;
            extra.draw = DrawStyle::Shaded;
            extra.parent = baseComponentIndex;
            extra.appearance.r = 0.64f;
            extra.appearance.g = 0.71f;
            extra.appearance.b = 0.78f;

            MachineMesh mm;
            mm.relativePath = stlPath.filename().u8string();
            mm.modelMatrix = baseAssemblyMatrix;
            mm.mesh = stl.mesh;
            extra.meshes.push_back(std::move(mm));

            TriMesh transformed;
            transformed.vertices.reserve(stl.mesh.vertices.size());
            for (const Vec3& v : stl.mesh.vertices)
                transformed.vertices.push_back(baseAssemblyMatrix.transformPoint(v));
            transformed.triangles.reserve(stl.mesh.triangles.size());
            for (const auto& tri : stl.mesh.triangles)
                transformed.triangles.push_back(tri);

            def.components.push_back(std::move(extra));
            result.componentMeshes.push_back(std::move(transformed));
        }
        // 门把手 (door_left_red / door_right_red) 挂到对应门部件下，随门一起运动。
        int leftDoorIndex = -1, rightDoorIndex = -1;
        for (int k = n; k < static_cast<int>(def.components.size()); ++k) {
            const std::string lower = toLowerAscii(def.components[static_cast<std::size_t>(k)].name);
            if (lower.find("toolchange") != std::string::npos ||
                lower.find("red") != std::string::npos)
                continue;
            if (lower.find("door_left") != std::string::npos) leftDoorIndex = k;
            else if (lower.find("door_right") != std::string::npos) rightDoorIndex = k;
        }
        for (int k = n; k < static_cast<int>(def.components.size()); ++k) {
            const std::string lower = toLowerAscii(def.components[static_cast<std::size_t>(k)].name);
            if (lower.find("door_left_red") != std::string::npos && leftDoorIndex >= 0)
                def.components[static_cast<std::size_t>(k)].parent = leftDoorIndex;
            else if (lower.find("door_right_red") != std::string::npos && rightDoorIndex >= 0)
                def.components[static_cast<std::size_t>(k)].parent = rightDoorIndex;
        }
    }

    // 若存在 STL 条目但全部读取失败 → 失败。
    if (stlEntries > 0 && stlLoaded == 0) {
        result.ok = false;
        result.error = "定义中引用的 STL 全部读取失败";
        return result;
    }

    // 校验: error → 失败(取首条 error);warning → 合并进 warnings。
    MachineValidation validation = validateMachine(def);
    for (const MachineIssue& issue : validation.issues) {
        if (issue.isError) {
            if (result.error.empty()) result.error = issue.message;
        } else {
            result.warnings.push_back(issue.message);
        }
    }
    if (!result.error.empty()) {
        result.ok = false;
        return result;
    }
    result.ok = true;
    return result;
}

} // namespace camx::sim
