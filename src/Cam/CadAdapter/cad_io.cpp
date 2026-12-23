#include "Cam/CadAdapter/cad_io.h"

#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <IGESControl_Reader.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <STEPControl_StepModelType.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>

namespace camx::cam {

namespace {

// 内核内部的路径字符串统一为 UTF-8(Qt 的 toStdString() 就是 UTF-8);MSVC 的
// std::filesystem::path 直接由 std::string 构造时会按系统 ANSI 代码页解释,
// 必须显式用 u8path() 才能正确打开中文路径。
std::filesystem::path pathFromUtf8(const std::string& path) {
    return std::filesystem::u8path(path);
}

std::string extensionOf(const std::string& path) {
    std::string ext = pathFromUtf8(path).extension().u8string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

bool fileExists(const std::string& path, std::string* error) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(pathFromUtf8(path), ec)) {
        if (error) *error = "文件不存在或不可读：" + path;
        return false;
    }
    return true;
}

// OCCT 的 STEP/IGES/BRep 读写接口只接受窄字符路径(char*),在 Windows 上会按 ANSI
// 解释,中文等非 ASCII 路径会直接读失败(IFSelect_RetFail)。这里先复制到纯 ASCII 的
// 临时文件再交给 OCCT,读完后删除;ASCII 路径则原样使用。
struct ScopedReadPath {
    std::string path;
    std::filesystem::path temporary;
    ~ScopedReadPath() {
        if (!temporary.empty()) {
            std::error_code ec;
            std::filesystem::remove(temporary, ec);
        }
    }
};

ScopedReadPath prepareReadPath(const std::string& path) {
    ScopedReadPath result;
    result.path = path;

    bool ascii = true;
    for (unsigned char c : path) {
        if (c >= 0x80) {
            ascii = false;
            break;
        }
    }
    if (ascii)
        return result;

    std::error_code ec;
    const auto tempDir = std::filesystem::temp_directory_path(ec);
    if (ec)
        return result;
    static std::atomic<unsigned> counter{0};
    const auto stamp =
        std::chrono::high_resolution_clock::now().time_since_epoch().count();
    const std::filesystem::path temporary =
        tempDir / ("camx_cad_import_" + std::to_string(stamp) + "_" +
                   std::to_string(counter.fetch_add(1)) + extensionOf(path));
    std::filesystem::copy_file(pathFromUtf8(path), temporary,
                               std::filesystem::copy_options::overwrite_existing, ec);
    if (ec)
        return result;

    result.temporary = temporary;
    const std::string utf8Path = temporary.u8string();
    bool tempAscii = true;
    for (unsigned char c : utf8Path) {
        if (c >= 0x80) {
            tempAscii = false;
            break;
        }
    }
    if (tempAscii)
        result.path = utf8Path;
    return result;
}

} // namespace

std::string modelIdFromPath(const std::string& path) {
    std::string stem = pathFromUtf8(path).stem().u8string();
    if (stem.empty())
        stem = "MODEL";
    // ID 只保留 ASCII 字母数字/下划线，避免 JSON/UI 转义问题。
    std::string id;
    for (unsigned char c : stem) {
        if (std::isalnum(c) || c == '_')
            id.push_back(static_cast<char>(c));
        else if (c == '-' || c == ' ')
            id.push_back('_');
    }
    if (id.empty())
        id = "MODEL";
    return id;
}

std::string modelNameFromPath(const std::string& path) {
    std::string stem = pathFromUtf8(path).stem().u8string();
    return stem.empty() ? std::string("模型") : stem;
}

bool isSupportedCadFile(const std::string& path) {
    const std::string ext = extensionOf(path);
    return ext == ".step" || ext == ".stp" || ext == ".igs" || ext == ".iges" ||
           ext == ".brep" || ext == ".brp";
}

bool importCadFile(const std::string& path, CadModel& model, const CadImportOptions& options,
                   std::string* error) {
    if (!fileExists(path, error))
        return false;
    const std::string ext = extensionOf(path);
    const ScopedReadPath readPath = prepareReadPath(path);
    TopoDS_Shape shape;

    if (ext == ".step" || ext == ".stp") {
        STEPControl_Reader reader;
        const IFSelect_ReturnStatus status = reader.ReadFile(readPath.path.c_str());
        if (status != IFSelect_RetDone) {
            if (error) *error = "STEP 读取失败：" + path;
            return false;
        }
        reader.TransferRoots();
        shape = reader.OneShape();
        if (shape.IsNull()) {
            if (error) *error = "STEP 中没有可用的几何：" + path;
            return false;
        }
    } else if (ext == ".igs" || ext == ".iges") {
        IGESControl_Reader reader;
        const IFSelect_ReturnStatus status = reader.ReadFile(readPath.path.c_str());
        if (status != IFSelect_RetDone) {
            if (error) *error = "IGES 读取失败：" + path;
            return false;
        }
        reader.TransferRoots();
        shape = reader.OneShape();
        if (shape.IsNull()) {
            if (error) *error = "IGES 中没有可用的几何：" + path;
            return false;
        }
    } else if (ext == ".brep" || ext == ".brp") {
        BRep_Builder builder;
        std::ifstream probe(path, std::ios::binary);
        if (!probe) {
            if (error) *error = "BREP 读取失败：" + path;
            return false;
        }
        probe.close();
        if (!BRepTools::Read(shape, readPath.path.c_str(), builder) || shape.IsNull()) {
            if (error) *error = "BREP 读取失败：" + path;
            return false;
        }
    } else {
        if (error) *error = "不支持的 CAD 文件类型：" + ext;
        return false;
    }

    model.id = options.modelId.empty() ? modelIdFromPath(path) : options.modelId;
    model.name = options.displayName.empty() ? modelNameFromPath(path) : options.displayName;
    model.sourceFile = path;
    model.shape = shape;
    model.geometryVersion = 1;
    model.rebuildIndexes();

    if (model.faces.empty()) {
        if (error) *error = "导入的模型中没有任何面：" + path;
        return false;
    }
    return true;
}

bool exportCadBrep(const std::string& path, const TopoDS_Shape& shape, std::string* error) {
    if (shape.IsNull()) {
        if (error) *error = "几何为空";
        return false;
    }
    if (!BRepTools::Write(shape, path.c_str())) {
        if (error) *error = "BREP 写入失败：" + path;
        return false;
    }
    return true;
}

bool exportCadStep(const std::string& path, const TopoDS_Shape& shape, std::string* error) {
    if (shape.IsNull()) {
        if (error) *error = "几何为空";
        return false;
    }
    STEPControl_Writer writer;
    if (writer.Transfer(shape, STEPControl_AsIs) != IFSelect_RetDone) {
        if (error) *error = "STEP 转换失败";
        return false;
    }
    if (writer.Write(path.c_str()) != IFSelect_RetDone) {
        if (error) *error = "STEP 写入失败：" + path;
        return false;
    }
    return true;
}

} // namespace camx::cam
