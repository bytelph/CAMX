#pragma once

// 刀具库内核（ToolLib）——纯 C++，无 Qt / 无 OCCT 依赖。
//
// 本模块是「刀具库」的领域模型与持久化核心：
//   * 类型：HolderSection / ToolParams / HolderParams / Assembly（与 QML 装备树一一对应）
//   * 默认参数工厂：defaultToolParams / defaultHolderParams / defaultSeeded
//   * 装配构造：makeToolAssembly / attachHolder
//   * 归一化：normalize（补齐缺省值，容忍旧版本/缺字段的数据）
//   * 序列化：toJson / fromJson / loadFromFile / saveToFile
//
// 设计上与 CAMX 其它内核一致：GUI（src/Gui/ToolLibraryController）只负责 QML
// QVariantList 与该模型的互转 + 选择落盘路径，真正的数据格式由本模块拥有，
// 便于 MCP server / headless 复用同一份刀具库。

#include <string>
#include <vector>

namespace camx::toollib {

// 参数化刀柄的一段截锥：D=上圆直径，L=高，B=下圆比上圆小多少（下圆=D-B），R=下圆圆角。
struct HolderSection {
    double D = 15.0;
    double L = 6.0;
    double B = 0.0;
    double R = 0.0;
};

// 刀具参数（与 ToolParamsPanel 的字段一致）。
struct ToolParams {
    std::string id;
    std::string name;
    std::string spec;
    std::string desc;
    double D = 10.0;    // 直径
    double R = 0.0;     // 圆角/球头半径
    double LC = 30.0;   // 刃部长度
    double B = 0.0;     // 锥度
    double LT = 100.0;  // 刀具总长
    double DB = 0.0;    // 刀杆直径（笔直非刃部）
    double D1 = 0.0;    // 台阶非刃部：台阶段直径（直径1）
    double L1 = 0.0;    // 台阶非刃部：台阶段长度
    double D2 = 0.0;    // 台阶非刃部：主杆段直径（直径2）
    double L2 = 0.0;    // 台阶非刃部：主杆段长度
    double feed = 0.0;  // 进给率
    double speed = 0.0; // 主轴转速
    int flutes = 4;     // 刀刃数
    int mode = 0;       // 非刃部：0=笔直 1=台阶 2=坐标化
    // 探针专用（铣刀不用，保持 0）：测量速度
    double probeFeed = 0.0;   // 探测进给 (mm/min)
    double probeFeed2 = 0.0;  // 二次探测进给 (mm/min)
    // 探头座模型名（探针专用）：对应 library/probe_head_lib/probe_head 下的 .stp 文件名
    //（不含扩展名，如 "OMP40"）。3D 预览把该模型加载并平移到测杆顶部相接。
    std::string probeHead;
    // 探头接口刀柄模型名（探针专用）：对应 library/probe_head_lib/holder_interface 下的 .stp
    // 文件名（不含扩展名，如 "HSK63A_Renishaw"）。3D 预览把该模型加载并平移到探头座顶部相接。
    std::string probeHolder;
};

// 刀柄参数（与 HolderParamsPanel 的字段一致）。
struct HolderParams {
    std::string id = "HSEC001";
    std::string name;
    std::string spec;
    std::string desc;
    bool custom = false;
    std::vector<HolderSection> sections;
};

// 一台「刀号」装配：刀具（可缺省）+ 刀柄（可缺省）。
struct Assembly {
    std::string id;                    // "T1"
    int number = 0;                    // 1
    std::string asmId;                 // "ASMB00001"
    std::string asmDesc;               // 描述
    std::string clampPoint = "0, 0, 188.9 mm";

    bool hasTool = false;
    std::string toolLabel;             // "球头刀"
    std::string toolKind;              // "ball"
    ToolParams toolParams;

    bool hasHolder = false;
    std::string holderLabel;           // "参数化刀柄"
    std::string holderKind;            // "holder_param"
    HolderParams holderParams;

    bool expanded = true;
};

// 整个刀具库（装备列表 + 序号计数）。
class ToolLibrary {
public:
    std::vector<Assembly> assemblies;
    int equipSeq = 0;   // 已分配的最大刀号序号（新增刀号 = ++equipSeq）

    // —— 默认参数工厂 ——
    static ToolParams defaultToolParams(const std::string& kind, const std::string& label);
    static HolderParams defaultHolderParams();
    static HolderSection defaultHolderSection();

    // —— 装配构造 ——
    // 新建一个含刀具的刀号（自动分配序号/ID/ASMB 号），追加并返回该装配。
    Assembly makeToolAssembly(const std::string& label, const std::string& kind);
    // 把刀柄挂到第 index 个装配；index 无效时新建一个仅含刀柄的刀号。返回目标下标。
    int attachHolder(int index, const std::string& label, const std::string& kind);

    // 补齐缺省值、修正非法尺寸，使旧数据 / 缺字段数据可用。
    void normalize();

    // —— 序列化（自带 JSON 编解码，格式由本模块拥有）——
    // 文件读写（路径/编码）由 Qt 桥接层负责，内核只拥有内存中的文本格式。
    std::string toJson() const;
    bool fromJson(const std::string& text);   // 解析失败返回 false，库保持原状

    // 首次运行（无存档）时的示例刀具库：T1 仅刀柄、T2 球头刀 + 刀柄。
    static ToolLibrary defaultSeeded();
};

} // namespace camx::toollib
