import QtQuick
import QtQuick.Controls
import QtQuick.Window
import QtQml
import CAMX.Theme 1.0
import CAMX.WindowManager 1.0
import CAMX.NotificationManager 1.0
import CAMX.Lang 1.0

// 工作区 ribbon（现代 Word 风格）：
//   第一行 = 标题栏（应用名 + 快速操作 + 拖动区 + 窗口控制按钮）
//   第二行 = 标签栏（菜单，独立于快速操作行）
//   第三行 = 当前标签的工具组
// 标签与内容均由下方 tabs 数组驱动，新增标签只需在数组里加一项即可自动扩展。
Rectangle {
    id: ribbon
    // 标签页切换信号（供 CamxWindow 联动项目树显示：文件→模型树，CAD/CAM/SIM→对应模块树）
    signal tabActivated(string title)
    property var target: null
    property var viewport: null               // 中央 3D 视口（Viewport），供「视图」标签的显示模式下拉框调用
    property string projectName: "未命名.ccpj"   // 当前项目名（M0 占位，待 App 文档模块接入后绑定真实项目）
    property bool collapsed: false               // ribbon 收起/展开：收起时隐藏第三行工具组
    property var collapsedEntries: []            // 收起态下拉菜单当前标签页的条目（共享菜单的模型）
    // Agent 模式（由 CamxWindow.root.agentMode 驱动）：开启时隐藏标签栏与工具组，只留标题栏，界面为「左 Agent / 右 3D」。
    readonly property bool agentMode: target ? target.agentMode : false
    height: agentMode ? 40 : (collapsed ? 68 : 188)   // 标题栏 40 + 标签栏 28 + 内容区 120（Agent 态仅标题栏）
    Behavior on height { NumberAnimation { duration: 200; easing.type: Easing.OutCubic } }
    // 第二/三行（标签栏 + 工具组）背景：淡灰色；第一行标题栏另以蓝色矩形覆盖（见 titleRow）
    color: Theme.panelBg
    clip: true   // Agent 态高度收缩到 40 时裁剪标签栏与工具组

    // —— CAM 工序分类（《加工策略》五类，工序列表组右下角切换）——
    // mill_planar / mill_contour / hole_making / mill_multi_axis / mill_multi_blade
    property int strategyCategory: 0
    property var strategyCategories: [
        { name: "平面加工", actions: [
            "面铣-中间刀路", "面铣-单向", "面铣-往复", "不含壁的底面加工",
            "底壁铣", "腔铣", "不含底面的壁2D轮廓", "含底面的壁2D轮廓",
            "2D线框平面轮廓", "平面铣", "槽铣削", "手工面铣",
            "平面文本", "平面去毛刺"
        ]},
        { name: "轮廓加工", actions: [
            "型腔铣", "3D自适应粗加工", "插铣", "快速粗加工", "剩余铣",
            "深度轮廓铣-陡峭", "深度加工底切", "固定轴引导曲线", "区域轮廓铣",
            "清根铣-单刀路", "清根铣-多刀路", "清根铣-参考刀具", "曲线驱动",
            "实体3D轮廓铣", "3D轮廓铣", "轮廓文本", "流线",
            "曲面区域轮廓铣", "3轴去毛刺"
        ]},
        { name: "孔加工", actions: [
            "定心钻", "钻孔", "钻深孔", "顺序钻", "惚孔", "孔铣",
            "凸台铣", "钻埋头孔", "沉头孔加工", "背面埋头钻孔", "孔倒斜铣",
            "径向槽铣", "镗孔/铰", "攻丝", "螺纹铣", "凸台螺纹铣"
        ]},
        { name: "多轴加工", actions: [
            "多轴粗加工", "可变引导曲线", "外形轮廓铣", "可变流线铣",
            "可变轮廓铣", "壁精加工鼓形刀侧刃", "深度五轴铣", "顺序铣",
            "管粗加工", "管精加工", "多轴去毛刺"
        ]},
        { name: "叶轮与叶盘", actions: [
            "叶轮粗加工", "叶轮轮毂精加工", "叶轮叶片精加工", "叶轮圆角精加工",
            "叶轮叶片侧刃", "叶盘粗加工", "叶盘轮毂精加工", "叶盘叶片精加工",
            "叶盘圆角精加工", "非旋转叶盘粗加工", "非旋转叶盘轮毂精加工",
            "非旋转叶盘叶片精加工", "非旋转叶盘圆角精加工"
        ]}
    ]

    // CAM 工具组：插入 / 推荐工序 / 工序分类列表（第三组标题 = 当前分类名，
    // 由 strategyCategory 决定；组右下角 ▾ 可点击切换五类；tab 数据随 strategyCategory 重新求值）。
    // rows: 2 —— 工具多的组按两行排布，缩短工具栏长度。
    function aicamGroups() {
        var names = []
        for (var i = 0; i < ribbon.strategyCategories.length; i++)
            names.push(ribbon.strategyCategories[i].name)
        var cat = Math.max(0, Math.min(ribbon.strategyCategory,
                                      ribbon.strategyCategories.length - 1))
        return [
            { name: "插入", large: true, actions: ["毛坯", "加工坐标", "安全高度", "刀具库", "创建工序", "导入刀路"] },
            { name: "推荐工序", rows: 2, actions: [
                "面铣-往复", "面铣-单向", "面铣-中间刀路",
                "2D线框平面轮廓", "腔铣",
                "型腔铣", "深度轮廓铣-陡峭",
                "钻孔", "钻深孔"
            ]},
            { name: ribbon.strategyCategories[cat].name, rows: 2,
              actions: ribbon.strategyCategories[cat].actions,
              cornerOptions: names,
              cornerSelected: cat }
        ]
    }

    // CAD 工具组（三大模块之一，建模能力尚未实现，占位）：草图 / 基础体 / 特征 / 布尔。
    function cadGroups() {
        return [
            { name: "建模", rows: 2, actions: ["草图", "拉伸", "旋转", "扫掠", "放样"] },
            { name: "特征", rows: 2, actions: ["圆角", "倒角", "抽壳", "拔模"] },
            { name: "布尔", actions: ["并集", "差集", "交集"] }
        ]
    }

    // SIM 工具组（三大模块之一）：刀路仿真（开始/停止仿真驱动 APT 刀路仿真）
    // + 机床/材料去除仿真（模式切换、机床选择、三/五轴内置案例、NC/机床仿真、显示与导出）。
    function simGroups() {
        return [
            { name: "仿真", actions: ["开始仿真", "停止仿真"] },
            { name: "模式", widget: "simMode" },
            { name: "机床", widget: "simMachine" },
            { name: "三轴切削", widget: "actionGrid", columns: 4,
              actions: ["3轴综合测试", "3轴双刀测试", "平底刀铣圆",
                        "平底刀铣方", "平底刀铣三角", "平底刀铣S线",
                        "球头竖直下刀"] },
            { name: "五轴切削", actions: ["S件加工仿真"] },
            { name: "实测案例", actions: ["NC 文件仿真…", "机床仿真…"] },
            { name: "模型 / 精度", widget: "simModelPrecision" },
            { name: "显示", widget: "simDisplay" },
            { name: "控制 / 速度", widget: "simControl", actions: ["暂停", "重置"] },
            { name: "导出", actions: ["导出毛坯 STL…"] },
            { name: "仿真设置", actions: ["毛坯设置", "仿真精度"] }
        ]
    }

    // 切换「工序列表」显示的分类（工序列表组右下角菜单调用）
    function selectStrategyCategory(index) {
        if (index >= 0 && index < ribbon.strategyCategories.length)
            ribbon.strategyCategory = index
    }

    // —— 可扩展标签数据：title = 标签名，groups = 工具组列表 ——
    // 软件规划三大模块：CAD（建模）、CAM（加工）、SIM（仿真），各占一个标签页；
    // 文件 / 视图 / 配置 / 帮助为跨模块的公共页。
    property var tabs: [
        { title: "文件", groups: [
            { name: "文件操作", actions: ["新建项目", "打开项目", "导入模型", "保存", "另存为"] },
            { name: "数据交换", actions: ["导出模型", "CLData"] },
            { name: "配置", actions: ["刀具库", "机床库", "后处理库"] }
        ]},
        // CAD：几何建模模块（尚未实现，占位）——草图 / 基础体 / 特征 / 布尔。
        { title: "CAD", groups: ribbon.cadGroups() },
        // CAM：加工模块——插入 / 推荐工序 / 工序列表（工序列表在组右下角切换
        // 《加工策略》五类，工具名与文档小节标题一致）。
        { title: "CAM", groups: ribbon.aicamGroups() },
        // SIM：仿真模块（刀路仿真已实现，开始/停止仿真可用；材料去除仿真待接入）。
        { title: "SIM", groups: ribbon.simGroups() },
        { title: "视图", groups: [
            { name: "视角", actions: ["适应", "平移", "旋转", "缩放"] },
            { name: "显示模式", widget: "displayMode" },
            { name: "拾取", widget: "pickMode" },
            { name: "显示", widget: "display" },
            { name: "导航", actions: ["前视", "俯视", "侧视", "等轴测"] },
            { name: "网页", actions: ["网页 3D"] }
        ]},
        { title: "配置", groups: [
            { name: "系统", actions: ["单位", "语言", "路径"] },
            { name: "库", actions: ["刀具库", "机床库", "后处理"] },
            { name: "参数", actions: ["默认参数", "公差"] }
        ]},
        { title: "帮助", groups: [
            { name: "帮助", actions: ["文档", "快捷键", "关于"] },
            { name: "在线", actions: ["官网", "更新", "反馈"] }
        ]}
    ]

    // —— 显示/拾取模式选项（显示模式现为图标切换，选项同时供收起态下拉菜单使用）——
    // 显示模式拆成形状（DisplayMode 0..3）与网格（DisplayMode 4..7）两个子类，
    // 收起态菜单里再加「形状 ·」/「网格 ·」前缀以区分来源。
    property var shapeModes: [
        { text: "线框",     mode: 0, icon: "disp_wire" },
        { text: "隐藏线",   mode: 1, icon: "disp_hidden" },
        { text: "着色",     mode: 2, icon: "disp_shaded" },
        { text: "着色带边", mode: 3, icon: "disp_shadeedge" }
    ]
    property var meshModes: [
        { text: "线框", mode: 4, icon: "disp_meshwire" },
        { text: "着色", mode: 5, icon: "disp_meshshade" },
        { text: "实体", mode: 6, icon: "disp_solid" },
        { text: "收缩", mode: 7, icon: "disp_shrink" }
    ]
    property var pickModes: [
        { text: "无", mode: 0 },
        { text: "体", mode: 1 },
        { text: "面", mode: 2 },
        { text: "边", mode: 3 },
        { text: "点", mode: 4 }
    ]

    // 动作文字 → 图标名映射（ribbon 展开态工具按钮与收起态下拉菜单共用）
    function iconForAction(text) {
        if (text.indexOf("精度 · ") === 0) return "tol"
        if (text.indexOf("模型 · ") === 0) return "sliders"
        switch (text) {
        case "新建项目": return "new"
        case "打开项目": return "path"
        case "导入模型": return "import"
        case "保存":     return "save"
        case "另存为":   return "saveas"
        case "导出模型": return "export"
        case "CLData":   return "cldata"

        case "适应":     return "fit"
        case "平移":     return "pan"
        case "旋转":     return "rotate"
        case "缩放":     return "zoom"
        case "网格":     return "grid"
        case "坐标系":   return "axis"
        case "线框":     return "wire"
        case "前视":     return "front"
        case "俯视":     return "top"
        case "侧视":     return "side"
        case "等轴测":   return "cube"
        case "网页 3D":  return "cube"

        case "创建几何": return "cube"
        case "毛坯": return "stock"
        case "加工坐标": return "axis"
        case "安全高度": return "clearance"
        case "创建工序": return "newop"
        case "导入刀路": return "import"
        case "生成刀路": return "play"
        case "导出NC":   return "post"
        case "复制":     return "copy"
        case "粘贴":     return "paste"
        case "删除":     return "delete"
        // —— CAM / 平面加工（mill_planar）——
        case "面铣-中间刀路":     return "face"
        case "面铣-单向":         return "face"
        case "面铣-往复":         return "face"
        case "不含壁的底面加工":  return "face"
        case "底壁铣":            return "face"
        case "腔铣":              return "pocket"
        case "不含底面的壁2D轮廓": return "contour"
        case "含底面的壁2D轮廓":  return "contour"
        case "2D线框平面轮廓":    return "contour"
        case "平面铣":            return "face"
        case "槽铣削":            return "pocket"
        case "手工面铣":          return "face"
        case "平面文本":          return "face"
        case "平面去毛刺":        return "contour"

        // —— CAM / 轮廓加工（mill_contour）——
        case "型腔铣":            return "pocket"
        case "3D自适应粗加工":    return "pocket"
        case "插铣":              return "drill"
        case "快速粗加工":        return "pocket"
        case "剩余铣":            return "pocket"
        case "深度轮廓铣-陡峭":   return "zlevel"
        case "深度加工底切":      return "zlevel"
        case "固定轴引导曲线":    return "parallel"
        case "区域轮廓铣":        return "contour"
        case "清根铣-单刀路":     return "rest"
        case "清根铣-多刀路":     return "rest"
        case "清根铣-参考刀具":   return "rest"
        case "曲线驱动":          return "parallel"
        case "实体3D轮廓铣":      return "contour"
        case "3D轮廓铣":          return "spiral"
        case "轮廓文本":          return "contour"
        case "流线":              return "parallel"
        case "曲面区域轮廓铣":    return "parallel"
        case "3轴去毛刺":         return "contour"

        // —— CAM / 孔加工（hole_making）——
        case "定心钻":            return "drill"
        case "钻孔":              return "drill"
        case "钻深孔":            return "drill"
        case "顺序钻":            return "drill"
        case "惚孔":              return "drill"
        case "孔铣":              return "spiral"
        case "凸台铣":            return "spiral"
        case "钻埋头孔":          return "drill"
        case "沉头孔加工":        return "drill"
        case "背面埋头钻孔":      return "drill"
        case "孔倒斜铣":          return "contour"
        case "径向槽铣":          return "spiral"
        case "镗孔/铰":           return "drill"
        case "攻丝":              return "drill"
        case "螺纹铣":            return "spiral"
        case "凸台螺纹铣":        return "spiral"

        // —— CAM / 多轴加工（mill_multi_axis）——
        case "多轴粗加工":        return "pocket"
        case "可变引导曲线":      return "parallel"
        case "外形轮廓铣":        return "contour"
        case "可变流线铣":        return "spiral"
        case "可变轮廓铣":        return "contour"
        case "壁精加工鼓形刀侧刃": return "contour"
        case "深度五轴铣":        return "zlevel"
        case "顺序铣":            return "face"
        case "管粗加工":          return "spiral"
        case "管精加工":          return "spiral"
        case "多轴去毛刺":        return "contour"

        // —— CAM / 叶轮与叶盘（mill_multi_blade）——
        case "叶轮粗加工":        return "pocket"
        case "叶轮轮毂精加工":    return "zlevel"
        case "叶轮叶片精加工":    return "parallel"
        case "叶轮圆角精加工":    return "rest"
        case "叶轮叶片侧刃":      return "contour"
        case "叶盘粗加工":        return "pocket"
        case "叶盘轮毂精加工":    return "zlevel"
        case "叶盘叶片精加工":    return "parallel"
        case "叶盘圆角精加工":    return "rest"
        case "非旋转叶盘粗加工":  return "pocket"
        case "非旋转叶盘轮毂精加工": return "zlevel"
        case "非旋转叶盘叶片精加工": return "parallel"
        case "非旋转叶盘圆角精加工": return "rest"

        // —— CAD / 建模（尚未实现，占位；旋转复用视图的 rotate 图标）——
        case "草图":     return "sketch"
        case "拉伸":     return "extrude"
        case "扫掠":     return "sweep"
        case "放样":     return "loft"
        case "圆角":     return "fillet"
        case "倒角":     return "chamfer"
        case "抽壳":     return "shell"
        case "拔模":     return "draft"
        case "并集":     return "union"
        case "差集":     return "subtract"
        case "交集":     return "intersect"

        // —— SIM / 仿真 ——
        case "开始仿真": return "play"
        case "停止仿真": return "stop"
        case "毛坯设置": return "stock"
        case "仿真精度": return "tol"

        // —— SIM / 机床与材料去除仿真 ——
        case "面铣":     return "face"
        case "型腔":     return "pocket"
        case "轮廓":     return "contour"
        case "钻孔":     return "drill"
        case "平行":     return "parallel"
        case "等高":     return "zlevel"
        case "环绕":     return "spiral"
        case "清根":     return "rest"
        case "S件加工仿真": return "play"
        case "3轴综合测试": return "play"
        case "3轴双刀测试": return "play"
        case "平底刀铣圆": return "play"
        case "平底刀铣方": return "play"
        case "平底刀铣三角": return "play"
        case "平底刀铣S线": return "play"
        case "球头竖直下刀": return "play"
        case "NC 文件仿真…": return "play"
        case "机床仿真…": return "play"
        case "暂停":     return "pause"
        case "重置":     return "reset"
        case "导出毛坯 STL…": return "export"

        case "单位":     return "units"
        case "语言":     return "lang"
        case "路径":     return "path"
        case "刀具库":   return "toollib"
        case "机床库":   return "machlib"
        case "后处理":   return "post"
        case "后处理库": return "post"
        case "默认参数": return "sliders"
        case "公差":     return "tol"

        case "文档":     return "doc"
        case "快捷键":   return "keyboard"
        case "关于":     return "info"
        case "官网":     return "lang"
        case "更新":     return "reset"
        case "反馈":     return "chat"
        default:         return ""
        }
    }

    // 已实现的工序工具 → CamController::addOperation 的类型序号（-1 = 尚未实现）。
    function camOperationType(text) {
        switch (text) {
        case "创建工序":          return 0   // 默认往复面铣
        case "面铣-往复":         return 0
        case "面铣-单向":         return 1
        case "面铣-中间刀路":     return 2
        case "2D线框平面轮廓":    return 3
        case "腔铣":              return 4
        case "型腔铣":            return 5
        case "深度轮廓铣-陡峭":   return 6
        case "钻孔":              return 7
        case "钻深孔":            return 8
        default:                  return -1
        }
    }

    // 《加工策略》中已列出、但内核尚未实现的工序：点击时给出明确提示。
    function isPendingCamAction(text) {
        switch (text) {
        // mill_planar
        case "不含壁的底面加工": case "底壁铣":
        case "不含底面的壁2D轮廓": case "含底面的壁2D轮廓":
        case "平面铣": case "槽铣削": case "手工面铣": case "平面文本": case "平面去毛刺":
        // mill_contour
        case "3D自适应粗加工": case "插铣": case "快速粗加工": case "剩余铣":
        case "深度加工底切": case "固定轴引导曲线": case "区域轮廓铣":
        case "清根铣-单刀路": case "清根铣-多刀路": case "清根铣-参考刀具":
        case "曲线驱动": case "实体3D轮廓铣": case "3D轮廓铣": case "轮廓文本":
        case "流线": case "曲面区域轮廓铣": case "3轴去毛刺":
        // hole_making
        case "定心钻": case "顺序钻": case "惚孔": case "孔铣": case "凸台铣":
        case "钻埋头孔": case "沉头孔加工": case "背面埋头钻孔": case "孔倒斜铣":
        case "径向槽铣": case "镗孔/铰": case "攻丝": case "螺纹铣": case "凸台螺纹铣":
        // mill_multi_axis
        case "多轴粗加工": case "可变引导曲线": case "外形轮廓铣": case "可变流线铣":
        case "可变轮廓铣": case "壁精加工鼓形刀侧刃": case "深度五轴铣": case "顺序铣":
        case "管粗加工": case "管精加工": case "多轴去毛刺":
        // mill_multi_blade
        case "叶轮粗加工": case "叶轮轮毂精加工": case "叶轮叶片精加工":
        case "叶轮圆角精加工": case "叶轮叶片侧刃": case "叶盘粗加工":
        case "叶盘轮毂精加工": case "叶盘叶片精加工": case "叶盘圆角精加工":
        case "非旋转叶盘粗加工": case "非旋转叶盘轮毂精加工":
        case "非旋转叶盘叶片精加工": case "非旋转叶盘圆角精加工":
            return true
        default:
            return false
        }
    }

    // CAD / SIM 模块中已列入开发计划、但尚未实现的动作：点击时给出明确提示。
    // 注意「旋转」同时出现在视图「视角」组与 CAD「建模」组——两个入口都还未接线，
    // 统一按「尚未实现」提示（原为静默 console.log，改为气泡提示更明确）。
    function isModulePlaceholder(text) {
        switch (text) {
        // CAD 建模
        case "草图": case "拉伸": case "旋转": case "扫掠": case "放样":
        case "圆角": case "倒角": case "抽壳": case "拔模":
        case "并集": case "差集": case "交集":
        // SIM 设置（材料去除仿真相关）
        case "毛坯设置": case "仿真精度":
            return true
        default:
            return false
        }
    }

    // 「xxx」已列入开发计划 提示文案（英文用引号包裹动作名）
    function roadmapMessage(actionText) {
        if (Lang.language === "en")
            return "\"" + Lang.td(actionText) + "\" is on the development roadmap"
        return "「" + Lang.td(actionText) + Lang.t("」已列入开发计划")
    }

    // 打开语言选择菜单（配置 → 语言）
    function openLanguagePopup() {
        languagePopup.x = Math.max(8, (ribbon.width - languagePopup.width) / 2)
        languagePopup.y = ribbon.collapsed ? 34 : 74
        languagePopup.open()
    }

    // 收起态菜单条目显示文本：处理 "形状 · 线框" / "精度 · 1.0 mm" 等组合串
    function displayMenuText(text) {
        var idx = text.indexOf(" · ")
        if (idx > 0) {
            var head = text.substring(0, idx + 3)
            var tail = text.substring(idx + 3)
            return Lang.t(head) + Lang.t(tail)
        }
        return Lang.td(text)
    }

    // 动作点击分发：ribbon 展开态按钮与收起态下拉菜单共用
    function triggerAction(text) {
        var target = ribbon.target
        if (text === "新建项目")
            WindowManager.openNewWindow()
        else if (text === "打开项目")
            WindowManager.openProject(target)
        else if (text === "导入模型")
            WindowManager.importModel(target)
        else if (text === "导出模型")
            WindowManager.exportModel(target)
        else if (text === "保存" || text === "另存为")
            WindowManager.saveProject(target)
        else if (text === "网页 3D") {
            if (target && target.toggleWebView)
                target.toggleWebView()
        }
        else if (text === "刀具库") {
            if (target && target.openToolLibrary)
                target.openToolLibrary()
        } else if (text === "语言") {
            ribbon.openLanguagePopup()
        }

        // —— CAM 工序 ——
        else if (text === "创建几何") {
            if (target && target.openCreateGeometryDialog)
                target.openCreateGeometryDialog()
        } else if (text === "毛坯") {
            if (target && target.openStockSetupDialog)
                target.openStockSetupDialog()
        } else if (text === "加工坐标") {
            if (target && target.openMcsDialog)
                target.openMcsDialog()
        } else if (text === "安全高度") {
            NotificationManager.push("warning", Lang.t("尚未实现"), ribbon.roadmapMessage(text))
        } else if (text === "导入刀路") {
            WindowManager.importAptToolpath(target)
        } else if (text === "生成刀路") {
            if (target) target.generateCamOperation()
        } else if (text === "导出NC") {
            WindowManager.exportNc(target)
        } else if (text === "删除") {
            if (target) target.removeCamOperation()

        // —— SIM：APT 刀路仿真 ——
        } else if (text === "开始仿真") {
            var vp = ribbon.viewport
            var camCtrl = vp ? vp.cam : null
            if (!camCtrl) {
                NotificationManager.push("error", Lang.t("无法仿真"), Lang.t("3D 视口尚未就绪"))
            } else if (!camCtrl.aptToolpathSegments || camCtrl.aptToolpathSegments.length === 0) {
                NotificationManager.push("warning", Lang.t("无法仿真"), Lang.t("请先导入 APT 刀路"))
            } else {
                camCtrl.startAptSimulation()
            }
        } else if (text === "停止仿真") {
            var vp2 = ribbon.viewport
            if (vp2 && vp2.cam)
                vp2.cam.stopAptSimulation()

        // —— SIM：机床 / 材料去除仿真（内置案例 + NC / 机床仿真）——
        } else if (text === "S件加工仿真") {
            if (ribbon.target && ribbon.target.runSDemo)
                ribbon.target.runSDemo()
        } else if (text === "3轴综合测试") {
            if (ribbon.target && ribbon.target.runCombinedDemo)
                ribbon.target.runCombinedDemo()
        } else if (text === "3轴双刀测试") {
            if (ribbon.target && ribbon.target.run3AxisDemo)
                ribbon.target.run3AxisDemo()
        } else if (text === "平底刀铣圆") {
            if (ribbon.target && ribbon.target.runFlatCircleDemo)
                ribbon.target.runFlatCircleDemo()
        } else if (text === "平底刀铣方") {
            if (ribbon.target && ribbon.target.runSquareRingDemo)
                ribbon.target.runSquareRingDemo()
        } else if (text === "平底刀铣三角") {
            if (ribbon.target && ribbon.target.runTriangleRingDemo)
                ribbon.target.runTriangleRingDemo()
        } else if (text === "平底刀铣S线") {
            if (ribbon.target && ribbon.target.runSLineDemo)
                ribbon.target.runSLineDemo()
        } else if (text === "球头竖直下刀") {
            if (ribbon.target && ribbon.target.runBallHoleDemo)
                ribbon.target.runBallHoleDemo()
        } else if (text === "NC 文件仿真…") {
            if (ribbon.target && ribbon.target.openNcSimulationDialog)
                ribbon.target.openNcSimulationDialog()
        } else if (text === "机床仿真…") {
            if (ribbon.target && ribbon.target.openMachineSimulationDialog)
                ribbon.target.openMachineSimulationDialog()
        } else if (text === "暂停") {
            if (ribbon.target && ribbon.target.pauseSimulation)
                ribbon.target.pauseSimulation()
        } else if (text === "重置") {
            if (ribbon.target && ribbon.target.resetSimulation)
                ribbon.target.resetSimulation()
        } else if (text === "导出毛坯 STL…") {
            if (ribbon.target && ribbon.target.exportStockStl)
                ribbon.target.exportStockStl()
        } else if (text.indexOf("精度 · ") === 0) {
            var v = parseFloat(text.substring(text.indexOf("·") + 1))
            if (!isNaN(v) && ribbon.target && ribbon.target.setSimulationResolution)
                ribbon.target.setSimulationResolution(v)
        } else if (text.indexOf("模型 · ") === 0) {
            var isTri = text.indexOf("Tri-Dexel") >= 0
            if (ribbon.target && ribbon.target.setSimulationThreeAxisModel)
                ribbon.target.setSimulationThreeAxisModel(isTri ? 1 : 0)

        } else if (ribbon.isModulePlaceholder(text)) {
            NotificationManager.push("warning", Lang.t("模块尚未实现"),
                                     ribbon.roadmapMessage(text))
        } else {
            var camType = ribbon.camOperationType(text)
            if (camType >= 0) {
                if (target) target.createCamOperation(camType)
            } else if (ribbon.isPendingCamAction(text)) {
                NotificationManager.push("warning", Lang.t("工序尚未实现"),
                                         ribbon.roadmapMessage(text))
            } else {
                console.log("操作：" + text + "（待接入）")
            }
        }
    }

    // 「显示」开关当前是否打开（供收起态下拉菜单回显勾选态）
    function isDisplayToggleOn(key) {
        var vp = ribbon.viewport
        if (!vp)
            return false
        if (key === "grid")
            return !!vp.gridVisible
        if (key === "origin")
            return !!vp.originVisible
        if (key === "finalOnly")
            return ribbon.target ? !!ribbon.target.simulationFinalOnly : false
        if (key === "sweptVolume")
            return ribbon.target ? !!ribbon.target.simulationSweptVolume : false
        if (key === "toolVisible")
            return ribbon.target ? !!ribbon.target.simulationToolVisible : true
        if (key === "smoothWorkpiece")
            return ribbon.target ? !!ribbon.target.simulationSmoothShading : false
        return false
    }

    // 切换「显示」开关（收起态下拉菜单与展开态按钮共用）
    function toggleDisplay(key) {
        var vp = ribbon.viewport
        if (!vp)
            return
        if (key === "grid" && vp.setGridVisible)
            vp.setGridVisible(!vp.gridVisible)
        else if (key === "origin" && vp.setOriginVisible)
            vp.setOriginVisible(!vp.originVisible)
        else if (key === "finalOnly" && ribbon.target && ribbon.target.setSimulationFinalOnly)
            ribbon.target.setSimulationFinalOnly(!ribbon.target.simulationFinalOnly)
        else if (key === "sweptVolume" && ribbon.target
                 && ribbon.target.setSimulationSweptVolume)
            ribbon.target.setSimulationSweptVolume(!ribbon.target.simulationSweptVolume)
        else if (key === "toolVisible" && ribbon.target
                 && ribbon.target.setSimulationToolVisible)
            ribbon.target.setSimulationToolVisible(!ribbon.target.simulationToolVisible)
        else if (key === "smoothWorkpiece" && ribbon.target
                 && ribbon.target.setSimulationSmoothShading)
            ribbon.target.setSimulationSmoothShading(!ribbon.target.simulationSmoothShading)
    }

    // 把某个标签页的 groups 展平为收起态下拉菜单条目：
    // { type:"header", text } 分组标题；{ type:"action", text } 常规动作；
    // { type:"mode", target, text, mode } 显示/拾取模式项
    function buildMenuModel(tab) {
        var list = []
        var isMachineMode = ribbon.target ? !!ribbon.target.machineMode : false
        for (var g = 0; g < tab.groups.length; g++) {
            var group = tab.groups[g]
            if (group.widget === "simPlaybackSpeed" || group.widget === "simMode"
                    || group.widget === "simMachine") continue
            if (group.showWhen === "machine" && !isMachineMode) continue
            if (group.showWhen === "normal" && isMachineMode) continue
            list.push({ type: "header", text: group.name })
            if (group.widget === "displayMode") {
                for (var i = 0; i < ribbon.shapeModes.length; i++)
                    list.push({ type: "mode", target: "displayMode", text: "形状 · " + ribbon.shapeModes[i].text, mode: ribbon.shapeModes[i].mode })
                for (var j = 0; j < ribbon.meshModes.length; j++)
                    list.push({ type: "mode", target: "displayMode", text: "网格 · " + ribbon.meshModes[j].text, mode: ribbon.meshModes[j].mode })
            } else if (group.widget === "pickMode") {
                for (var j = 0; j < ribbon.pickModes.length; j++)
                    list.push({ type: "mode", target: "pickMode", text: ribbon.pickModes[j].text, mode: ribbon.pickModes[j].mode })
            } else if (group.widget === "display") {
                list.push({ type: "toggle", key: "grid", text: "网格" })
                list.push({ type: "toggle", key: "origin", text: "坐标系" })
            } else if (group.widget === "simModel") {
                list.push({ type: "action", text: "模型 · 2.5D Z-MAP" })
                list.push({ type: "action", text: "模型 · Tri-Dexel" })
            } else if (group.widget === "simResolution") {
                var presets = [0.1, 0.2, 0.5, 1.0, 2.0]
                for (var r = 0; r < presets.length; r++)
                    list.push({ type: "action", text: "精度 · " + presets[r].toFixed(1) + " mm" })
            } else if (group.widget === "simModelPrecision") {
                list.push({ type: "action", text: "模型 · 2.5D Z-MAP" })
                list.push({ type: "action", text: "模型 · Tri-Dexel" })
                var simPresets = [0.1, 0.2, 0.5, 1.0, 2.0]
                for (var sr = 0; sr < simPresets.length; sr++)
                    list.push({ type: "action", text: "精度 · " + simPresets[sr].toFixed(1) + " mm" })
            } else if (group.widget === "simDisplay") {
                list.push({ type: "toggle", key: "finalOnly", text: "只显示最终结果" })
                list.push({ type: "toggle", key: "smoothWorkpiece", text: "毛坯光滑着色" })
                list.push({ type: "toggle", key: "sweptVolume", text: "显示扫掠体" })
                list.push({ type: "toggle", key: "toolVisible", text: "显示刀具" })
            } else if (group.widget === "simResultMode") {
                list.push({ type: "toggle", key: "finalOnly", text: "只显示最终结果" })
            } else if (group.widget === "simSweptVolume") {
                list.push({ type: "toggle", key: "sweptVolume", text: "显示扫掠体" })
            } else if (group.widget === "simTool") {
                list.push({ type: "toggle", key: "toolVisible", text: "显示刀具" })
            } else if (group.widget === "simSmoothShading") {
                list.push({ type: "toggle", key: "smoothWorkpiece", text: "毛坯光滑着色" })
            } else if (group.actions) {
                for (var a = 0; a < group.actions.length; a++)
                    list.push({ type: "action", text: group.actions[a] })
            }
        }
        return list
    }

    // 测量菜单文字宽度（用于让收起态菜单按最宽条目自适应宽度）
    TextMetrics {
        id: menuMetrics
        font.pixelSize: 12
        font.family: Theme.fontFamily
    }

    // 在标签栏下方弹出收起态菜单：宽度按最宽条目自适应，高度按条目累加（超长时限高内部滚动）
    function showCollapsedMenu(tab, x, y) {
        var entries = ribbon.buildMenuModel(tab)
        collapsedMenu.entries = entries

        // 宽度 = 最宽条目（左留白 8 + [图标 16 + 间距 6] + 文字 + 右留白 10）
        var w = 0
        for (var i = 0; i < entries.length; i++) {
            menuMetrics.text = ribbon.displayMenuText(entries[i].text)
            var extra = entries[i].type === "header" ? 0 : (16 + 6)
            var itemW = 8 + extra + menuMetrics.advanceWidth + 10
            if (itemW > w) w = itemW
        }
        collapsedMenu.width = Math.max(120, w) + collapsedMenu.padding * 2

        // 高度 = 各条目累加（标题 16 / 工具项 22）；若超过标签栏下方可用空间则限高（内部滚动）
        var h = 0
        for (var j = 0; j < entries.length; j++)
            h += entries[j].type === "header" ? 16 : 22
        var avail = (ribbon.target && ribbon.target.height) ? ribbon.target.height - y - 12 : 400
        collapsedMenu.height = Math.min(h + collapsedMenu.padding * 2, avail)

        collapsedMenu.x = x
        collapsedMenu.y = y
        collapsedMenu.open()
    }

    Column {
        anchors.fill: parent
        spacing: 0

        // —— 第一行：标题栏（应用名 + 快速操作 + 拖动区 + 窗口控制按钮）——
        Item {
            id: titleRow
            width: parent.width
            height: 40

            // 第一行背景：Word 蓝（后续子项——拖动区、文字、按钮——绘制在其上）
            Rectangle {
                anchors.fill: parent
                color: Theme.titleBar
            }

            // 拖动窗口 / 双击最大化。
            // - 非最大化：原生标题栏拖动（含 Aero 吸附）。
            // - 最大化：向下拖 → 恢复窗口并跟随鼠标移动。
            // （位于按钮之后，只接管空白处）
            MouseArea {
                id: topDrag
                anchors.fill: parent
                acceptedButtons: Qt.LeftButton

                property bool dragging: false
                property bool restoring: false
                property real pressX: 0
                property real pressY: 0
                property real grabRatioX: 0.5
                property int grabLocalY: 20

                onPressed: (mouse) => {
                    dragging = false
                    restoring = false
                    pressX = mouse.x
                    pressY = mouse.y
                    if (WindowController.isMaximized(ribbon.target)) {
                        grabRatioX = ribbon.target.width > 0 ? mouse.x / ribbon.target.width : 0.5
                        grabLocalY = Math.round(mouse.y)
                    }
                }

                onPositionChanged: (mouse) => {
                    if (!ribbon.target) return
                    if (restoring) {
                        WindowController.followCursor(ribbon.target, grabRatioX, grabLocalY)
                        return
                    }
                    if (dragging) return

                    if (WindowController.isMaximized(ribbon.target)) {
                        // 最大化：向下拖 → 恢复并跟随鼠标
                        if (mouse.y - pressY > 12) {
                            dragging = true
                            restoring = true
                            WindowController.restoreUnderCursor(ribbon.target, grabRatioX, grabLocalY)
                        }
                    } else if (Math.abs(mouse.x - pressX) + Math.abs(mouse.y - pressY) > 6) {
                        // 非最大化：原生标题栏拖动
                        dragging = true
                        WindowController.startSystemMove(ribbon.target)
                    }
                }

                onReleased: { dragging = false; restoring = false }
                onCanceled: { dragging = false; restoring = false }

                onDoubleClicked: if (ribbon.target) WindowController.toggleMaximize(ribbon.target)
            }

            Text {
                id: logo
                text: "CAMX"
                color: Theme.titleBarText
                font.pixelSize: 13
                font.bold: true
                font.family: Theme.fontFamily
                anchors.left: parent.left
                anchors.leftMargin: 12
                anchors.verticalCenter: parent.verticalCenter
            }

            // —— 快速访问工具栏（QAT）：保存 / 撤销 / 重做 ——
            Row {
                id: quickActions
                anchors.left: logo.right
                anchors.leftMargin: 8
                anchors.verticalCenter: parent.verticalCenter
                spacing: 2

                ToolIconButton { icon: "save"; tooltip: Lang.t("保存"); titleBarStyle: true; onClicked: WindowManager.saveProject(ribbon.target) }
                ToolIconButton { icon: "undo"; tooltip: Lang.t("撤销"); titleBarStyle: true; onClicked: console.log("撤销（待接入撤销/重做）") }
                ToolIconButton { icon: "redo"; tooltip: Lang.t("重做"); titleBarStyle: true; onClicked: console.log("重做（待接入撤销/重做）") }
            }

            // —— 项目名：居中显示（第一行中间）——
            Text {
                id: projectNameText
                text: Lang.td(ribbon.projectName)
                color: Theme.titleBarText
                font.pixelSize: 13
                font.family: Theme.fontFamily
                anchors.horizontalCenter: parent.horizontalCenter
                anchors.verticalCenter: parent.verticalCenter
            }

            // —— Agent 模式拨钮：位于搜索框左侧，切换「左 3D / 右 Agent 聊天」布局 ——
            Row {
                id: agentToggle
                anchors.right: searchField.left
                anchors.rightMargin: 14
                anchors.verticalCenter: parent.verticalCenter
                spacing: 6

                Text {
                    text: "Agent"
                    color: Theme.titleBarText
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    anchors.verticalCenter: parent.verticalCenter
                }

                Item {
                    id: agentSwitch
                    width: 38
                    height: 20
                    anchors.verticalCenter: parent.verticalCenter

                    readonly property bool checked: ribbon.agentMode

                    Rectangle {
                        anchors.fill: parent
                        radius: height / 2
                        color: agentSwitch.checked ? Theme.accent : Qt.rgba(255, 255, 255, 0.32)
                        Behavior on color { ColorAnimation { duration: 160 } }
                    }

                    Rectangle {
                        width: 16
                        height: 16
                        radius: 8
                        x: agentSwitch.checked ? parent.width - width - 2 : 2
                        y: 2
                        color: "#ffffff"
                        Behavior on x { NumberAnimation { duration: 180; easing.type: Easing.OutCubic } }
                    }

                    MouseArea {
                        anchors.fill: parent
                        cursorShape: Qt.PointingHandCursor
                        onClicked: if (ribbon.target) ribbon.target.agentMode = !ribbon.target.agentMode
                    }
                }
            }

            // —— 搜索框：位于窗口控制按钮左侧 ——
            TextField {
                id: searchField
                width: 200
                height: 28
                anchors.right: windowButtons.left
                anchors.rightMargin: 8
                anchors.verticalCenter: parent.verticalCenter
                placeholderText: Lang.t("搜索命令、工具…")
                placeholderTextColor: Theme.textMuted
                color: Theme.text
                font.pixelSize: 12
                font.family: Theme.fontFamily
                verticalAlignment: TextInput.AlignVCenter
                leftPadding: 30
                rightPadding: 10
                selectByMouse: true

                background: Rectangle {
                    radius: 4
                    color: "#ffffff"
                    border.color: searchField.activeFocus ? Theme.accent : Theme.borderLight
                    border.width: 1
                }

                ToolIcon {
                    anchors.left: parent.left
                    anchors.leftMargin: 9
                    anchors.verticalCenter: parent.verticalCenter
                    name: "search"
                    size: 14
                    color: Theme.textMuted
                }
            }

            // 窗口控制按钮
            Row {
                id: windowButtons
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom

                WindowButton {
                    type: "min"
                    titleBarStyle: true
                    onClicked: WindowController.minimize(ribbon.target)
                }
                WindowButton {
                    type: WindowController.isMaximized(ribbon.target) ? "restore" : "max"
                    titleBarStyle: true
                    onClicked: WindowController.toggleMaximize(ribbon.target)
                }
                WindowButton {
                    type: "close"
                    titleBarStyle: true
                    onClicked: WindowController.close(ribbon.target)
                }
            }
        }

        // —— 第二行：标签栏（菜单，独立于快速操作行）——
        Item {
            id: tabRow
            width: parent.width
            height: 28

            Row {
                id: tabs
                property int currentIndex: 0
                anchors.left: parent.left
                anchors.leftMargin: 12
                anchors.verticalCenter: parent.verticalCenter
                spacing: 2

                Repeater {
                    model: ribbon.tabs
                    Rectangle {
                        id: tabRect
                        width: tabText.implicitWidth + 28
                        height: 28
                        radius: 4
                        color: tabMouse.containsMouse ? Theme.bgElevated : "transparent"
                        Behavior on color { ColorAnimation { duration: 120 } }

                        Text {
                            id: tabText
                            text: Lang.t(modelData.title)
                            color: index === tabs.currentIndex ? Theme.textBright : (tabMouse.containsMouse ? Theme.textBright : Theme.textDim)
                            font.pixelSize: 14
                            font.bold: index === tabs.currentIndex
                            font.family: Theme.fontFamily
                            anchors.centerIn: parent
                        }

                        Rectangle {
                            anchors.bottom: parent.bottom
                            anchors.horizontalCenter: parent.horizontalCenter
                            width: index === tabs.currentIndex ? parent.width : (tabMouse.containsMouse ? parent.width * 0.5 : 0)
                            height: 2
                            color: index === tabs.currentIndex ? Theme.accent : (tabMouse.containsMouse ? Theme.textMuted : "transparent")
                            Behavior on width { NumberAnimation { duration: 120 } }
                            Behavior on color { ColorAnimation { duration: 120 } }
                        }

                        MouseArea {
                            id: tabMouse
                            anchors.fill: parent
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: {
                                // 收起时点击标签 → 弹出传统下拉菜单（位于标签栏正下方）；
                                // 展开时 → 切换 ribbon 页。两种情况都更新当前标签，
                                // 使标签栏底部的高亮下划线跟随点击移动。
                                tabs.currentIndex = index
                                ribbon.tabActivated(modelData.title)
                                if (ribbon.collapsed) {
                                    var p = tabRect.mapToItem(ribbon, 0, tabRect.height)
                                    ribbon.showCollapsedMenu(modelData, p.x, p.y + 8)
                                }
                            }
                        }
                    }
                }
            }

            // —— 收起/展开 ribbon 按钮（标签栏最右）——
            Rectangle {
                id: collapseBtn
                width: 30
                height: 28
                radius: 4
                anchors.right: parent.right
                anchors.rightMargin: 8
                anchors.verticalCenter: parent.verticalCenter
                color: collapseMouse.containsMouse ? Theme.bgElevated : "transparent"
                Behavior on color { ColorAnimation { duration: 120 } }

                Text {
                    anchors.centerIn: parent
                    text: ribbon.collapsed ? "▾" : "▴"
                    color: collapseMouse.containsMouse ? Theme.textBright : Theme.textDim
                    font.pixelSize: 11
                    font.family: Theme.fontFamily
                }

                ToolTip.visible: collapseMouse.containsMouse
                ToolTip.text: Lang.t(ribbon.collapsed ? "展开功能区" : "收起功能区")
                ToolTip.delay: 400

                MouseArea {
                    id: collapseMouse
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    onClicked: ribbon.collapsed = !ribbon.collapsed
                }
            }
        }

        // —— 第三行：工具组内容区（整条圆角栏，内部工具组保持扁平）——
        // 高度由 ribbon 总高派生（40 标题栏 + 28 标签栏 = 68），与 ribbon.height 的动画保持同步，
        // 收起时自然缩到 0，展开时恢复到 120，无需单独的 Behavior。
        Item {
            id: content
            width: parent.width
            height: Math.max(0, ribbon.height - 68)
            clip: true

            Rectangle {
                id: contentBar
                anchors.fill: parent
                anchors.leftMargin: 8
                anchors.rightMargin: 8
                anchors.topMargin: 6
                anchors.bottomMargin: 6
                radius: 6
                color: "#ffffff"
                border.color: Qt.rgba(0, 0, 0, 0.14)
                border.width: 1

                Repeater {
                    model: ribbon.tabs
                    RibbonPage {
                        current: index === tabs.currentIndex
                        groups: modelData.groups
                        viewport: ribbon.viewport
                        host: ribbon
                    }
                }
            }
        }
    }

    // —— 收起态下拉菜单（传统菜单栏）：单个共享 Popup，位置/尺寸/内容在点击标签时动态设置 ——
    Popup {
        id: collapsedMenu
        property var entries: []
        padding: 2
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside

        background: Rectangle {
            radius: 6
            color: "#ffffff"
            border.color: "#d0d0d0"
            border.width: 1
        }

        contentItem: ListView {
            id: menuList
            clip: true
            model: collapsedMenu.entries
            boundsBehavior: Flickable.StopAtBounds
            delegate: collapsedMenuDelegate
            ScrollBar.vertical: ScrollBar { }
        }
    }

    // 收起态菜单条目：紧凑的一行（图标 + 文字），悬停高亮
    Component {
        id: collapsedMenuDelegate
        Item {
            id: rowItem
            width: collapsedMenu.width - collapsedMenu.padding * 2
            height: modelData.type === "header" ? 16 : 22

            readonly property bool isToggle: modelData.type === "toggle"
            readonly property bool toggleChecked: isToggle && ribbon.isDisplayToggleOn(modelData.key)

            Rectangle {
                anchors.fill: parent
                radius: 3
                color: (modelData.type !== "header" && rowMouse.containsMouse) ? "#fdf3e3" : "transparent"
            }

            Row {
                anchors.left: parent.left
                anchors.leftMargin: 8
                anchors.verticalCenter: parent.verticalCenter
                spacing: 6

                ToolIcon {
                    width: modelData.type === "header" ? 0 : 16
                    height: 16
                    anchors.verticalCenter: parent.verticalCenter
                    name: modelData.type === "action" ? ribbon.iconForAction(modelData.text) : ""
                    color: rowMouse.containsMouse ? "#d97706" : "#6a6a6a"
                }

                Text {
                    visible: rowItem.isToggle
                    width: rowItem.isToggle ? 14 : 0
                    text: rowItem.toggleChecked ? "✓" : ""
                    color: "#d97706"
                    font.pixelSize: 12
                    font.family: Theme.fontFamily
                    verticalAlignment: Text.AlignVCenter
                }

                Text {
                    text: ribbon.displayMenuText(modelData.text)
                    color: modelData.type === "header" ? "#888888"
                         : (rowItem.toggleChecked ? "#d97706"
                         : (rowMouse.containsMouse ? "#d97706" : "#2a2a2a"))
                    font.pixelSize: modelData.type === "header" ? 10 : 12
                    font.bold: modelData.type === "header"
                    font.family: Theme.fontFamily
                    verticalAlignment: Text.AlignVCenter
                }
            }

            MouseArea {
                id: rowMouse
                anchors.fill: parent
                hoverEnabled: true
                acceptedButtons: Qt.LeftButton
                cursorShape: Qt.PointingHandCursor
                enabled: modelData.type !== "header"
                onClicked: {
                    if (modelData.type === "action") {
                        ribbon.triggerAction(modelData.text)
                    } else if (modelData.type === "mode") {
                        var vp = ribbon.viewport
                        if (modelData.target === "displayMode" && vp && vp.setDisplayMode)
                            vp.setDisplayMode(modelData.mode)
                        else if (modelData.target === "pickMode" && vp && vp.setPickMode)
                            vp.setPickMode(modelData.mode)
                    } else if (modelData.type === "toggle") {
                        ribbon.toggleDisplay(modelData.key)
                    }
                    collapsedMenu.close()
                }
            }
        }
    }

    // —— 语言选择菜单（配置 → 语言）：简体中文 / 繁體中文 / English ——
    Popup {
        id: languagePopup
        width: 184
        padding: 2
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside

        background: Rectangle {
            radius: 6
            color: "#ffffff"
            border.color: "#d0d0d0"
            border.width: 1
        }

        contentItem: Column {
            spacing: 1
            Repeater {
                model: Lang.languages
                Item {
                    id: langRow
                    width: 180
                    height: 26
                    readonly property bool current: Lang.language === modelData.code

                    Rectangle {
                        anchors.fill: parent
                        radius: 3
                        color: langMouse.containsMouse ? "#fdf3e3" : "transparent"
                    }

                    Row {
                        anchors.left: parent.left
                        anchors.leftMargin: 6
                        anchors.verticalCenter: parent.verticalCenter
                        spacing: 4
                        Text {
                            width: 14
                            text: langRow.current ? "✓" : ""
                            color: "#d97706"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                        Text {
                            text: modelData.name
                            color: (langRow.current || langMouse.containsMouse) ? "#d97706" : "#2a2a2a"
                            font.pixelSize: 12
                            font.family: Theme.fontFamily
                            verticalAlignment: Text.AlignVCenter
                        }
                    }

                    MouseArea {
                        id: langMouse
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: {
                            Lang.setLanguage(modelData.code)
                            languagePopup.close()
                        }
                    }
                }
            }
        }
    }
}
