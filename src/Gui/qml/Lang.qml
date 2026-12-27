pragma Singleton
import QtQuick
import QtCore
import "LangData.js" as LangData

// UI 语言单例（简体中文 / 繁體中文 / English）。
// 组件里用 Lang.t("中文原文") 包住显示文本；QML 绑定会读取 Lang.language，
// 因此切换语言后所有绑定自动重算。Ribbon 的工序名等「逻辑键」保持中文原文，
// 仅在显示处翻译，避免破坏动作分发与比较逻辑。
Item {
    id: root
    visible: false

    // 当前语言："zh_CN"（默认）| "zh_TW" | "en"，经 QtCore Settings 持久化
    property alias language: settings.language

    readonly property var languages: [
        { code: "zh_CN", name: "简体中文" },
        { code: "zh_TW", name: "繁體中文" },
        { code: "en", name: "English" }
    ]

    function setLanguage(code) {
        if (code === "zh_CN" || code === "zh_TW" || code === "en")
            settings.language = code
    }

    // 静态文本翻译（不在词典中时原样返回）
    function t(text) {
        if (text === undefined || text === null)
            return ""
        var s = String(text)
        var lang = root.language
        if (lang === "zh_CN" || s === "")
            return s
        return LangData.translateDynamic(s, lang)
    }

    // 动态文本翻译（C++ 状态/进度消息、拼接后的工序名等，含模式与片段匹配）
    function td(text) {
        if (text === undefined || text === null)
            return ""
        var s = String(text)
        var lang = root.language
        if (lang === "zh_CN" || s === "")
            return s
        return LangData.translateDynamic(s, lang)
    }

    Settings {
        id: settings
        category: "ui"
        property string language: "zh_CN"
    }
}
