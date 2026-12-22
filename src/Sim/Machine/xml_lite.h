#pragma once

// 极简 XML DOM 解析(Qt-free / 无第三方依赖)。
// 仅支持机床 .qmch 所需的子集:标签、属性(单/双引号)、自闭合、文本、
// <!-- --> 注释、<?xml ...?> 等处理指令、基本实体(&amp; &lt; &gt; &quot; &apos;)。
// 标签不匹配 / 未闭合时返回 ok=false 且 error 非空。

#include <string>
#include <utility>
#include <vector>

namespace camx::sim::xml {

struct Node {
    std::string name;
    std::vector<std::pair<std::string, std::string>> attributes;
    std::vector<Node> children;
    std::string text;
};

struct ParseResult {
    bool ok = false;
    std::string error;
    Node root;
};

ParseResult parseXml(const std::string& text);

// 返回属性值指针;不存在返回 nullptr。
const std::string* attribute(const Node& node, const std::string& name);

} // namespace camx::sim::xml
