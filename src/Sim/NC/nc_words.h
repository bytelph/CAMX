#pragma once

// NC(G-code)行分词公共逻辑:提取一行中的字母地址词。
// 支持括号注释(可嵌套)、分号(% 或 ;)后为行注释、正负号与小数点。
// Qt-free / OCCT-free。

#include <cctype>
#include <string>
#include <vector>

namespace camx::sim::nc {

struct Word {
    char letter = 0;
    double value = 0.0;
    bool hasValue = false;
};

// 提取一行中的字母地址词;括号内为注释,分号/百分号后为行注释。
inline std::vector<Word> tokenizeLine(const std::string& line) {
    std::vector<Word> words;
    std::size_t i = 0;
    while (i < line.size()) {
        const char c = line[i];
        if (std::isspace(static_cast<unsigned char>(c))) {
            ++i;
            continue;
        }
        if (c == '(') {
            int depth = 1;
            ++i;
            while (i < line.size() && depth > 0) {
                if (line[i] == '(') ++depth;
                else if (line[i] == ')') --depth;
                ++i;
            }
            continue;
        }
        if (c == ';' || c == '%') break;
        if (std::isalpha(static_cast<unsigned char>(c))) {
            Word w;
            w.letter = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            ++i;
            const std::size_t begin = i;
            if (i < line.size() && (line[i] == '+' || line[i] == '-')) ++i;
            bool sawDigit = false;
            while (i < line.size() &&
                   (std::isdigit(static_cast<unsigned char>(line[i])) || line[i] == '.')) {
                if (std::isdigit(static_cast<unsigned char>(line[i]))) sawDigit = true;
                ++i;
            }
            if (sawDigit) {
                try {
                    w.value = std::stod(line.substr(begin, i - begin));
                    w.hasValue = true;
                } catch (...) {
                    w.hasValue = false;
                }
            }
            words.push_back(w);
            continue;
        }
        ++i;
    }
    return words;
}

} // namespace camx::sim::nc
