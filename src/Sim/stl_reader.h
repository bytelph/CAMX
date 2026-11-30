#pragma once

// 最小 STL 读取器(ASCII + 二进制),无外部依赖。
// 用于把 STL 毛坯转为 TriMesh,供 OctreeStock 初始化。

#include "Sim/sim_types.h"

#include <cstdint>
#include <string>

namespace camx::sim {

// 从文件路径读取 STL(自动识别 ASCII/二进制)。失败返回 false 并写 err(可选)。
bool readStl(const std::string& path, TriMesh* out, std::string* err = nullptr);

// 从内存读取二进制 STL(假设小端主机)。
bool readStlBinary(const uint8_t* data, size_t size, TriMesh* out);

// 从字符串读取 ASCII STL。
bool readStlAscii(const std::string& text, TriMesh* out);

} // namespace camx::sim
