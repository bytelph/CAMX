#pragma once

// 公共数据结构版本（方案 §1 原则 5：公共数据结构先冻结）。
// 任何破坏兼容性的字段调整都必须递增 kCamDataVersion，并在项目反序列化时做迁移。

#include <cstdint>
#include <string>

namespace camx::cam {

inline constexpr std::uint32_t kCamDataVersion = 1;
inline constexpr const char* kCamProductName = "CAMX CAM";
inline constexpr const char* kCamDataVersionKey = "camDataVersion";

} // namespace camx::cam
