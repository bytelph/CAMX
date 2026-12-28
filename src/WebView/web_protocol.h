#pragma once

// WebView 协议常量与二进制打包（小端）。
// 二进制帧：u32 jsonLen | JSON(UTF-8) | blobs...
// JSON 头中的 blobs 数组项为 {"off":<相对 blob 区起点>,"len":<字节数>}，
// 网格描述里的 "v"/"i"/"m" 等字段是 blobs 数组下标。

#include "Sim/Common/mat4.h"
#include "Sim/Common/sim_types.h"

#include <QByteArray>
#include <QJsonObject>
#include <QList>
#include <QtGlobal>

#include <array>
#include <cstdint>
#include <vector>

namespace camx::web {

constexpr quint16 kDefaultPort = 17650;
constexpr int kPortAttempts = 11;
constexpr int kProtocolVersion = 1;

// Float32 小端：每个 Vec3 三个 float。
QByteArray packVec3(const std::vector<camx::sim::Vec3>& v);
// Uint32 小端：每个三角形三个索引。
QByteArray packTriangles(const std::vector<std::array<std::uint32_t, 3>>& tris);
// Float32 小端、列主序 16 个元素。
QByteArray packMat4(const camx::sim::Mat4& m);
QByteArray packMat4s(const std::vector<camx::sim::Mat4>& ms);

// 组装二进制帧：自动把 header["blobs"] 设为 [{"off":..,"len":..}]（off 顺序紧排，无额外对齐）。
QByteArray makeBinaryFrame(QJsonObject header, const QList<QByteArray>& blobs);
// compact JSON UTF-8 文本帧。
QByteArray makeTextFrame(const QJsonObject& msg);

} // namespace camx::web
