#pragma once

// 扫掠 FBO 池(技术方案 §6.7,Phase 6):延迟创建、按尺寸复用、固定档位取整、LRU 预算回收、
// 创建/复用/显存统计。Qt-free / 无第三方依赖,直接操作 WGL GL 3.3 函数指针。

#include "Sim/Sweep/gl_wgl.h"

#include <cstddef>
#include <cstdint>
#include <map>

namespace camx::sim {

// FBO 配置键(§6.7)。首版:单层颜色 RG32F + 24 位深度渲染缓冲。
struct FboKey {
    int width = 0;
    int height = 0;
    GLenum colorFormat = GL_RG32F;
    int layerCount = 1; // 首版不用数组纹理,恒为 1
    int depthMode = 1;  // 0 = 无深度,1 = DEPTH_COMPONENT24

    bool operator<(const FboKey& o) const {
        if (width != o.width) return width < o.width;
        if (height != o.height) return height < o.height;
        if (colorFormat != o.colorFormat) return colorFormat < o.colorFormat;
        if (layerCount != o.layerCount) return layerCount < o.layerCount;
        return depthMode < o.depthMode;
    }
};

// 一组 FBO 资源句柄。complete==false 表示 FBO 完整性检查失败(调用方不得读取)。
struct FboHandle {
    GLuint fbo = 0;
    GLuint colorTex = 0;
    GLuint depthRb = 0;
    bool complete = true;
};

struct FboPoolStats {
    std::size_t createCount = 0;  // 实际创建 FBO 的次数
    std::size_t acquireCount = 0; // acquire 调用次数
    std::size_t trimCount = 0;    // LRU 回收的次数
    std::size_t currentCount = 0; // 池中现存 FBO 数
    std::size_t currentBytes = 0; // 池中现存 FBO 显存估算字节数

    // 复用率 = 1 - create/acquire(全部 acquire 都命中缓存时为 1)。
    double reuseRate() const {
        return acquireCount == 0 ? 0.0
                                 : 1.0 - static_cast<double>(createCount) /
                                             static_cast<double>(acquireCount);
    }
};

// 尺寸档位:向上取整到 64 的倍数(最小 64),减少尺寸碎片(§6.7 要求 3)。
inline int roundUpToTier(int n) {
    if (n <= 0) return 64;
    const int t = (n + 63) / 64 * 64;
    return t < 64 ? 64 : t;
}

// FBO 显存估算字节数:颜色 RG32F = 8 B/像素,深度 24 位按 4 B/像素计(对齐)。
inline std::size_t fboKeyBytes(const FboKey& key) {
    const std::size_t px = static_cast<std::size_t>(key.width) * key.height;
    std::size_t bytes = px * 8 * static_cast<std::size_t>(key.layerCount);
    if (key.depthMode != 0) bytes += px * 4;
    return bytes;
}

// 扫掠 FBO 池(§6.7)。
class SweepFboPool {
public:
    explicit SweepFboPool(std::size_t maxBytes = 256u << 20);

    // 获取(key 已按档位取整)。命中缓存直接复用;否则延迟创建。FBO 完整性失败时返回
    // complete==false 的空句柄且不缓存(下次 acquire 重试)。
    FboHandle acquire(GlProc& g, const FboKey& key);

    // 按 LRU 回收空闲资源直到显存占用 <= maxBytes(§6.7 要求 5)。
    void trimToBudget(GlProc& g);

    // 销毁全部资源(析构 / 上下文销毁前调用)。
    void clear(GlProc& g);

    const FboPoolStats& stats() const { return stats_; }

private:
    struct Entry {
        FboHandle handle;
        std::uint64_t lastUse = 0; // 单调时钟,LRU 依据
    };

    FboHandle create(GlProc& g, const FboKey& key);
    void destroyOne(GlProc& g, const FboKey& key, const Entry& e);

    std::map<FboKey, Entry> pool_;
    std::size_t maxBytes_;
    std::uint64_t clock_ = 0;
    FboPoolStats stats_;
};

} // namespace camx::sim
