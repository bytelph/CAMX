#pragma once

// PBO 环形缓冲 + fence 异步回读(技术方案 §6.8,Phase 6)。
// GPU 完成深度写入后,把结果异步拷贝进 PBO 并用 glFenceSync 标记完成;CPU 后续
// glClientWaitSync + glMapBufferRange 读取,不阻塞 glReadPixels。环形至少区分
// 「GPU 写入中 / 等待完成 / CPU 读取中」三种状态。

#include "Sim/Sweep/gl_wgl.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace camx::sim {

class PboRingBuffer {
public:
    explicit PboRingBuffer(std::size_t slotCount = 3);

    PboRingBuffer(const PboRingBuffer&) = delete;
    PboRingBuffer& operator=(const PboRingBuffer&) = delete;

    // 开始一次异步回读:取下一个槽位(若仍被上次回读占用则等待其完成),按需分配/扩容 PBO,
    // glReadPixels 写入 PBO 并插 fence。返回槽位索引,失败返回 -1。
    // 调用前须已绑定 GL_READ_FRAMEBUFFER 到目标 FBO。
    int beginReadback(GlProc& g, int width, int height, GLenum format, GLenum type);

    // 等待槽位 fence(最多 timeoutNanos;0 = 立即返回)。若已就绪则 map + memcpy 到 dst。
    // 返回是否成功取到数据。
    bool completeReadback(GlProc& g, int slot, void* dst, std::size_t bytes,
                          std::uint64_t timeoutNanos);

    // 槽位回读是否已就绪(非阻塞)。
    bool ready(GlProc& g, int slot);

    // 销毁全部 PBO 与 fence(析构 / 上下文销毁前调用)。
    void clear(GlProc& g);

private:
    struct Slot {
        GLuint pbo = 0;
        std::size_t bytes = 0;
        GLsync fence = nullptr;
        bool inFlight = false;
    };

    std::vector<Slot> slots_;
    std::size_t next_ = 0;
};

} // namespace camx::sim
