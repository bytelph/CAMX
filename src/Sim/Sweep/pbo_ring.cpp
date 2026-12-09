#include "Sim/Sweep/pbo_ring.h"

#include <cstring>

namespace camx::sim {

namespace {
constexpr std::uint64_t kRingWrapTimeout = 5000000000ull; // 环形回绕等待上限 5s
}

PboRingBuffer::PboRingBuffer(std::size_t slotCount) : slots_(slotCount > 0 ? slotCount : 3) {}

int PboRingBuffer::beginReadback(GlProc& g, int width, int height, GLenum format, GLenum type) {
    if (width <= 0 || height <= 0) return -1;
    const std::size_t idx = next_;
    next_ = (next_ + 1) % slots_.size();
    Slot& s = slots_[idx];

    // 槽位仍被上次回读占用:等待其完成(环形回绕)。
    if (s.inFlight && s.fence != nullptr) {
        g.clientWaitSync(s.fence, GL_SYNC_FLUSH_COMMANDS_BIT, kRingWrapTimeout);
        g.deleteSync(s.fence);
        s.fence = nullptr;
        s.inFlight = false;
    }

    const std::size_t need = static_cast<std::size_t>(width) * height * 8; // RG32F = 8 B/像素
    if (s.pbo == 0) {
        g.genBuffers(1, &s.pbo);
    }
    g.bindBuffer(GL_PIXEL_PACK_BUFFER, s.pbo);
    if (need > s.bytes) {
        // 扩容(orphan):glBufferData 分配新存储,复用同一 GLuint。
        g.bufferData(GL_PIXEL_PACK_BUFFER, static_cast<GLsizeiptr>(need), nullptr, GL_STREAM_READ);
        s.bytes = need;
    }
    glReadPixels(0, 0, width, height, format, type, nullptr); // 异步写入 PBO
    g.bindBuffer(GL_PIXEL_PACK_BUFFER, 0);

    s.fence = g.fenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    s.inFlight = true;
    return static_cast<int>(idx);
}

bool PboRingBuffer::completeReadback(GlProc& g, int slot, void* dst, std::size_t bytes,
                                     std::uint64_t timeoutNanos) {
    if (slot < 0 || static_cast<std::size_t>(slot) >= slots_.size()) return false;
    Slot& s = slots_[static_cast<std::size_t>(slot)];
    if (!s.inFlight) return true; // 无回读(可能已读)

    if (s.fence != nullptr) {
        const GLenum r = g.clientWaitSync(s.fence, 0, timeoutNanos);
        if (r == GL_TIMEOUT_EXPIRED || r == GL_WAIT_FAILED) return false;
        g.deleteSync(s.fence);
        s.fence = nullptr;
        s.inFlight = false;
    }
    if (bytes == 0) return true;
    if (bytes > s.bytes) return false;

    g.bindBuffer(GL_PIXEL_PACK_BUFFER, s.pbo);
    void* p = g.mapBufferRange(GL_PIXEL_PACK_BUFFER, 0, static_cast<GLsizeiptr>(bytes),
                               GL_MAP_READ_BIT);
    if (p == nullptr) {
        g.bindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        return false;
    }
    std::memcpy(dst, p, bytes);
    g.unmapBuffer(GL_PIXEL_PACK_BUFFER);
    g.bindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    return true;
}

bool PboRingBuffer::ready(GlProc& g, int slot) {
    if (slot < 0 || static_cast<std::size_t>(slot) >= slots_.size()) return true;
    Slot& s = slots_[static_cast<std::size_t>(slot)];
    if (!s.inFlight) return true;
    if (s.fence == nullptr) return true;
    const GLenum r = g.clientWaitSync(s.fence, 0, 0);
    return r == GL_ALREADY_SIGNALED || r == GL_CONDITION_SATISFIED;
}

void PboRingBuffer::clear(GlProc& g) {
    for (Slot& s : slots_) {
        if (s.fence != nullptr) {
            g.deleteSync(s.fence);
            s.fence = nullptr;
        }
        if (s.pbo != 0) {
            g.deleteBuffers(1, &s.pbo);
            s.pbo = 0;
        }
        s.bytes = 0;
        s.inFlight = false;
    }
}

} // namespace camx::sim
