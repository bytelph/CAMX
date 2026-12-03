#include "Sim/Sweep/fbo_pool.h"

#include <algorithm>

namespace camx::sim {

SweepFboPool::SweepFboPool(std::size_t maxBytes) : maxBytes_(maxBytes) {}

FboHandle SweepFboPool::acquire(GlProc& g, const FboKey& key) {
    // 尺寸按固定档位向上取整(§6.7 要求 3),减少尺寸碎片。
    FboKey k = key;
    k.width = roundUpToTier(key.width);
    k.height = roundUpToTier(key.height);

    ++stats_.acquireCount;
    auto it = pool_.find(k);
    if (it != pool_.end() && it->second.handle.complete) {
        it->second.lastUse = ++clock_;
        return it->second.handle;
    }
    // 缓存里是不完整条目(极少见):先移除再重建。
    if (it != pool_.end()) {
        destroyOne(g, k, it->second);
        pool_.erase(it);
    }
    return create(g, k);
}

FboHandle SweepFboPool::create(GlProc& g, const FboKey& key) {
    ++stats_.createCount;
    FboHandle h;
    g.genFramebuffers(1, &h.fbo);
    g.bindFramebuffer(GL_FRAMEBUFFER, h.fbo);

    glGenTextures(1, &h.colorTex);
    glBindTexture(GL_TEXTURE_2D, h.colorTex);
    glTexImage2D(GL_TEXTURE_2D, 0, key.colorFormat, key.width, key.height, 0, GL_RG, GL_FLOAT,
                 nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    g.framebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, h.colorTex, 0);

    if (key.depthMode != 0) {
        g.genRenderbuffers(1, &h.depthRb);
        g.bindRenderbuffer(GL_RENDERBUFFER, h.depthRb);
        g.renderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, key.width, key.height);
        g.framebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER,
                                  h.depthRb);
    }

    const GLenum status = g.checkFramebufferStatus(GL_FRAMEBUFFER);
    g.bindFramebuffer(GL_FRAMEBUFFER, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        // 完整性失败:立即销毁,返回 complete=false 空句柄,不缓存(§6.7 要求 6)。
        h.complete = false;
        Entry e;
        e.handle = h;
        destroyOne(g, key, e);
        h.fbo = 0;
        h.colorTex = 0;
        h.depthRb = 0;
        return h;
    }

    Entry e;
    e.handle = h;
    e.lastUse = ++clock_;
    pool_[key] = e;
    stats_.currentCount += 1;
    stats_.currentBytes += fboKeyBytes(key);
    return h;
}

void SweepFboPool::trimToBudget(GlProc& g) {
    // LRU:反复移除 lastUse 最小的条目,直到占用 <= 预算。
    while (stats_.currentBytes > maxBytes_ && !pool_.empty()) {
        auto victim = pool_.end();
        for (auto it = pool_.begin(); it != pool_.end(); ++it) {
            if (victim == pool_.end() || it->second.lastUse < victim->second.lastUse) {
                victim = it;
            }
        }
        ++stats_.trimCount;
        destroyOne(g, victim->first, victim->second);
        pool_.erase(victim);
    }
}

void SweepFboPool::clear(GlProc& g) {
    for (auto& kv : pool_) {
        destroyOne(g, kv.first, kv.second);
    }
    pool_.clear();
    stats_.currentCount = 0;
    stats_.currentBytes = 0;
}

void SweepFboPool::destroyOne(GlProc& g, const FboKey& key, const Entry& e) {
    if (e.handle.colorTex != 0) {
        glDeleteTextures(1, &e.handle.colorTex);
    }
    if (e.handle.depthRb != 0) {
        g.deleteRenderbuffers(1, &e.handle.depthRb);
    }
    if (e.handle.fbo != 0) {
        g.deleteFramebuffers(1, &e.handle.fbo);
    }
    if (e.handle.complete) {
        stats_.currentCount = stats_.currentCount > 0 ? stats_.currentCount - 1 : 0;
        const std::size_t b = fboKeyBytes(key);
        stats_.currentBytes = stats_.currentBytes >= b ? stats_.currentBytes - b : 0;
    }
}

} // namespace camx::sim
