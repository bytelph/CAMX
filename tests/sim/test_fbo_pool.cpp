// Phase 6 单元测试:扫掠 FBO 池容量策略(技术方案 §6.7)。
// 纯函数部分(档位取整 / 字节估算)无 GL;FBO 复用 / LRU 回收部分需 GL 3.3,无 GL 时跳过。

#include "Sim/Sweep/fbo_pool.h"
#include "Sim/Sweep/gl_wgl.h"
#include "test_runner.h"

#include <cstdio>

int main() {
    using namespace camx::sim;

    // ============ 纯函数:尺寸档位取整(§6.7 要求 3) ============
    {
        CHECK(roundUpToTier(0) == 64);
        CHECK(roundUpToTier(1) == 64);
        CHECK(roundUpToTier(63) == 64);
        CHECK(roundUpToTier(64) == 64);
        CHECK(roundUpToTier(65) == 128);
        CHECK(roundUpToTier(127) == 128);
        CHECK(roundUpToTier(128) == 128);
        CHECK(roundUpToTier(129) == 192);
    }

    // ============ 纯函数:字节估算 ============
    {
        const FboKey k{64, 64, GL_RG32F, 1, 1};
        // 颜色 RG32F = 8 B/px,深度 24 位按 4 B/px:64*64*(8+4) = 49152。
        CHECK(fboKeyBytes(k) == 49152u);
        const FboKey kNoDepth{64, 64, GL_RG32F, 1, 0};
        CHECK(fboKeyBytes(kNoDepth) == 64u * 64 * 8);
    }

    // ============ GL:FBO 创建 / 复用 / LRU 回收 ============
    WglContext ctx;
    if (!ctx.valid()) {
        std::printf("SKIP: GPU 不可用(%s)\n", ctx.error().c_str());
        return 0;
    }
    if (!ctx.makeCurrent()) {
        std::printf("SKIP: 无法绑定 GL 上下文(%s)\n", ctx.error().c_str());
        return 0;
    }
    auto& g = ctx.gl;

    // 复用:同尺寸第二次 acquire 命中缓存。
    {
        SweepFboPool pool(1u << 20);
        const FboHandle h1 = pool.acquire(g, {10, 10, GL_RG32F, 1, 1});
        CHECK(h1.complete);
        CHECK(h1.fbo != 0 && h1.colorTex != 0 && h1.depthRb != 0);
        CHECK(pool.stats().createCount == 1);
        CHECK(pool.stats().acquireCount == 1);

        const FboHandle h2 = pool.acquire(g, {10, 10, GL_RG32F, 1, 1});
        CHECK(h2.fbo == h1.fbo);            // 复用同一 FBO
        CHECK(pool.stats().createCount == 1); // 未新建
        CHECK(pool.stats().acquireCount == 2);

        // 不同尺寸档位 → 新建。
        const FboHandle h3 = pool.acquire(g, {100, 100, GL_RG32F, 1, 1});
        CHECK(h3.fbo != h1.fbo);
        CHECK(pool.stats().createCount == 2);
        CHECK(pool.stats().acquireCount == 3);
        CHECK(pool.stats().currentCount == 2);
        CHECK(pool.stats().currentBytes > 0);

        pool.clear(g);
        CHECK(pool.stats().currentCount == 0);
        CHECK(pool.stats().currentBytes == 0);
    }

    // LRU 回收:极小预算下 trimToBudget 回收全部空闲 FBO(§6.7 要求 5)。
    {
        SweepFboPool pool(1); // 1 字节预算
        const FboHandle h = pool.acquire(g, {10, 10, GL_RG32F, 1, 1});
        CHECK(h.complete);
        CHECK(pool.stats().currentCount == 1);
        pool.trimToBudget(g);
        CHECK(pool.stats().currentCount == 0);
        CHECK(pool.stats().trimCount >= 1);
        pool.clear(g);
    }

    ctx.doneCurrent();
    return camx::test::reportAndExit();
}
