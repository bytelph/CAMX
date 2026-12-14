// 优先级线程池测试：区间覆盖、异常重抛、High/Low 共存、Low 排空。

#include "Sim/Common/task_pool.h"
#include "test_runner.h"

#include <atomic>
#include <stdexcept>
#include <vector>

int main() {
    using namespace camx::sim;

    {
        TaskPool pool(4, 8);
        CHECK(pool.workerCount() == 4u);
        std::vector<std::atomic<int>> hit(10000);
        pool.parallelFor(0, 10000, [&](int b, int e) {
            for (int i = b; i < e; ++i) hit[static_cast<std::size_t>(i)].fetch_add(1);
        });
        for (auto& h : hit) CHECK(h.load() == 1);
    }

    {
        TaskPool pool(2, 4);
        std::atomic<int> lowRan{0};
        for (int i = 0; i < 4; ++i)
            CHECK(pool.submitLow([&] { lowRan.fetch_add(1); }));

        std::atomic<int> calls{0};
        bool threw = false;
        try {
            pool.parallelFor(0, 100, [&](int b, int e) {
                for (int i = b; i < e; ++i) {
                    calls.fetch_add(1);
                    if (i == 50) throw std::runtime_error("boom");
                }
            });
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CHECK(threw);
        pool.waitLowIdle();
        CHECK(lowRan.load() == 4);
        // 抛出后该 range 的剩余索引不再执行;只要求异常前有调用、且总数不超界。
        CHECK(calls.load() > 0);
        CHECK(calls.load() <= 100);
    }

    {
        TaskPool pool(2, 4);
        std::atomic<int> lowRan{0};
        for (int i = 0; i < 4; ++i)
            pool.submitLow([&] { lowRan.fetch_add(1); });
        std::atomic<int> highRan{0};
        pool.parallelFor(0, 2, [&](int, int) { highRan.fetch_add(1); });
        pool.waitLowIdle();
        CHECK(highRan.load() == 2);
        CHECK(lowRan.load() == 4);
    }

    {
        TaskPool pool(2, 2);
        pool.parallelFor(5, 5, [](int, int) { CHECK(false); });
        pool.parallelFor(5, 1, [](int, int) { CHECK(false); });
        pool.waitLowIdle();
    }

    return camx::test::reportAndExit();
}
