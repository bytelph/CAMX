// Phase 1 单元测试:Dexel 一维区间操作(技术方案 §8.2、§17.1)。
// 覆盖:排序/归并、合法性校验、区间差(无交集/完全覆盖/左切/右切/中间切/多扫掠
//       切单区间/单扫掠跨多区间/端点重合/epsilon 极短区间/非凸多区间)。

#include "Sim/Dexel/dexel_grid.h"
#include "Sim/Dexel/dexel_interval.h"
#include "test_runner.h"

#include <utility>
#include <vector>

namespace {

using camx::sim::DexelInterval;
using camx::sim::DexelIntervals;
using camx::sim::GeometryTolerance;

using Pairs = std::vector<std::pair<double, double>>;

DexelIntervals mk(Pairs segs) {
    DexelIntervals r;
    r.reserve(segs.size());
    for (auto& s : segs) {
        r.push_back({s.first, s.second});
    }
    return r;
}

Pairs asPairs(const DexelIntervals& r) {
    Pairs out;
    out.reserve(r.size());
    for (auto& iv : r) {
        out.push_back({iv.begin, iv.end});
    }
    return out;
}

// 比较区间集合与期望的 (begin,end) 列表。把期望列表放进函数参数中,避免逗号在
// CHECK 宏的实参顶层被拆分。
bool eq(const DexelIntervals& got, Pairs want) { return asPairs(got) == want; }

GeometryTolerance tol() {
    GeometryTolerance t;
    t.intervalMergeEpsilon = 1e-9;
    t.minIntervalLength = 1e-9;
    return t;
}

} // namespace

int main() {
    using namespace camx::sim;
    const GeometryTolerance T = tol();

    // ---- sortAndMerge ----
    CHECK(eq([&] { auto r = mk({{3, 4}, {1, 2}, {2, 3}}); sortAndMerge(r, T.intervalMergeEpsilon); return r; }(), {{1, 4}}));
    CHECK(eq([&] { auto r = mk({{3, 4}, {1, 2}, {2.5, 3.5}}); sortAndMerge(r, T.intervalMergeEpsilon); return r; }(), {{1, 2}, {2.5, 4}}));
    CHECK(eq([&] { auto r = mk({{1, 2}, {2 + 5e-10, 3}}); sortAndMerge(r, T.intervalMergeEpsilon); return r; }(), {{1, 3}}));
    CHECK(eq([&] { auto r = mk({{2, 1}, {1, 2}}); sortAndMerge(r, T.intervalMergeEpsilon); return r; }(), {{1, 2}}));

    // ---- validateIntervals ----
    CHECK(validateIntervals(mk({{1, 2}, {3, 4}}), T));
    CHECK(!validateIntervals(mk({{1, 2}, {1.5, 3}}), T)); // 重叠
    CHECK(!validateIntervals(mk({{3, 4}, {1, 2}}), T));   // 未排序
    CHECK(!validateIntervals(mk({{2, 1}}), T));           // begin >= end

    // ---- subtractIntervals:单工件区间 ----
    {
        const DexelIntervals w = mk({{0, 4}});
        CHECK(eq(subtractIntervals(w, mk({{5, 6}}), T), {{0, 4}})); // 1) 无交集
        CHECK(subtractIntervals(w, mk({{0, 4}}), T).empty());        // 2) 完全覆盖
        CHECK(eq(subtractIntervals(w, mk({{0, 2}}), T), {{2, 4}}));  // 3) 左切
        CHECK(eq(subtractIntervals(w, mk({{2, 4}}), T), {{0, 2}}));  // 4) 右切
        CHECK(eq(subtractIntervals(w, mk({{1, 3}}), T), {{0, 1}, {3, 4}})); // 5) 中间切
    }

    // 6) 多个扫掠区间切同一工件区间
    CHECK(eq(subtractIntervals(mk({{0, 4}}), mk({{1, 2}, {3, 4}}), T), {{0, 1}, {2, 3}}));

    // 7) 一个扫掠区间跨多个工件区间
    CHECK(eq(subtractIntervals(mk({{0, 2}, {4, 6}}), mk({{1, 5}}), T), {{0, 1}, {5, 6}}));

    // 8) 端点重合 / 零长切段 → 不变
    CHECK(eq(subtractIntervals(mk({{0, 4}}), mk({{0, 0}}), T), {{0, 4}}));
    CHECK(eq(subtractIntervals(mk({{0, 4}}), mk({{4, 4}}), T), {{0, 4}}));

    // 9) epsilon 极短切段(短于 mergeEps)应被忽略
    CHECK(eq(subtractIntervals(mk({{0, 4}}), mk({{1.0, 1.0 + 1e-10}}), T), {{0, 4}}));

    // 10) 非凸:一条射线多个材料区间
    CHECK(eq(subtractIntervals(mk({{0, 2}, {4, 6}}), mk({{3, 3.5}}), T), {{0, 2}, {4, 6}}));
    CHECK(eq(subtractIntervals(mk({{0, 2}, {4, 6}}), mk({{1, 5}}), T), {{0, 1}, {5, 6}}));

    // ---- intervalsEqual ----
    CHECK(intervalsEqual(mk({{1, 2}, {3, 4}}), mk({{1, 2}, {3, 4}}), 1e-9));
    CHECK(!intervalsEqual(mk({{1, 2}}), mk({{1, 2}, {3, 4}}), 1e-9));
    CHECK(!intervalsEqual(mk({{1, 2}}), mk({{1, 2.0000001}}), 1e-9));
    CHECK(intervalsEqual(mk({{1, 2}}), mk({{1, 2 + 1e-10}}), 1e-9));

    // ---- 扁平内联存储:单区间不产生堆分配,多区间/拷贝/移动/交换保持语义 ----
    {
        DexelIntervals a;
        CHECK(a.empty());
        CHECK(a.heapBytes() == 0);
        a.push_back({1, 2});
        CHECK(a.size() == 1);
        CHECK(a.heapBytes() == 0); // 单区间内联
        a.push_back({3, 4});
        CHECK(a.size() == 2);
        CHECK(a.heapBytes() > 0); // 多区间才回退堆
        CHECK_NEAR(a[0].begin, 1.0, 1e-12);
        CHECK_NEAR(a[1].end, 4.0, 1e-12);

        DexelIntervals b = a; // 拷贝
        CHECK(eq(b, {{1, 2}, {3, 4}}));
        DexelIntervals c = std::move(a);
        CHECK(eq(c, {{1, 2}, {3, 4}}));
        CHECK(a.empty()); // moved-from
        a = c;            // 拷贝赋值
        CHECK(eq(a, {{1, 2}, {3, 4}}));
        a = DexelIntervals{{7, 8}}; // 单区间
        CHECK(a.size() == 1);
        CHECK(a.heapBytes() == 0);
        b.swap(a);
        CHECK(eq(b, {{7, 8}}));
        CHECK(c.size() == 2); // 交换不影响第三方
    }

    // ---- DexelGrid tile 存储:整料不逐射线存区间,写入才物化 Mixed ----
    {
        DexelGrid g;
        g.configure(8, 6, 0.0, 0.0, 1.0, 1.0); // 单 tile
        const std::size_t emptyBytes = g.memoryBytes();
        CHECK(!g.hasMaterial());
        CHECK(g.ray(0, 0).empty());
        CHECK(emptyBytes < sizeof(DexelGrid) + static_cast<std::size_t>(8 * 6) * sizeof(DexelIntervals));

        g.fillSolid({0.0, 10.0});
        CHECK(g.hasMaterial());
        CHECK(g.ray(0, 0).size() == 1);
        CHECK_NEAR(g.ray(7, 5)[0].end, 10.0, 1e-12);
        const std::size_t solidBytes = g.memoryBytes();
        CHECK(solidBytes < sizeof(DexelGrid) + static_cast<std::size_t>(8 * 6) * sizeof(DexelIntervals));

        // 第一次写:该 tile 物化为 Mixed,其他射线仍是整料默认。
        g.mutableRay(1, 1) = DexelIntervals{{0.0, 2.0}, {5.0, 10.0}};
        CHECK(g.memoryBytes() > solidBytes);
        CHECK(g.ray(1, 1).size() == 2);
        CHECK(g.ray(0, 0).size() == 1);

        // 若整 tile 又变成全等,compress 收敛回 Solid。
        g.mutableRay(1, 1) = DexelIntervals{{0.0, 10.0}};
        g.compressUniformTiles();
        CHECK(g.memoryBytes() <= solidBytes);
        CHECK(g.ray(1, 1).size() == 1);
    }

    // ---- copySubGrid(Chunk 快照):保留 Solid 状态,只对 Mixed/跨界 tile 逐射线 ----
    {
        DexelGrid src;
        src.configure(40, 40, 0.0, 0.0, 1.0, 1.0); // 3×3 tiles
        src.fillSolid({0.0, 10.0});
        src.mutableRay(20, 20) = DexelIntervals{{0.0, 2.0}, {5.0, 10.0}};

        const DexelGrid aligned = src.copySubGrid(16, 16, 32, 32); // 完整覆盖源 tile (1,1)
        CHECK(aligned.uCount == 16 && aligned.vCount == 16);
        CHECK(aligned.tiles.size() == 1);
        CHECK(aligned.tiles[0].state == DexelGrid::TileState::Mixed);
        CHECK(aligned.ray(4, 4).size() == 2); // 全局 (20,20) → 局部 (4,4)
        CHECK(aligned.ray(0, 0).size() == 1);
        CHECK_NEAR(aligned.ray(0, 0)[0].end, 10.0, 1e-12);

        const DexelGrid partial = src.copySubGrid(8, 8, 24, 24); // 跨源 tile
        CHECK(partial.uCount == 16 && partial.vCount == 16);
        CHECK(partial.ray(12, 12).size() == 2); // 全局 (20,20) → 局部 (12,12)
        CHECK(partial.ray(0, 0).size() == 1);
    }

    return camx::test::reportAndExit();
}
