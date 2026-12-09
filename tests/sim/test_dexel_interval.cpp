// Phase 1 单元测试:Dexel 一维区间操作(技术方案 §8.2、§17.1)。
// 覆盖:排序/归并、合法性校验、区间差(无交集/完全覆盖/左切/右切/中间切/多扫掠
//       切单区间/单扫掠跨多区间/端点重合/epsilon 极短区间/非凸多区间)。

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

    return camx::test::reportAndExit();
}
