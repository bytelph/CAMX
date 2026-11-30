#include "Sim/dexel_boolean.h"

#include <algorithm>
#include <cstddef>

namespace camx::sim {

std::vector<std::pair<double, double>> dexelSubtractSegments(
    const std::vector<std::pair<double, double>>& segments,
    double hbot, double htop) {
    std::vector<std::pair<double, double>> out;
    out.reserve(segments.size() + 1);

    if (hbot >= htop) return segments;  // 空切段

    for (const auto& seg : segments) {
        const double s = seg.first;
        const double e = seg.second;

        // 情况 5:无交集(切段完全在节点之前或之后)。
        if (htop <= s || hbot >= e) {
            out.emplace_back(s, e);
            continue;
        }

        // 情况 2/4 的左残留 [s, Hbot](当 Hbot > s)。
        if (hbot > s) out.emplace_back(s, hbot);
        // 情况 3/4 的右残留 [Htop, e](当 e > Htop)。
        if (e > htop) out.emplace_back(htop, e);
        // 情况 1:两残留均不存在 → 整段删除。
    }
    return out;
}

bool dexelArraySubtract(DexelArray& arr, int i, int j, double hbot, double htop) {
    if (i < 0 || j < 0 || i >= arr.N || j >= arr.N) return false;

    // 读取当前区间(升序)。
    std::vector<std::pair<double, double>> segs;
    for (const DexelNode* n = arr.head(i, j); n; n = n->next)
        segs.emplace_back(n->start, n->end);

    const std::vector<std::pair<double, double>> res =
        dexelSubtractSegments(segs, hbot, htop);

    if (res.size() == segs.size()) {
        bool same = true;
        for (std::size_t k = 0; k < res.size(); ++k)
            if (res[k] != segs[k]) { same = false; break; }
        if (same) return false;  // 未发生实际变化
    }

    // 按序收集现有节点(裸指针,不改变所有权)。
    std::vector<DexelNode*> nodes;
    for (DexelNode* n = arr.head(i, j); n; n = n->next) nodes.push_back(n);

    // 结果比现有节点多(分裂等)→ 追加新节点。
    while (nodes.size() < res.size()) {
        auto node = std::make_unique<DexelNode>(DexelNode{0.0, 0.0, nullptr});
        DexelNode* raw = node.get();
        arr.owned.push_back(std::move(node));
        nodes.push_back(raw);
    }

    // 就地重写并链接(多余节点自然脱离链表,留在 owned 池中待 clear 回收)。
    for (std::size_t k = 0; k < res.size(); ++k) {
        nodes[k]->start = res[k].first;
        nodes[k]->end = res[k].second;
        nodes[k]->next = (k + 1 < res.size()) ? nodes[k + 1] : nullptr;
    }

    arr.heads[std::size_t(arr.index(i, j))] = res.empty() ? nullptr : nodes.front();
    return true;
}

} // namespace camx::sim
