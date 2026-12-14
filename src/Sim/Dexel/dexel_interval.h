#pragma once

// Dexel 一维材料区间与区间集合操作(技术方案 §3.2、§8.2)。
// 一条 Dexel 射线上,材料以零个或多个「进入/离开」深度区间表示;所有区间按起点
// 升序排列且互不重叠(允许在 mergeEpsilon 内相邻)。
//
// DexelIntervals 是扁平化的单小对象容器:常见情况(整料 / 单次切削)只有 1 个区间,
// 内联存储在对象里,不再为每条射线单独堆分配。这等价于“单射线 CSR 段”的内存
// 语义 —— 区间连续存放、空射线/单区间射线零堆开销;多区间薄壁才回退到堆。
// 注意:这是只读重建视图之外唯一被写的地方(布尔/扫掠),所以保持 vector 风格接口
// 可以让所有调用点无需改动。

#include "Sim/Common/geometry_tolerance.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <new>
#include <utility>

namespace camx::sim {

// 单个材料区间:沿 Dexel 射线的进入深度 begin 与离开深度 end,不变量 begin < end。
struct DexelInterval {
    double begin = 0.0;
    double end = 0.0;
};

// 单射线区间集合(扁平内联小对象)。接口兼容常用 std::vector 子集。
class DexelIntervals {
public:
    using value_type = DexelInterval;
    using iterator = DexelInterval*;
    using const_iterator = const DexelInterval*;
    using size_type = std::size_t;

    DexelIntervals() noexcept = default;
    DexelIntervals(std::initializer_list<DexelInterval> init) { append(init.begin(), init.end()); }
    DexelIntervals(const DexelIntervals& other) { append(other.begin(), other.end()); }
    DexelIntervals(DexelIntervals&& other) noexcept { steal(other); }
    ~DexelIntervals() { release(); }

    DexelIntervals& operator=(const DexelIntervals& other) {
        if (this != &other) {
            release();
            append(other.begin(), other.end());
        }
        return *this;
    }
    DexelIntervals& operator=(DexelIntervals&& other) noexcept {
        if (this != &other) {
            release();
            steal(other);
        }
        return *this;
    }
    DexelIntervals& operator=(std::initializer_list<DexelInterval> init) {
        release();
        append(init.begin(), init.end());
        return *this;
    }

    iterator begin() noexcept { return data(); }
    iterator end() noexcept { return data() + size_; }
    const_iterator begin() const noexcept { return data(); }
    const_iterator end() const noexcept { return data() + size_; }
    const_iterator cbegin() const noexcept { return data(); }
    const_iterator cend() const noexcept { return data() + size_; }

    bool empty() const noexcept { return size_ == 0; }
    size_type size() const noexcept { return size_; }
    // 注意:内联模式下 union 的 active member 是 inlineBuf_,不能读取 heap_。
    // 用 cap_ 判断当前是否堆模式。
    size_type capacity() const noexcept { return cap_ != 0 ? cap_ : kInlineCapacity; }
    DexelInterval* data() noexcept { return cap_ != 0 ? heap_ : inlinePtr(); }
    const DexelInterval* data() const noexcept { return cap_ != 0 ? heap_ : inlinePtr(); }

    DexelInterval& operator[](size_type i) noexcept { return data()[i]; }
    const DexelInterval& operator[](size_type i) const noexcept { return data()[i]; }
    DexelInterval& front() noexcept { return data()[0]; }
    const DexelInterval& front() const noexcept { return data()[0]; }
    DexelInterval& back() noexcept { return data()[size_ - 1]; }
    const DexelInterval& back() const noexcept { return data()[size_ - 1]; }

    void reserve(size_type n) {
        if (n > capacity()) grow(n);
    }

    void push_back(const DexelInterval& v) {
        if (size_ == capacity()) grow(size_ + 1);
        if (cap_ != 0) {
            heap_[size_] = v;
        } else if (size_ == 0) {
            new (inlineBuf_) DexelInterval(v);
        } else {
            *inlinePtr() = v;
        }
        ++size_;
    }

    // 只支持追加到 end() 的用法(项目里 insert 的唯一用法)。
    template <class InputIt>
    void insert(iterator /*pos*/, InputIt first, InputIt last) {
        for (; first != last; ++first) push_back(*first);
    }

    void assign(size_type n, const DexelInterval& v) {
        release();
        reserve(n);
        for (size_type i = 0; i < n; ++i) push_back(v);
    }

    void clear() noexcept { release(); }

    void pop_back() noexcept {
        if (size_ > 0) --size_;
    }

    void swap(DexelIntervals& other) noexcept {
        DexelIntervals tmp(std::move(*this));
        *this = std::move(other);
        other = std::move(tmp);
    }

    // 堆上区间存储字节数(诊断/基准用;不含对象自身)。
    size_type heapBytes() const noexcept {
        return cap_ != 0 ? static_cast<size_type>(cap_) * sizeof(DexelInterval) : 0;
    }

private:
    static constexpr std::uint32_t kInlineCapacity = 1;

    DexelInterval* inlinePtr() noexcept {
        return reinterpret_cast<DexelInterval*>(inlineBuf_);
    }
    const DexelInterval* inlinePtr() const noexcept {
        return reinterpret_cast<const DexelInterval*>(inlineBuf_);
    }

    void release() noexcept {
        if (cap_ != 0) {
            delete[] heap_;
            heap_ = nullptr;
        }
        cap_ = 0;
        size_ = 0;
    }

    void grow(size_type minCap) {
        size_type newCap = capacity() * 2;
        if (newCap < minCap) newCap = minCap;
        if (newCap < 2) newCap = 2;
        DexelInterval* p = new DexelInterval[newCap];
        const DexelInterval* src = data();
        for (size_type i = 0; i < size_; ++i) p[i] = src[i];
        if (cap_ != 0) delete[] heap_;
        heap_ = p;
        cap_ = static_cast<std::uint32_t>(newCap);
    }

    void steal(DexelIntervals& other) noexcept {
        size_ = other.size_;
        if (other.cap_ != 0) {
            heap_ = other.heap_;
            cap_ = other.cap_;
        } else {
            if (other.size_ > 0) {
                new (inlineBuf_) DexelInterval(*other.inlinePtr());
            }
            cap_ = 0;
        }
        other.size_ = 0;
        other.cap_ = 0;
    }

    template <class InputIt>
    void append(InputIt first, InputIt last) {
        for (; first != last; ++first) push_back(*first);
    }

    std::uint32_t size_ = 0;
    std::uint32_t cap_ = 0; // 0 = 内联;>0 = 堆容量
    union {
        unsigned char inlineBuf_[sizeof(DexelInterval)];
        DexelInterval* heap_;
    };
};

// 是否为合法区间(有限且 begin < end)。
bool isValidInterval(const DexelInterval& iv);

// 排序并按 mergeEps 归并相邻 / 重叠区间;原地修改。丢弃非法区间。
void sortAndMerge(DexelIntervals& intervals, double mergeEps);

// 校验区间集合:已按 begin 升序、无非法区间、无重叠(允许 mergeEps 容差)。
bool validateIntervals(const DexelIntervals& intervals, const GeometryTolerance& tol);

// 一维区间差:workpiece \ sweep(减材,技术方案 §8.2 双指针算法)。
// 前置条件:workpiece 与 sweep 均已排序 / 归并(否则结果未定义)。
// 返回差运算后的区间集合(已排序 / 归并,短于 minIntervalLength 的碎片被丢弃)。
DexelIntervals subtractIntervals(const DexelIntervals& workpiece,
                                 const DexelIntervals& sweep,
                                 const GeometryTolerance& tol);

// 一维区间并集(扫掠覆盖并集)。输入需有序;输出有序/归并。
DexelIntervals unionIntervals(const DexelIntervals& a, const DexelIntervals& b,
                              const GeometryTolerance& tol);

// 两个区间集合在 eps 容差内是否一致(用于判定射线是否「实际变化」)。
bool intervalsEqual(const DexelIntervals& a, const DexelIntervals& b, double eps);

} // namespace camx::sim
