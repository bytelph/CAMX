#pragma once

// OpenVDB 库生命周期 RAII(refcount),供所有持有 OpenVDB 网格的对象(工件模型/扫掠体模型)复用。
// 进程内首个实例构造时 openvdb::initialize(),最后一个析构时 openvdb::uninitialize()。
// 头文件内联实现:函数局部 static 计数器在 C++17 下跨 TU 共享单实例。

#include <openvdb/openvdb.h>

namespace camx::sim {

class VdbLibrary {
public:
    VdbLibrary() {
        if (++refCount() == 1) openvdb::initialize();
    }
    ~VdbLibrary() {
        if (--refCount() == 0) openvdb::uninitialize();
    }

    VdbLibrary(const VdbLibrary&) = delete;
    VdbLibrary& operator=(const VdbLibrary&) = delete;

private:
    static int& refCount() {
        static int n = 0;
        return n;
    }
};

} // namespace camx::sim
