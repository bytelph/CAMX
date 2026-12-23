#pragma once

// 轻量测试断言(无外部测试框架),沿用 tests/sim/test_runner.h 风格。

#include <cmath>
#include <cstdio>

namespace camx::test {

inline int failures = 0;
inline int checks = 0;

inline void checkImpl(bool ok, const char* file, int line, const char* expr) {
    ++checks;
    if (!ok) {
        ++failures;
        std::printf("FAIL %s:%d: %s\n", file, line, expr);
    }
}

inline void checkNearImpl(double a, double b, double tol, const char* file, int line,
                          const char* ea, const char* eb) {
    ++checks;
    if (std::fabs(a - b) > tol) {
        ++failures;
        std::printf("FAIL %s:%d: |%s - %s| = |%.9g - %.9g| = %.3g > %.1e\n", file,
                    line, ea, eb, a, b, std::fabs(a - b), tol);
    }
}

inline int reportAndExit() {
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}

} // namespace camx::test

#define CHECK(c) ::camx::test::checkImpl((c), __FILE__, __LINE__, #c)
#define CHECK_NEAR(a, b, tol) \
    ::camx::test::checkNearImpl((a), (b), (tol), __FILE__, __LINE__, #a, #b)
