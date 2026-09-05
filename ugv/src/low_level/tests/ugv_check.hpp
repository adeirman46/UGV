/*!
 * @file  ugv_check.hpp
 * @brief The whole test harness. Deliberately about forty lines.
 *
 * PlatformIO runs these with `test_framework = custom`, which means the only
 * contract is "main() returns non-zero on failure". That buys something worth
 * more than any framework's feature list: the same file compiles with a bare
 * `g++ test.cpp lib.cpp -o t && ./t`, so a developer with no PlatformIO, no
 * board and no network can run the logic tests. A test that is hard to run is a
 * test that stops being run.
 */
#ifndef UGV_CHECK_HPP
#define UGV_CHECK_HPP

#include <cmath>
#include <cstdio>

namespace ugv_check {
inline int& failures() { static int n = 0; return n; }

inline int report(const char* suite)
{
    if (failures() == 0) { std::printf("PASS  %s\n", suite); return 0; }
    std::printf("FAIL  %s — %d check(s) failed\n", suite, failures());
    return 1;
}
}  // namespace ugv_check

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            std::printf("  %s:%d  CHECK(%s)\n", __FILE__, __LINE__, #cond);    \
            ++ugv_check::failures();                                           \
        }                                                                      \
    } while (0)

//! Absolute tolerance, and it must be passed explicitly. A default tolerance is
//! a tolerance nobody chose, which is how a test ends up asserting less than its
//! author believed.
#define CHECK_NEAR(got, want, tol)                                             \
    do {                                                                       \
        const double g_ = (got), w_ = (want), t_ = (tol);                      \
        if (!(std::fabs(g_ - w_) <= t_)) {                                     \
            std::printf("  %s:%d  %s = %.9g, expected %.9g +/- %.3g\n",        \
                        __FILE__, __LINE__, #got, g_, w_, t_);                 \
            ++ugv_check::failures();                                           \
        }                                                                      \
    } while (0)

#endif  // UGV_CHECK_HPP
