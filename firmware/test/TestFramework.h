// Minimal host-side test harness for the Arduino 1 firmware (no external dependencies).
// Tests register themselves; test_main.cpp runs them all and returns non-zero on failure.
#ifndef ADR_TEST_FRAMEWORK_H
#define ADR_TEST_FRAMEWORK_H

#include <cstdio>

struct TestCase {
  const char *name;
  void (*fn)();
  TestCase *next;
};

inline TestCase *&testRegistry() {
  static TestCase *head = nullptr;
  return head;
}

struct TestRegistrar {
  explicit TestRegistrar(TestCase *t) {
    t->next = testRegistry();
    testRegistry() = t;
  }
};

extern int g_checks;
extern int g_failures;

#define TEST(name)                                       \
  static void name();                                    \
  static TestCase name##_case = {#name, name, nullptr};  \
  static TestRegistrar name##_registrar(&name##_case);   \
  static void name()

#define CHECK(cond)                                                          \
  do {                                                                       \
    ++g_checks;                                                              \
    if (!(cond)) {                                                           \
      std::printf("    FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
      ++g_failures;                                                          \
    }                                                                        \
  } while (0)

#define CHECK_EQ(a, b)                                                                          \
  do {                                                                                          \
    ++g_checks;                                                                                 \
    long long va_ = (long long)(a), vb_ = (long long)(b);                                       \
    if (va_ != vb_) {                                                                           \
      std::printf("    FAIL %s:%d  %s == %s  (%lld vs %lld)\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
      ++g_failures;                                                                             \
    }                                                                                           \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                                          \
  do {                                                                                                 \
    ++g_checks;                                                                                        \
    double va_ = (double)(a), vb_ = (double)(b);                                                       \
    if (va_ - vb_ > (tol) || vb_ - va_ > (tol)) {                                                      \
      std::printf("    FAIL %s:%d  %s ≈ %s  (%g vs %g)\n", __FILE__, __LINE__, #a, #b, va_, vb_);    \
      ++g_failures;                                                                                    \
    }                                                                                                  \
  } while (0)

#endif
