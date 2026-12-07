// Runs every registered host test of the Arduino 2 firmware (and the Arduino 1 → 2 link).
#include "../test/TestFramework.h"

int g_checks = 0;
int g_failures = 0;

int main() {
  int tests = 0;
  int failedTests = 0;
  // Registration order is reversed; run in source order for readable output
  TestCase *items[512];
  int n = 0;
  for (TestCase *t = testRegistry(); t && n < 512; t = t->next) items[n++] = t;
  for (int i = n - 1; i >= 0; --i) {
    int before = g_failures;
    items[i]->fn();
    ++tests;
    bool ok = g_failures == before;
    if (!ok) ++failedTests;
    std::printf("  %s %s\n", ok ? "ok  " : "FAIL", items[i]->name);
  }
  std::printf("\n%d tests, %d checks, %d failed tests, %d failed checks\n", tests, g_checks, failedTests, g_failures);
  return g_failures == 0 ? 0 : 1;
}
