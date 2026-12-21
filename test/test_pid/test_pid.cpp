#include <unity.h>

#include "PID.h"

void setUp(void) {}
void tearDown(void) {}

void test_proportional_only() {
  PID pid(2.0f, 0.0f, 0.0f, -100.0f, 100.0f);
  float out = pid.compute(10.0f, 0.0f, 0.1f); // error = 10

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f, out);
}

void test_output_is_clamped() {
  PID pid(10.0f, 0.0f, 0.0f, -50.0f, 50.0f);
  float out = pid.compute(100.0f, 0.0f, 0.1f);

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f, out);
}

void test_integral_accumulates() {
  PID pid(0.0f, 1.0f, 0.0f, -100.0f, 100.0f);
  pid.compute(10.0f, 0.0f, 0.5f); // integral = 5
  float out = pid.compute(10.0f, 0.0f, 0.5f); // integral = 10

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, out);
}

void test_reset_clears_state() {
  PID pid(1.0f, 1.0f, 0.0f, -100.0f, 100.0f);
  pid.compute(10.0f, 0.0f, 1.0f);
  pid.reset();

  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.getIntegral());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.getLastError());
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, pid.getLastOutput());
}

void test_zero_dt_returns_last_output() {
  PID pid(1.0f, 0.0f, 0.0f, -100.0f, 100.0f);
  float first = pid.compute(10.0f, 0.0f, 0.1f);
  float second = pid.compute(20.0f, 0.0f, 0.0f);

  TEST_ASSERT_FLOAT_WITHIN(0.001f, first, second);
}

int main(int argc, char **argv) {
  UNITY_BEGIN();
  RUN_TEST(test_proportional_only);
  RUN_TEST(test_output_is_clamped);
  RUN_TEST(test_integral_accumulates);
  RUN_TEST(test_reset_clears_state);
  RUN_TEST(test_zero_dt_returns_last_output);
  return UNITY_END();
}
