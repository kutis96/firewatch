// SPDX-License-Identifier: MIT
// Webhook body {{placeholder}} substitution (core/template.h).
#include <unity.h>

#include "core/template.h"

// Unity's unity.c references these; every test program must provide them.
void setUp(void) {}
void tearDown(void) {}

void test_basic_substitution(void) {
  const fw::TemplateTokens tokens{{"name", "world"}, {"n", "42"}};
  TEST_ASSERT_EQUAL_STRING("hello world, n=42",
                           fw::renderTemplate("hello {{name}}, n={{n}}", tokens).c_str());
}

void test_all_occurrences_replaced(void) {
  const fw::TemplateTokens tokens{{"x", "1"}};
  TEST_ASSERT_EQUAL_STRING("1-1-1", fw::renderTemplate("{{x}}-{{x}}-{{x}}", tokens).c_str());
}

void test_unknown_tokens_left_untouched(void) {
  const fw::TemplateTokens tokens{{"known", "v"}};
  TEST_ASSERT_EQUAL_STRING("v {{unknown}}", fw::renderTemplate("{{known}} {{unknown}}", tokens).c_str());
}

void test_value_containing_token_is_not_reexpanded(void) {
  // Scanning continues past a replacement: a value that itself contains the
  // token must not be expanded again (infinite-loop guard).
  const fw::TemplateTokens tokens{{"x", "{{x}}!"}};
  TEST_ASSERT_EQUAL_STRING("{{x}}! {{x}}!", fw::renderTemplate("{{x}} {{x}}", tokens).c_str());
}

void test_empty_inputs(void) {
  const fw::TemplateTokens none;
  TEST_ASSERT_EQUAL_STRING("", fw::renderTemplate("", none).c_str());
  TEST_ASSERT_EQUAL_STRING("plain", fw::renderTemplate("plain", none).c_str());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_basic_substitution);
  RUN_TEST(test_all_occurrences_replaced);
  RUN_TEST(test_unknown_tokens_left_untouched);
  RUN_TEST(test_value_containing_token_is_not_reexpanded);
  RUN_TEST(test_empty_inputs);
  return UNITY_END();
}