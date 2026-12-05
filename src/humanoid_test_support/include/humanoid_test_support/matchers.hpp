// Copyright 2026 UTRA-RoboSoccer
// gmock matchers for the workspace's "a value, or why not" results: std::expected<T, std::string>,
// as make_layout(), drive_layout() and parse_safety_manifest() return, and std::expected<void,
// std::string> for an action that can fail. For the std::optional<std::string> results of a query
// for a problem, such as hardware_contract_violation(), use gmock's own Optional(HasSubstr(...))
// and Eq(std::nullopt).
//
//   EXPECT_THAT(make_layout(joints), HoldsValue());
//   EXPECT_THAT(make_layout(joints), HoldsError(HasSubstr("already wired")));
//
// A failure prints the error the result holds, which EXPECT_TRUE(result.has_value()) cannot.
#ifndef HUMANOID_TEST_SUPPORT__MATCHERS_HPP_
#define HUMANOID_TEST_SUPPORT__MATCHERS_HPP_

#include <gmock/gmock.h>

#include <string>
#include <variant>

namespace humanoid::test_support
{

namespace detail
{

template<typename Result>
const std::string * error_of(const Result & result)
{
  if constexpr (requires {result.error();}) {
    return result.has_value() ? nullptr : &result.error();
  } else {
    return std::get_if<std::string>(&result);
  }
}

}  // namespace detail

/// The result holds a value, not an error.
MATCHER(HoldsValue, negation ? "holds an error" : "holds a value, not an error")
{
  if (const auto * error = detail::error_of(arg)) {
    *result_listener << "holds the error \"" << *error << "\"";
    return false;
  }
  return true;
}

/// The result holds an error that `matcher` matches (a gmock matcher, or a string it equals).
MATCHER_P(
  HoldsError, matcher,
  std::string(negation ? "does not hold" : "holds") + " an error that " +
  ::testing::DescribeMatcher<std::string>(matcher))
{
  const auto * error = detail::error_of(arg);
  if (error == nullptr) {
    *result_listener << "holds a value, not an error";
    return false;
  }
  *result_listener << "holds the error \"" << *error << "\"";
  return ::testing::ExplainMatchResult(matcher, *error, result_listener);
}

}  // namespace humanoid::test_support

#endif  // HUMANOID_TEST_SUPPORT__MATCHERS_HPP_
