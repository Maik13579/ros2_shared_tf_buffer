// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "configuration.hpp"

#include <cmath>
#include <cstdlib>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <rclcpp/expand_topic_or_service_name.hpp>

namespace shared_tf_buffer::detail
{
namespace
{
std::string value(const char * name, const char * fallback)
{
  const char * text = std::getenv(name);
  return text ? text : fallback;
}

[[noreturn]] void invalid(const char * name, const std::string & reason)
{
  throw std::invalid_argument(std::string(name) + ": " + reason);
}

bool boolean(const char * name)
{
  auto text = value(name, "false");
  for (auto & c : text) {
    if (c >= 'A' && c <= 'Z') {c = static_cast<char>(c - 'A' + 'a');}
  }
  if (text == "true" || text == "1") {return true;}
  if (text == "false" || text == "0") {return false;}
  invalid(name, "expected true, false, 1, or 0");
}

tf2::Duration parse_cache_time()
{
  constexpr auto name = "SHARED_TF_BUFFER_CACHE_TIME_SECONDS";
  std::istringstream input(value(name, "10.0"));
  input.imbue(std::locale::classic());
  long double seconds = 0;
  input >> std::noskipws >> seconds;
  const auto nanoseconds = seconds * 1000000000.0L;
  if (!input || !input.eof() || !std::isfinite(nanoseconds) || nanoseconds < 1 ||
    nanoseconds > static_cast<long double>(std::numeric_limits<tf2::Duration::rep>::max()))
  {
    invalid(name, "expected a positive, finite duration representable in nanoseconds");
  }
  return tf2::Duration(static_cast<tf2::Duration::rep>(nanoseconds));
}

std::string topic(const char * name, const char * fallback)
{
  const auto text = value(name, fallback);
  if (text.empty() || text.front() != '/') {invalid(name, "expected an absolute ROS topic");}
  try {
    return rclcpp::expand_topic_or_service_name(text, "shared_tf_buffer", "/");
  } catch (const std::exception & error) {
    invalid(name, error.what());
  }
}
}  // namespace

Configuration Configuration::from_environment()
{
  return {parse_cache_time(), boolean("SHARED_TF_BUFFER_STATIC_ONLY"),
    boolean("SHARED_TF_BUFFER_USE_SIM_TIME"),
    topic("SHARED_TF_BUFFER_TF_TOPIC", "/tf"),
    topic("SHARED_TF_BUFFER_TF_STATIC_TOPIC", "/tf_static")};
}
}  // namespace shared_tf_buffer::detail
