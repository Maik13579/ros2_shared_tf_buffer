// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER_TEST__ENVIRONMENT_HPP_
#define SHARED_TF_BUFFER_TEST__ENVIRONMENT_HPP_
#include <cstdlib>
#include <map>
#include <optional>
#include <string>

namespace shared_tf_buffer_test
{
class Environment
{
public:
  Environment()
  {
    for (const auto * name : {"SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "SHARED_TF_BUFFER_STATIC_ONLY",
        "SHARED_TF_BUFFER_USE_SIM_TIME", "SHARED_TF_BUFFER_TF_TOPIC", "SHARED_TF_BUFFER_TF_STATIC_TOPIC"})
    {
      const auto * previous = std::getenv(name);
      saved_[name] = previous ? std::optional<std::string>(previous) : std::nullopt;
      unsetenv(name);
    }
  }
  ~Environment()
  {
    for (const auto & entry : saved_) {
      if (entry.second) {setenv(entry.first.c_str(), entry.second->c_str(), 1);} else {
        unsetenv(entry.first.c_str());
      }
    }
  }
  void set(const std::string & name, const std::string & value)
  {
    setenv(name.c_str(), value.c_str(), 1);
  }
private:
  std::map<std::string, std::optional<std::string>> saved_;
};
}  // namespace shared_tf_buffer_test
#endif
