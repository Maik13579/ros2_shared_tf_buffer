// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "configuration.hpp"
#include "environment.hpp"
#include <gtest/gtest.h>

namespace shared_tf_buffer_test
{
using shared_tf_buffer::detail::Configuration;
TEST(Configuration, Defaults)
{
  Environment environment;
  const auto config = Configuration::from_environment();
  EXPECT_EQ(config.cache_time, std::chrono::seconds(10));
  EXPECT_FALSE(config.static_only);
  EXPECT_FALSE(config.use_sim_time);
  EXPECT_EQ(config.tf_topic, "/tf");
  EXPECT_EQ(config.tf_static_topic, "/tf_static");
}

TEST(Configuration, ParsesSettings)
{
  Environment environment;
  environment.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "0.125");
  environment.set("SHARED_TF_BUFFER_STATIC_ONLY", "TRUE");
  environment.set("SHARED_TF_BUFFER_USE_SIM_TIME", "1");
  environment.set("SHARED_TF_BUFFER_TF_TOPIC", "/robot/tf");
  environment.set("SHARED_TF_BUFFER_TF_STATIC_TOPIC", "/robot/tf_static");
  const auto config = Configuration::from_environment();
  EXPECT_EQ(config.cache_time, std::chrono::milliseconds(125));
  EXPECT_TRUE(config.static_only);
  EXPECT_TRUE(config.use_sim_time);
  EXPECT_EQ(config.tf_topic, "/robot/tf");
  EXPECT_EQ(config.tf_static_topic, "/robot/tf_static");
}

TEST(Configuration, RejectsInvalidDurations)
{
  Environment environment;
  for (const auto * text : {"", "0", "-1", "nan", "inf", "1e100", "1e-12", "1s", " 1"}) {
    SCOPED_TRACE(text);
    environment.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", text);
    EXPECT_THROW(Configuration::from_environment(), std::invalid_argument);
  }
}

TEST(Configuration, RejectsInvalidBooleansAndTopics)
{
  Environment environment;
  for (const auto * name : {"SHARED_TF_BUFFER_STATIC_ONLY", "SHARED_TF_BUFFER_USE_SIM_TIME"}) {
    environment.set(name, "yes");
    EXPECT_THROW(Configuration::from_environment(), std::invalid_argument);
    environment.set(name, "false");
  }
  for (const auto * name : {"SHARED_TF_BUFFER_TF_TOPIC", "SHARED_TF_BUFFER_TF_STATIC_TOPIC"}) {
    for (const auto * text : {"", "relative", "/bad topic", "/bad//topic", "/123bad"}) {
      environment.set(name, text);
      EXPECT_THROW(Configuration::from_environment(), std::invalid_argument);
    }
    environment.set(name, "/tf");
  }
}
}  // namespace shared_tf_buffer_test
