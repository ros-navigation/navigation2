// Copyright (c) 2026 Anubhav Kalita (nixnord)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <memory>

#include "gtest/gtest.h"
#include "nav2_amcl/pf/pf.hpp"
#include "nav2_amcl/portable_utils.hpp"

TEST(PfResample, SkipsZeroWeightsAtExactBoundary)
{
  constexpr int count = 5;
  std::unique_ptr<pf_t, decltype(& pf_free)> pf(
    pf_alloc(count, count, 0.0, 0.0, nullptr), pf_free);
  ASSERT_NE(pf, nullptr);
  pf->w_slow = pf->w_fast = 1.0;

  // The first draw checks recovery. Make the second draw an exact CDF boundary.
  constexpr int seed = 42;
  srand48(seed);
  (void)drand48();
  const double boundary = drand48();
  ASSERT_GT(boundary, 0.0);
  ASSERT_LT(boundary, 1.0);

  const double weights[count] = {0.0, boundary, 0.0, 1.0 - boundary, 0.0};
  auto & input = pf->sets[pf->current_set];
  input.sample_count = count;
  for (int i = 0; i < count; ++i) {
    input.samples[i].pose = {{static_cast<double>(i), 0.0, 0.0}};
    input.samples[i].weight = weights[i];
  }

  srand48(seed);
  pf_update_resample(pf.get(), nullptr);

  const auto & output = pf->sets[pf->current_set];
  ASSERT_EQ(output.sample_count, count);
  EXPECT_DOUBLE_EQ(output.samples[0].pose.v[0], 3.0);
  for (int i = 0; i < count; ++i) {
    const double x = output.samples[i].pose.v[0];
    EXPECT_TRUE(x == 1.0 || x == 3.0);
    EXPECT_DOUBLE_EQ(output.samples[i].weight, 1.0 / count);
  }
}
