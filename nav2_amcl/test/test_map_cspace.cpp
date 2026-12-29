// Copyright (c) 2026 Open Navigation LLC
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

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "gtest/gtest.h"
#include "nav2_amcl/map/map.hpp"

TEST(MapCspaceTest, distanceToClosestObstacle)
{
  map_t * map = map_alloc();
  map->scale = 1.0;
  map->size_x = 20;
  map->size_y = 20;
  map->cells = static_cast<map_cell_t *>(calloc(map->size_x * map->size_y, sizeof(map_cell_t)));
  for (int i = 0; i < map->size_x * map->size_y; i++) {
    map->cells[i].occ_state = -1;
  }

  // The first obstacle is close enough to compete with the second one for the cells in between
  const int obstacles[2][2] = {{5, 10}, {12, 10}};
  for (const auto & obstacle : obstacles) {
    map->cells[MAP_INDEX(map, obstacle[0], obstacle[1])].occ_state = +1;
  }

  const double max_occ_dist = 8.0;
  map_update_cspace(map, max_occ_dist);

  for (int j = 0; j < map->size_y; j++) {
    for (int i = 0; i < map->size_x; i++) {
      double expected = max_occ_dist;
      for (const auto & obstacle : obstacles) {
        expected = std::min(expected, std::hypot(i - obstacle[0], j - obstacle[1]));
      }
      EXPECT_NEAR(map->cells[MAP_INDEX(map, i, j)].occ_dist, expected, 1e-4)
        << "at cell " << i << ", " << j;
    }
  }

  map_free(map);
}
