// Copyright 2026 Navigation2 Contributors
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <limits>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/physics/World.hh>

#include "nav2_collision_monitor/pole_tracker.hpp"
#include "nav2_collision_monitor/static_slowdown.hpp"
#include "nav2_collision_monitor/types.hpp"

using nav2_collision_monitor::Point;
using nav2_collision_monitor::PoleTracker;

bool run(
  const gazebo::physics::WorldPtr & world, const std::string & scenario, std::ostream & scans)
{
  auto ray = boost::dynamic_pointer_cast<gazebo::physics::RayShape>(
    world->Physics()->CreateShape("ray", gazebo::physics::CollisionPtr()));
  auto crossing = world->ModelByName("crossing");
  auto vehicle = world->ModelByName("vehicle");
  if (!vehicle || !crossing || !ray) {
    return false;
  }
  auto body = vehicle->GetLink("body");
  nav2_collision_monitor::StaticRecovery recovery;
  PoleTracker tracker;
  std::vector<double> map{4, 0.72, 0.1, 7, -0.72, 0.1, 10, 0.72, 0.1};
  if (scenario == "unmarked") {
    map[0] = 20;
  }
  if (!tracker.configure(map, 0.02, 2.0, 0.25, 3.0, 10)) {
    return false;
  }
  const double speed = scenario == "fast" ? 0.8 : 0.5;
  const nav2_collision_monitor::Velocity command{speed, 0, 0};
  const nav2_collision_monitor::StaticObstaclePolicy policy{
    speed > 0.6 ? 0.70 : 0.55, speed > 0.6 ? 1.90 : 1.75, 0.20};
  int slowed = 0;
  double lowest_moving_speed = speed;
  int recoveries = 0;
  double last_speed = speed;
  const double y = scenario == "close" ? 0.20 : 0.0;
  int baseline = 0;
  int passed = 0;
  bool stopped = false;
  bool rest = false;
  double first_stop = -1;
  std::array<float, 1440> ranges;
  bool correct = false;
  double x = scenario == "cold_start" ? 2.7 : 0.0;
  vehicle->SetWorldPose({x, y, 0.08, 0, 0, 0});
  vehicle->SetLinearVel({scenario == "cold_start" ? 0.0 : speed, 0, 0});
  for (int frame = 0; x <= 11.5 && frame < 2400; ++frame) {
    const double t = 0.04 * frame;
    // A descending load blocks the whole visible face of a previously confirmed pole.
    const bool load = scenario == "occluded";
    const double cy = load ? 0.52 :
      scenario == "crossing" ? std::max(-2.0, 1.10 - 0.6 * (t - 5.5)) : 5.0;
    const double cz = load ? std::max(0.5, 0.8 + (5.82 - t) * 0.5) : 0.5;
    const bool confirmed = tracker.confidence(0) == 1.0;
    crossing->SetWorldPose({3.70, cy, cz, 0, 0, 0});
    const double measured = vehicle->WorldLinearVel().X();
    ranges.fill(std::numeric_limits<float>::infinity());
    tracker.beginScan((frame + 1LL) * 40000000, x, y);
    nav2_collision_monitor::StopZoneResponse slowdown;
    int raw = 0, kept = 0, moving = 0, moving_kept = 0, near = 0;
    for (int beam = 0; beam < 1440; ++beam) {
      const double a = beam * 2 * M_PI / 1440;
      const double c = std::cos(a), s = std::sin(a);
      ray->SetPoints({x, y, 0.3}, {x + 10 * c, y + 10 * s, 0.3});
      double r = 10.0;
      std::string hit;
      ray->GetIntersection(r, hit);
      if (hit.empty() || r >= 10.0) {
        continue;
      }
      ranges[beam] = static_cast<float>(r);
      Point p{r * c, r * s};
      p.confirmed_static = tracker.observe(x + p.x, y + p.y) >= 1.0;
      if (p.x < -0.4 || p.x > 1.5 || std::abs(p.y) > 0.8) {
        continue;
      }
      ++raw;
      slowdown.observe(p);
      const bool keep = p.keepForCollision(policy.keep_distance);
      kept += keep;
      near += r <= policy.keep_distance;
      // Ground truth is only used to check the decision after classification.
      if (hit.find("crossing") != std::string::npos) {
        ++moving;
        moving_kept += keep;
      } else if (!keep) {
        for (int i = 0; i < 3; ++i) {
          if (hit.find("pole" + std::to_string(i + 1)) != std::string::npos) {
            passed |= 1 << i;
          }
        }
      }
    }
    scans.write(reinterpret_cast<const char *>(ranges.data()), sizeof(ranges));
    baseline += raw >= 3;
    nav2_collision_monitor::Action action{nav2_collision_monitor::DO_NOTHING, command, "", {}};
    slowdown.apply(policy, "Stop", command, kept >= 3, {}, action);
    const bool recovering = recovery.apply(
      frame * 40000000LL, command, action.action_type == nav2_collision_monitor::SLOWDOWN, action);
    stopped = action.action_type == nav2_collision_monitor::STOP;
    if (action.action_type == nav2_collision_monitor::SLOWDOWN) {
      ++slowed;
      lowest_moving_speed = std::min(lowest_moving_speed, action.req_vel.x);
    }
    const double output = action.req_vel.x;
    const double distance = std::isfinite(slowdown.distance_squared) ?
      std::sqrt(slowdown.distance_squared) : -1.0;
    if (stopped != (kept >= 3) || output < 0 || output > speed || (stopped && output != 0) ||
      output - last_speed > 0.020001 ||
      (!stopped && distance < 0 && !recovering && output != speed))
    {
      return false;
    }
    recoveries += last_speed < speed && output == speed;
    last_speed = output;
    std::cout << scenario << ',' << t << ',' << x << ',' << cy << ',' << raw << ',' << kept
              << ',' << moving << ',' << tracker.confidence(0) << ',' << tracker.confidence(1)
              << ',' << tracker.confidence(2) << ',' << stopped << ',' << distance << ','
              << speed << ',' << output << ',' << policy.keep_distance << ','
              << policy.slowdown_distance << ',' << measured << ',' << recovering << ',' << y
              << '\n';
    if (moving != moving_kept || (first_stop >= 0 && !stopped)) {
      return false;
    }
    if (stopped && first_stop < 0) {
      first_stop = x;
      correct = load ? confirmed && raw == moving && tracker.confidence(0) == 0 :
        scenario == "crossing" ? moving >= 3 && raw > moving && kept == moving :
        scenario == "close" || scenario == "fast" ? near >= 3 && tracker.confidence(0) == 1 :
        scenario == "unmarked" || scenario == "cold_start";
    }
    if (stopped && std::abs(measured) < 1e-6) {
      rest = true;
      break;
    }
    // ODE integrates a longitudinal drive force on the 80 kg body at 100 Hz.
    // Limit acceleration to 0.5 m/s² and braking to 1.0 m/s².
    for (int step = 0; step < 4; ++step) {
      const double accel = std::clamp((output - body->WorldLinearVel().X()) / 0.01, -1.0, 0.5);
      body->SetForce({80.0 * accel, 0, 0});
      world->Step(1);
    }
    x = vehicle->WorldPose().Pos().X();
  }
  if (scenario == "pass") {
    correct = !stopped && passed == 7 && x > 11.5 && recoveries == 3 &&
      lowest_moving_speed > 0 && lowest_moving_speed < 0.15;
  } else if (scenario != "unmarked" && scenario != "cold_start") {
    correct &= slowed > 0;
  }
  if (stopped) {
    correct &= rest;
  }
  std::cerr << scenario << " x=" << x << " baseline_frames=" << baseline
            << " slowdown_frames=" << slowed << " min_moving_speed=" << lowest_moving_speed
            << " braking_m=" << (stopped ? x - first_stop : 0)
            << " stop=" << stopped << (correct ? " PASS" : " FAIL") << std::endl;
  return correct && baseline > 0;
}

int main(int argc, char ** argv)
{
  if (argc != 3 || !gazebo::setupServer()) {
    return 2;
  }
  auto world = gazebo::loadWorld(argv[1]);
  if (!world) {
    gazebo::shutdown();
    return 2;
  }
  world->SetPaused(true);
  world->Run();
  std::ofstream scans(argv[2], std::ios::binary);
  std::cout << std::setprecision(10);
  std::cout << "scenario,time_s,base_x,crossing_y,raw,kept,moving,score1,score2,score3,stop,"
            << "static_distance,requested_mps,output_mps,keep_distance,slowdown_distance,"
            << "measured_mps,recovery,base_y\n";
  bool ok = true;
  for (const auto & name : {"pass", "crossing", "occluded", "close", "fast", "unmarked",
      "cold_start"})
  {
    ok &= run(world, name, scans);
  }
  world->Stop();
  gazebo::shutdown();
  return ok && scans.good() ? 0 : 1;
}
