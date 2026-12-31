// Copyright (c) 2022 Samsung Research America, @artofnothingness Alexey Budyakov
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

#include "nav2_mppi_controller/tools/noise_generator.hpp"

#include <memory>
#include <mutex>

namespace mppi
{

void NoiseGenerator::initialize(
  mppi::models::OptimizerSettings & settings, bool is_holonomic,
  const std::string & name, ParametersHandler * param_handler)
{
  settings_ = settings;
  is_holonomic_ = is_holonomic;
  active_ = true;

  setDistributions();

  auto getParam = param_handler->getParamGetter(name);
  getParam(regenerate_noises_, "regenerate_noises", false, ParameterType::Static);

  if (regenerate_noises_) {
    noise_thread_ = std::thread(std::bind(&NoiseGenerator::noiseThread, this));
  } else {
    generateNoisedControls();
  }
}

void NoiseGenerator::shutdown()
{
  {
    std::unique_lock<std::mutex> guard(noise_lock_);
    active_ = false;
    ready_ = true;
  }
  noise_cond_.notify_all();
  if (noise_thread_.joinable()) {
    noise_thread_.join();
  }
}

void NoiseGenerator::generateNextNoises()
{
  // Trigger the thread to run in parallel to this iteration
  // to generate the next iteration's noises (if applicable).
  {
    std::unique_lock<std::mutex> guard(noise_lock_);
    ready_ = true;
  }
  noise_cond_.notify_all();
}

void NoiseGenerator::setNoisedControls(
  models::State & state,
  const models::ControlSequence & control_sequence)
{
  std::unique_lock<std::mutex> guard(noise_lock_);

  state.cvx = noises_vx_.rowwise() + control_sequence.vx.transpose();
  state.cvy = noises_vy_.rowwise() + control_sequence.vy.transpose();
  state.cwz = noises_wz_.rowwise() + control_sequence.wz.transpose();
}

void NoiseGenerator::reset(mppi::models::OptimizerSettings & settings, bool is_holonomic)
{
  // Recompute the noises on reset, initialization, and fallback
  {
    std::unique_lock<std::mutex> guard(noise_lock_);
    settings_ = settings;
    is_holonomic_ = is_holonomic;

    setDistributions();
    noises_vx_.setZero(settings_.batch_size, settings_.time_steps);
    noises_vy_.setZero(settings_.batch_size, settings_.time_steps);
    noises_wz_.setZero(settings_.batch_size, settings_.time_steps);
    ready_ = true;
  }

  if (regenerate_noises_) {
    noise_cond_.notify_all();
  } else {
    generateNoisedControls();
  }
}

void NoiseGenerator::noiseThread()
{
  std::unique_lock<std::mutex> guard(noise_lock_);
  do {
    noise_cond_.wait(guard, [this]() {return ready_;});
    ready_ = false;
    generateNoisedControls();
  } while (active_);
}

void NoiseGenerator::setDistributions()
{
  // Acceleration noise is drawn as the velocity change that it causes in one time step
  auto step_std = [this](float velocity_std, float accel_std) {
      return accel_std > 0.0f ? accel_std * settings_.model_dt : velocity_std;
    };
  const auto & vel = settings_.sampling_std;
  const auto & accel = settings_.accel_sampling_std;
  ndistribution_vx_ = std::normal_distribution(0.0f, step_std(vel.vx, accel.vx));
  ndistribution_vy_ = std::normal_distribution(0.0f, step_std(vel.vy, accel.vy));
  ndistribution_wz_ = std::normal_distribution(0.0f, step_std(vel.wz, accel.wz));
}

void NoiseGenerator::generateNoisedControls()
{
  auto & s = settings_;
  auto generate = [&](
    Eigen::ArrayXXf & noises, std::normal_distribution<float> & distribution, float accel_std) {
      noises = Eigen::ArrayXXf::NullaryExpr(
        s.batch_size, s.time_steps, [&]() {return distribution(generator_);});
      if (accel_std > 0.0f) {
        // Integrate the noise on the acceleration into noise on the velocity
        for (Eigen::Index i = 1; i < noises.cols(); ++i) {
          noises.col(i) += noises.col(i - 1);
        }
      }
    };

  generate(noises_vx_, ndistribution_vx_, s.accel_sampling_std.vx);
  generate(noises_wz_, ndistribution_wz_, s.accel_sampling_std.wz);
  if (is_holonomic_) {
    generate(noises_vy_, ndistribution_vy_, s.accel_sampling_std.vy);
  }
}

}  // namespace mppi
