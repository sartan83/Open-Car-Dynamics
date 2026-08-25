// Copyright 2026 Simon Sagmeister
// Reference trace + step timing generator for the Java migration (phase 0).
//
// Instantiates the PoC model combination
//   DrivetrainFx + PT1 steering actuator + single track vehicle dynamics
//   with a linear tire model and the default aerodynamics model
// and writes the resulting trajectory to stdout as CSV so that the Java
// implementation can be compared against it step by step.

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>

#include "ocd_aerodynamics_models_cpp/default.hpp"
#include "ocd_drivetrain_fx_cpp/drivetrain_fx_model.hpp"
#include "ocd_steering_actuator_pt1_cpp/steering_actuator_pt1_model.hpp"
#include "ocd_tire_models_cpp/linear.hpp"
#include "ocd_vehicle_dynamics_single_track_cpp/vehicle_dynamics_model.hpp"
#include "ocd_vehicle_model_cpp/vehicle_model.hpp"

using VehicleDynamics = tam::ocd::vehicle_dynamics::VehicleDynamicsSingleTrackModel<
  tam::ocd::tire_models::Linear, tam::ocd::aerodynamics::DefaultAerodynamicsModel>;
using Vehicle = tam::ocd::VehicleModel<
  tam::ocd::drivetrain::DrivetrainFxModel, tam::ocd::steering_actuator::PT1SteeringActuatorModel,
  VehicleDynamics>;

namespace
{
constexpr double kStepSize = 0.0008;
constexpr int kTraceSteps = 12500;
constexpr int kTraceStride = 25;
constexpr int kTimingWarmup = 20000;
constexpr int kTimingSteps = 200000;

// Deterministic excitation shared with the Java implementation.
double steering_input(int step) { return 0.02 * std::sin(2.0 * M_PI * 0.5 * step * kStepSize); }
double fx_input(int step)
{
  return 4000.0 + 2000.0 * std::sin(2.0 * M_PI * 0.2 * step * kStepSize);
}

void configure(Vehicle * model)
{
  auto params = model->get_param_manager();
  params->set_value("integration_step_size_s", kStepSize);
  params->set_value("initial_state.vehicle_dynamics.v_x_mps", 0.0);
  params->set_value("initial_state.drivetrain.omega_FL_radps", 0.0);
  params->set_value("initial_state.drivetrain.omega_FR_radps", 0.0);
  params->set_value("initial_state.drivetrain.omega_rear_axle_radps", 0.0);
  // The default linear tire coefficients are placeholders; use stiffnesses that keep the
  // fixed step size stable so that the trace is meaningful for a parity comparison.
  for (std::string const & wheel : {"front_left", "front_right", "rear_left", "rear_right"}) {
    params->set_value("vehicle_dynamics_single_track.z.tire_model." + wheel + ".C_sx", 15.0);
    params->set_value("vehicle_dynamics_single_track.z.tire_model." + wheel + ".C_alpha", 12.0);
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  bool timing_only = argc > 1 && std::string(argv[1]) == "--timing";

  Vehicle model;
  configure(&model);
  model.reset();

  if (!timing_only) {
    std::printf(
      "step,x_m,y_m,psi_rad,v_x_mps,v_y_mps,psi_dot_radps,omega_fl,omega_fr,omega_rl,omega_rr,"
      "delta_fl,a_x,a_y,fx_fl,fy_fl,fz_fl\n");
  }

  for (int step = 0; step < kTraceSteps; ++step) {
    model.set_drivetrain_input(fx_input(step));
    model.set_steering_input({steering_input(step)});
    model.step();
    if (timing_only || step % kTraceStride != 0) continue;
    auto const out = model.get_vehicle_model_output();
    auto const & vd = out.vehicle_dynamics_output;
    std::printf(
      "%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,"
      "%.17g,%.17g\n",
      step, vd.position_m.x, vd.position_m.y, vd.orientation_rad.z, vd.velocity_mps.x,
      vd.velocity_mps.y, vd.angular_velocity_radps.z, out.wheel_speeds_radps.front_left,
      out.wheel_speeds_radps.front_right, out.wheel_speeds_radps.rear_left,
      out.wheel_speeds_radps.rear_right, out.steering_angle_per_wheel_rad.front_left,
      vd.acceleration_mps2.x, vd.acceleration_mps2.y,
      vd.longitudinal_tire_force_tire_frame_per_wheel_N.front_left,
      vd.lateral_tire_force_tire_frame_per_wheel_N.front_left,
      vd.vertical_tire_force_per_wheel_N.front_left);
  }

  if (!timing_only) return 0;

  // Timing run: reset to the same initial conditions and measure the step function.
  Vehicle timed_model;
  configure(&timed_model);
  timed_model.reset();

  for (int step = 0; step < kTimingWarmup; ++step) {
    timed_model.set_drivetrain_input(fx_input(step));
    timed_model.set_steering_input({steering_input(step)});
    timed_model.step();
  }

  std::vector<double> samples;
  samples.reserve(kTimingSteps);
  for (int step = 0; step < kTimingSteps; ++step) {
    timed_model.set_drivetrain_input(fx_input(step));
    timed_model.set_steering_input({steering_input(step)});
    auto const t0 = std::chrono::steady_clock::now();
    timed_model.step();
    auto const t1 = std::chrono::steady_clock::now();
    samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
  }

  std::sort(samples.begin(), samples.end());
  double sum = 0.0;
  for (double s : samples) sum += s;
  auto quantile = [&samples](double q) {
    return samples[static_cast<std::size_t>(q * (samples.size() - 1))];
  };
  std::printf("samples: %zu\n", samples.size());
  std::printf("mean_us: %.3f\n", sum / samples.size());
  std::printf("p50_us: %.3f\n", quantile(0.5));
  std::printf("p99_us: %.3f\n", quantile(0.99));
  std::printf("p999_us: %.3f\n", quantile(0.999));
  std::printf("max_us: %.3f\n", samples.back());
  return 0;
}
