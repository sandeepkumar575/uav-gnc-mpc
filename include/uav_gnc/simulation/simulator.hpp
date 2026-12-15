#pragma once

#include <functional>
#include <string>
#include <vector>

#include "uav_gnc/dynamics/quadrotor_model.hpp"

namespace uav_gnc {

struct SimConfig {
  double dt = 0.002;           ///< Fixed integration step [s] (default 500 Hz)
  double duration_s = 3.0;     ///< Total simulation duration [s]
  int log_decimation = 1;      ///< Record every N-th step (1 = record every step)
};

struct SimRecord {
  double time_s = 0.0;
  QuadrotorState state{};
  MotorCommand command{};
};

using CommandFn = std::function<MotorCommand(double, const QuadrotorState&)>;
using DisturbanceFn = std::function<Disturbance(double, const QuadrotorState&)>;

/**
 * @brief Deterministic fixed-step open-loop simulator for the 6-DOF quadrotor plant.
 */
class OpenLoopSimulator {
 public:
  explicit OpenLoopSimulator(const QuadrotorModel& model);

  std::vector<SimRecord> run(const QuadrotorState& initial_state,
                             const SimConfig& config,
                             const CommandFn& command_fn,
                             const DisturbanceFn& disturbance_fn = nullptr) const;

 private:
  QuadrotorModel model_;
};

/**
 * @brief Writes simulation records to CSV with full double precision (15 significant digits).
 */
void write_sim_csv(const std::string& file_path, const std::vector<SimRecord>& records);

}  // namespace uav_gnc
