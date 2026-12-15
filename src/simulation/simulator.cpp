#include "uav_gnc/simulation/simulator.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "uav_gnc/common/quaternion.hpp"

namespace uav_gnc {

OpenLoopSimulator::OpenLoopSimulator(const QuadrotorModel& model) : model_(model) {}

std::vector<SimRecord> OpenLoopSimulator::run(const QuadrotorState& initial_state,
                                              const SimConfig& config,
                                              const CommandFn& command_fn,
                                              const DisturbanceFn& disturbance_fn) const {
  if (config.dt <= 0.0) {
    throw std::invalid_argument("SimConfig.dt must be strictly positive");
  }
  if (config.duration_s < 0.0) {
    throw std::invalid_argument("SimConfig.duration_s must be non-negative");
  }
  if (config.log_decimation < 1) {
    throw std::invalid_argument("SimConfig.log_decimation must be >= 1");
  }
  if (!command_fn) {
    throw std::invalid_argument("command_fn must be callable");
  }

  const int num_steps = static_cast<int>(std::llround(config.duration_s / config.dt));
  std::vector<SimRecord> records;
  records.reserve(static_cast<std::size_t>(num_steps / config.log_decimation) + 2);

  QuadrotorState state = initial_state;
  for (int k = 0; k < num_steps; ++k) {
    const double t = static_cast<double>(k) * config.dt;
    const MotorCommand cmd = command_fn(t, state);
    const Disturbance dist = disturbance_fn ? disturbance_fn(t, state) : Disturbance{};

    if (k % config.log_decimation == 0) {
      records.push_back(SimRecord{t, state, cmd});
    }

    state = model_.step(state, cmd, config.dt, dist);
  }

  const double t_final = static_cast<double>(num_steps) * config.dt;
  records.push_back(SimRecord{t_final, state, command_fn(t_final, state)});
  return records;
}

void write_sim_csv(const std::string& file_path, const std::vector<SimRecord>& records) {
  const std::filesystem::path out_path(file_path);
  if (out_path.has_parent_path()) {
    std::filesystem::create_directories(out_path.parent_path());
  }

  std::ofstream out(out_path);
  if (!out.is_open()) {
    throw std::runtime_error("Failed to open output CSV file: " + file_path);
  }

  out << "t,px,py,pz,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,m1,m2,m3,m4,roll,pitch,yaw\n";
  out << std::setprecision(15);

  for (const auto& rec : records) {
    const auto& s = rec.state;
    const Vec3 rpy = quat_to_euler_zyx(s.attitude_nb);
    out << rec.time_s << ','
        << s.position_ned.x() << ',' << s.position_ned.y() << ',' << s.position_ned.z() << ','
        << s.velocity_ned.x() << ',' << s.velocity_ned.y() << ',' << s.velocity_ned.z() << ','
        << s.attitude_nb.w() << ',' << s.attitude_nb.x() << ',' << s.attitude_nb.y() << ',' << s.attitude_nb.z() << ','
        << s.angular_velocity_frd.x() << ',' << s.angular_velocity_frd.y() << ',' << s.angular_velocity_frd.z() << ','
        << s.motor_speeds_radps(0) << ',' << s.motor_speeds_radps(1) << ','
        << s.motor_speeds_radps(2) << ',' << s.motor_speeds_radps(3) << ','
        << rpy.x() << ',' << rpy.y() << ',' << rpy.z() << '\n';
  }
}

}  // namespace uav_gnc
