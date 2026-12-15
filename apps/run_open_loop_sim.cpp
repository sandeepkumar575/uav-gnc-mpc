#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "uav_gnc/simulation/simulator.hpp"

namespace {

constexpr double kTimeEps = 1e-9;

bool in_window(double t, double t_start, double t_end) {
  return (t >= t_start - kTimeEps) && (t < t_end - kTimeEps);
}

struct ScenarioSpec {
  std::string name;
  double duration_s;
  bool start_at_hover;
  uav_gnc::CommandFn command_fn;
};

std::vector<ScenarioSpec> build_scenarios(const uav_gnc::QuadrotorModel& model) {
  const auto& params = model.params();
  const double mg = params.mass_kg * params.gravity_mps2;
  const double w_hover = model.hover_motor_speed();

  return {
      {"hover", 3.0, true,
       [w_hover](double /*t*/, const uav_gnc::QuadrotorState&) {
         return uav_gnc::MotorCommand{uav_gnc::Vec4::Constant(w_hover)};
       }},

      {"free_fall", 2.0, false,
       [](double /*t*/, const uav_gnc::QuadrotorState&) {
         return uav_gnc::MotorCommand{uav_gnc::Vec4::Zero()};
       }},

      {"vertical_climb", 3.0, true,
       [&model, mg](double /*t*/, const uav_gnc::QuadrotorState&) {
         return uav_gnc::MotorCommand{
             model.wrench_to_motor_speeds(1.25 * mg, uav_gnc::Vec3::Zero())};
       }},

      {"roll_doublet", 3.0, true,
       [&model, mg](double t, const uav_gnc::QuadrotorState&) {
         uav_gnc::Vec3 tau = uav_gnc::Vec3::Zero();
         if (in_window(t, 0.5, 0.8)) {
           tau.x() = 0.04;
         } else if (in_window(t, 0.8, 1.1)) {
           tau.x() = -0.04;
         }
         return uav_gnc::MotorCommand{model.wrench_to_motor_speeds(mg, tau)};
       }},

      {"pitch_doublet", 3.0, true,
       [&model, mg](double t, const uav_gnc::QuadrotorState&) {
         uav_gnc::Vec3 tau = uav_gnc::Vec3::Zero();
         if (in_window(t, 0.5, 0.8)) {
           tau.y() = 0.04;
         } else if (in_window(t, 0.8, 1.1)) {
           tau.y() = -0.04;
         }
         return uav_gnc::MotorCommand{model.wrench_to_motor_speeds(mg, tau)};
       }},

      {"yaw_doublet", 3.0, true,
       [&model, mg](double t, const uav_gnc::QuadrotorState&) {
         uav_gnc::Vec3 tau = uav_gnc::Vec3::Zero();
         if (in_window(t, 0.5, 0.8)) {
           tau.z() = 0.015;
         } else if (in_window(t, 0.8, 1.1)) {
           tau.z() = -0.015;
         }
         return uav_gnc::MotorCommand{model.wrench_to_motor_speeds(mg, tau)};
       }},

      {"coupled_manoeuvre", 4.0, true,
       [&model, mg](double t, const uav_gnc::QuadrotorState&) {
         double thrust = mg;
         uav_gnc::Vec3 tau = uav_gnc::Vec3::Zero();
         if (in_window(t, 0.4, 0.8)) {
           thrust = 1.15 * mg;
           tau = uav_gnc::Vec3(0.03, 0.025, 0.01);
         } else if (in_window(t, 0.8, 1.2)) {
           thrust = 1.0 * mg;
           tau = uav_gnc::Vec3(-0.03, -0.025, -0.01);
         }
         return uav_gnc::MotorCommand{model.wrench_to_motor_speeds(thrust, tau)};
       }},
  };
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_dir = "logs/cpp";
  std::string target_scenario = "all";
  double dt = 0.002;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--out-dir" && i + 1 < argc) {
      out_dir = argv[++i];
    } else if (arg == "--scenario" && i + 1 < argc) {
      target_scenario = argv[++i];
    } else if (arg == "--dt" && i + 1 < argc) {
      dt = std::stod(argv[++i]);
    } else {
      std::cerr << "Usage: run_open_loop_sim [--out-dir DIR] [--scenario NAME|all] [--dt SEC]\n";
      return 1;
    }
  }

  const uav_gnc::QuadrotorModel model;
  const uav_gnc::OpenLoopSimulator sim(model);
  const double w_hover = model.hover_motor_speed();
  const auto scenarios = build_scenarios(model);

  int ran_count = 0;
  for (const auto& sc : scenarios) {
    if (target_scenario != "all" && target_scenario != sc.name) {
      continue;
    }

    uav_gnc::QuadrotorState init_state{};
    if (sc.start_at_hover) {
      init_state.motor_speeds_radps = uav_gnc::Vec4::Constant(w_hover);
    }

    const uav_gnc::SimConfig cfg{dt, sc.duration_s, 1};
    const auto records = sim.run(init_state, cfg, sc.command_fn);

    const std::filesystem::path csv_path = std::filesystem::path(out_dir) / (sc.name + ".csv");
    uav_gnc::write_sim_csv(csv_path.string(), records);
    std::cout << "Wrote " << records.size() << " samples to " << csv_path.string() << '\n';
    ++ran_count;
  }

  if (ran_count == 0) {
    std::cerr << "Unknown scenario: " << target_scenario << '\n';
    return 1;
  }
  return 0;
}
