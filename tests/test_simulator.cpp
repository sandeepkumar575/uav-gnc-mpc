#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "uav_gnc/simulation/simulator.hpp"

namespace {

TEST(SimulatorTest, RunsExpectedStepsAndWritesValidCsv) {
  const uav_gnc::QuadrotorModel model;
  const uav_gnc::OpenLoopSimulator sim(model);
  const double w_hover = model.hover_motor_speed();

  uav_gnc::QuadrotorState init_state{};
  init_state.motor_speeds_radps = uav_gnc::Vec4::Constant(w_hover);

  const uav_gnc::SimConfig cfg{0.01, 0.5, 1};
  const auto records = sim.run(
      init_state, cfg,
      [w_hover](double /*t*/, const uav_gnc::QuadrotorState&) {
        return uav_gnc::MotorCommand{uav_gnc::Vec4::Constant(w_hover)};
      });

  ASSERT_EQ(records.size(), 51u);
  EXPECT_DOUBLE_EQ(records.front().time_s, 0.0);
  EXPECT_NEAR(records.back().time_s, 0.5, 1e-12);
  EXPECT_LT(records.back().state.position_ned.norm(), 1e-11);

  const std::filesystem::path tmp_csv =
      std::filesystem::temp_directory_path() / "uav_gnc_test_simulator.csv";
  uav_gnc::write_sim_csv(tmp_csv.string(), records);

  std::ifstream in(tmp_csv);
  ASSERT_TRUE(in.is_open());

  std::string header;
  ASSERT_TRUE(std::getline(in, header));
  EXPECT_EQ(header, "t,px,py,pz,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,m1,m2,m3,m4,roll,pitch,yaw");

  int data_rows = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty()) {
      ++data_rows;
    }
  }
  EXPECT_EQ(data_rows, 51);

  std::filesystem::remove(tmp_csv);
}

}  // namespace
