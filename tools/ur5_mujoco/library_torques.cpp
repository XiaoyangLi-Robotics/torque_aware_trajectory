// This library's torques for motion states read from standard input, for
// compare.py to hold against MuJoCo's.
//
//   library_torques URDF LIMITS_YAML MASS_KG LINK COM_Z_M INERTIA_KG_M2
//
// In: one state a line, positions, velocities and accelerations, in the
// order of the joint names. Out: the joint names, then one line of torques
// for each state, with every digit a double has.
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

#include "tat/robot_model.hpp"

int main(int argc, char **argv) {
  if (argc != 7) {
    std::cerr << "usage: library_torques URDF LIMITS_YAML MASS_KG LINK "
                 "COM_Z_M INERTIA_KG_M2\n";
    return 2;
  }
  tat::Payload payload;
  payload.mass_kg = std::stod(argv[3]);
  payload.link = argv[4];
  payload.center_of_mass = {0.0, 0.0, std::stod(argv[5])};
  // The library takes the inertia per kilogram.
  if (payload.mass_kg > 0.0)
    payload.inertia_per_kg =
        Eigen::Matrix3d::Identity() * (std::stod(argv[6]) / payload.mass_kg);
  const tat::RobotModel arm(argv[1], tat::Limits::fromYaml(argv[2]), payload);

  for (const std::string &name : arm.jointNames()) std::cout << name << ' ';
  std::cout << '\n'
            << std::setprecision(std::numeric_limits<double>::max_digits10);

  const int dof = arm.dof();
  Eigen::VectorXd state(3 * dof);
  while (true) {
    for (int i = 0; i < state.size(); ++i)
      if (!(std::cin >> state[i])) return i == 0 && std::cin.eof() ? 0 : 1;
    const Eigen::VectorXd torque = arm.inverseDynamics(
        state.head(dof), state.segment(dof, dof), state.tail(dof));
    for (int i = 0; i < dof; ++i) std::cout << torque[i] << ' ';
    std::cout << '\n';
  }
}
