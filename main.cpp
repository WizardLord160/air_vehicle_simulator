#include <iostream>
#include <Eigen/Dense>

/*
State indices

Position: 0-2 (x, y, z)
Velocity: 3-5 (u, v, w)
Orientation: 6-9 (roll, pitch, yaw, quarternion)
Angular Rates: 10-12 (roll, pitch, yaw rates)
*/
using State = Eigen::Matrix<double, 13, 1>;

State computeDynamics(double t, const State& state) {
  State state_dot = State::Zero();
  // State dot positions are state velocities
  state_dot[0] = state[3]; // x
  state_dot[1] = state[4]; // y
  state_dot[2] = state[5]; // z
  // State dot velocities are state accelerations
  state_dot[3] = 0.0; // u
  state_dot[4] = 0.0; // v
  state_dot[5] = 9.81; // w: gravity constant
  // Set up quarternion math
  double q_w = state[6]; // Real scalar
  double q_x = state[7]; // Imaginary parts
  double q_y = state[8];
  double q_z = state[9];
  double p = state[10]; // Roll rate
  double q = state[11]; // Pitch rate
  double r = state[12]; // Yaw rate
  // Quaternion derivatives based on angular rates
  state_dot[6] = 0.5 * (-p * q_x - q * q_y - r * q_z);
  state_dot[7] = 0.5 * (p * q_w + r * q_y - q * q_z);
  state_dot[8] = 0.5 * (q * q_w - r * q_x + p * q_z);
  state_dot[9] = 0.5 * (r * q_w + q * q_x - p * q_y);
  // Angular accelerations
  state_dot[10] = 0.0;
  state_dot[11] = 0.0;
  state_dot[12] = 0.0;
  return state_dot;
}

State rk4(double t, const State& state, double dt) {
  State k1 = computeDynamics(t, state);
  State k2 = computeDynamics(t + 0.5 * dt, state + 0.5 * dt * k1);
  State k3 = computeDynamics(t + 0.5 * dt, state + 0.5 * dt * k2);
  State k4 = computeDynamics(t + dt, state + dt * k3);
  State newState = state + dt/6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
  // Normalize quarternion
  newState.segment<4>(6).normalize();
  return newState;
}

int main() {
  State state = State::Zero();
  // Quaternion must be non-zero
  state[6] = 1.0;
  // Initial roll rate, radians per sec.
  state[10] = 3.14159; // Half roll a sec.

  // Time
  double time = 0.0;
  const double dt = 0.01;

  for (int i = 0; i < 100; ++i) {
    state = rk4(time, state, dt);
    time += dt;
  }
  std::cout << "P : " << state[0] << ' ' << state[1] << ' ' << state[2] << '\n';
  std::cout << "V : " << state[3] << ' ' << state[4] << ' ' << state[5] << '\n';
  std::cout << "O : " << state[6] << ' ' << state[7] << ' ' << state[8] << ' ' << state[8] << '\n';
  return 0;
}