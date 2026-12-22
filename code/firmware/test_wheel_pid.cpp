// Prints controller outputs for a fixed input sequence; the Python test compares them.
#include <cmath>
#include <cstdio>
#include "wheel_pid.hpp"

int main() {
  WheelPid pid(1.0f, 5.6f, 0.02f, 0.01f, 12.0f, 0.02f);
  for (int k = 0; k < 400; ++k) {
    const float target = k < 200 ? 30.0f : 10.0f;
    const float measured = 15.0f * (1.0f - std::exp(-k / 40.0f)) + std::sin(k * 0.3f);
    std::printf("%.5f\n", pid.update(target, measured, 0.1f * target));
  }
}
