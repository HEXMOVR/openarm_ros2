#include <openarm/can/socket/openarm.hpp>

#include <iostream>

int main() {
  // Compile/link smoke test only. No CAN interface is opened in the container.
  std::cout << "OpenArmCAN C++ consumer linked successfully" << std::endl;
  return 0;
}
