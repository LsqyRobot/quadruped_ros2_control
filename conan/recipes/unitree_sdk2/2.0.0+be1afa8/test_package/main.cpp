#include <unitree/robot/channel/channel_factory.hpp>

#include <cstdio>

int main() {
  auto* factory = unitree::robot::ChannelFactory::Instance();
  // Init on loopback creates a CycloneDDS participant, forcing the linker to
  // pull in libunitree_sdk2.a, libddscxx.so.0 and libddsc.so.0.
  factory->Init(0, "lo");
  std::printf("unitree_sdk2 ChannelFactory Init/Release OK\n");
  factory->Release();
  return 0;
}
