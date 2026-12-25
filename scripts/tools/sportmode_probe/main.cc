// Read-only verification probe for Unitree Go2 rt/sportmodestate.
// Prints the base position and velocity published by unitree_mujoco's Go2Bridge.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <thread>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>

using namespace unitree::robot;

static std::mutex g_mutex;
static std::atomic<int> g_count{0};
static float g_pos[3] = {0, 0, 0};
static float g_vel[3] = {0, 0, 0};
static float g_quat[4] = {0, 0, 0, 0};

static void Handler(const void* msg) {
  const auto* s = static_cast<const unitree_go::msg::dds_::SportModeState_*>(msg);
  std::lock_guard<std::mutex> lk(g_mutex);
  for (int i = 0; i < 3; ++i) {
    g_pos[i] = s->position()[i];
    g_vel[i] = s->velocity()[i];
  }
  for (int i = 0; i < 4; ++i) g_quat[i] = s->imu_state().quaternion()[i];
  g_count.fetch_add(1);
}

int main(int argc, char** argv) {
  double seconds = (argc > 1) ? std::atof(argv[1]) : 10.0;
  int domain = (argc > 2) ? std::atoi(argv[2]) : 1;
  const char* iface = (argc > 3) ? argv[3] : "lo";

  ChannelFactory::Instance()->Init(domain, iface);
  ChannelSubscriber<unitree_go::msg::dds_::SportModeState_> sub("rt/sportmodestate");
  sub.InitChannel(Handler);

  std::printf("[sportmode] listening on rt/sportmodestate domain=%d iface=%s for %.1fs\n",
              domain, iface, seconds);
  std::fflush(stdout);
  const auto t0 = std::chrono::steady_clock::now();
  int last_count = 0;
  while (true) {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (t >= seconds) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::lock_guard<std::mutex> lk(g_mutex);
    const int c = g_count.load();
    if (c != last_count || t < 1.1) {
      std::printf("[sportmode] t=%5.1fs msgs=%d pos=[%+.3f,%+.3f,%+.3f] vel=[%+.3f,%+.3f,%+.3f] quat=[%+.3f,%+.3f,%+.3f,%+.3f]\n",
                  t, c, g_pos[0], g_pos[1], g_pos[2], g_vel[0], g_vel[1], g_vel[2],
                  g_quat[0], g_quat[1], g_quat[2], g_quat[3]);
      std::fflush(stdout);
    }
    last_count = c;
  }
  // The probe is read-only and short-lived. Skip the CycloneDDS-C++ teardown
  // here: its process-exit destructor can assert after many rapid invocations.
  // Flush the captured result and leave without running static destructors.
  std::printf("[sportmode] done: total_msgs=%d\n", g_count.load());
  std::fflush(stdout);
  std::_Exit(g_count.load() > 0 ? 0 : 2);
}
