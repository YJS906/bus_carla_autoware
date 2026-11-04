// Isolated CARLA Traffic Manager server; the bridge remains the sole world ticker.
#include <carla/client/Client.h>
#include <carla/trafficmanager/TrafficManager.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <thread>
namespace { volatile std::sig_atomic_t running = 1; void stop(int) { running = 0; } }
int main(int argc, char **argv) {
  const uint16_t port = argc > 1 ? static_cast<uint16_t>(std::stoi(argv[1])) : 8050;
  std::signal(SIGINT, stop); std::signal(SIGTERM, stop);
  try {
    carla::client::Client client("127.0.0.1", 2000, 2);
    client.SetTimeout(std::chrono::seconds(10));
    auto manager = client.GetInstanceTM(port);
    manager.SetSynchronousMode(false);
    // Called only before this owned server accepts the trial's NPCs. CARLA
    // resets traffic lights when seeding; never reseed during a driving trial.
    manager.SetRandomDeviceSeed(20261103);
    std::cout << "{\"event\":\"traffic_manager_ready\",\"port\":" << port
              << ",\"zero_target_brake_fix\":true,\"seed\":20261103,\"initial_light_reset\":true"
              << ",\"preserve_blocked_actors\":"
              << (std::getenv("CARLA_BUS_PRESERVE_BLOCKED_ACTORS") ? "true" : "false")
              << "}" << std::endl;
    while (running) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    manager.ShutDown();
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl; return 1;
  }
}
