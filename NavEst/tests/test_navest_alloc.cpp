// SIM-NAV-002: once built, the onboard estimator never touches the heap. A global operator new counts
// every allocation (fixed-size Eigen matrices never allocate; std containers would).
// The sensor frames are produced first (SimCore allocates), then fed to the runner while counting.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

#include "navest/nav_runner.hpp"

static std::atomic<long> g_allocations{0};
void* operator new(std::size_t n) {
    ++g_allocations;
    if (void* p = std::malloc(n)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

int main() {
    simcore::SimulatorConfig c;
    c.vehicle_file = std::string(PX4SIM_CONFIG_DIR) + "/vehicles/aerosonde.json";
    c.start_airspeed = 25.0;
    c.start_altitude = 150.0;
    std::vector<simcore::SensorFrame> frames;
    {
        simcore::Simulator sim(c);
        frames.reserve(16000);
        while (sim.timeUs() < 60000000ULL)
            if (auto f = sim.step()) frames.push_back(*f);
    }
    navest::NavRunner nav(navest::configFor(c.sensors, c.sensors.mag, true, true));
    const long before = g_allocations.load();
    double sink = 0.0;
    for (const auto& f : frames) {
        nav.push(f);
        if (f.time_us % 20000 == 0) sink += nav.output().pos_ned.x;
    }
    const long during = g_allocations.load() - before;
    const auto& st = nav.stats();
    std::printf("SIM-NAV-002: %zu frames, %llu IMU, %llu GNSS, %llu airspeed, %llu dropped, %ld allocations (%g)\n",
                frames.size(), static_cast<unsigned long long>(st.imu), static_cast<unsigned long long>(st.gnss),
                static_cast<unsigned long long>(st.airspeed), static_cast<unsigned long long>(st.dropped), during, sink);
    const bool ok = during == 0 && nav.initialised() && st.dropped == 0 && st.gnss > 500 && st.airspeed > 2000;
    std::printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
