#include "native.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <string_view>
#include <vector>

int main(int argc, char** argv) {
    int ticks = 100000;
    if (argc > 1) {
        const std::string_view input(argv[1]);
        const auto parsed = std::from_chars(input.data(), input.data() + input.size(), ticks);
        if (parsed.ec != std::errc() || parsed.ptr != input.data() + input.size()) ticks = 0;
    }
    if (argc > 3 || ticks < 1 || ticks > 10000000)
        return std::fprintf(stderr, "usage: speed_test [ticks (1-10000000)] [data-dir]\n"), 2;

    std::error_code error;
    const auto data = argc == 3 ? std::filesystem::path(argv[2])
                               : std::filesystem::read_symlink("/proc/self/exe", error).parent_path().parent_path();
    std::array<float, 16> spawn{};
    std::ifstream spawnFile(data / "spawn_0.bin", std::ios::binary);
    if (error || !spawnFile.read(reinterpret_cast<char*>(spawn.data()), sizeof(spawn)) || spawnFile.peek() != std::ifstream::traits_type::eof())
        return std::fprintf(stderr, "speed_test: could not read spawn_0.bin from %s\n", data.c_str()), 1;
    const std::unique_ptr<void, decltype(&roarsim_destroy)> sim(
        roarsim_create((data / "linux/track.bin").c_str(), (data / "setup_0.bin").c_str(),
                       (data / "friction_0.txt").c_str(), spawn.data()),
        roarsim_destroy);
    if (!sim) return 1;

    using Control = std::array<float, 5>;
    std::vector<Control> controls(ticks);
    std::mt19937 rng(42);
    const auto unit = [&] { return static_cast<float>(rng() >> 8) * 0x1p-24f; };
    for (int tick = 0; tick < ticks;) {
        const int until = std::min(ticks, tick + 2 + static_cast<int>(rng() % 59));
        const bool braking = unit() < 0.1f;
        const bool reverse = !braking && unit() < 0.1f;
        const float minThrottle = reverse ? 0.5f : 0.7f;
        const Control control{2.0f * unit() - 1.0f, minThrottle + (1.0f - minThrottle) * unit(),
                              braking ? 0.3f + 0.7f * unit() : 0.0f, float(reverse), float(unit() < 0.05f)};
        std::fill(controls.begin() + tick, controls.begin() + until, control);
        tick = until;
    }

    const Control neutral{};
    for (int tick = 0; tick < 200; ++tick) roarsim_frame(sim.get(), neutral.data());
    using Clock = std::chrono::steady_clock;
    std::chrono::duration<double> elapsed{};
    for (int first = 0; first < ticks; first += 1000) {
        roarsim_reset(sim.get());
        const int until = std::min(ticks, first + 1000);
        const auto start = Clock::now();
        for (int tick = first; tick < until; ++tick) roarsim_frame(sim.get(), controls[tick].data());
        elapsed += Clock::now() - start;
    }

    std::array<float, 21> state{};
    roarsim_state(sim.get(), state.data());
    if (!std::all_of(state.begin(), state.end(), [](float value) { return std::isfinite(value); }))
        return std::fprintf(stderr, "speed_test: non-finite final state\n"), 1;
    const double seconds = elapsed.count();
    const double rate = ticks / seconds;
    std::printf("ticks=%d elapsed_s=%.6f ticks_per_second=%.1f us_per_tick=%.2f simulated_seconds_per_second=%.1f\n",
                ticks, seconds, rate, 1e6 / rate, rate * 0.05);
}
