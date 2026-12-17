#pragma once
#include <ekf2_standalone.hpp>
#include <filesystem>
#include <functional>

namespace px4_ekf2 {
struct ReplaySink;
}

namespace ekf2_replay {
struct Options {
    bool use_log_parameters = false;
    std::filesystem::path user_ini;
};

struct Counts {
    size_t frames{}, aiding_inputs{};
};
using AfterUpdate = std::function<void(Ekf &filter, uint64_t imu_us, bool updated)>;
Counts replay(const std::filesystem::path &input, const Options &options, const AfterUpdate &after_update,
              px4_ekf2::ReplaySink *sink = nullptr);
}
