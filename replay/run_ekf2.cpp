#include "run_ekf2.hpp"
#include <px4_ekf2/replay_publications.hpp>
#include <optional>
#include <charconv>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace ekf2_replay {
namespace {
class InputLine {
public:
    InputLine(std::string_view text, size_t number) : number_(number)
    {
        for (size_t start = 0;;) {
            const auto comma = text.find(',', start);
            fields_.push_back(text.substr(start, comma - start));
            if (comma == text.npos) {
                break;
            }
            start = comma + 1;
        }
    }

    std::string_view type() const { return fields_[0]; }
    size_t field_count() const { return fields_.size(); }

    std::string_view get_text()
    {
        if (next_ >= fields_.size()) {
            throw error("missing field");
        }
        return fields_[next_++];
    }

    template <typename T> T get()
    {
        const auto f = get_text();
        T value{};
        const auto r = std::from_chars(f.data(), f.data() + f.size(), value);
        if (r.ec != std::errc{} || r.ptr != f.data() + f.size()) {
            throw error("invalid number '" + std::string(f) + "'");
        }
        return value;
    }

    Vector3f get_vector3()
    {
        const float x = get<float>(), y = get<float>();
        return Vector3f(x, y, get<float>());
    }

    bool get_flag() { return get<int>() != 0; }

    std::runtime_error error(const std::string &message) const
    {
        return std::runtime_error("line " + std::to_string(number_) + ": " + message);
    }

private:
    std::vector<std::string_view> fields_;
    size_t next_ = 1;
    size_t number_;
};

void feed(Ekf &filter, InputLine &line)
{
    const auto type = line.type();
    if (type == "baro") {
        baroSample s{line.get<uint64_t>(), line.get<float>(), line.get_flag()};
        filter.setBaroData(s);
        if (const float rho = line.get<float>(); std::isfinite(rho) && rho > 0) {
            filter.set_air_density(rho);
        }
    } else if (type == "mag") {
        magSample s{line.get<uint64_t>(), line.get_vector3(), line.get_flag()};
        filter.setMagData(s);
    } else if (type == "gps") {
        gnssSample g{};
        g.time_us = line.get<uint64_t>();
        g.lat = line.get<double>();
        g.lon = line.get<double>();
        g.alt = line.get<float>();
        g.vel = line.get_vector3();
        g.hacc = line.get<float>();
        g.vacc = line.get<float>();
        g.sacc = line.get<float>();
        g.fix_type = line.get<uint8_t>();
        g.nsats = line.get<uint8_t>();
        g.pdop = line.get<float>();
        g.yaw = line.get<float>();
        g.yaw_acc = line.get<float>();
        g.yaw_offset = line.get<float>();
        g.spoofed = line.get_flag();
        filter.setGpsData(g);
    } else if (type == "vision") {
        extVisionSample ev{};
        ev.time_us = line.get<uint64_t>();
        ev.pos = line.get_vector3();
        ev.vel = line.get_vector3();
        const float w = line.get<float>(), x = line.get<float>(), y = line.get<float>();
        ev.quat = Quatf(w, x, y, line.get<float>());
        ev.position_var = line.get_vector3();
        ev.velocity_var = line.get_vector3();
        ev.orientation_var = line.get_vector3();
        ev.pos_frame = static_cast<PositionFrame>(line.get<int>());
        ev.vel_frame = static_cast<VelocityFrame>(line.get<int>());
        ev.reset_counter = line.get<uint8_t>();
        ev.quality = line.get<int8_t>();
        filter.setExtVisionData(ev);
    } else if (type == "range") {
        estimator::sensor::rangeSample s{line.get<uint64_t>(), line.get<float>(), line.get<int8_t>()};
        const float min = line.get<float>(), max = line.get<float>();
        filter.setRangeData(s);
        filter.set_rangefinder_limits(min, max);
    } else if (type == "airspeed") {
        airspeedSample s{line.get<uint64_t>(), line.get<float>(), line.get<float>()};
        filter.setSyntheticAirspeed(line.get_flag());
        filter.setAirspeedData(s);
    } else if (type == "flow") {
        flowSample s{};
        s.time_us = line.get<uint64_t>();
        const float fx = line.get<float>();
        s.flow_rate = Vector2f(fx, line.get<float>());
        s.gyro_rate = line.get_vector3();
        s.quality = line.get<uint8_t>();
        const float max_rate = line.get<float>(), min_distance = line.get<float>(), max_distance = line.get<float>();
        filter.set_optical_flow_limits(max_rate, min_distance, max_distance);
        filter.setOpticalFlowData(s);
    } else if (type == "flags") {
        systemFlagUpdate s{};
        s.time_us = line.get<uint64_t>();
        s.in_air = line.get_flag();
        s.at_rest = line.get_flag();
        s.gnd_effect = line.get_flag();
        s.is_fixed_wing = line.get_flag();
        const bool tailsitter = line.get_flag();
        if (tailsitter) {
            filter.getParamHandle()->ekf2_fuse_beta = 0;
        }
        filter.setSystemFlagData(s);
    } else {
        throw line.error("unknown sample type '" + std::string(type) + "'");
    }
}

void read_param_line(InputLine &line, ekf2_standalone::ParameterSet &parameters, bool use_log_parameters)
{
    if (line.field_count() != 3) {
        throw line.error("expected param,NAME,value");
    }
    const std::string name(line.get_text());
    const double value = line.get<double>();
    if (use_log_parameters) {
        parameters.set(name, value);
    }
}

uint64_t feed_imu(Ekf &filter, InputLine &line)
{
    const auto time_us = line.get<uint64_t>();
    const float delta_angle_dt = line.get<float>();
    const Vector3f delta_angle = line.get_vector3();
    const float delta_velocity_dt = line.get<float>();
    const Vector3f delta_velocity = line.get_vector3();
    const auto clipping = line.get<uint8_t>();
    if (line.get_flag()) {
        filter.resetGyroBias();
    }
    if (line.get_flag()) {
        filter.resetAccelBias();
    }
    filter.setIMUData(ekf2_standalone::imu_from_deltas(time_us, delta_angle, delta_angle_dt, delta_velocity,
                                                       delta_velocity_dt, clipping));
    return time_us;
}
}

Counts replay(const std::filesystem::path &input, const Options &options, const AfterUpdate &after_update,
              px4_ekf2::ReplaySink *sink)
{
    std::ifstream file(input, std::ios::binary);
    if (!file) {
        throw std::runtime_error("Cannot open " + input.u8string());
    }
    ekf2_standalone::ParameterSet parameters;
    std::unique_ptr<Ekf> filter;
    std::optional<px4_ekf2::ReplayPublisher> publications;
    uint64_t imu_us = 0;
    Counts counts;
    size_t line_number = 0;
    auto finish_frame = [&] {
        const bool updated = filter->update();
        if (updated && publications) {
            publications->PublishUpdate(imu_us);
        }
        if (after_update) {
            after_update(*filter, imu_us, updated);
        }
    };
    for (std::string text; std::getline(file, text);) {
        ++line_number;
        if (!text.empty() && text.back() == '\r') {
            text.pop_back();
        }
        if (text.empty() || text[0] == '#') {
            continue;
        }
        InputLine line(text, line_number);
        if (line.type() == "param") {
            if (filter) {
                throw line.error("param lines must precede the first imu line");
            }
            read_param_line(line, parameters, options.use_log_parameters);
            continue;
        }
        if (line.type() != "imu") {
            if (!filter) {
                throw line.error("an imu line must come first");
            }
            feed(*filter, line);
            ++counts.aiding_inputs;
            continue;
        }
        if (filter) {
            finish_frame();
        } else {
            if (!options.user_ini.empty()) {
                parameters.overlay_ini(options.user_ini);
            }
            filter = ekf2_standalone::make_filter(parameters);
            if (sink) {
                publications.emplace(*filter, *sink);
            }
        }
        imu_us = feed_imu(*filter, line);
        if (publications) {
            publications->PublishAttitude(imu_us);
        }
        ++counts.frames;
    }
    if (!filter) {
        throw std::runtime_error(input.u8string() + " contains no imu lines.");
    }
    finish_frame();
    return counts;
}

}
