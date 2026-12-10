#include "ekf2_standalone.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <unordered_set>

namespace ekf2_standalone {
namespace {
constexpr double no_max = std::numeric_limits<float>::max();
constexpr double no_min = -no_max;
constexpr double max_gps_seconds = 4294; // whole seconds whose microseconds fit in uint32_t

struct ParameterDefinition {
    std::string_view name;
    double initial, low, high;
    bool integer;
    unsigned choices;
    void (*write)(Ekf &, double);
};

#define EKF2_PARAMETER(key, member, type, initial, low, high, choices)                                                 \
    {#key, initial, low, high, std::is_integral_v<type>, choices, [](Ekf &f, double value) {                           \
         f.getParamHandle()->member = static_cast<type>(value);                                                        \
     }},
constexpr ParameterDefinition parameter_definitions[] = {
#include "parameter_definitions.inc"
    {"EKF2_REQ_GPS_H", 10., .1, max_gps_seconds, false, 0,
     [](Ekf &f, double seconds) { f.set_min_required_gps_health_time(static_cast<uint32_t>(seconds * 1e6)); }},
    {"EKF2_TAU_POS", .25, .1, 1., false, 0,
     [](Ekf &f, double v) { f.output_predictor().set_pos_correction_tc(static_cast<float>(v)); }},
    {"EKF2_TAU_VEL", .25, 0., 1., false, 0,
     [](Ekf &f, double v) { f.output_predictor().set_vel_correction_tc(static_cast<float>(v)); }}};
#undef EKF2_PARAMETER

constexpr size_t not_found = std::size(parameter_definitions);

size_t find_parameter(std::string_view name)
{
    for (size_t i = 0; i < std::size(parameter_definitions); ++i) {
        if (parameter_definitions[i].name == name) {
            return i;
        }
    }
    return not_found;
}

enum class ValueProblem { none, out_of_range, not_integer, unsupported_choice };

ValueProblem check_value(const ParameterDefinition &definition, double value)
{
    // PX4 stores float parameters as binary32, so they are compared after rounding to float.
    const auto stored = [&](double v) { return definition.integer ? v : static_cast<double>(static_cast<float>(v)); };
    if (!std::isfinite(value) || value < no_min || value > no_max || stored(value) < stored(definition.low) ||
        stored(value) > stored(definition.high)) {
        return ValueProblem::out_of_range;
    }
    if (definition.integer && std::trunc(value) != value) {
        return ValueProblem::not_integer;
    }
    if (definition.choices && !(definition.choices & (1u << static_cast<unsigned>(value)))) {
        return ValueProblem::unsupported_choice;
    }
    return ValueProblem::none;
}

std::string_view trim(std::string_view s)
{
    constexpr auto space = " \t\r\n";
    const auto first = s.find_first_not_of(space);
    if (first == s.npos) {
        return {};
    }
    return s.substr(first, s.find_last_not_of(space) - first + 1);
}

template <typename T> bool parse_number(std::string_view s, T &out)
{
    if (s.empty()) {
        return false;
    }
    if (s.front() == '+') {
        s.remove_prefix(1);
        if (s.empty() || s.front() == '-') {
            return false;
        }
    }
    const char *end = s.data() + s.size();
    const auto result = std::from_chars(s.data(), end, out);
    return result.ec == std::errc{} && result.ptr == end && std::isfinite(out);
}

double read_value(const ParameterDefinition &definition, std::string_view text)
{
    double value{};
    if (definition.integer) {
        int32_t i{};
        if (!parse_number(text, i)) {
            throw std::runtime_error("expected a decimal integer");
        }
        value = i;
    } else if (!parse_number(text, value)) {
        throw std::runtime_error("expected a finite decimal number");
    }
    switch (check_value(definition, value)) {
    case ValueProblem::out_of_range: {
        std::ostringstream message;
        message.imbue(std::locale::classic());
        message.precision(12);
        message << "value " << text << " out of range";
        if (definition.low != no_min) {
            message << " (minimum " << definition.low << ')';
        }
        if (definition.high != no_max) {
            message << " (maximum " << definition.high << ')';
        }
        throw std::runtime_error(message.str());
    }
    case ValueProblem::unsupported_choice:
        throw std::runtime_error("unsupported enum value " + std::string(text));
    default:
        return value;
    }
}

struct IniAssignment {
    size_t index;
    double value;
};

std::vector<IniAssignment> read_ini(const std::filesystem::path &path)
{
    const auto filename = path.u8string();
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw std::runtime_error("Cannot open EKF2 configuration: " + filename);
    }
    std::vector<IniAssignment> assignments;
    std::unordered_set<size_t> seen;
    bool in_section = false;
    std::string line;
    size_t line_number = 0;
    while (std::getline(input, line)) {
        ++line_number;
        std::string_view text(line);
        if (line_number == 1 && text.substr(0, 3) == "\xEF\xBB\xBF") {
            text.remove_prefix(3);
        }
        text = trim(text.substr(0, text.find_first_of("#;")));
        if (text.empty()) {
            continue;
        }
        const auto fail = [&](const std::string &message) {
            return std::runtime_error(filename + ":" + std::to_string(line_number) + ": " + message);
        };
        if (text.front() == '[') {
            if (text != "[EKF2]") {
                throw fail("unknown section " + std::string(text));
            }
            if (in_section) {
                throw fail("duplicate [EKF2] section");
            }
            in_section = true;
            continue;
        }
        if (!in_section) {
            throw fail("expected [EKF2] before parameter assignments");
        }
        const auto equal = text.find('=');
        if (equal == text.npos) {
            throw fail("expected NAME = value");
        }
        const std::string key(trim(text.substr(0, equal)));
        const auto index = find_parameter(key);
        if (index == not_found) {
            throw fail("unknown PX4 v1.17.0 core parameter '" + key + "'");
        }
        if (!seen.insert(index).second) {
            throw fail("duplicate " + key);
        }
        try {
            assignments.push_back({index, read_value(parameter_definitions[index], trim(text.substr(equal + 1)))});
        } catch (const std::runtime_error &e) {
            throw fail(key + ": " + e.what());
        }
    }
    if (input.bad() || !input.eof()) {
        throw std::runtime_error(filename + ": read error");
    }
    if (!in_section) {
        throw std::runtime_error(filename + ": missing [EKF2] section");
    }
    return assignments;
}

void apply_derived_parameters(Ekf &filter)
{
    auto &p = *filter.getParamHandle();
    p.ekf2_delay_max =
        std::max({p.ekf2_delay_max, p.ekf2_avel_delay, p.ekf2_baro_delay, p.ekf2_asp_delay, p.ekf2_mag_delay,
                  p.ekf2_rng_delay, p.ekf2_gps_delay, p.ekf2_of_delay, p.ekf2_ev_delay});
    filter.output_predictor().set_imu_offset(p.imu_pos_body);
}

bool fits_buffer_limits(Ekf &filter)
{
    const auto &p = *filter.getParamHandle();
    const float period_ms = p.ekf2_predict_us / 1000.f;
    const float imu_slots = std::ceil(p.ekf2_delay_max / period_ms);
    const float obs_slots = std::round(p.ekf2_delay_max * 1.5f / period_ms);
    constexpr auto max_slots = std::numeric_limits<uint8_t>::max();
    return imu_slots <= max_slots && obs_slots >= 2 && obs_slots <= max_slots;
}
}

ParameterSet::ParameterSet()
{
    values_.reserve(std::size(parameter_definitions));
    for (const auto &definition : parameter_definitions) {
        values_.push_back(definition.initial);
    }
}

void ParameterSet::overlay_ini(const std::filesystem::path &path)
{
    for (const auto &assignment : read_ini(path)) {
        values_[assignment.index] = assignment.value;
    }
}

ParameterStatus ParameterSet::set(std::string_view name, double value)
{
    const auto index = find_parameter(name);
    if (index == not_found) {
        return ParameterStatus::unknown;
    }
    if (check_value(parameter_definitions[index], value) != ValueProblem::none) {
        return ParameterStatus::invalid;
    }
    values_[index] = value;
    return ParameterStatus::accepted;
}

void ParameterSet::apply_to(Ekf &filter) const
{
    for (size_t i = 0; i < values_.size(); ++i) {
        parameter_definitions[i].write(filter, values_[i]);
    }
    apply_derived_parameters(filter);
    if (!fits_buffer_limits(filter)) {
        throw std::runtime_error(
            "effective EKF2_PREDICT_US and maximum sensor delay (EKF2_DELAY_MAX) do not fit PX4 buffer limits");
    }
}

std::unique_ptr<Ekf> make_filter(const ParameterSet &parameters)
{
    auto filter = std::make_unique<Ekf>();
    parameters.apply_to(*filter);
    return filter;
}

std::unique_ptr<Ekf> make_filter(const std::filesystem::path &user_ini)
{
    ParameterSet parameters;
    if (!user_ini.empty()) {
        parameters.overlay_ini(user_ini);
    }
    return make_filter(parameters);
}
}
