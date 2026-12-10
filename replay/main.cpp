#include "run_ekf2.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
namespace fs = std::filesystem;
using namespace ekf2_replay;

std::ofstream open_output(const fs::path &path)
{
    if (path.has_parent_path()) {
        fs::create_directories(path.parent_path());
    }
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(path, std::ios::binary);
    return out;
}

std::string usage()
{
    return "ekf2-replay INPUT.ekf2 [--use-log-params] [--config FILE.ini] [--csv FILE.csv]\n"
           "Make INPUT.ekf2 from a PX4 v1.17.0 ULog with ulog2ekf2/ulog2ekf2.py.\n";
}

struct CommandLine {
    fs::path input;
    Options options;
    fs::path csv_path;
};

CommandLine parse_command_line(const std::vector<std::string> &args)
{
    CommandLine command{fs::path(args[1])};
    for (size_t i = 2; i < args.size(); ++i) {
        const auto &option = args[i];
        if (option == "--use-log-params") {
            command.options.use_log_parameters = true;
            continue;
        }
        if (i + 1 >= args.size()) {
            throw std::runtime_error("Missing option value: " + option);
        }
        const auto &value = args[++i];
        if (option == "--csv") {
            command.csv_path = fs::path(value);
        } else if (option == "--config") {
            command.options.user_ini = fs::path(value);
        } else {
            throw std::runtime_error("Unknown option: " + option);
        }
    }
    return command;
}

void check_output_path(const CommandLine &command)
{
    if (!fs::exists(command.csv_path)) {
        return;
    }
    for (const auto &path : {command.input, command.options.user_ini}) {
        if (fs::exists(path) && fs::equivalent(path, command.csv_path)) {
            throw std::runtime_error("CSV output must have a different path from the input files.");
        }
    }
}

void write_frame_csv(const fs::path &path, const std::vector<ekf2_standalone::EstimateSnapshot> &frames)
{
    auto out = open_output(path);
    out << "time_s,timestamp_us,delayed_us,north_m,east_m,down_m,vn_m_s,ve_m_s,vd_m_s,roll_deg,pitch_deg,"
           "yaw_deg,tilt_aligned,yaw_aligned,xy_valid,z_valid,ekf_updated\n";
    const double start = frames.empty() ? 0. : double(frames.front().measurement_us);
    for (const auto &f : frames) {
        out << std::fixed << std::setprecision(6) << (double(f.measurement_us) - start) * 1e-6;
        out << ',' << f.measurement_us << ',' << f.fusion_horizon_us << std::defaultfloat << std::setprecision(9);
        const auto euler = f.euler_rad();
        for (unsigned k = 0; k < 3; ++k) {
            out << ',' << double(f.position_ned_m(k));
        }
        for (unsigned k = 0; k < 3; ++k) {
            out << ',' << double(f.velocity_ned_m_s(k));
        }
        for (unsigned k = 0; k < 3; ++k) {
            out << ',' << double(math::degrees(euler(k)));
        }
        for (bool flag :
             {f.tilt_aligned, f.yaw_aligned, f.horizontal_position_valid, f.vertical_position_valid, f.updated}) {
            out << ',' << int(flag);
        }
        out << '\n';
    }
}

void write_frames(const CommandLine &command)
{
    std::vector<ekf2_standalone::EstimateSnapshot> frames;
    AfterUpdate after_update;
    if (!command.csv_path.empty()) {
        after_update = [&](Ekf &filter, uint64_t imu_us, bool updated) {
            frames.push_back(ekf2_standalone::read_estimate(filter, imu_us, updated));
        };
    }
    const auto counts = replay(command.input, command.options, after_update);
    if (!command.csv_path.empty()) {
        write_frame_csv(command.csv_path, frames);
    }
    std::cout << counts.frames << " IMU frames | " << counts.aiding_inputs << " aiding inputs\n";
}

int run(const std::vector<std::string> &args)
{
    if (args.size() < 2 || args[1] == "--help" || args[1] == "-h") {
        std::cout << usage();
        return args.size() < 2 ? 1 : 0;
    }
    const auto command = parse_command_line(args);
    check_output_path(command);
    write_frames(command);
    return 0;
}
}

int main(int argc, char **argv)
{
    const std::vector<std::string> args(argv, argv + argc);
    try {
        return run(args);
    } catch (const std::exception &e) {
        std::cerr << "ekf2-replay: " << e.what() << '\n';
        return 1;
    }
}
