#pragma once
#include <filesystem>
#include <fstream>
#include <map>
#include <string>

namespace ekf2_replay {
// One stream per topic. The spool directory keeps memory independent of flight duration.
class TopicArchive {
public:
    explicit TopicArchive(const std::filesystem::path &output);
    ~TopicArchive();
    TopicArchive(const TopicArchive &) = delete;
    TopicArchive &operator=(const TopicArchive &) = delete;
    std::ostream &file(const std::string &name, bool &first);
    void finish();

private:
    std::filesystem::path output_, spool_;
    std::map<std::string, std::ofstream> files_;
};
}
