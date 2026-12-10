#pragma once
#include <cstdint>

struct estimator_aid_source2d_s {
    std::uint64_t timestamp;
    std::uint64_t timestamp_sample;
    std::uint8_t estimator_instance;
    std::uint32_t device_id;
    std::uint64_t time_last_fuse;
    double observation[2];
    float observation_variance[2];
    float innovation[2];
    float innovation_filtered[2];
    float innovation_variance[2];
    float test_ratio[2];
    float test_ratio_filtered[2];
    bool innovation_rejected;
    bool fused;
};
