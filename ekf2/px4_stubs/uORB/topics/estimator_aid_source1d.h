#pragma once
#include <cstdint>

struct estimator_aid_source1d_s {
    std::uint64_t timestamp;
    std::uint64_t timestamp_sample;
    std::uint8_t estimator_instance;
    std::uint32_t device_id;
    std::uint64_t time_last_fuse;
    float observation;
    float observation_variance;
    float innovation;
    float innovation_filtered;
    float innovation_variance;
    float test_ratio;
    float test_ratio_filtered;
    bool innovation_rejected;
    bool fused;
};
