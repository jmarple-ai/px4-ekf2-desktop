#include <ekf.h>
#include <px4_ekf2/uorb.hpp>

namespace px4_ekf2 {
using EKF2 = UorbPublisher;
using hrt_abstime = uint64_t;
constexpr hrt_abstime operator""_s(unsigned long long seconds) { return seconds * 1'000'000; }
hrt_abstime hrt_absolute_time(); // The firmware wall-clock branch is compiled out.
#include <ekf2_publications.inc>
} // namespace px4_ekf2
