#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cinttypes>

inline bool PX4_ISFINITE(float value) { return std::isfinite(value); }
inline bool PX4_ISFINITE(double value) { return std::isfinite(value); }
#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#define M_PI_2_F 1.57079632679489661923f
#define M_TWOPI_F 6.28318530717958647692f
#endif
