#pragma once
#include <cstdio>

#define PX4_DEBUG(FMT, ...) std::fprintf(stderr, FMT "\n", ##__VA_ARGS__)
