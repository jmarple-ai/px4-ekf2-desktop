// Host declarations required by the generated PX4 headers.
#pragma once
#include <cstdint>
struct orb_metadata;
#ifndef __EXPORT
#define __EXPORT
#endif
#define ORB_DECLARE(name) extern const orb_metadata __orb_##name
