#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// The action codes are the rows of g_feature_taps in main/features.c.
#define MULTI_FINGER_ACTION_NONE  0   // unbound / disabled

#define MULTI_FINGER_MIN_FINGERS  3
#define MULTI_FINGER_MAX_FINGERS  5

#ifdef __cplusplus
}
#endif
