/*
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MOUSE_CONSOLE_PORTABLE_UTIL_H_
#define MOUSE_CONSOLE_PORTABLE_UTIL_H_

#include <stddef.h>

#define MOUSE_ARRAY_SIZE(array)            (sizeof(array) / sizeof((array)[0]))
#define MOUSE_BIT(bit)                     (1UL << (bit))
#define MOUSE_DIV_ROUND_UP(value, divisor) (((value) + (divisor) - 1U) / (divisor))
#define MOUSE_MIN(left, right)             ((left) < (right) ? (left) : (right))
#define MOUSE_MAX(left, right)             ((left) > (right) ? (left) : (right))
#define MOUSE_CLAMP(val, lo, hi)           (MOUSE_MAX((lo), MOUSE_MIN((hi), (val))))

#endif /* MOUSE_CONSOLE_PORTABLE_UTIL_H_ */
