/* SPDX-License-Identifier: Apache-2.0 */

#ifndef LIS3DH_SCAN_H_
#define LIS3DH_SCAN_H_

#include <stdbool.h>
#include <stdint.h>

#define LIS3DH_WHO_AM_I_REG 0x0FU
#define LIS3DH_WHO_AM_I_ID 0x33U

/*
 * Reads one 8-bit register from the sensor at @p addr.
 * Returns 0 on success, a negative error code otherwise.
 */
typedef int (*lis3dh_read_fn)(void *ctx, uint8_t addr, uint8_t reg, uint8_t *value);

struct lis3dh_scan_result {
	uint8_t addr;
	uint8_t who_am_i;
};

/*
 * Probes the two possible LIS3DH I2C addresses (SA0 low/high) and accepts
 * only a device that reports LIS3DH_WHO_AM_I_ID. Returns false when neither
 * candidate answers with the expected identity.
 */
bool lis3dh_scan(lis3dh_read_fn read_fn, void *ctx, struct lis3dh_scan_result *result);

#endif /* LIS3DH_SCAN_H_ */
