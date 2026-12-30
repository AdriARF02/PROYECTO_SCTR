/* SPDX-License-Identifier: Apache-2.0 */

#include "lis3dh_scan.h"

#include <stddef.h>

bool lis3dh_scan(lis3dh_read_fn read_fn, void *ctx, struct lis3dh_scan_result *result)
{
	static const uint8_t candidates[] = {0x18U, 0x19U};

	if (read_fn == NULL || result == NULL) {
		return false;
	}

	for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
		uint8_t id = 0U;

		if (read_fn(ctx, candidates[i], LIS3DH_WHO_AM_I_REG, &id) == 0 &&
		    id == LIS3DH_WHO_AM_I_ID) {
			result->addr = candidates[i];
			result->who_am_i = id;
			return true;
		}
	}

	return false;
}
