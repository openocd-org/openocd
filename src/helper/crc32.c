// SPDX-License-Identifier: GPL-2.0-or-later

/***************************************************************************
 *   Copyright (C) 2013-2014 by Franck Jullien                             *
 *   elec4fun@gmail.com                                                    *
 *                                                                         *
 *   Copyright (C) 2022 Otto-von-Guericke-Universität Magdeburg            *
 *   marian.buschsieweke@ovgu.de                                           *
 ***************************************************************************/

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "helper/crc32.h"
#include "helper/log.h"

#include <stdint.h>
#include <stddef.h>

/**
 * CRC32 polynomial commonly used for little endian CRC32
 */
#define CRC32_POLY_LE	0xedb88320

static uint32_t *table_crc32_le;

int crc32_le(uint32_t seed, const uint8_t *data, size_t data_len,
		uint32_t *crc)
{
	if (!table_crc32_le) {
		table_crc32_le = malloc(256 * sizeof(*table_crc32_le));
		if (!table_crc32_le) {
			LOG_ERROR("Out of memory");
			return ERROR_FAIL;
		}
		for (unsigned int i = 0; i < 256; i++) {
			uint32_t c = i;
			for (unsigned int j = 0; j < 8; j++)
				c = c & 1 ? (c >> 1) ^ CRC32_POLY_LE : c >> 1;
			table_crc32_le[i] = c;
		}
	}

	for (size_t i = 0; i < data_len; i++)
		seed = (seed >> 8) ^ table_crc32_le[(seed ^ data[i]) & 0xff];


	*crc = seed;

	return ERROR_OK;
}

void crc32_exit(void)
{
	free(table_crc32_le);
}
