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
#include "server/server.h"

#include <stdint.h>
#include <stddef.h>

/**
 * CRC32 polynomials commonly used for little and big endian CRC32
 */
#define CRC32_POLY_LE	0xedb88320
#define CRC32_POLY_BE	0x04c11db7

#define KEEP_ALIVE_CHUNK_SIZE 65536

static uint32_t *table_crc32_le;
static uint32_t *table_crc32_be;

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

	while (data_len) {
		size_t chunk = MIN(data_len, KEEP_ALIVE_CHUNK_SIZE);

		for (size_t i = 0; i < chunk; i++)
			seed = (seed >> 8) ^ table_crc32_le[(seed ^ data[i]) & 0xff];

		data += chunk;
		data_len -= chunk;

		keep_alive();

		if (openocd_is_shutdown_pending())
			return ERROR_SERVER_INTERRUPTED;
	}

	*crc = seed;

	return ERROR_OK;
}

int crc32_be(uint32_t seed, const uint8_t *data, size_t data_len,
		uint32_t *crc)
{
	if (!table_crc32_be) {
		table_crc32_be = malloc(256 * sizeof(*table_crc32_be));
		if (!table_crc32_be) {
			LOG_ERROR("Out of memory");
			return ERROR_FAIL;
		}
		for (unsigned int i = 0; i < 256; i++) {
			uint32_t c = i << 24;
			for (unsigned int j = 0; j < 8; j++)
				c = c & 0x80000000 ? (c << 1) ^ CRC32_POLY_BE : (c << 1);
			table_crc32_be[i] = c;
		}
	}

	while (data_len) {
		size_t chunk = MIN(data_len, KEEP_ALIVE_CHUNK_SIZE);

		for (size_t i = 0; i < chunk; i++)
			seed = (seed << 8) ^ table_crc32_be[((seed >> 24) ^ data[i]) & 255];

		data += chunk;
		data_len -= chunk;

		keep_alive();

		if (openocd_is_shutdown_pending())
			return ERROR_SERVER_INTERRUPTED;
	}

	*crc = seed;

	return ERROR_OK;
}

void crc32_exit(void)
{
	free(table_crc32_le);
	free(table_crc32_be);
}
