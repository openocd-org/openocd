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

static uint32_t crc_le_step(uint32_t poly, uint32_t crc, uint8_t data_in)
{
	for (unsigned int i = 0; i < 8; i++) {
		uint32_t d, c;
		d = ((data_in >> i) & 0x1) ? 0xffffffff : 0;
		c = (crc & 0x1) ? 0xffffffff : 0;
		crc = crc >> 1;
		crc = crc ^ ((d ^ c) & poly);
	}

	return crc;
}

int crc32_le(uint32_t seed, const uint8_t *data, size_t data_len,
		uint32_t *crc)
{
	for (size_t i = 0; i < data_len; i++)
		seed = crc_le_step(CRC32_POLY_LE, seed, data[i]);

	*crc = seed;

	return ERROR_OK;
}
