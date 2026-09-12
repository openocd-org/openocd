/* SPDX-License-Identifier: GPL-2.0-or-later */

/***************************************************************************
 *   Copyright (C) 2022 Otto-von-Guericke-Universität Magdeburg            *
 *   marian.buschsieweke@ovgu.de                                           *
 ***************************************************************************/

#ifndef OPENOCD_HELPER_CRC32_H
#define OPENOCD_HELPER_CRC32_H

#include <stdint.h>
#include <stddef.h>

/** @file
 * A generic CRC32 implementation
 */

/**
 * Calculate the little endian CRC32 value of the given data
 * @param	seed		The seed to use (mostly either `0` or `0xffffffff`)
 * @param	data		The data to calculate the CRC32 of
 * @param	data_len	The length of the data in @p data in bytes
 * @param	crc			The CRC value of the first @p data_len bytes at @p data
 * @return	ERROR_OK on success, negative error code otherwise
 * @note	This function can be used to incrementally compute the CRC one
 *			chunk of data at a time by using the CRC32 of the previous chunk
 *			as @p seed for the next chunk.
 */
int crc32_le(uint32_t seed, const uint8_t *data, size_t data_len,
		uint32_t *crc);

/**
 * Calculate the big endian CRC32 value of the given data
 * @param	seed		The seed to use (mostly either `0` or `0xffffffff`)
 * @param	data		The data to calculate the CRC32 of
 * @param	data_len	The length of the data in @p data in bytes
 * @param	crc			The CRC value of the first @p data_len bytes at @p data
 * @return	ERROR_OK on success, negative error code otherwise
 * @note	This function can be used to incrementally compute the CRC one
 *			chunk of data at a time by using the CRC32 of the previous chunk
 *			as @p seed for the next chunk.
 */
int crc32_be(uint32_t seed, const uint8_t *data, size_t data_len,
		uint32_t *crc);

/**
 * Deallocates memory used by CRC32 tables
 */
void crc32_exit(void);

#endif /* OPENOCD_HELPER_CRC32_H */
