// SPDX-License-Identifier: BSD-2-Clause

/*-
 * Copyright (c) 2011 The NetBSD Foundation, Inc.
 * All rights reserved.
 */

/*
 * This file has been copied from NetBSD pkgsrc 2026Q3
 * https://github.com/NetBSD/pkgsrc/blob/trunk/pkgtools/libnbcompat/files/getline.c
 *
 * and edited to met OpenOCD build and coding style.
 */

#include <stdio.h>

ssize_t
getdelim(char **buf, size_t *bufsiz, int delimiter, FILE *fp);

ssize_t
getline(char **buf, size_t *bufsiz, FILE *fp)
{
	return getdelim(buf, bufsiz, '\n', fp);
}
