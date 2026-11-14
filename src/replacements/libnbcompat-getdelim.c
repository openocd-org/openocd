// SPDX-License-Identifier: BSD-2-Clause

/*-
 * Copyright (c) 2011 The NetBSD Foundation, Inc.
 * All rights reserved.
 */

/*
 * This file has been copied from NetBSD pkgsrc 2026Q3
 * https://github.com/NetBSD/pkgsrc/blob/trunk/pkgtools/libnbcompat/files/getdelim.c
 *
 * and edited to met OpenOCD build and coding style.
 */

#include <stdio.h>
#include <stdlib.h>

ssize_t
getdelim(char **buf, size_t *bufsiz, int delimiter, FILE *fp)
{
	char *ptr, *eptr;

	if (!*buf || *bufsiz == 0) {
		*bufsiz = BUFSIZ;
		*buf = malloc(*bufsiz);
		if (!*buf)
			return -1;
	}

	for (ptr = *buf, eptr = *buf + *bufsiz;;) {
		int c = fgetc(fp);
		if (c == -1) {
			if (feof(fp)) {
				ssize_t diff = (ssize_t)(ptr - *buf);
				if (diff != 0) {
					*ptr = '\0';
					return diff;
				}
			}
			return -1;
		}
		*ptr++ = c;
		if (c == delimiter) {
			*ptr = '\0';
			return ptr - *buf;
		}
		if (ptr + 2 >= eptr) {
			char *nbuf;
			size_t nbufsiz = *bufsiz * 2;
			ssize_t d = ptr - *buf;
			nbuf = realloc(*buf, nbufsiz);
			if (!nbuf)
				return -1;
			*buf = nbuf;
			*bufsiz = nbufsiz;
			eptr = nbuf + nbufsiz;
			ptr = nbuf + d;
		}
	}
}
