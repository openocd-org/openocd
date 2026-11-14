# SPDX-License-Identifier: GPL-2.0-or-later

noinst_LTLIBRARIES += %D%/libreplacements.la

%C%_libreplacements_la_SOURCES = \
	%D%/replacements.c \
	%D%/musl-elf.h \
	%D%/replacements.h

if REPLACE_GETDELIM
%C%_libreplacements_la_SOURCES += %D%/libnbcompat-getdelim.c
endif

if REPLACE_GETLINE
%C%_libreplacements_la_SOURCES += %D%/libnbcompat-getline.c
endif
