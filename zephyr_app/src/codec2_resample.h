/*
 * 48 kHz <-> 8 kHz sample rate converters from Codec2's fdmdv.c, which
 * upstream removed in 2.0.0.
 *
 * Copyright (C) 2012 David Rowe
 *
 * All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License version 2.1, as
 * published by the Free Software Foundation.  This program is
 * distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public
 * License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with this program; if not, see <http://www.gnu.org/licenses/>.
 */
#ifndef CODEC2_RESAMPLE_H
#define CODEC2_RESAMPLE_H

#define FDMDV_OS_48 6        /* oversampling rate */
#define FDMDV_OS_TAPS_48K 48 /* number of OS filter taps at 48kHz */
#define FDMDV_OS_TAPS_48_8K \
	(FDMDV_OS_TAPS_48K / FDMDV_OS_48) /* number of OS filter taps at 8kHz */

/*
 * n is the number of samples at 8 kHz. Each input needs filter history in
 * front of it, FDMDV_OS_TAPS_48_8K samples for 8 to 48 and FDMDV_OS_TAPS_48K
 * for 48 to 8, and the call updates that history.
 */
void fdmdv_8_to_48_short(short out48k[], short in8k[], int n);
void fdmdv_48_to_8_short(short out8k[], short in48k[], int n);

#endif
