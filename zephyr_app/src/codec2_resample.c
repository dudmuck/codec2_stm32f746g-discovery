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
#include "codec2_resample.h"

/* From codec2/src/os.h */
static const float fdmdv_os_filter48[] = {
    -3.55606818e-04, -8.98615286e-04, -1.40119781e-03, -1.71713852e-03,
    -1.56471179e-03, -6.28128960e-04, 1.24522223e-03,  3.83138676e-03,
    6.41309478e-03,  7.85893186e-03,  6.93514929e-03,  2.79361991e-03,
    -4.51051400e-03, -1.36671853e-02, -2.21034939e-02, -2.64084653e-02,
    -2.31425052e-02, -9.84218694e-03, 1.40648474e-02,  4.67316298e-02,
    8.39615986e-02,  1.19925275e-01,  1.48381174e-01,  1.64097819e-01,
    1.64097819e-01,  1.48381174e-01,  1.19925275e-01,  8.39615986e-02,
    4.67316298e-02,  1.40648474e-02,  -9.84218694e-03, -2.31425052e-02,
    -2.64084653e-02, -2.21034939e-02, -1.36671853e-02, -4.51051400e-03,
    2.79361991e-03,  6.93514929e-03,  7.85893186e-03,  6.41309478e-03,
    3.83138676e-03,  1.24522223e-03,  -6.28128960e-04, -1.56471179e-03,
    -1.71713852e-03, -1.40119781e-03, -8.98615286e-04, -3.55606818e-04};

void fdmdv_8_to_48_short(short out48k[], short in8k[], int n) {
  int i, j, k, l;
  float acc;

  for (i = 0; i < n; i++) {
    for (j = 0; j < FDMDV_OS_48; j++) {
      acc = 0.0;
      for (k = 0, l = 0; k < FDMDV_OS_TAPS_48K; k += FDMDV_OS_48, l++)
        acc += fdmdv_os_filter48[k + j] * in8k[i - l];
      out48k[i * FDMDV_OS_48 + j] = acc * FDMDV_OS_48;
    }
  }

  /* update filter memory */

  for (i = -FDMDV_OS_TAPS_48_8K; i < 0; i++) in8k[i] = in8k[i + n];
}

void fdmdv_48_to_8_short(short out8k[], short in48k[], int n) {
  int i, j;
  float acc;

  for (i = 0; i < n; i++) {
    acc = 0.0;
    for (j = 0; j < FDMDV_OS_TAPS_48K; j++)
      acc += fdmdv_os_filter48[j] * in48k[i * FDMDV_OS_48 - j];
    out8k[i] = acc;
  }

  /* update filter memory */

  for (i = -FDMDV_OS_TAPS_48K; i < 0; i++)
    in48k[i] = in48k[i + n * FDMDV_OS_48];
}
