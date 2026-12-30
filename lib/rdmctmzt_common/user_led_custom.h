/* Copyright 2024 Finalkey
 * Copyright 2024 LiWenLiu <https://github.com/LiuLiuQMK>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
 
#pragma once
#include <stdint.h>

// Triangle wave 0, 4, ..., 248, 255, 255, 248, ..., 0 (was a 128-entry table, now computed)
static inline uint8_t led_wave_pwm(uint8_t idx) {
    if (idx < 63) return idx * 4;
    if (idx < 65) return 255;
    return (uint8_t)((127 - idx) * 4);
}

extern void rgb_matrix_driver_init(void);
extern void User_Pwm_Deinit(void);
extern void rgb_matrix_driver_flush_pwm_dma_start(void);
extern void rgb_matrix_driver_flush(void);
extern void rgb_matrix_driver_set_color(int index, uint8_t r, uint8_t g, uint8_t b);
extern void rgb_matrix_driver_set_color_all(uint8_t r, uint8_t g, uint8_t b);
extern const rgb_matrix_driver_t rgb_matrix_driver;
