// Copyright 2026 rafale77
// SPDX-License-Identifier: GPL-2.0-or-later
#include QMK_KEYBOARD_H
#include "solid_fx.h"
#include "eeconfig.h"
#include "lib/lib8tion/lib8tion.h"
#ifdef VIA_ENABLE
#    include "via.h"
#endif

ASSERT_COMMUNITY_MODULES_MIN_API_VERSION(1, 1, 3);

#define SOLID_FX_DEG_TO_255(d) ((uint8_t)((((uint32_t)((d) % 360) * 255UL) + 180UL) / 360UL))
#define SOLID_FX_PCT_TO_255(p) ((uint8_t)((((uint32_t)(p) * 255UL) + 50UL) / 100UL))

#define SOLID_FX_DEFAULTS                                  \
    {                                                      \
        .hue      = SOLID_FX_DEG_TO_255(SOLID_FX_HUE_DEG), \
        .sat      = SOLID_FX_PCT_TO_255(SOLID_FX_SAT_PCT), \
        .val      = SOLID_FX_PCT_TO_255(SOLID_FX_VAL_PCT), \
        .fade_pct   = SOLID_FX_FADE_PCT,                   \
        .hue_travel = SOLID_FX_HUE_TRAVEL,                 \
        .flags      = (SOLID_FX_NEXUS_ROW_TINT) ? SOLID_FX_FLAG_NEXUS_ROW_TINT : 0, \
    }

solid_fx_config_t solid_fx = SOLID_FX_DEFAULTS;

_Static_assert(sizeof(solid_fx_config_t) == (EECONFIG_MODULE_SOLID_FX_DATA_SIZE), "Solid FX datablock size mismatch");

// Called by QMK when the module's saved block is blank or from an older layout
// (first boot, EEPROM reset): store the compile-time defaults.
void eeconfig_init_solid_fx_datablock(void) {
    solid_fx = (solid_fx_config_t)SOLID_FX_DEFAULTS;
    eeconfig_update_solid_fx_datablock(&solid_fx, 0, sizeof(solid_fx));
}

void solid_fx_save(void) {
    eeconfig_update_solid_fx_datablock(&solid_fx, 0, sizeof(solid_fx));
}

void keyboard_post_init_solid_fx(void) {
    eeconfig_read_solid_fx_datablock(&solid_fx, 0, sizeof(solid_fx));
    if (solid_fx.fade_pct > 100) solid_fx.fade_pct = 100;
}

#if !defined(SOLID_FX_NO_HEATMAP)
// Heatmap: warm the pressed key and, more weakly, its neighbours (as QMK's Typing Heatmap does).
static void solid_fx_heat(uint8_t row, uint8_t col) {
    uint8_t led = g_led_config.matrix_co[row][col];
    if (led == NO_LED) return;
    for (uint8_t r = 0; r < MATRIX_ROWS; r++) {
        for (uint8_t c = 0; c < MATRIX_COLS; c++) {
            uint8_t other = g_led_config.matrix_co[r][c];
            if (other == NO_LED) continue;
            if (r == row && c == col) {
                g_rgb_frame_buffer[r][c] = qadd8(g_rgb_frame_buffer[r][c], RGB_MATRIX_TYPING_HEATMAP_INCREASE_STEP);
                continue;
            }
            int16_t dx = (int16_t)g_led_config.point[led].x - g_led_config.point[other].x;
            int16_t dy = (int16_t)g_led_config.point[led].y - g_led_config.point[other].y;
            if (dx > RGB_MATRIX_TYPING_HEATMAP_SPREAD || dx < -RGB_MATRIX_TYPING_HEATMAP_SPREAD || dy > RGB_MATRIX_TYPING_HEATMAP_SPREAD || dy < -RGB_MATRIX_TYPING_HEATMAP_SPREAD) continue; // too far to warm up: skip the sqrt
            uint8_t dist = sqrt16(dx * dx + dy * dy);
            if (dist <= RGB_MATRIX_TYPING_HEATMAP_SPREAD) {
                uint8_t amount = qsub8(RGB_MATRIX_TYPING_HEATMAP_SPREAD, dist);
                if (amount > RGB_MATRIX_TYPING_HEATMAP_AREA_LIMIT) amount = RGB_MATRIX_TYPING_HEATMAP_AREA_LIMIT;
                g_rgb_frame_buffer[r][c] = qadd8(g_rgb_frame_buffer[r][c], amount);
            }
        }
    }
}

// Runs for every key event before any key processing, so keys that other code
// swallows still count. Same press/release choice as QMK's reactive effects.
bool pre_process_record_solid_fx(uint16_t keycode, keyrecord_t *record) {
#    if defined(RGB_MATRIX_KEYRELEASES)
    bool trigger = !record->event.pressed;
#    else
    bool trigger = record->event.pressed;
#    endif
    if (trigger && IS_KEYEVENT(record->event) && record->event.key.row < MATRIX_ROWS && record->event.key.col < MATRIX_COLS &&
        rgb_matrix_get_mode() == RGB_MATRIX_COMMUNITY_MODULE_SOLID_FX_HEATMAP) {
        solid_fx_heat(record->event.key.row, record->event.key.col);
    }
    return true;
}
#endif

bool solid_fx_via_command(uint8_t *data, uint8_t length) {
#ifdef VIA_ENABLE
    // data = [ command_id, channel_id, value_id, value_data... ]
    if (length < 3 || data[1] != SOLID_FX_VIA_CHANNEL) return false;
    if (data[0] == id_custom_save) {
        solid_fx_save();
        return true;
    }
    if (data[0] != id_custom_set_value && data[0] != id_custom_get_value) return false;
    if (length < 4 || (data[2] == 1 && length < 5)) return false; // color carries two bytes, the rest one
    uint8_t *v = &data[3];
    bool     set = data[0] == id_custom_set_value;
    switch (data[2]) {
        case 1: // color: hue, sat
            if (set) {
                solid_fx.hue = v[0];
                solid_fx.sat = v[1];
            } else {
                v[0] = solid_fx.hue;
                v[1] = solid_fx.sat;
            }
            return true;
        case 2: // brightness
            if (set) solid_fx.val = v[0]; else v[0] = solid_fx.val;
            return true;
        case 3: // fade %
            if (set) solid_fx.fade_pct = v[0] > 100 ? 100 : v[0]; else v[0] = solid_fx.fade_pct;
            return true;
        case 4: // hue travel
            if (set) solid_fx.hue_travel = v[0]; else v[0] = solid_fx.hue_travel;
            return true;
        case 5: // Nexus row tint
            if (set) {
                if (v[0]) solid_fx.flags |= SOLID_FX_FLAG_NEXUS_ROW_TINT;
                else solid_fx.flags &= ~SOLID_FX_FLAG_NEXUS_ROW_TINT;
            } else {
                v[0] = (solid_fx.flags & SOLID_FX_FLAG_NEXUS_ROW_TINT) ? 1 : 0;
            }
            return true;
        default: return false;
    }
#endif
    return false;
}

#if defined(VIA_ENABLE) && !defined(SOLID_FX_NO_VIA_HANDLER)
void via_custom_value_command_kb(uint8_t *data, uint8_t length) {
    if (!solid_fx_via_command(data, length)) {
        data[0] = id_unhandled; // not ours: let VIA's built-in channels handle it
    }
}
#endif
