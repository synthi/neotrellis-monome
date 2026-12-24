/*
 * palettes.cpp - Motor de color + UI de paletas del NeoTrellis (iii / monome)
 *
 * Extraído 1:1 de device.cpp ("PALETTED EDITION V4 - ULTIMATE /
 * FORENSICALLY CORRECTED ENGINE V7: PLASMA ENGINE + CHROMATIC RECTIFICATION")
 * con idéntico comportamiento para las 4 páginas de selección, más:
 *
 *   - Página 5: Editor RGB en tiempo real (inspirado en FREEPOET-GRID)
 *       Fila 0   : 16 niveles en vivo; pulsar columna = nivel a editar (parpadeo sutil)
 *       Filas 1-6: R+ / R- / G+ / G- / B+ / B- con auto-repeat (400 ms / 50 ms)
 *       Fila 7   : Guardar (x=0..4) / Restaurar fábrica (x=5..10) / Volver (x=11..15)
 *   - Guardar con selector visual de destino: al pulsar Guardar se salta a las
 *     páginas 1-4 con un indicador verde parpadeante en (0,0); al pulsar una
 *     fila de paleta se copia el buffer editado a ese slot, se selecciona,
 *     se graba todo el bloque en flash (CRC32) y se muestra un destello verde.
 *     El gesto de 3 teclas durante save_target_mode cancela sin sobrescribir.
 *   - Persistencia en un sector aislado de 4 KB al final de la flash
 *     (fuera del firmware y de littlefs), con magic + version + CRC32.
 */

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/time.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/multicore.h"

// Neutralizar macros tóxicas de Adafruit antes de nada
#undef min
#undef max

#include "config.h"
#include "Adafruit_seesaw/Adafruit_NeoTrellis.h"
#include "palettes.h"

extern Adafruit_MultiTrellis trellis;   // definido en device.cpp
extern uint8_t mode;                    // definido en neotrellis_monome.cpp
// Cache de LEDs de device.cpp (sendLeds_iii). La UI de paletas pinta directo
// sobre trellis (trellis.setPixelColor/show), saltandose local_leds[], asi que
// al entrar/salir de la UI o cambiar de paleta hay que invalidar la cache para
// que el siguiente repintado vuelque los 128 pixeles.
extern "C" void device_led_cache_invalidate(void);

// ===========================================================================
// PALETAS DE FÁBRICA (const, nunca se modifican: son la referencia para
// restaurar y el fallback limpio si el bloque de flash no es válido)
// ===========================================================================

static const uint8_t allpalettes[25][3][16] = {
  // 0 (Paleta 1)
  {{0,45,55,65,75,85,96,107,118,133,152,171,190,210,230,250},{0,45,55,65,75,85,96,107,118,133,152,171,190,210,230,250},{0,45,55,65,75,85,96,107,118,133,152,171,190,210,230,250}},
  // 1 (Paleta 2)
  {{0,43,52,66,80,95,110,125,140,155,170,185,200,215,230,250},{0,43,52,66,80,95,110,125,140,155,170,185,200,215,230,250},{0,22,27,34,40,48,55,62,70,77,85,92,100,107,115,125}},
  // 2 (Paleta 3) - Corregido salto Luma
  {{0, 15, 25, 36, 45, 55, 65, 75, 85, 95, 105, 115, 125, 140, 155, 175},{0, 30, 45, 70, 90, 110, 130, 150, 170, 190, 210, 225, 240, 250, 255, 255},{0, 30, 45, 70, 90, 110, 130, 150, 170, 190, 210, 225, 240, 250, 255, 255}},
  // 3 (Paleta 4) - Naranja inicial equilibrado, sin rojo crudo
  {{0, 100, 120, 150, 180, 210, 240, 255, 255, 255, 255, 255, 255, 255, 255, 255},{0, 60, 80, 100, 120, 140, 160, 180, 200, 214, 224, 231, 236, 238, 239, 240},{0, 0, 0, 0, 2, 5, 11, 20, 32, 50, 72, 97, 125, 156, 187, 220}},
  // 4 (Paleta 5) - Naranja oscuro inicial estabilizado
  {{0, 80, 88, 100, 115, 130, 145, 160, 175, 190, 205, 220, 235, 250, 255, 255},{0, 45, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145, 160, 180, 200, 220},{0, 4, 5, 6, 7, 8, 9, 11, 15, 25, 39, 57, 78, 101, 126, 152}},
  // 5 (Paleta 6) - Luma suave en los 3 primeros valores
  {{0, 16, 20, 24, 28, 32, 38, 45, 52, 60, 68, 78, 90, 105, 120, 140},{0, 55, 65, 75, 85, 95, 105, 115, 125, 135, 145, 155, 165, 180, 195, 210},{0, 90, 105, 120, 135, 150, 165, 180, 195, 210, 225, 240, 255, 255, 255, 255}},
  // 6 (Paleta 7)
  {{0, 21, 24, 28, 33, 39 ,46, 54, 64, 76, 90, 105, 122, 140, 158, 177},{0, 77, 89, 101, 107, 124, 135, 146, 156, 166, 175, 184, 193, 201 ,210 ,218},{0, 4, 5, 6, 7, 8, 9, 11, 15, 25, 39, 57, 78, 101, 126, 152}},
  // 7 (Paleta 8) - Curva Magenta con paso lineal infalible
  {{0, 20, 40, 55, 70, 85, 100, 115, 130, 145, 160, 175, 190, 205, 220, 240},{0, 10, 15, 20, 30, 40, 50, 65, 80, 95, 110, 125, 140, 155, 170, 185},{0, 20, 40, 55, 70, 85, 100, 115, 130, 145, 160, 175, 190, 205, 220, 240}},
  // 8 (Paleta 9) - Unificación de matriz (Eliminado el 77 en el índice apagado)
  {{0, 12, 25, 35, 45, 55, 70, 90, 110, 130, 150, 170, 190, 210, 230, 250},{0, 10, 20, 30, 40, 55, 70, 90, 110, 130, 150, 170, 190, 210, 230, 245},{0, 30, 55, 75, 95, 115, 130, 145, 155, 165, 175, 185, 200, 215, 230, 240}},
  // 9 (Paleta 10)
  {{0, 10 ,11, 12, 13, 14, 15, 16, 20, 25, 35, 45, 55, 65, 75, 88},{100, 115, 133, 150, 159, 167, 175, 180, 185, 189, 197, 205, 213, 220, 230, 240},{102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102}},
  // 10 (Paleta 11)
  {{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},{0, 14, 30, 47, 62, 79, 96, 111, 127, 143, 159, 175, 191, 207, 223, 240},{255, 247, 239, 231, 223, 215, 207, 199, 190, 183, 175, 167, 159, 150, 143, 135}},
  // 11 (Paleta 12) - THE HOLY GRAIL PALETTE
  {{0, 14, 30, 47, 62, 79, 96, 111, 127, 143, 159, 175, 191, 207, 223, 240},{127, 135, 143, 150, 159, 167, 175, 183, 191, 199, 207, 215, 223, 231, 239, 247},{102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102, 102}},
  // 12 (Paleta 13)
  {{0, 14, 30, 47, 62, 79, 96, 111, 127, 143, 159, 175, 191, 207, 223, 240},{127, 135, 143, 150, 159, 167, 175, 183, 191, 199, 207, 215, 223, 231, 239, 247},{0, 14, 30, 37, 42, 59, 66, 71, 87, 93, 109, 115, 121, 127, 127, 127}},
  // 13 (Paleta 14)
  {{107, 115, 123, 130, 139, 147, 155, 163, 171, 179, 187, 195, 203, 211, 229, 247},{0, 14, 30, 37, 42, 75, 96, 111, 127, 143, 159, 175, 191, 207, 223, 240},{30, 30, 30, 30, 30, 40, 50, 60, 67, 73, 89, 95, 101, 102, 102, 103}},
  // 14 (Paleta 15)
  {{0,43,52,66,80,95,110,125,140,155,170,185,200,215,230,250},{0,43,52,66,80,95,110,125,140,155,170,185,200,215,230,250},{0, 4, 5, 6, 7, 8, 9, 11, 15, 25, 39, 57, 78, 101, 126, 152}},
  // 15 (Paleta 16)
  {{0, 100, 120, 140, 160, 180, 200, 215, 230, 240, 250, 255, 255, 255, 255, 255},{0, 0, 0, 0, 0, 10, 25, 45, 65, 85, 110, 135, 160, 185, 210, 230},{0, 0, 0, 5, 15, 30, 50, 70, 90, 110, 135, 160, 185, 210, 230, 245}},
  // 16 (Paleta 17) - NUEVA: "Bioluminescence / Aurora" (Deep Purple -> Cyan -> Lime Green)
  {{0, 10, 20, 15, 10, 5, 0, 0, 0, 20, 50, 90, 140, 190, 220, 255},{0, 5, 10, 30, 60, 90, 130, 170, 210, 230, 250, 255, 255, 255, 255, 255},{0, 30, 60, 100, 140, 180, 210, 240, 255, 255, 255, 220, 180, 140, 100, 50}},
  // 17 (Paleta 18) - Valor 1 y 2 sincronizados a cromaticidad de Azul Claro exacta
  {{0, 25, 15, 30, 50, 70, 90, 110, 130, 150, 170, 190, 210, 225, 240, 255},{0, 45, 45, 65, 85, 105, 125, 145, 165, 185, 205, 220, 235, 245, 255, 255},{0, 80, 80, 100, 120, 140, 160, 180, 200, 215, 230, 240, 250, 255, 255, 255}},
  // 18 (Paleta 19)
  {{0, 5, 15, 27, 40, 51, 58, 66, 92, 125, 152, 178, 188, 201, 219, 237},{0, 17, 55, 87, 114, 132, 141, 150, 160, 169, 175, 182, 170, 166, 182, 212},{0, 117, 120, 123, 126, 118, 99, 79, 75, 83, 88, 93, 98, 119, 159, 206}},
  // 19 (Paleta 20) - Blanco Frío Definido (Sin desvío verdoso ni amarillento en sombras)
  {{0, 25, 40, 60, 80, 100, 120, 140, 160, 180, 200, 220, 240, 255, 255, 255},{0, 30, 50, 75, 100, 125, 150, 175, 200, 225, 250, 255, 255, 255, 255, 255},{0, 35, 60, 90, 120, 150, 180, 210, 240, 255, 255, 255, 255, 255, 255, 255}},
  // 20 (Paleta 21)
  {{0, 10, 20, 35, 50, 70, 90, 110, 130, 150, 170, 190, 210, 230, 245, 255},{0, 5, 15, 30, 45, 65, 85, 105, 125, 145, 165, 185, 205, 225, 240, 255},{0, 40, 60, 80, 100, 120, 140, 160, 180, 200, 215, 230, 240, 250, 255, 255}},
  // 21 (Paleta 22)
  {{0, 70, 100, 130, 160, 190, 220, 240, 255, 255, 255, 255, 255, 255, 255, 255},{0, 0, 0, 10, 25, 45, 70, 95, 120, 145, 170, 195, 215, 235, 245, 255},{0, 0, 0, 0, 0, 0, 0, 0, 10, 30, 50, 80, 110, 150, 200, 255}},
  // 22 (Paleta 23)
  {{0, 35, 45, 70, 100, 130, 160, 190, 215, 235, 250, 255, 255, 255, 255, 255},{0, 0, 0, 5, 15, 30, 50, 75, 100, 130, 160, 190, 215, 235, 250, 255},{0, 70, 100, 130, 160, 190, 215, 235, 250, 255, 255, 255, 255, 255, 255, 255}},
  // 23 (Paleta 24) - Cierre Cálido/Rosa (Erradicado el amarillo tóxico)
  {{15, 20, 40, 60, 80, 100, 120, 140, 160, 180, 200, 220, 240, 255, 255, 255},{0, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 80, 120, 200},{0, 40, 60, 80, 90, 100, 110, 120, 130, 140, 150, 170, 200, 220, 240, 255}},
  // 24 (Paleta 25)
  {{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},{0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0}}
};

// ===========================================================================
// ESTADO (copia activa en RAM: la que se edita desde el grid)
// ===========================================================================

static uint8_t active_palettes[PALETTES_COUNT][3][PALETTE_LEVELS];

static uint8_t selected_palette = 11;
static uint8_t current_page = 1;

static bool key_13_7 = false;
static bool key_14_7 = false;
static bool key_15_7 = false;
static bool key_0_7_held = false;      // Botón (0,7) mantenido -> plasma al seleccionar

static bool palette_ui_active = false;
static bool palette_preview_active = false;
static bool plasma_preview_active = false; // Motor Plasma I/O
static uint32_t palette_preview_start = 0;
static uint32_t last_plasma_update = 0;

// --- Editor RGB (Página 5) ---
static uint8_t  editor_buf[3][PALETTE_LEVELS];  // buffer temporal de edición
static uint8_t  editor_level = 1;               // nivel seleccionado a editar
static uint8_t  editor_return_page = 0;         // página de selección de la que se vino
static bool     editor_blink_on = true;
static uint32_t last_blink_toggle = 0;

// --- Flujo de guardado con selector de destino ---
static bool     save_target_mode = false;       // eligiendo slot destino en páginas 1-4
static bool     save_flash_active = false;      // destello verde de confirmación
static uint32_t save_flash_start = 0;
static uint8_t  save_flash_row = 0;

// --- Auto-repeat de R+/-, G+/-, B+/- ---
static int8_t   repeat_row = -1;                // fila 1..6 mantenida (-1 = ninguna)
static uint32_t repeat_press_start = 0;
static uint32_t repeat_last_step = 0;
#define REPEAT_DELAY_MS 400
#define REPEAT_RATE_MS  50

// --- Auto-guardado con debounce (selección normal de paleta) ---
static bool     pending_save = false;
static uint32_t pending_save_due = 0;
#define AUTOSAVE_DELAY_MS 2000

// ===========================================================================
// MOTOR VECTORIAL FORENSE V7 (ANTI-TRUNCAMIENTO CROMÁTICO)
// ===========================================================================

static uint8_t current_brightness_row = 2; // Fila 3 es el índice 2

static void set_dynamic_gamma(uint8_t row) {
    if (row < 7) current_brightness_row = row;
}

void palettes_set_dynamic_gamma(uint8_t row) { set_dynamic_gamma(row); }

static void get_color_for_level(uint8_t pal_idx, uint8_t val, uint32_t *r_out, uint32_t *g_out, uint32_t *b_out) {
    if (val == 0) {
        *r_out = 0; *g_out = 0; *b_out = 0;
        return;
    }

    uint32_t r_orig = active_palettes[pal_idx][0][val];
    uint32_t g_orig = active_palettes[pal_idx][1][val];
    uint32_t b_orig = active_palettes[pal_idx][2][val];

    uint32_t max_orig = r_orig;
    if (g_orig > max_orig) max_orig = g_orig;
    if (b_orig > max_orig) max_orig = b_orig;

    if (max_orig == 0) {
        *r_out = 0; *g_out = 0; *b_out = 0;
        return;
    }

    // 1. Simulación Cuadrática
    float luma = (float)max_orig / 255.0f;
    float quad = (float)val / 15.0f;

    // 2. Escalado general del UI
    float row_scale = (8.0f - (float)current_brightness_row) / 8.0f;
    float target = luma * quad * row_scale * (float)BRIGHTNESS;

    // 3. SUELO ANTI-QUANTIZACIÓN
    float floor_val = ((float)val * 1.1f) + 0.9f;

    if (target < floor_val) {
        target = floor_val;
    }

    if (target > (float)BRIGHTNESS) {
        target = (float)BRIGHTNESS;
    }

    // 4. REPROYECCIÓN CROMÁTICA CON REDONDEO FLOTANTE EXACTO (+ 0.5f)
    *r_out = (uint32_t)( ((float)r_orig * target) / (float)max_orig + 0.5f );
    *g_out = (uint32_t)( ((float)g_orig * target) / (float)max_orig + 0.5f );
    *b_out = (uint32_t)( ((float)b_orig * target) / (float)max_orig + 0.5f );
}

uint32_t palettes_level_color(uint8_t pal_idx, uint8_t val) {
    uint32_t r, g, b;
    get_color_for_level(pal_idx, val, &r, &g, &b);
    return (r << 16) | (g << 8) | b;
}

uint32_t palettes_active_color(uint8_t val) {
    return palettes_level_color(selected_palette, val);
}

// ===========================================================================
// PERSISTENCIA EN FLASH (sector aislado de 4 KB al final de la flash)
//
//   offset = PICO_FLASH_SIZE_BYTES - 4096   (0x101FF000 en un Pico de 2 MB)
//
// littlefs está recortado 4 KB (III_FLASH_END_RESERVE en flash.c del núcleo
// iii), por lo que este sector queda completamente fuera del firmware y del
// filesystem. Escrituras desde core 0 con multicore_lockout (mismo patrón
// que fs.c) + interrupciones deshabilitadas: cero riesgo de corrupción.
// ===========================================================================

#define PALETTE_FLASH_MAGIC   0x4E504F33UL  // "NPO3"
#define PALETTE_FLASH_VERSION 1

typedef struct {
    uint32_t magic;                                    // PALETTE_FLASH_MAGIC
    uint16_t version;                                  // PALETTE_FLASH_VERSION
    uint8_t  selected;                                 // selected_palette
    uint8_t  reserved;
    uint8_t  palettes[PALETTES_COUNT][3][PALETTE_LEVELS];
    uint32_t crc32;                                    // CRC32 de todo lo anterior
} PaletteFlashBlock;

static_assert(sizeof(PaletteFlashBlock) <= 4096,
              "palette flash block must fit in one 4K sector");

// Programar en múltiplos de 256 bytes: 1212 -> 1280
#define PALETTE_FLASH_PROG_BYTES 1280

static uint32_t crc32_buf(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (uint32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

static uint32_t palettes_flash_offset(void) {
    return PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE;  // 4 KB al final
}

static void palettes_write_flash(void) {
    // Core 1 debe estar vivo como lockout victim (multicore_launch_core1 en
    // main): esta función solo se llama desde palettes_task (runtime).
    static uint8_t buf[PALETTE_FLASH_PROG_BYTES] __attribute__((aligned(4)));

    PaletteFlashBlock blk;
    memset(&blk, 0, sizeof(blk));
    blk.magic    = PALETTE_FLASH_MAGIC;
    blk.version = PALETTE_FLASH_VERSION;
    blk.selected = selected_palette;
    memcpy(blk.palettes, active_palettes, sizeof(blk.palettes));
    blk.crc32    = crc32_buf((const uint8_t *)&blk, offsetof(PaletteFlashBlock, crc32));

    memset(buf, 0xFF, sizeof(buf));  // estado tras erase, inofensivo
    memcpy(buf, &blk, sizeof(blk));

    multicore_lockout_start_blocking();
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(palettes_flash_offset(), FLASH_SECTOR_SIZE);
    flash_range_program(palettes_flash_offset(), buf, PALETTE_FLASH_PROG_BYTES);
    restore_interrupts(ints);
    multicore_lockout_end_blocking();
}

void palettes_init(void) {
    // Solo LECTURA vía XIP: no toca flash (device_init corre antes de que
    // core 1 esté lanzado, así que aquí no puede escribirse nada).
    const volatile PaletteFlashBlock *blk =
        (const volatile PaletteFlashBlock *)(XIP_BASE + palettes_flash_offset());

    bool ok = (blk->magic == PALETTE_FLASH_MAGIC) &&
              (blk->version == PALETTE_FLASH_VERSION) &&
              (blk->selected < PALETTES_COUNT);

    if (ok) {
        uint32_t crc = crc32_buf((const uint8_t *)blk, offsetof(PaletteFlashBlock, crc32));
        ok = (crc == blk->crc32);
    }

    if (ok) {
        // Bloque válido: cargar las paletas y la selección guardadas
        memcpy(active_palettes, (const void *)blk->palettes, sizeof(active_palettes));
        selected_palette = blk->selected;
    } else {
        // Primer arranque (o CRC inválido): inicialización limpia de fábrica.
        // No se escribe flash aquí; se grabará al primer guardado del editor
        // o al auto-guardado de la selección.
        memcpy(active_palettes, allpalettes, sizeof(active_palettes));
        selected_palette = 11;  // THE HOLY GRAIL PALETTE
    }
}

static void palettes_schedule_save(uint32_t delay_ms) {
    pending_save = true;
    pending_save_due = to_ms_since_boot(get_absolute_time()) + delay_ms;
}

// ===========================================================================
// RENDER DE LA UI (selección páginas 1-4 / editor página 5)
// ===========================================================================

static void draw_palette_ui() {
    for(int y=0; y<7; y++){
        float row_scale = (8.0f - (float)y) / 8.0f;
        uint32_t gam_val = (uint32_t)(row_scale * (float)BRIGHTNESS + 0.5f);
        if (gam_val < 2) gam_val = 2;
        trellis.setPixelColor(y * NUM_COLS, (gam_val << 16) | (gam_val << 8) | gam_val);
    }
    trellis.setPixelColor(7 * NUM_COLS, 0x444444);

    for(int y=0; y<8; y++){
        int pal_idx = y + (8 * current_page);
        for(int x=1; x<NUM_COLS; x++){
            if (pal_idx < 25) {
                trellis.setPixelColor(y * NUM_COLS + x, palettes_level_color((uint8_t)pal_idx, (uint8_t)x));
            } else {
                trellis.setPixelColor(y * NUM_COLS + x, 0);
            }
        }
    }

    // Indicador de "eligiendo slot destino" tras pulsar Guardar:
    // (0,0) parpadea en verde (0,255,0) / apagado.
    if (save_target_mode) {
        trellis.setPixelColor(0, editor_blink_on ? 0x00FF00 : 0x000000);
    }
    trellis.show();
}

static uint32_t editor_level_color(uint8_t level) {
    return ((uint32_t)editor_buf[0][level] << 16) |
           ((uint32_t)editor_buf[1][level] << 8) |
           (uint32_t)editor_buf[2][level];
}

static void draw_editor_ui() {
    // Fila 0: los 16 niveles del buffer de edición en vivo.
    // El nivel seleccionado parpadea sutilmente (atenuado a la mitad).
    for (int x = 0; x < PALETTE_LEVELS && x < NUM_COLS; x++) {
        uint32_t color = editor_level_color((uint8_t)x);
        if ((uint8_t)x == editor_level && !editor_blink_on) {
            color = ((color >> 1) & 0x007F7F7Fu);  // ~50% de brillo
        }
        trellis.setPixelColor(x, color);
    }

    // Filas 1-6: R+ / R- / G+ / G- / B+ / B-
    // El color de cada fila muestra el valor del canal del nivel en edición.
    const uint8_t rv = editor_buf[0][editor_level];
    const uint8_t gv = editor_buf[1][editor_level];
    const uint8_t bv = editor_buf[2][editor_level];
    for (int x = 0; x < NUM_COLS; x++) {
        trellis.setPixelColor(1 * NUM_COLS + x, ((uint32_t)rv << 16));           // R+
        trellis.setPixelColor(2 * NUM_COLS + x, ((uint32_t)rv << 16));           // R-
        trellis.setPixelColor(3 * NUM_COLS + x, ((uint32_t)gv << 8));            // G+
        trellis.setPixelColor(4 * NUM_COLS + x, ((uint32_t)gv << 8));            // G-
        trellis.setPixelColor(5 * NUM_COLS + x, (uint32_t)bv);                   // B+
        trellis.setPixelColor(6 * NUM_COLS + x, (uint32_t)bv);                   // B-
    }

    // Fila 7: Guardar (x=0..4) / Restaurar fábrica (x=5..10) / Volver (x=11..15)
    for (int x = 0; x < NUM_COLS; x++) {
        uint32_t color;
        if (x <= 4)        color = 0x808080;  // Guardar (blanco)
        else if (x <= 10)  color = 0x2020C0;  // Restaurar fábrica (azul)
        else               color = 0x101010;  // Volver (gris muy tenue)
        trellis.setPixelColor(7 * NUM_COLS + x, color);
    }
    trellis.show();
}

static void start_palette_preview() {
    palette_ui_active = false;
    palette_preview_active = true;
    palette_preview_start = to_ms_since_boot(get_absolute_time());
    device_led_cache_invalidate();
    for(int i=0; i<NUM_ROWS; i++){
        for(int j=0; j<NUM_COLS; j++){
            uint8_t val = j % 16;
            trellis.setPixelColor(i * NUM_COLS + j, palettes_level_color(selected_palette, val));
        }
    }
    trellis.show();
}

static void editor_enter() {
    // Buffer temporal inicializado desde la paleta activa
    memcpy(editor_buf, active_palettes[selected_palette], sizeof(editor_buf));
    if (editor_level >= PALETTE_LEVELS) editor_level = 1;
    editor_return_page = current_page;  // página de selección desde la que se entró
    draw_editor_ui();
}

// ===========================================================================
// MANEJO DE TECLAS DE LA UI
// ===========================================================================

// Fila del control -> canal (0=R,1=G,2=B) y dirección (+1/-1)
static void editor_apply_step(uint8_t row) {
    int ch  = (row - 1) / 2;
    int dir = ((row - 1) % 2 == 0) ? 1 : -1;
    int v   = (int)editor_buf[ch][editor_level] + dir;
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    editor_buf[ch][editor_level] = (uint8_t)v;
    draw_editor_ui();
}

static void handle_editor_key(uint8_t x, uint8_t y, uint8_t z) {
    if (z == 0) {
        // Soltar el control con auto-repeat
        if ((int8_t)y == repeat_row) repeat_row = -1;
        return;
    }

    if (y == 0) {
        // Fila 0: seleccionar el nivel a editar (parpadeo sutil)
        if (x < PALETTE_LEVELS) {
            editor_level = x;
            draw_editor_ui();
        }
        return;
    }

    if (y >= 1 && y <= 6) {
        // Filas 1-6: R+ / R- / G+ / G- / B+ / B-
        // Paso inmediato + auto-repeat al mantener (400 ms / 50 ms en task)
        repeat_row = (int8_t)y;
        uint32_t now = to_ms_since_boot(get_absolute_time());
        repeat_press_start = now;
        repeat_last_step = now;
        editor_apply_step(y);
        return;
    }

    if (y == 7) {
        if (x <= 4) {
            // GUARDAR: no sobrescribe nada todavía; saltar a las páginas 1-4
            // con el indicador verde parpadeante para elegir el slot destino.
            save_target_mode = true;
            current_page = editor_return_page % PALETTE_PAGES_SELECT;
            draw_palette_ui();
        } else if (x <= 10) {
            // RESTAURAR: valores de fábrica de la paleta activa (solo el buffer
            // de edición; se graba en flash al pulsar Guardar y elegir slot)
            memcpy(editor_buf, allpalettes[selected_palette], sizeof(editor_buf));
            draw_editor_ui();
        } else {
            // VOLVER a la selección de paletas
            current_page = editor_return_page % PALETTE_PAGES_SELECT;
            draw_palette_ui();
        }
    }
}

bool palettes_process_key(uint8_t x, uint8_t y, uint8_t z) {
    // FLAGS DE RETENCIÓN (gesto de 3 teclas + plasma)
    if (x == 13 && y == 7) key_13_7 = (z == 1);
    if (x == 14 && y == 7) key_14_7 = (z == 1);
    if (x == 15 && y == 7) key_15_7 = (z == 1);
    if (x == 0 && y == 7) key_0_7_held = (z == 1);

    // SI PLASMA ESTÁ ACTIVO, CUALQUIER BOTÓN LO CIERRA Y VUELVE AL UI
    if (plasma_preview_active) {
        if (z == 1) {
            plasma_preview_active = false;
            palette_ui_active = true;
            device_led_cache_invalidate();
            if (current_page == PALETTE_PAGE_EDITOR) draw_editor_ui();
            else draw_palette_ui();
        }
        return true;
    }

    // Durante el destello verde de confirmación, ignorar teclas
    if (save_flash_active) return true;

    // --- MODO ELEGIR SLOT DESTINO (tras pulsar Guardar en el editor) ---
    if (save_target_mode) {
        if (z == 1) {
            // El gesto de 3 teclas cancela el guardado sin sobrescribir nada
            if (key_13_7 && key_14_7 && key_15_7) {
                save_target_mode = false;
                current_page = PALETTE_PAGE_EDITOR;
                draw_editor_ui();
                return true;
            }
            if (x == 0 && y < 7) {
                // Columna 0 (filas 0-6): cancelar y volver al editor
                save_target_mode = false;
                current_page = PALETTE_PAGE_EDITOR;
                draw_editor_ui();
            } else if (x == 0 && y == 7) {
                // Navegación libre entre las páginas 1-4
                current_page = (current_page + 1) % PALETTE_PAGES_SELECT;
                draw_palette_ui();
            } else if (x > 0) {
                // Pulsar una fila de paleta = guardar aquí
                int slot = y + (8 * current_page);
                if (slot < 25) {
                    // Copiar la paleta editada al slot, seleccionarla y grabar
                    memcpy(active_palettes[slot], editor_buf, sizeof(editor_buf));
                    selected_palette = (uint8_t)slot;
                    device_led_cache_invalidate();
                    palettes_schedule_save(0);  // grabar bloque completo YA

                    // Breve destello verde en esa fila, luego preview normal
                    save_target_mode = false;
                    save_flash_active = true;
                    save_flash_start = to_ms_since_boot(get_absolute_time());
                    save_flash_row = y;
                    for (int i = 0; i < NUM_COLS; i++) {
                        trellis.setPixelColor(y * NUM_COLS + i, 0x00FF00);
                    }
                    trellis.show();
                }
            }
        }
        return true;
    }

    // GESTO DE ENTRADA A LA UI: (13,7)+(14,7)+(15,7) simultáneas
    if (key_13_7 && key_14_7 && key_15_7 && !palette_ui_active && !palette_preview_active) {
        palette_ui_active = true;
        device_led_cache_invalidate();
        if (current_page == PALETTE_PAGE_EDITOR) draw_editor_ui();
        else draw_palette_ui();
        return true;
    }

    // --- UI ACTIVA (selección páginas 1-4 / editor página 5) ---
    if (palette_ui_active) {
        if (z == 1) {
            if (current_page == PALETTE_PAGE_EDITOR) {
                handle_editor_key(x, y, z);
            } else if (x == 0) {
                if (y < 7) {
                    set_dynamic_gamma(y);
                    draw_palette_ui();
                } else if (y == 7) {
                    // Cambio de página: 1..4 selección + 5 editor
                    current_page = (current_page + 1) % (PALETTE_PAGES_SELECT + 1);
                    if (current_page == PALETTE_PAGE_EDITOR) editor_enter();
                    else draw_palette_ui();
                }
            } else {
                int chosen = y + (8 * current_page);
                if (chosen < 25) {
                    selected_palette = (uint8_t)chosen;
                    device_led_cache_invalidate();

                    if (key_0_7_held) {
                        // ENTRAR AL MODO PLASMA
                        palette_ui_active = false;
                        plasma_preview_active = true;
                    } else {
                        // PREVIEW NORMAL (1 SEGUNDO) + auto-guardado debounced
                        start_palette_preview();
                        palettes_schedule_save(AUTOSAVE_DELAY_MS);
                    }
                }
            }
        }
        return true;
    }

    if (palette_preview_active) return true;

    return false;  // evento no consumido: enviar al script iii o al host monome
}

// ===========================================================================
// TICK DE LA UI (llamado desde device_task / device_monome_loop)
// ===========================================================================

bool palettes_leds_suppressed(void) {
    return palette_ui_active || palette_preview_active || plasma_preview_active ||
           save_target_mode || save_flash_active;
}

palettes_task_event_t palettes_task(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());

    // 1. Destello verde de confirmación de guardado (~400 ms) -> preview normal
    if (save_flash_active && now - save_flash_start >= 400) {
        save_flash_active = false;
        start_palette_preview();
        // tras el preview, check_palette_preview repinta el grid normal
    }

    // 2. Timeout del preview de 1 s -> repintar el grid del script/host
    if (palette_preview_active && now - palette_preview_start >= 1000) {
        palette_preview_active = false;
        device_led_cache_invalidate();
        return (mode == 0) ? PALETTES_TASK_REPAINT_III : PALETTES_TASK_REPAINT_MONOME;
    }

    // 3. Parpadeos (indicador verde de destino / nivel del editor)
    if (now - last_blink_toggle >= 250) {
        last_blink_toggle = now;
        editor_blink_on = !editor_blink_on;
        if (save_target_mode) {
            // (0,0) en verde (0,255,0) / apagado
            trellis.setPixelColor(0, editor_blink_on ? 0x00FF00 : 0x000000);
            trellis.show();
        } else if (palette_ui_active && current_page == PALETTE_PAGE_EDITOR) {
            // Nivel en edición: parpadeo sutil (color pleno / color atenuado)
            uint32_t color = editor_level_color(editor_level);
            if (!editor_blink_on) color = ((color >> 1) & 0x007F7F7Fu);
            trellis.setPixelColor(editor_level, color);
            trellis.show();
        }
    }

    // 4. AUTO-REPEAT de R+/-, G+/-, B+/-: retardo 400 ms, luego cada 50 ms
    if (repeat_row >= 1 && repeat_row <= 6 &&
        palette_ui_active && current_page == PALETTE_PAGE_EDITOR && !save_target_mode) {
        if (now - repeat_press_start >= REPEAT_DELAY_MS &&
            now - repeat_last_step  >= REPEAT_RATE_MS) {
            repeat_last_step = now;
            editor_apply_step((uint8_t)repeat_row);
        }
    }

    // 5. AUTO-GUARDADO debounced (selección normal / guardado del editor)
    if (pending_save && (int32_t)(now - pending_save_due) >= 0) {
        pending_save = false;
        palettes_write_flash();
    }

    // 6. MODULACIÓN DE PLASMA EN TIEMPO REAL (~60 fps target limit)
    if (plasma_preview_active && now - last_plasma_update >= 16) {
        last_plasma_update = now;
        float t = (float)now * 0.0005f; // Factor de tiempo ultra-fluido
        for(int y=0; y<NUM_ROWS; y++) {
            for(int x=0; x<NUM_COLS; x++) {
                // Traducción FPU de C++: func[1] del Lua Original
                float val_f = 16.0f * (sinf((float)x / 3.0f + t * 1.0f) + cosf((float)y / 5.0f + t * 1.1f));
                int val = abs((int)val_f) % 16;
                trellis.setPixelColor(y * NUM_COLS + x, palettes_level_color(selected_palette, (uint8_t)val));
            }
        }
        trellis.show();
    }

    return PALETTES_TASK_NONE;
}


