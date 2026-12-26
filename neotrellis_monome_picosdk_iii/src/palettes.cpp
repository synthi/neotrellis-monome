/*
 * palettes.cpp - Motor de color + UI de paletas del NeoTrellis (iii / monome)
 *
 * Extraído 1:1 de device.cpp ("PALETTED EDITION V4 - ULTIMATE /
 * FORENSICALLY CORRECTED ENGINE V7: PLASMA ENGINE + CHROMATIC RECTIFICATION")
 * con idéntico comportamiento para las 4 páginas de selección, más:
 *
 *   - Página 5: Editor RGB en tiempo real (inspirado en FREEPOET-GRID)
 *       Fila 1   : muestra en vivo los 15 niveles (columna = nivel; C1 = nivel
 *                  0 fijo apagado). No es un selector: se pinta a través del
 *                  motor de color completo con el brillo/gamma activo, así que
 *                  es idéntico al color real que tendrá la paleta al salir.
 *       Filas 2-7: edición DIRECTA por columna (como FREEPOET-GRID):
 *                  - C2..C16 (x = 1..15): +/- del nivel de ESA misma columna
 *                  - C1 (x = 0): control MAESTRO del canal sobre los 15 niveles
 *                    a la vez (matiz blanco para distinguirlo)
 *                  + / - atenuados (100 / 26), auto-repeat 400 ms / 50 ms que
 *                  se detiene al soltar la tecla. Botones y barra escalados
 *                  con el brillo activo (current_brightness_row, suelo 0.35)
 *                  para respetar el presupuesto de brillo del hardware.
 *       Fila 8   : C1 PÁG (cambia de página, igual que en páginas 1-4) |
 *                  C2-C7 GUARDAR | C8-C12 RESTAURAR fábrica | C13-C16 CANCELAR
 *   - Páginas 1-4: muestran las 25 paletas reales (active_palettes, cargadas
 *     de flash si el CRC32 es válido). Tocar una fila la selecciona
 *     (selected_palette) y graba la selección en flash tras 2 s.
 *   - Guardar desde el editor: al pulsar GUARDAR se salta a las páginas 1-4
 *     (save_target_mode) con (C1,F1) verde parpadeante y la fila de la paleta
 *     activa en parpadeo suave; C1,F8 navega páginas y C1 (F1-F7) cancela.
 *     Pulsar cualquier fila de paleta copia el buffer editado DIRECTAMENTE en
 *     esa fila (active_palettes[slot]), la deja activa (selected_palette),
 *     graba el bloque completo en flash (CRC32) al instante y confirma con un
 *     doble parpadeo rojo (255,0,0) de ~120 ms por destello; al terminar la
 *     fila queda pintada con el nuevo degradado y se sale de save_target_mode.
 *   - Todo el dibujado de la UI pasa por ui_px()/ui_flush(): sombra por celda
 *     y volcado por chip 4x4 con setPixelColorLocal() + writePixelsBulk()
 *     (1-2 transacciones I2C por chip que cambia; antes 1 por píxel).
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
// Chips 4x4 (definidos en device.cpp). El dibujado de la UI escribe en la RAM
// local de cada chip (setPixelColorLocal, 0 I2C) y vuelca por chip con
// writePixelsBulk() + show(): 1-2 transacciones I2C por chip en vez de una
// por pixel.
extern Adafruit_NeoTrellis trellis_array[NUM_ROWS / 4][NUM_COLS / 4];
// Cache de LEDs de device.cpp (sendLeds_iii). La UI de paletas pinta por su
// cuenta, saltandose local_leds[], asi que al entrar/salir de la UI o cambiar
// de paleta hay que invalidar la cache para que el siguiente repintado vuelque
// los 128 pixeles.
extern "C" void device_led_cache_invalidate(void);

// ===========================================================================
// DIBUJADO EN BLOQUE DE LA UI (sombra + volcado por chip 4x4)
// ---------------------------------------------------------------------------
// Antes: cada vista (paginas 1-4, editor, preview, parpadeos, plasma) hacia
// hasta 128 x trellis.setPixelColor() = 128 transacciones I2C (~330 us cada
// una a 400 kHz = ~42 ms por cuadro).
// Ahora: toda la UI pasa por ui_px(x, y, rgb):
//   - ui_shadow[] recuerda el color que la UI cree tener en cada celda: si el
//     color no cambia no se toca nada (coste 0 para celdas iguales),
//   - las celdas que cambian se dejan en la RAM local de su chip
//     (setPixelColorLocal) y se marca el chip 4x4 como sucio,
//   - ui_flush() vuelca SOLO los chips sucios con writePixelsBulk() (8 px =
//     26 B por transaccion, 2 por chip) + un show() por chip.
// Un parpadeo de 1 celda cuesta 1 transaccion (~0.5 ms); un volcado completo
// ~24 ms (antes ~42 ms y con 128 transacciones).
// ===========================================================================
#define UI_CHIPS_X (NUM_COLS / 4)
#define UI_CHIPS_Y (NUM_ROWS / 4)

// Pixeles por transaccion I2C al volcar un chip. 8 -> 26 B (2 transacciones
// por chip; cabe de sobra en el buffer de 32 B del ATSAMD09 del NeoTrellis).
// Subirlo a 16 (50 B, 1 transaccion) acelera el volcado completo pero excede
// el buffer de 32 B del seesaw clasico: dejarlo en 8 salvo medicion positiva.
#ifndef UI_CHIP_BULK_PX
#define UI_CHIP_BULK_PX 8
#endif

static uint32_t ui_shadow[NUM_ROWS * NUM_COLS];
static uint16_t ui_chip_mask = 0;

static void ui_invalidate(void) {
    for (int i = 0; i < NUM_ROWS * NUM_COLS; i++) ui_shadow[i] = 0xFFFFFFFFu;
    ui_chip_mask = 0;
}

static uint32_t ui_dim_half(uint32_t c) {
    return (c >> 1) & 0x007F7F7Fu;   // ~50% de brillo por canal
}

static void ui_px(int x, int y, uint32_t rgb) {
    if (x < 0 || x >= NUM_COLS || y < 0 || y >= NUM_ROWS) return;
    rgb &= 0x00FFFFFFu;
    const int idx = y * NUM_COLS + x;
    if (ui_shadow[idx] == rgb) return;
    ui_shadow[idx] = rgb;
    Adafruit_NeoTrellis *chip = &trellis_array[y / 4][x / 4];
    chip->pixels.setPixelColorLocal((uint16_t)((y % 4) * 4 + (x % 4)), rgb);
    ui_chip_mask |= (uint16_t)(1u << ((y / 4) * UI_CHIPS_X + (x / 4)));
}

static void ui_flush(void) {
    if (!ui_chip_mask) return;
    for (int cy = 0; cy < UI_CHIPS_Y; cy++) {
        for (int cx = 0; cx < UI_CHIPS_X; cx++) {
            if (!(ui_chip_mask & (uint16_t)(1u << (cy * UI_CHIPS_X + cx)))) continue;
            Adafruit_NeoTrellis *chip = &trellis_array[cy][cx];
            for (uint16_t px = 0; px < 16; px += UI_CHIP_BULK_PX) {
                chip->pixels.writePixelsBulk(px, UI_CHIP_BULK_PX);
            }
            chip->pixels.show();
        }
    }
    ui_chip_mask = 0;
}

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
static uint8_t current_page = 0;   // 0..3 = paginas 1..4 de seleccion; 4 = editor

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
static uint8_t  editor_return_page = 0;         // página de selección de la que se vino
static bool     editor_blink_on = true;         // parpadeo del modo "elegir fila destino"
static uint32_t last_blink_toggle = 0;

// --- Flujo de guardado con selector de destino ---
static bool     save_target_mode = false;       // eligiendo fila destino en páginas 1-4
static bool     save_flash_active = false;      // confirmación: doble destello rojo
static uint32_t save_flash_start = 0;
static uint8_t  save_flash_row = 0;
static int8_t   save_flash_phase = -1;          // 0 rojo, 1 negro, 2 rojo, 3 negro
#define SAVE_BLINK_HALF_MS  120                          // medio período (on / off)
#define SAVE_BLINK_COUNT    2                            // 2 destellos rojos
#define SAVE_BLINK_TOTAL_MS (SAVE_BLINK_HALF_MS * 2 * SAVE_BLINK_COUNT)  // 480 ms

// --- Auto-repeat de R+/-, G+/-, B+/- ---
static int8_t   repeat_row = -1;                // fila 1..6 mantenida (-1 = ninguna)
static int8_t   repeat_col = -1;                // columna mantenida (0 = C1 maestro)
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

// Motor de color V7 aplicado a un color crudo (R,G,B originales) y un nivel:
// lo usan tanto las paletas activas (get_color_for_level) como el buffer de
// edición de la Página 5 (editor_level_color) -> así la fila 1 del editor se ve
// EXACTAMENTE igual que el color real de la paleta en las páginas 1-4.
static void get_color_for_rgb(uint32_t r_orig, uint32_t g_orig, uint32_t b_orig,
                              uint8_t val, uint32_t *r_out, uint32_t *g_out, uint32_t *b_out) {
    if (val == 0) {
        *r_out = 0; *g_out = 0; *b_out = 0;
        return;
    }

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

static void get_color_for_level(uint8_t pal_idx, uint8_t val,
                               uint32_t *r_out, uint32_t *g_out, uint32_t *b_out) {
    get_color_for_rgb((uint32_t)active_palettes[pal_idx][0][val],
                      (uint32_t)active_palettes[pal_idx][1][val],
                      (uint32_t)active_palettes[pal_idx][2][val],
                      val, r_out, g_out, b_out);
}

// Escala un color de la UI (botones RGB y barra de la página 5) por el mismo
// row_scale del motor (current_brightness_row) con un SUELO legible (0.35) para
// que en los pasos más bajos de gamma no se apaguen del todo. Respeta así el
// presupuesto de brillo configurado en C1,F1-F7.
#define UI_BRIGHT_FLOOR 0.35f
static uint32_t ui_brightness_rgb(uint32_t rgb) {
    float s = (8.0f - (float)current_brightness_row) / 8.0f;
    if (s < UI_BRIGHT_FLOOR) s = UI_BRIGHT_FLOOR;
    uint32_t r = (uint32_t)((float)((rgb >> 16) & 0xFFu) * s + 0.5f);
    uint32_t g = (uint32_t)((float)((rgb >>  8) & 0xFFu) * s + 0.5f);
    uint32_t b = (uint32_t)((float)( rgb        & 0xFFu) * s + 0.5f);
    return (r << 16) | (g << 8) | b;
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
    ui_invalidate();   // la sombra de dibujo de la UI arranca vacia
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
        ui_px(0, y, (gam_val << 16) | (gam_val << 8) | gam_val);
    }
    ui_px(0, 7, 0x444444);

    // Fila de la paleta activa: en modo "elegir fila destino" parpadea suave
    // (atenuada a la mitad) para indicar cual está activa ahora mismo.
    const bool blink_row = save_target_mode && ((int)selected_palette / 8 == (int)current_page);
    const int blink_y = (int)selected_palette % 8;

    for(int y=0; y<8; y++){
        int pal_idx = y + (8 * current_page);
        for(int x=1; x<NUM_COLS; x++) {
            uint32_t color = 0;
            if (pal_idx < PALETTES_COUNT) {
                color = palettes_level_color((uint8_t)pal_idx, (uint8_t)x);
                if (blink_row && y == blink_y && !editor_blink_on) color = ui_dim_half(color);
            }
            ui_px(x, y, color);
        }
    }

    // Indicador de "eligiendo fila destino" tras pulsar Guardar:
    // (0,0) parpadea en verde (0,255,0) / apagado.
    if (save_target_mode) {
        ui_px(0, 0, editor_blink_on ? 0x00FF00 : 0x000000);
    }
    ui_flush();
}

// Color del nivel en edición tal como se verá al salir del editor: pasa por el
// MISMO motor V7 (brillo/gamma activos) que las páginas 1-4.
static uint32_t editor_level_color(uint8_t level) {
    if (level == 0 || level >= PALETTE_LEVELS) return 0;  // nivel 0 siempre apagado
    uint32_t r, g, b;
    get_color_for_rgb((uint32_t)editor_buf[0][level],
                      (uint32_t)editor_buf[1][level],
                      (uint32_t)editor_buf[2][level],
                      level, &r, &g, &b);
    return (r << 16) | (g << 8) | b;
}

static void draw_editor_ui() {
    // Fila 0 (F1): muestra en vivo los 15 niveles (columna = nivel).
    // No es un selector: pulsarla no hace nada. C1 = nivel 0 (negro fijo).
    // Cada nivel se pinta con el motor de color completo (brillo/gamma activo),
    // así que el degradado es idéntico al que tendrá la paleta al guardar.
    for (int x = 0; x < NUM_COLS; x++) {
        uint32_t color = 0;
        if (x >= 1 && x < PALETTE_LEVELS) color = editor_level_color((uint8_t)x);
        ui_px(x, 0, color);
    }

    // Filas 1-6 (F2..F7): R+ / R- / G+ / G- / B+ / B-
    //   C2..C16 (x = 1..15): +/- DIRECTO del nivel de esa misma columna
    //                        (+ = 100, - = 26)
    //   C1 (x = 0)          : control MAESTRO del canal sobre TODOS los niveles
    //                        1..15 (matiz blanco para distinguirlo a simple vista)
    // Todo se escala con el brillo activo (ui_brightness_rgb, suelo legible)
    // para respetar el presupuesto de brillo y no deslumbrar.
    static const uint32_t row_colors[6] = {
        0x640000u, 0x1A0000u,   // R+ (100,0,0) / R- (26,0,0)
        0x006400u, 0x001A00u,   // G+ / G-
        0x000064u, 0x00001Au    // B+ / B-
    };
    static const uint32_t master_colors[6] = {
        0x822828u, 0x2D0E0Eu,   // R+ maestro (130,40,40) / R- maestro (45,14,14)
        0x288228u, 0x0E2D0Eu,   // G+ / G- maestro
        0x282882u, 0x0E0E2Du    // B+ / B- maestro
    };
    for (int y = 1; y <= 6; y++) {
        for (int x = 0; x < NUM_COLS; x++)
            ui_px(x, y, ui_brightness_rgb((x == 0) ? master_colors[y - 1] : row_colors[y - 1]));
    }

    // Fila 7 (F8): C1 PAG | C2-C7 GUARDAR | C8-C12 RESTAURAR | C13-C16 CANCELAR
    // (C1 es el cambio de pagina en TODAS las paginas: nunca se pisa)
    for (int x = 0; x < NUM_COLS; x++) {
        uint32_t color;
        if (x == 0)       color = 0x444444u;  // PAG (gris igual que paginas 1-4)
        else if (x <= 6)  color = 0xFFFFFFu;  // GUARDAR (blanco)
        else if (x <= 11) color = 0x2040FFu;  // RESTAURAR fábrica (azul)
        else              color = 0x800000u;  // CANCELAR (rojo tenue)
        ui_px(x, 7, ui_brightness_rgb(color));
    }
    ui_flush();
}

static void start_palette_preview() {
    palette_ui_active = false;
    palette_preview_active = true;
    palette_preview_start = to_ms_since_boot(get_absolute_time());
    device_led_cache_invalidate();
    for(int i=0; i<NUM_ROWS; i++){
        for(int j=0; j<NUM_COLS; j++){
            uint8_t val = j % 16;
            ui_px(j, i, palettes_level_color(selected_palette, val));
        }
    }
    ui_flush();
}

// Entra en la pagina 5 (editor RGB). `return_page` es la pagina de seleccion
// (0..3) desde la que se llego, capturada ANTES de cambiar a la pagina 5.
static void editor_enter(uint8_t return_page) {
    // Buffer temporal inicializado desde la paleta activa
    memcpy(editor_buf, active_palettes[selected_palette], sizeof(editor_buf));
    editor_return_page = return_page;
    repeat_row = -1;
    draw_editor_ui();
}

// ===========================================================================
// MANEJO DE TECLAS DE LA UI
// ===========================================================================

// Aplica un paso (+/-1) del canal correspondiente a la fila:
//   col == 0  -> control MAESTRO (C1): TODOS los niveles 1..15, clamp 0..255
//   col 1..15 -> edición DIRECTA del nivel de esa misma columna (lv = col)
// El nivel 0 nunca se toca (siempre apagado).
static void editor_apply_step(uint8_t row, uint8_t col) {
    int ch  = (row - 1) / 2;
    int dir = ((row - 1) % 2 == 0) ? 1 : -1;
    if (col == 0) {
        for (int lv = 1; lv < PALETTE_LEVELS; lv++) {
            int v = (int)editor_buf[ch][lv] + dir;
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            editor_buf[ch][lv] = (uint8_t)v;
        }
    } else {
        int lv = (int)col;
        if (lv >= PALETTE_LEVELS) lv = PALETTE_LEVELS - 1;
        int v = (int)editor_buf[ch][lv] + dir;
        if (v < 0) v = 0;
        if (v > 255) v = 255;
        editor_buf[ch][lv] = (uint8_t)v;
    }
    draw_editor_ui();
}

// Cambio de pagina comun a la seleccion (1..4) y al editor (5):
//   1 -> 2 -> 3 -> 4 -> 5 -> 1
// Al entrar en la pagina 5 se captura la pagina de ORIGEN (prev) antes de
// cambiar, para que Guardar/Cancelar vuelvan a la pagina correcta.
static void palette_next_page(void) {
    uint8_t prev = current_page;
    repeat_row = -1;
    current_page = (uint8_t)((current_page + 1) % (PALETTE_PAGES_SELECT + 1));
    if (current_page == PALETTE_PAGE_EDITOR) {
        editor_enter(prev);   // captura editor_return_page = prev
    } else {
        draw_palette_ui();
    }
}

static void handle_editor_key(uint8_t x, uint8_t y, uint8_t z) {
    if (z == 0) {
        // Soltar el control con auto-repeat: parar la repeticion
        if ((int8_t)y == repeat_row && (int8_t)x == repeat_col) repeat_row = -1;
        return;
    }

    if (y == 0) {
        // Fila 0 (F1): muestra en vivo de los 15 niveles. No es un selector:
        // pulsarla no hace nada (se edita directamente en las columnas).
        return;
    }

    if (y >= 1 && y <= 6) {
        // Filas 1-6 (F2..F7): R+ / R- / G+ / G- / B+ / B-
        //   C1 (x == 0)      : control MAESTRO (todos los niveles 1..15)
        //   C2..C16 (x > 0)  : edición DIRECTA del nivel de ESA columna (lv = x)
        // Paso inmediato + auto-repeat al mantener (400 ms / 50 ms en task).
        // El repeat se para al soltar (z == 0) o al cambiar de pagina.
        repeat_row = (int8_t)y;
        repeat_col = (int8_t)x;
        uint32_t now = to_ms_since_boot(get_absolute_time());
        repeat_press_start = now;
        repeat_last_step = now;
        editor_apply_step(y, x);
        return;
    }

    if (y == 7) {
        if (x == 0) {
            // PAG (C1, F8): cicla a la pagina siguiente (1->2->3->4->5->1).
            // key_0_7_held a false para no dejar armado el plasma al volver.
            key_0_7_held = false;
            palette_next_page();
        } else if (x <= 6) {
            // GUARDAR (C2..C7, F8): salta a las paginas 1-4 a elegir la FILA
            // que se sustituye (indicador verde en (0,0) + parpadeo de la
            // fila de la paleta activa). C1 (F1-F7) cancela; C1,F8 navega.
            repeat_row = -1;
            save_target_mode = true;
            current_page = editor_return_page % PALETTE_PAGES_SELECT;
            draw_palette_ui();
        } else if (x <= 11) {
            // RESTAURAR (C8..C12, F8): valores de fabrica de la paleta activa
            // (solo el buffer de edicion; no se graba flash hasta guardar)
            memcpy(editor_buf, allpalettes[selected_palette], sizeof(editor_buf));
            draw_editor_ui();
        } else {
            // CANCELAR (C13..C16, F8): descarta el buffer y vuelve a la pagina
            // de seleccion desde la que se entro, sin tocar flash.
            repeat_row = -1;
            memcpy(editor_buf, active_palettes[selected_palette], sizeof(editor_buf));
            current_page = editor_return_page % PALETTE_PAGES_SELECT;
            draw_palette_ui();
        }
    }
}

// Confirmación de guardado: pinta la fila destino en rojo (255,0,0) o la
// apaga (negro) durante el doble parpadeo. Usa la sombra + volcado en bloque,
// así que solo se manda el chip 4x4 que cambia.
static void draw_confirm_row(bool red) {
    uint32_t color = red ? 0xFF0000u : 0x000000u;
    for (int x = 0; x < NUM_COLS; x++) ui_px(x, (int)save_flash_row, color);
    ui_flush();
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

    // Durante el doble destello rojo de confirmación, ignorar teclas
    if (save_flash_active) return true;

    // --- MODO ELEGIR FILA DESTINO (tras pulsar Guardar en el editor) ---
    if (save_target_mode) {
        if (z == 1) {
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
                // Pulsar una fila de paleta = guardar el buffer en esa fila
                int slot = y + (8 * current_page);
                if (slot < PALETTES_COUNT) {
                    // 1) Copiar el buffer editado a esa fila y dejarla activa
                    memcpy(active_palettes[slot], editor_buf, sizeof(editor_buf));
                    selected_palette = (uint8_t)slot;

                    // 2) Grabar el bloque completo en flash (magic + CRC32) YA
                    palettes_write_flash();

                    // 3) Confirmación: doble parpadeo rojo (255,0,0) de la fila
                    save_target_mode = false;
                    save_flash_active = true;
                    save_flash_start = to_ms_since_boot(get_absolute_time());
                    save_flash_row = y;
                    save_flash_phase = 0;
                    draw_confirm_row(true);
                }
            }
        }
        return true;
    }

    // GESTO DE ENTRADA A LA UI: (13,7)+(14,7)+(15,7) simultáneas
    if (key_13_7 && key_14_7 && key_15_7 && !palette_ui_active && !palette_preview_active) {
        palette_ui_active = true;
        // Los LEDs pueden venir de sendLeds_iii() o del script: la sombra de la
        // UI ya no es fiable y hay que reenviar el primer cuadro completo.
        ui_invalidate();
        device_led_cache_invalidate();
        if (current_page == PALETTE_PAGE_EDITOR) draw_editor_ui();
        else draw_palette_ui();
        return true;
    }

    // --- UI ACTIVA (selección páginas 1-4 / editor página 5) ---
    if (palette_ui_active) {
        if (current_page == PALETTE_PAGE_EDITOR) {
            // El editor recibe también z == 0 (soltar): con eso el auto-repeat
            // de R+/-, G+/-, B+/- se detiene al levantar el dedo.
            handle_editor_key(x, y, z);
        } else if (z == 1) {
            if (x == 0) {
                if (y < 7) {
                    set_dynamic_gamma(y);
                    draw_palette_ui();
                } else if (y == 7) {
                    // Cambio de página: 1..4 selección + 5 editor
                    palette_next_page();
                }
            } else {
                int chosen = y + (8 * current_page);
                if (chosen < PALETTES_COUNT) {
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

    // 1. Confirmación de guardado: doble destello rojo (255,0,0) de la fila
    //    destino (120 ms encendida / 120 ms apagada, x2). Al terminar, la fila
    //    queda pintada con el nuevo degradado en la vista de selección.
    if (save_flash_active) {
        uint32_t el = now - save_flash_start;
        if (el >= SAVE_BLINK_TOTAL_MS) {
            save_flash_active = false;
            save_flash_phase = -1;
            draw_palette_ui();
        } else {
            int8_t phase = (int8_t)(el / SAVE_BLINK_HALF_MS);
            if (phase != save_flash_phase) {
                save_flash_phase = phase;
                draw_confirm_row((phase & 1) == 0);
            }
        }
    }

    // 2. Timeout del preview de 1 s -> repintar el grid del script/host
    if (palette_preview_active && now - palette_preview_start >= 1000) {
        palette_preview_active = false;
        device_led_cache_invalidate();
        ui_invalidate();   // el repintado del script/host reescribira los chips
        return (mode == 0) ? PALETTES_TASK_REPAINT_III : PALETTES_TASK_REPAINT_MONOME;
    }

    // 3. Parpadeos (indicador verde de destino / fila de la paleta activa)
    if (now - last_blink_toggle >= 250) {
        last_blink_toggle = now;
        editor_blink_on = !editor_blink_on;
        if (save_target_mode) {
            // (0,0) en verde (0,255,0) / apagado + fila de la paleta activa en
            // parpadeo suave (draw_palette_ui solo reenvia lo que cambia)
            draw_palette_ui();
        }
    }

    // 4. AUTO-REPEAT de R+/-, G+/-, B+/-: retardo 400 ms, luego cada 50 ms
    //    (en C1 = maestro de los 15 niveles; en C2..C16 = nivel de esa columna)
    if (repeat_row >= 1 && repeat_row <= 6 &&
        palette_ui_active && current_page == PALETTE_PAGE_EDITOR && !save_target_mode) {
        if (now - repeat_press_start >= REPEAT_DELAY_MS &&
            now - repeat_last_step  >= REPEAT_RATE_MS) {
            repeat_last_step = now;
            editor_apply_step((uint8_t)repeat_row,
                              (uint8_t)((repeat_col < 0) ? 0 : repeat_col));
        }
    }

    // 5. AUTO-GUARDADO debounced (selección normal / guardado del editor)
    if (pending_save && (int32_t)(now - pending_save_due) >= 0) {
        pending_save = false;
        palettes_write_flash();
    }

    // 6. MODULACIÓN DE PLASMA EN TIEMPO REAL (60 fps target)
    if (plasma_preview_active && now - last_plasma_update >= 16) {
        last_plasma_update = now;
        float t = (float)now * 0.0005f; // Factor de tiempo ultra-fluido
        // Los 16 colores del cuadro se calculan una sola vez (antes: 128
        // llamadas con flotantes dentro del bucle de pixeles).
        uint32_t cols[PALETTE_LEVELS];
        for (uint8_t v = 0; v < PALETTE_LEVELS; v++)
            cols[v] = palettes_level_color(selected_palette, v);
        for(int y=0; y<NUM_ROWS; y++) {
            for(int x=0; x<NUM_COLS; x++) {
                // Traducción FPU de C++: func[1] del Lua Original
                float val_f = 16.0f * (sinf((float)x / 3.0f + t * 1.0f) + cosf((float)y / 5.0f + t * 1.1f));
                int val = abs((int)val_f) % 16;
                ui_px(x, y, cols[val]);
            }
        }
        ui_flush();
    }

    return PALETTES_TASK_NONE;
}


