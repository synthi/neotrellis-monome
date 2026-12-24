/*
 * device.cpp - NeoTrellis device implementation for iii (PALETTED EDITION V4 - ULTIMATE)
 * FORENSICALLY CORRECTED ENGINE V7: PLASMA ENGINE + CHROMATIC RECTIFICATION
 */

// 1. LIBRERÍAS ESTÁNDAR PRIMERO (Inmunes a la contaminación de macros)
#include <math.h>
#include <string.h>
#include "pico/time.h"
#include "pico/stdlib.h"
#include "tusb.h"

// 2. LIBRERÍAS DE TERCEROS DESPUÉS
#include "MonomeSerialDevice.h"
#include "Adafruit_seesaw/Adafruit_NeoTrellis.h"

// 3. NEUTRALIZACIÓN DE MACROS TÓXICAS DE ADAFRUIT
#undef min
#undef max

#include "config.h"
#include "palettes.h"

extern "C" {
#include "device.h"
#include "device_ext.h"
#include "serial.h"
#include "util.h"
#include "flash.h"
}

extern uint8_t mode;
extern uint8_t g_monome_mode;

#if GRIDCOUNT == SIXTEEN
Adafruit_NeoTrellis trellis_array[NUM_ROWS / 4][NUM_COLS / 4] = {
    {Adafruit_NeoTrellis(addrRowOne[0])}};
#endif

#if GRIDCOUNT == SIXTYFOUR
Adafruit_NeoTrellis trellis_array[NUM_ROWS / 4][NUM_COLS / 4] = {
    {Adafruit_NeoTrellis(addrRowOne[0]), Adafruit_NeoTrellis(addrRowOne[1])},
    {Adafruit_NeoTrellis(addrRowTwo[0]), Adafruit_NeoTrellis(addrRowTwo[1])}};
#endif

#if GRIDCOUNT == ONETWENTYEIGHT
Adafruit_NeoTrellis trellis_array[NUM_ROWS / 4][NUM_COLS / 4] = {
    {Adafruit_NeoTrellis(addrRowOne[0]), Adafruit_NeoTrellis(addrRowOne[1]),
     Adafruit_NeoTrellis(addrRowOne[2]), Adafruit_NeoTrellis(addrRowOne[3])},
    {Adafruit_NeoTrellis(addrRowTwo[0]), Adafruit_NeoTrellis(addrRowTwo[1]),
     Adafruit_NeoTrellis(addrRowTwo[2]), Adafruit_NeoTrellis(addrRowTwo[3])}};
#endif

Adafruit_MultiTrellis trellis((Adafruit_NeoTrellis *)trellis_array, NUM_ROWS / 4, NUM_COLS / 4);

MonomeSerialDevice mdp;
static int prevLedBuffer[MonomeSerialDevice::MAXLEDCOUNT];

static uint8_t local_leds[NUM_ROWS * NUM_COLS];
static uint8_t mmap[NUM_ROWS * NUM_COLS];
static bool    grid_dirty = false;

#define GRID_EVENTS_MAX 64
static uint8_t grid_event_count = 0;
static struct {
    uint8_t x;
    uint8_t y;
    uint8_t z;
} grid_events[GRID_EVENTS_MAX];

static void grid_add_event(uint8_t x, uint8_t y, uint8_t z) {
    if (grid_event_count < GRID_EVENTS_MAX) {
        grid_events[grid_event_count].x = x;
        grid_events[grid_event_count].y = y;
        grid_events[grid_event_count].z = z;
        grid_event_count++;
    }
}

// ===========================================================================
// MOTOR DE COLOR Y UI DE PALETAS -> src/palettes.{h,cpp}
// (25 paletas, 4 paginas de seleccion identicas + pagina 5 Editor RGB,
//  plasma ~60fps, persistencia en el ultimo sector de 4KB de flash)
// ===========================================================================

// ===========================================================================
// LEDs en modo iii: volcado I2C en bloque por chip + cache por celda
// ---------------------------------------------------------------------------
// Antes: 128 x trellis.setPixelColor() = 128 transacciones I2C por cuadro
// (una por pixel; ~330 us cada una a 400 kHz = ~42 ms por refresco).
// Ahora:
//   - el color de cada celda se calcula con la paleta activa y se deja solo
//     en la RAM local del chip (setPixelColorLocal: 0 trafico I2C),
//   - cada chip 4x4 se vuelca en 2 transacciones de 8 pixeles (26 B: 2 de
//     direccion + 24 de RGB, comodo para el buffer I2C del ATSAMD09) y un
//     unico show(),
//   - prev_local_leds[] guarda el nivel por celda del ultimo volcado: solo se
//     toca el bus (y solo se hace show()) en los chips que cambiaron de verdad.
// Resultado: ~2-4 ms por cuadro completo (antes ~42 ms) y 0 ms si nada cambio.
// La cache se invalida al entrar/salir de la UI de paletas o cambiar de paleta
// (la UI dibuja directo sobre trellis y no pasa por local_leds[]).
// ===========================================================================
#define LED_CHIP_PX 8   // pixeles por transaccion I2C (8 x 3 B + 2 = 26 B)

static uint8_t prev_local_leds[NUM_ROWS * NUM_COLS];
static bool    prev_local_leds_valid = false;
static bool    leds_suppressed_last = false;

extern "C" void device_led_cache_invalidate(void) {
    prev_local_leds_valid = false;
}

static void sendLeds_iii() {
    if (palettes_leds_suppressed()) {
        // La UI de paletas pinta por su cuenta: la cache queda obsoleta
        leds_suppressed_last = true;
        return;
    }
    if (leds_suppressed_last) {
        leds_suppressed_last = false;
        prev_local_leds_valid = false;
    }

    const bool force_all = !prev_local_leds_valid;
    const int chips_x = NUM_COLS / 4;
    const int chips_y = NUM_ROWS / 4;

    for (int cy = 0; cy < chips_y; cy++) {
        for (int cx = 0; cx < chips_x; cx++) {
            Adafruit_NeoTrellis *chip = &trellis_array[cy][cx];
            bool changed = false;
            for (int ly = 0; ly < 4; ly++) {
                for (int lx = 0; lx < 4; lx++) {
                    const int gidx = (cy * 4 + ly) * NUM_COLS + (cx * 4 + lx);
                    const uint8_t val = local_leds[gidx];
                    if (!force_all && val == prev_local_leds[gidx]) continue;
                    prev_local_leds[gidx] = val;
                    // Pixel local dentro del chip = NEO_TRELLIS_XY(lx, ly)
                    chip->pixels.setPixelColorLocal((uint16_t)(ly * 4 + lx),
                                                    palettes_active_color(val));
                    changed = true;
                }
            }
            if (!changed) continue;
            for (uint16_t px = 0; px < 16; px += LED_CHIP_PX) {
                chip->pixels.writePixelsBulk(px, LED_CHIP_PX);
            }
            chip->pixels.show();
        }
    }
    if (force_all) prev_local_leds_valid = true;
}

static void sendLeds_monome() {
    if (palettes_leds_suppressed()) return;
    bool dirty = false;
    for (int i = 0; i < NUM_ROWS * NUM_COLS; i++) {
        uint8_t val = mdp.leds[i];
        if (val != (uint8_t)prevLedBuffer[i]) {
            trellis.setPixelColor(i, palettes_active_color(val));
            prevLedBuffer[i] = val;
            dirty = true;
        }
    }
    if (dirty) trellis.show();
}

static TrellisCallback keyCallback(keyEvent evt) {
    if (evt.bit.EDGE != SEESAW_KEYPAD_EDGE_RISING && evt.bit.EDGE != SEESAW_KEYPAD_EDGE_FALLING) return 0;

    uint8_t x = evt.bit.NUM % NUM_COLS;
    uint8_t y = evt.bit.NUM / NUM_COLS;
    uint8_t z = (evt.bit.EDGE == SEESAW_KEYPAD_EDGE_RISING) ? 1 : 0;

    // UI de paletas en el propio grid. Si la tecla fue consumida por la
    // UI no llega ni al script iii ni al host monome.
    if (palettes_process_key(x, y, z)) return 0;

    if (mode == 0) {
        grid_add_event(x, y, z);
    } else {
        mdp.sendGridKey(x, y, z);
    }
    return 0;
}

static TrellisCallback keyCheck(keyEvent evt) {
    uint8_t x = evt.bit.NUM % NUM_COLS;
    uint8_t y = evt.bit.NUM / NUM_COLS;
    uint8_t z = (evt.bit.EDGE == SEESAW_KEYPAD_EDGE_RISING) ? 1 : 0;
    if (x == 0 && y == 0 && z == 1) {
        mode = 1; 
    }
    return 0;
}

extern "C" bool check_device_key() {
    trellis_array[0][0].setKeypadEvent(NEO_TRELLIS_KEY(0), SEESAW_KEYPAD_EDGE_HIGH, true);
    bool detected = false;
    for (int i = 0; i < 50 && !detected; i++) {
        sleep_ms(10);
        uint8_t count = trellis_array[0][0].getKeypadCount();
        sleep_us(500);
        if (count > 0) {
            keyEventRaw e[count];
            trellis_array[0][0].readKeypad(e, count);
            for (int j = 0; j < count; j++) {
                uint8_t key = NEO_TRELLIS_SEESAW_KEY(e[j].bit.NUM);
                if (key == 0 && e[j].bit.EDGE == SEESAW_KEYPAD_EDGE_HIGH) {
                    mode = (mode == 0) ? 1 : 0;
                    detected = true;
                    break;
                }
            }
        }
    }
    trellis_array[0][0].setKeypadEvent(NEO_TRELLIS_KEY(0), SEESAW_KEYPAD_EDGE_HIGH, false);
    trellis_array[0][0].setKeypadEvent(NEO_TRELLIS_KEY(0), SEESAW_KEYPAD_EDGE_RISING, true);
    trellis_array[0][0].setKeypadEvent(NEO_TRELLIS_KEY(0), SEESAW_KEYPAD_EDGE_FALLING, true);
    uint8_t stale = trellis_array[0][0].getKeypadCount();
    sleep_us(500);
    if (stale > 0) {
        keyEventRaw tmp[stale + 2];
        trellis_array[0][0].readKeypad(tmp, stale + 2);
    }
    return detected;
}

extern "C" void mode_check() {
    uint8_t saved = flash_read_mode();
    mode = saved;
    check_device_key();   
    if (mode != saved) {
        flash_write_mode(mode);
        g_monome_mode = mode;
    }
}

// ---------------------------------------------------------------------
// GESTO DE RESCATE AL ARRANCAR: mantener la tecla de la esquina derecha
// (NUM_COLS-1, NUM_ROWS-1) durante la ventana de arranque para saltar
// init.lua y entrar limpio al REPL (por si un script Lua está defectuoso).
// main() consulta device_skip_script() antes de llamar a iii_loop().
// ---------------------------------------------------------------------
static bool g_skip_script = false;

static bool check_skip_script_key(void) {
    Adafruit_NeoTrellis &corner = trellis_array[(NUM_ROWS / 4) - 1][(NUM_COLS / 4) - 1];
    const uint8_t local = 15;  // esquina local (3,3) del chip de la esquina
    corner.setKeypadEvent(NEO_TRELLIS_KEY(local), SEESAW_KEYPAD_EDGE_HIGH, true);
    bool detected = false;
    for (int i = 0; i < 50 && !detected; i++) {
        sleep_ms(10);
        uint8_t count = corner.getKeypadCount();
        sleep_us(500);
        if (count > 0) {
            keyEventRaw e[count];
            corner.readKeypad(e, count);
            for (int j = 0; j < count; j++) {
                uint8_t key = NEO_TRELLIS_SEESAW_KEY(e[j].bit.NUM);
                if (key == local && e[j].bit.EDGE == SEESAW_KEYPAD_EDGE_HIGH) {
                    detected = true;
                    break;
                }
            }
        }
    }
    corner.setKeypadEvent(NEO_TRELLIS_KEY(local), SEESAW_KEYPAD_EDGE_HIGH, false);
    corner.setKeypadEvent(NEO_TRELLIS_KEY(local), SEESAW_KEYPAD_EDGE_RISING, true);
    corner.setKeypadEvent(NEO_TRELLIS_KEY(local), SEESAW_KEYPAD_EDGE_FALLING, true);
    uint8_t stale = corner.getKeypadCount();
    sleep_us(500);
    if (stale > 0) {
        keyEventRaw tmp[stale + 2];
        corner.readKeypad(tmp, stale + 2);
    }
    return detected;
}

extern "C" bool device_skip_script(void) { return g_skip_script; }

extern "C" void device_init() {
    trellis.begin();
    for (uint8_t x = 0; x < NUM_COLS; x++) {
        for (uint8_t y = 0; y < NUM_ROWS; y++) {
            trellis.activateKey(x, y, SEESAW_KEYPAD_EDGE_RISING, true);
            trellis.activateKey(x, y, SEESAW_KEYPAD_EDGE_FALLING, true);
            trellis.registerCallback(x, y, keyCallback);
        }
    }
    
    for (uint8_t x = 0; x < NUM_COLS / 4; x++) {
        for (uint8_t y = 0; y < NUM_ROWS / 4; y++) {
            trellis_array[y][x].pixels.setBrightness(255);
        }
    }

    memset(local_leds,   0, sizeof(local_leds));
    memset(mmap,         0, sizeof(mmap));
    memset(prevLedBuffer, 0, sizeof(prevLedBuffer));
    
    palettes_init();  // carga paletas desde flash (magic/version/CRC32) o fábrica
    palettes_set_dynamic_gamma(2); // Sincronizado a Nivel 3
    sendLeds_iii();

    gpio_put(LED_PIN, 0);
    mode_check();

    if (mode == 0){
        // GESTO DE RESCATE: mantener la esquina derecha al encender ->
        // saltar init.lua y entrar limpio al REPL
        if (check_skip_script_key()) {
            g_skip_script = true;
            trellis.setPixelColor((NUM_ROWS - 1) * NUM_COLS + (NUM_COLS - 1), 0xC00000);
            trellis.show();
            sleep_ms(250);
            trellis.setPixelColor((NUM_ROWS - 1) * NUM_COLS + (NUM_COLS - 1), 0);
            trellis.show();
        }
        trellis.setPixelColor(0, 0xFFFFFF);
        trellis.setPixelColor(7, 0xFFFFFF);
        trellis.setPixelColor(15, 0xFFFFFF);
        trellis.show();
        sleep_ms(100);
        trellis.setPixelColor(0, 0x000000);
        trellis.setPixelColor(7, 0x000000);
        trellis.setPixelColor(15, 0x000000);
        trellis.show();
    }else{
        trellis.setPixelColor(0, 0xFFFFFF);
        trellis.show();
        sleep_ms(100);
        trellis.setPixelColor(0, 0x000000);
        trellis.show();   
    }
}

extern "C" void device_task() {
    trellis.read();

    // Tick de la UI de paletas (preview 1s / plasma ~60fps / editor RGB
    // con auto-repeat / destello de guardado / auto-guardado debounced)
    if (palettes_task() == PALETTES_TASK_REPAINT_III) {
        grid_dirty = true;
    }

    uint8_t ewr = 0;
    while (grid_event_count > 0) {
        vm_handle_grid_key(grid_events[ewr].x, grid_events[ewr].y, grid_events[ewr].z);
        ewr++;
        if (ewr == grid_event_count) {
            grid_event_count = 0;
            ewr = 0;
        }
    }

    if (grid_dirty) {
        sendLeds_iii();
        grid_dirty = false;
    }
    tud_cdc_n_write_flush(0);
}

extern "C" void device_handle_serial(uint8_t *data, uint32_t len) {
    (void)data;
    (void)len;
}

extern "C" void device_led_set(int x, int y, int z, int rel) {
    if (x < 0 || x >= NUM_COLS || y < 0 || y >= NUM_ROWS) return;
    int idx = y * NUM_COLS + x;
    int8_t z8 = (int8_t)(rel ? clamp(z + (int)mmap[idx], 0, 15) : clamp(z, 0, 15));
    local_leds[idx] = (uint8_t)z8;
    mmap[idx]       = (uint8_t)z8;
    grid_dirty = true;
}

extern "C" int device_led_get(int x, int y) {
    x = ((x % NUM_COLS) + NUM_COLS) % NUM_COLS;
    y = ((y % NUM_ROWS) + NUM_ROWS) % NUM_ROWS;
    return (int)mmap[y * NUM_COLS + x];
}

extern "C" void device_led_all(int z, int rel) {
    if (rel) {
        for (int i = 0; i < NUM_ROWS * NUM_COLS; i++) {
            int8_t zz = (int8_t)clamp(z + (int)mmap[i], 0, 15);
            mmap[i]       = (uint8_t)zz;
            local_leds[i] = (uint8_t)zz;
        }
    } else {
        uint8_t z8 = (uint8_t)clamp(z, 0, 15);
        memset(mmap,       z8, sizeof(mmap));
        memset(local_leds, z8, sizeof(local_leds));
    }
    grid_dirty = true;
}

extern "C" void device_intensity(int z) {
    grid_dirty = true;
}

extern "C" void device_mark_dirty(void) { grid_dirty = true; }
extern "C" int  device_cols(void)       { return NUM_COLS; }
extern "C" int  device_rows(void)       { return NUM_ROWS; }
extern "C" void device_color_set(int r, int g, int b) {
    grid_dirty = true;
}

static const char *device_help_str =
    "grid\n"
    "  event_grid(x,y,z)  (alias: grid)\n"
    "  grid_led(x,y,z,rel)\n"
    "  grid_led_get(x,y)\n"
    "  grid_led_all(z,rel)\n"
    "  grid_intensity(z)\n"
    "  grid_refresh()\n"
    "  grid_size_x()\n"
    "  grid_size_y()\n";

extern "C" const char *device_help_txt() { return device_help_str; }
extern "C" const char *device_id()       { return "neotrellis-grid"; }
extern "C" const char *device_str1()     { return "monome"; }
extern "C" const char *device_str2()     { return (mode == 0) ? "iii grid" : "grid"; }
extern "C" const char *device_version()  { return DEVICE_VERSION; }

extern "C" void device_monome_loop() {
    mdp.isMonome = true;
    mdp.deviceID = deviceID;
    mdp.setupAsGrid(NUM_ROWS, NUM_COLS);

    for (int i = 0; i < 8; i++) {
        tud_task();
        mdp.poll();
        sleep_ms(100);
    }
    mdp.getDeviceInfo();

    mdp.setAllLEDs(0);
    sendLeds_monome();

    uint32_t last_refresh = to_ms_since_boot(get_absolute_time());

    while (true) {
        tud_task();
        mdp.poll();
        // Tick de la UI de paletas (mismo motor que en modo iii)
        if (palettes_task() == PALETTES_TASK_REPAINT_MONOME) {
            memset(prevLedBuffer, 255, sizeof(prevLedBuffer));
        }

        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - last_refresh >= 16) {
            trellis.read();
            sendLeds_monome();
            last_refresh = now;
        }
        tud_cdc_write_flush();
    }
}
