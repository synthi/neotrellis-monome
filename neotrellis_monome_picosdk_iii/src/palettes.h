#ifndef PALETTES_H
#define PALETTES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PALETTES_COUNT 25
#define PALETTE_LEVELS 16

// Páginas de la UI de paletas en el propio grid:
//   0..3  -> selección de las 25 paletas (4 páginas, igual que siempre)
//   4     -> "Página 5": Editor RGB en tiempo real
#define PALETTE_PAGES_SELECT 4
#define PALETTE_PAGE_EDITOR  4

// Evento devuelto por palettes_task() para que el caller repinte el grid
// cuando un overlay (preview / destello de guardado) termina.
typedef enum {
    PALETTES_TASK_NONE = 0,
    PALETTES_TASK_REPAINT_III,     // modo iii:    marcar grid_dirty
    PALETTES_TASK_REPAINT_MONOME,  // modo monome: forzar repintado completo
} palettes_task_event_t;

// Carga las paletas desde el sector reservado de flash (magic/version/CRC32);
// si el bloque no es válido (primer arranque o corrupción) inicializa
// limpiamente desde los valores de fábrica. Solo LEE flash: no escribe nada.
void palettes_init(void);

// Color RGB (0x00RRGGBB) para el nivel `val` de la paleta `pal_idx`.
// Usa la copia activa en RAM (editable en el grid), no las constantes de fábrica.
uint32_t palettes_level_color(uint8_t pal_idx, uint8_t val);

// Color RGB (0x00RRGGBB) para el nivel `val` de la paleta seleccionada.
uint32_t palettes_active_color(uint8_t val);

// Gamma dinámica por fila (misma firma/semántica que el motor V7 original).
void palettes_set_dynamic_gamma(uint8_t row);

// true si sendLeds_* debe saltarse (algún overlay de la UI está activo).
bool palettes_leds_suppressed(void);

// Tick de la UI (llamar desde device_task / device_monome_loop):
//   - timeout del preview de 1 s
//   - motor de plasma (~60 fps)
//   - parpadeo del editor / indicador de guardado
//   - auto-repeat de R+/-, G+/-, B+/- (400 ms de retardo, 50 ms de repetición)
//   - auto-guardado con debounce de la paleta seleccionada
//   - destello verde de confirmación tras guardar
palettes_task_event_t palettes_task(void);

// Procesa una tecla del grid. Devuelve true si el evento fue consumido por
// la UI de paletas (gesto de entrada, navegación, edición, guardado...),
// en cuyo caso el caller NO debe enviarla al script Lua ni al host monome.
bool palettes_process_key(uint8_t x, uint8_t y, uint8_t z);

#ifdef __cplusplus
}
#endif

#endif // PALETTES_H
