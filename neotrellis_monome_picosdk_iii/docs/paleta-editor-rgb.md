# UI de paletas en el grid + Página 5 (Editor RGB)

Firmware: `neotrellis_monome_picosdk_iii` (rama `feat/iii-v1.1.3-palette-editor`).
Coordenadas 1-based: columnas **C1..C16**, filas **F1..F8**.

## Entrada

Mantener a la vez **(C14, F8) + (C15, F8) + (C16, F8)** al arrancar el
firmware (el gesto se lee en el primer tick tras `device_init`, ~75 ms).
Ese mismo gesto, ya en marcha, entra en la UI de paletas.

## Páginas 1–4: selección de las 25 paletas

```
          C1..C7                       C8..C16
F1     gamma (7 pasos de brillo)      paleta  1  (niveles 1..15)
F2                                    paleta  2
...                                   ...
F8  (C1,F8) = CAMBIO DE PÁGINA        paleta  8
```

- **C1, F1–F7**: selecciona la fila de gamma dinámica (7 pasos).
- **C1, F8**: cambia de página `1 → 2 → 3 → 4 → 5 → 1` (0x444444).
- **C2..C16, F1–F8**: muestra las 25 paletas reales (`active_palettes`,
  cargadas de flash si el CRC32 es válido o de `allpalettes` si no); tocar
  una fila la selecciona (`selected_palette`) → preview de 1 s +
  auto-guardado de la selección en flash a los 2 s. Si `(C1,F8)` está
  mantenido al pulsar una paleta → **plasma** (~60 fps objetivo) hasta que
  se pulse cualquier tecla.

## Página 5: Editor RGB

```
          C1     C2     C3     C4     C5     C6 ... C16
F1     [ nv0 ] [ nv1 ] [ nv2 ] [ nv3 ] [ nv4 ]      [ nv15]   muestra en vivo (motor de color)
F2     [ R+m ] [ R+  ] [ R+  ] [ R+  ] [ R+  ] ...  [ R+  ]   C1 = maestro · C2..C16 = nivel de su columna
F3     [ R-m ] [ R-  ] [ R-  ] [ R-  ] [ R-  ] ...  [ R-  ]
F4     [ G+m ] [ G+  ] [ G+  ] [ G+  ] [ G+  ] ...  [ G+  ]
F5     [ G-m ] [ G-  ] [ G-  ] [ G-  ] [ G-  ] ...  [ G-  ]
F6     [ B+m ] [ B+  ] [ B+  ] [ B+  ] [ B+  ] ...  [ B+  ]
F7     [ B-m ] [ B-  ] [ B-  ] [ B-  ] [ B-  ] ...  [ B-  ]
F8     [PÁG ] [GUARDAR x6 ] [RESTAURAR x5 ] [CANCELAR x4 ]
          C1    C2..C7        C8..C12          C13..C16
```

- **Fila 1 (F1) = muestra en vivo, NO un selector**: cada columna es un
  nivel (`C1` = nivel 0, `C2..C16` = niveles `1..15`) y se pinta el **buffer
  de edición** a través del **mismo motor V7** (brillo/gamma activo,
  `get_color_for_rgb`) que usan las páginas 1–4 → el degradado que ves
  mientras editas es **idéntico** al color real que tendrá la paleta al
  salir, y nunca supera el presupuesto de brillo (`BRIGHTNESS`). Pulsar F1
  no hace nada.
- **Filas 2–7 (F2..F7): edición DIRECTA por columna** (estilo FREEPOET-GRID):
  - **`C2..C16` (`x = 1..15`)**: `±1` al canal del **nivel de esa misma
    columna** (`lv = x`). Es decir, la tecla que está justo debajo del nivel
    que quieres tocar. Colores base `+` = (100,0,0)/(0,100,0)/(0,0,100) y
    `−` = (26,0,0)/(0,26,0)/(0,0,26).
  - **`C1` (`x = 0`) = control MAESTRO**: `±1` al canal en **todos los
    niveles 1..15 a la vez** (clamp 0..255 en cada nivel; el nivel 0 nunca se
    toca). Mismo canal con matiz blanco para distinguirlo: `+`
    (130,40,40)/(40,130,40)/(40,40,130) y `−` (45,14,14)/(14,45,14)/(14,14,45).
  - **Todos los botones y la barra de F8** se escalan por el brillo activo
    (`current_brightness_row`, mismo `row_scale` del motor) con un **suelo
    legible de 0.35** (`ui_brightness_rgb`), así toda la Página 5 respeta el
    presupuesto de brillo del hardware sin quedarse ilegible en los pasos
    bajos de gamma.
  - **Auto-repeat** en ambas zonas: paso inmediato al pulsar, luego **400 ms
    de espera y repetición cada 50 ms** mientras se mantiene; **se detiene
    al soltar** (se procesa `z == 0`) y al cambiar de página / guardar.
    `repeat_col` guarda la columna pulsada para repetir en la zona correcta.
- **Fila 8** (4 botones, sin duplicados ni conceptos de «slot»):
  - **C1 PÁG** (gris `0x444444`): cicla `1 → 2 → 3 → 4 → 5 → 1` (igual que en
    las páginas 1–4: nunca se pisa). Limpia `repeat_row` y `key_0_7_held`.
  - **C2–C7 GUARDAR** (blanco `0xFFFFFF`): activa `save_target_mode` y salta
    a las páginas 1–4 para elegir la **fila** que se sustituye (ver abajo).
  - **C8–C12 RESTAURAR** (azul `0x2040FF`): recarga en el buffer los valores
    de fábrica (`allpalettes[selected_palette]`). No escribe flash hasta
    guardar.
  - **C13–C16 CANCELAR** (rojo tenue `0x800000`): descarta el buffer y vuelve
    a la página de selección desde la que se entró (`editor_return_page`,
    capturada **antes** de cambiar a la página 5), sin tocar flash.

### Guardar (directamente sobre la fila elegida)

Con `save_target_mode` activo se ven las páginas 1–4 con:

- **(C1, F1)** parpadeando en verde (0,255,0) / apagado, y
- la **fila de la paleta activa** en parpadeo suave (mitad de brillo).

| Tecla | Acción |
|---|---|
| C1, F1–F7 | Cancela y vuelve al editor (no toca nada) |
| C1, F8 | Navega libremente las páginas 1–4 (independiente del editor) |
| C2..C16, F1–F8 | **Guarda en esa fila**: copia el buffer editado directamente en `active_palettes[slot]`, la deja activa (`selected_palette`), graba el bloque completo en flash (magic + CRC32) **al instante** y confirma con un **doble parpadeo rojo `(255,0,0)`** de la fila (120 ms rojo / 120 ms negro ×2, 480 ms en total). Al terminar, sale de `save_target_mode` y la fila queda pintada con el nuevo degradado en la vista de selección. |

## Persistencia

Bloque `PaletteFlashBlock` (magic `NPO3` + versión + selección + 25×3×16
bytes + CRC32) en el último sector de 4 KB de la flash
(`PICO_FLASH_SIZE_BYTES - 4096`), fuera del firmware y de littlefs
(`III_FLASH_END_RESERVE`). Se escribe con `multicore_lockout` +
interrupciones deshabilitadas. Al arrancar, `palettes_init()` valida
magic/version/CRC y carga; si no, paleta de fábrica 12 (índice 11).

## Rendimiento del dibujado (dibujado en bloque)

Toda la UI pasa por `ui_px(x, y, rgb)` + `ui_flush()` (`src/palettes.cpp`):

- `ui_shadow[128]` recuerda lo que hay en cada celda; **si el color no
  cambia no se toca nada**;
- las celdas que cambian se dejan en la RAM local de su chip
  (`setPixelColorLocal`, 0 I²C) y marcan el chip 4×4;
- `ui_flush()` vuelca **solo los chips sucios** con `writePixelsBulk()`
  (2 transacciones de 26 B = 8 px por chip, `UI_CHIP_BULK_PX 8`) + un
  `show()` por chip.

| Caso | Antes | Ahora |
|---|---|---|
| Parpadeo de 1 celda | 128 transacciones (repintado completo) | 1 chip = 2 bulk + 1 show |
| Paso de R+/− (3 celdas en 2 chips) | 128 | ~2 chips |
| Cambio de página / preview | 128 | 8 chips = 16 bulk + 8 show |
| Plasma (128 px/cuadro) | 128 transacciones ≈ 42 ms → ~24 fps | 16 trans + 8 show ≈ 24 ms → **~41 fps** |

Medido en placa (bench de 16 ms sobre `sendLeds_iii`, mismo patrón de
volcado que `ui_flush`):

| LEDs por cuadro | ticks/s | ms | fps |
|---|---|---|---|
| 0 (reposo) | 62,4 | 16,0 | 60 |
| 1 chip (16) | 62,4 | 16,0 | 60 |
| 2 chips (32) | 62,4 | 16,0 | 60 |
| 4 chips (64) | 62,4 | 16,0 | 60 |
| 8 chips (128) | 41,3 | 24,2 | ~41 |

**Por qué 8 px (26 B) y no 16 px (50 B) por chip**: el firmware del
ATSAMD09 del NeoTrellis tiene un buffer I²C de 32 B (la propia librería
`seesaw_neopixel.cpp` de Adafruit trocea `show()` en bloques de 30 B por
ese motivo). 26 B va sobrado; 50 B quedaría por encima del buffer del
chip. Si en el futuro se quiere 1 sola transacción por chip habría que
subir `SEESAW_NEOPIXEL_BULK_BUF` y `UI_CHIP_BULK_PX` y validarlo en
hardware.

## Cambios y arreglos

### Iteración actual (edición directa por columna + gamma/brillo en la Página 5)

- **Sin selector de nivel ni parpadeo en F1**: la fila 1 pasa a ser una
  **muestra en vivo** de los 15 niveles (columna = nivel). Se eliminó
  `editor_level`, `editor_level_shown()` y el parpadeo a 250 ms de esa fila
  (el tick de parpadeo queda solo para el indicador verde del modo
  "elegir fila destino"); en reposo el editor ya no genera tráfico I²C.
- **Edición directa por columna**: `editor_apply_step(row, col)` con
  `col == 0` → maestro (todos los niveles 1..15) y `col = 1..15` → nivel de
  esa misma columna. Mantener pulsada la tecla repite en la misma zona
  (`repeat_col`).
- **Fila 1 con el motor de color completo**: `get_color_for_level()` se
  refactorizó en `get_color_for_rgb(r,g,b,val)` y `editor_level_color()`
  usa el mismo motor con `editor_buf`, así el degradado del editor es
  **idéntico** al que se verá en las páginas 1–4 tras guardar (mismo gamma
  `current_brightness_row`, mismo `BRIGHTNESS`, mismo suelo
  anti-cuantización) y nunca excede el presupuesto de brillo.
- **Botones y barra escalados por brillo**: `ui_brightness_rgb()` aplica el
  `row_scale` activo con **suelo 0.35** a todas las teclas de F2..F8
  (maestro, individuales, GUARDAR/RESTAURAR/CANCELAR/PÁG). Con la fila de
  gamma por defecto (2) el factor es 0,75; en la fila 6 (0,25) actúa el
  suelo. En la fila 0 el factor es 1,0 (colores base).
- Nota de cuantización: un solo paso de `±1` en un canal puede no cambiar
  el color mostrado (el motor reproyecta hacia el canal máximo), algo normal
  y esperado; varios pasos sí se ven.
- Tests host: **176 comprobaciones, 0 fallos** (secciones nuevas: edición
  directa C6,F2 → nivel 5 y C16,F4 → nivel 15; maestro C1 en los 15;
  replicas exactas del motor para F1 en 3 filas de gamma; botones/barra
  escalados con gamma 4 / 6 (suelo) / 0 (base); 48 bytes crudos en flash ==
  modelo; F1 no consume teclas ni genera I²C).

### Iteración anterior (control maestro C1 + brillos atenuados)

- **C1 (columnas 1, filas 2–7) = control maestro**: aplica el ±1 del canal
  a **todos los niveles 1..15** de la paleta activa (clamp 0..255 por nivel,
  nivel 0 intacto), con auto-repeat igual que las individuales. `C2..C16`
  siguen tocando solo el nivel seleccionado en F1.
- **Diferenciación visual de C1**: mismo canal con matiz blanco —
  `+` (130,40,40)/(40,130,40)/(40,40,130), `−` (45,14,14)/(14,45,14)/(14,14,45).
- **Brillo de los botones RGB a la mitad**: individuales `+` 200 → **100** y
  `−` 60 → **26**, para no deslumbrar y dejar leer los colores reales de los
  15 niveles de la fila 1.
- `repeat_col` guarda la columna pulsada (C1 vs C2..C16) para que el
  auto-repeat repita en la zona correcta y se detenga solo al soltar esa
  misma tecla (`repeat_master`).
- Tests host: **151 comprobaciones, 0 fallos** (sección 16 nueva: C1 F2/F4/F6
  suben 1 en los 15 niveles a la vez, C1 F3 deshace, C2 solo el nivel
  seleccionado, nivel 0 intacto en flash tras guardar, y los 12 colores
  nuevos de las filas 2–7).

### Iteración anterior (guardado directo + doble parpadeo rojo)

- **Sin «slots» en la Página 5**: se eliminó el concepto de slot dentro del
  editor. Sus 4 botones de la fila 8 son PÁG (C1) / GUARDAR (C2–C7,
  blanco) / RESTAURAR (C8–C12, azul) / CANCELAR (C13–C16, rojo tenue); no
  hay botones duplicados ni gestos ocultos.
- **Guardar = sustituir la fila pulsada**: al pulsar GUARDAR se salta a las
  páginas 1–4 y cualquier fila que se toque (`C2..C16, F1–F8`) se
  sustituye directamente: `memcpy(active_palettes[slot], editor_buf, …)`,
  `selected_palette = slot`, `palettes_write_flash()` **inmediato** (sin
  esperar al debounce de 2 s) y `save_target_mode = false`.
- **Confirmación visual**: doble parpadeo **rojo `(255,0,0)`** de toda la
  fila (fases de 120 ms: rojo / negro / rojo / negro, 480 ms en total,
  `save_flash_phase` para no repintar dos veces la misma fase). Al acabar
  se repinta la vista de selección y la fila queda con el nuevo degradado
  (la sombra de `ui_flush()` envía solo el chip 4×4 que cambia).
- **CANCELAR** recarga el buffer desde `active_palettes[selected_palette]`
  (descarte explícito) y vuelve a `editor_return_page` sin tocar flash.
- **PÁG** del editor limpia `repeat_row` y `key_0_7_held` (`palette_next_page()`).
- Tests host: **134 comprobaciones, 0 fallos** (incluye: bordes C7/C8 y
  C12/C13 del mapa, copia inmediata a `active_palettes[2]` + flash con
  magic/CRC, las 4 fases del parpadeo rojo verificando los 16 px de la fila,
  vuelcos limitados a los 4 chips de esa fila, y que al acabar la fila
  queda con el degradado).

### Iteración anterior (mapa sin solapes y dibujo en bloque)

- **(C1, F8) libre en la Página 5**: antes GUARDAR ocupaba C1..C5 de la
  fila 8, con lo que no se podía cambiar de página desde el editor.
- **Gesto de 3 teclas eliminado de `save_target_mode`** (chocaba con los
  slots 7, 15 y 23, que son C14–C16 de la fila 8); para cancelar se usa
  C1 (filas 1–7).
- **Auto-repeat que no paraba**: `palettes_process_key()` solo reenviaba
  `z == 1` a `handle_editor_key()`; el `z == 0` (soltar) nunca llegaba,
  así que `repeat_row` seguía activo y el canal subía/bajaba solo cada
  50 ms (y seguía al volver a entrar). Ahora el editor recibe `z == 0`.
- **`editor_return_page`**: se guardaba después de fijar `current_page`
  (siempre 4); ahora se captura antes (página de origen real).
- **`current_page` inicial**: era 1 (la UI arrancaba en la página 2); ahora
  arranca en 0 (página 1) para que el ciclo sea 1→2→3→4→5→1.
- **`key_0_7_held`**: se pone a false al usar PÁG en el editor, para no
  dejar armado el plasma al volver a la selección.

