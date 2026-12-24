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
F1     gamma (7 pasos de brillo)      paleta slot  0  (niveles 1..15)
F2                                    paleta slot  1
...                                   ...
F8  (C1,F8) = CAMBIO DE PÁGINA        paleta slot  7
```

- **C1, F1–F7**: selecciona la fila de gamma dinámica (7 pasos).
- **C1, F8**: cambia de página `1 → 2 → 3 → 4 → 5 → 1` (0x444444).
- **C2..C16, F1–F8**: selecciona la paleta de esa fila (niveles 0..15, uno
  por columna) → preview de 1 s + auto-guardado de la selección (2 s).
  Si `(C1,F8)` está mantenido al pulsar una paleta → **plasma** (~60 fps
  objetivo) hasta que se pulse cualquier tecla.

## Página 5: Editor RGB

```
          C1     C2     C3     C4     C5     C6 ... C16
F1     [ nv0 ] [ nv1 ] [ nv2 ] [ nv3 ] [ nv4 ]      [ nv15]   selector de nivel
F2     [  R+  ] ×16  color (200,0,0)   brillante
F3     [  R-  ] ×16  color ( 60,0,0)   tenue
F4     [  G+  ] ×16  color (0,200,0)
F5     [  G-  ] ×16  color (0, 60,0)
F6     [  B+  ] ×16  color (0,0,200)
F7     [  B-  ] ×16  color (0,0, 60)
F8     [PÁG ] [GUARDAR x5 ] [RESTAURAR x5 ] [CANCELAR x5 ]
          C1    C2..C6        C7..C11          C12..C16
```

- **Fila 1**: cada columna es un nivel (C1 = nivel 0, C2..C16 = niveles
  1..15). Muestra el color del **buffer de edición** (no el coloreado por
  gamma). El nivel seleccionado parpadea suave (pleno / mitad). El
  **nivel 0 es siempre apagado** (negro fijo) y **no es seleccionable**.
- **Filas 2–7**: R+ / R− / G+ / G− / B+ / B−. Cualquier tecla de la fila
  suma ±1 al canal del nivel seleccionado. `+` en color brillante (200) y
  `−` en tenue (60) para distinguirlas de un vistazo. Auto-repeat: paso
  inmediato al pulsar, luego **400 ms de espera y repetición cada 50 ms**
  mientras se mantiene; **se detiene al soltar** (se procesa `z == 0`) y al
  cambiar de página / guardar.
- **Fila 8**:
  - **C1 PÁG**: cicla `1 → 2 → 3 → 4 → 5 → 1` (igual que en las páginas
    1–4: nunca se pisa). Al salir, el buffer temporal se descarta.
  - **C2–C6 GUARDAR** (blanco): salta a las páginas 1–4 en modo «elegir
    slot destino» (ver abajo).
  - **C7–C11 RESTAURAR** (azul): recarga en el buffer los valores de
    fábrica (`allpalettes`) de la paleta activa. No escribe flash hasta
    guardar.
  - **C12–C16 CANCELAR** (rojo tenue): descarta el buffer y vuelve a la
    página de selección desde la que se entró (`editor_return_page`,
    capturada **antes** de cambiar a la página 5).

### Guardar (selector de destino)

Tras pulsar GUARDAR se muestran las páginas 1–4 con:

- **(C1, F1)** parpadeando en verde (0,255,0) / apagado, y
- la **fila de la paleta activa** en parpadeo suave (mitad de brillo).

Controles en ese modo:

| Tecla | Acción |
|---|---|
| C1, F1–F7 | Cancela y vuelve al editor (no toca nada) |
| C1, F8 | Navega las páginas 1–4 (independiente del editor) |
| C2..C16, F1–F8 | **Guarda aquí**: copia el buffer a ese slot (si < 25), lo selecciona, graba todo el bloque en flash (CRC32), destello verde de 400 ms en la fila y preview de 1 s |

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

## Arreglos de esta iteración

- **(C1, F8) libre en la Página 5**: antes GUARDAR ocupaba C1..C5 de la
  fila 8, con lo que no se podía cambiar de página desde el editor. Ahora
  la fila 8 es PÁG / GUARDAR / RESTAURAR / CANCELAR en C1 / C2–C6 /
  C7–C11 / C12–C16.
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

