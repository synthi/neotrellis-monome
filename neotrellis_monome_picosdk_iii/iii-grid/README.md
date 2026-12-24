# iii-grid — el NeoTrellis como grid de norns por USB-MIDI

`init.lua` convierte este NeoTrellis (firmware `iii` v1.1.3, modo iii, 16×8)
en un grid para norns / norns-skuld sin serialosc: las teclas salen como notas
MIDI y los LEDs se pintan con notas o con un SysEx de frame completo. El color
y el brillo son del firmware (paletas del NeoTrellis); norns solo manda el
nivel 0..15 de cada celda.

Documento hermano con la evidencia de código y el lado norns:
`norns-skuld/docs/hito5-iii-grid.md`. El mod que lo acompaña es
`norns-skuld/dust/code/iii-grid/lib/mod.lua` (se activa en `SYSTEM > MODS`).

## Protocolo (canal 1 en ambos sentidos)

`x` 1..16, `y` 1..8; **nota = (y-1) * 16 + (x-1)** (0..127).

| Dirección | Qué | Bytes |
|---|---|---|
| grid → norns | pulsar (x,y) | `0x90, nota, 127` (Note On, canal 1) |
| grid → norns | soltar (x,y) | `0x80, nota, 0` (Note Off, canal 1) |
| norns → grid | LED (x,y) nivel z | `0x90, nota, z` con z 0..15 (Note On, canal 1) |
| norns → grid | LED apagado | `0x80, nota, 0` (o `0x90, nota, 0`) |
| norns → grid | frame completo | `F0 7D 01 <128 bytes 0..15> F7` (132 bytes, byte i = celda de nota i) |

Notas de firmware que este script respeta:

- `event_grid(x, y, z)` llega con **x,y 1-based** (`device_lua.c:37-39`).
- `event_midi(b1, b2, b3)` recibe los 3 bytes de cada paquete USB-MIDI sin el
  byte CIN (`midi.c:13-23`): el SysEx llega troceado de 3 en 3 y con ceros de
  relleno al final; el script reensambla hasta `F7` y no usa *running status*
  (así los ceros de relleno no engañan al parser).
- `grid_refresh()` repinta **los 128 píxeles** (`device.cpp:297-300, 86-92`):
  por eso las órdenes de LED solo marcan sucio y un `metro` de 30 ms hace un
  único `grid_refresh()` por lote (sin parpadeo ni tráfico inútil).
- `midi_tx` es la nativa (siempre lleva byte de estado; `midi.c:26-73`).

## Subir el script a la flash del NeoTrellis

Con **diii** (Chrome, https://monome.org/diii), en modo iii: subir este
`init.lua` como `iii_grid.lua` y en el REPL ejecutar:

```lua
first('iii_grid.lua')
```

(o subirlo directamente como `init.lua`, que es lo que arranca al encender).
`first` escribe un `init.lua` que hace `fs_run_file('iii_grid.lua')`
(`lib.lua:3-6`); `ls()` / `cat('init.lua')` / `rm('iii_grid.lua')` para mirar
y limpiar la flash.

Por **serie/USB-CDC** (protocolo del REPL, `repl.c:148-261`: `^^s` + nombre +
`^^f` elige fichero; `^^s` + contenido + `^^w` escribe y compila; `^^i`
reinicia Lua), desde la raíz de `neotrellis-monome`:

```bash
SRC=neotrellis_monome_picosdk_iii/iii-grid/init.lua
PORT=$(ls /dev/cu.usbmodem* | head -1)
printf '^^s\niii_grid.lua\n^^f\n^^s\n' > /tmp/iii_up.txt
cat "$SRC" >> /tmp/iii_up.txt
printf '^^w\n' >> /tmp/iii_up.txt
cat /tmp/iii_up.txt > "$PORT"
# segunda terminal para ver la respuesta:
# cat "$PORT"   -> "-- compiled ok" y "-- file written: iii_grid.lua"
```

Después `^^i` en el REPL (o desenchufar/enchufar): el script arranca, apaga
la pantalla (`grid_led_all(0)` + `grid_refresh()`) y queda escuchando.

## Comprobar

- Al cargar el script la pantalla se apaga y queda escuchando.
- En norns (`SYSTEM > MODS`): `III-GRID` habilitado; el diario dice
  `iii-grid: grid conectado a "iii"` (o `"host"` si no encuentra el `iii`).
- En el menú del mod, `resend all LEDs` debe encender lo que el script tenga
  dibujado. Si la pantalla sigue a oscuras, no hay dispositivo recibiendo:
  mirar la línea `device` del menú y el cable.
- Si las luces van pero las teclas no llegan al script, comprobar que el mod
  estaba habilitado ANTES de cargar el script (los cambios de `active` aplican
  en el siguiente `grid.connect()`).
