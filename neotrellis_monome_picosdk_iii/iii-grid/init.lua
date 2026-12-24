-- iii-grid: el NeoTrellis (16x8) como grid de norns por USB-MIDI.
--
-- Script de dispositivo para el firmware iii v1.1.3 (modo iii). Se sube a la
-- flash como iii_grid.lua y se arranca con first('iii_grid.lua'); tambien vale
-- subirlo directamente como init.lua. Protocolo y receta de subida:
-- iii-grid/README.md (aqui al lado) y docs/hito5-iii-grid.md en norns-skuld.
--
-- Teclas (event_grid, x e y 1-based 1..16 / 1..8):
--   pulsar -> Note On  canal 1, nota (y-1)*16 + (x-1), velocidad 127
--   soltar -> Note Off canal 1, misma nota, velocidad 0
--
-- LEDs (event_midi, bytes crudos de los paquetes USB-MIDI):
--   Note On  canal 1, nota 0..127, velocidad 0..15 = nivel del LED
--   Note Off canal 1 -> nivel 0
--   SysEx F0 7D 01 <128 bytes 0..15> F7 = frame completo (orden = nota)
--
-- grid_refresh() del firmware repinta los 128 pixeles cada vez, asi que las
-- ordenes de LED solo marcan sucio y un metro pinta una vez cada 30 ms
-- (agrupa lotes: sin parpadeo y sin trafico inutil).

local COLS, ROWS = 16, 8
if grid_size_x then COLS = grid_size_x() end
if grid_size_y then ROWS = grid_size_y() end
local CELLS = COLS * ROWS

local NOTE_ON  = 0x90
local NOTE_OFF = 0x80

-- ------------------------------------------------------------------ LEDs

local dirty = false

local function flush()
  if dirty then
    dirty = false
    grid_refresh()
  end
end

local refresh_metro = metro.init(flush, 0.03, -1)
refresh_metro:start()

local function led_note(note, level)
  if note < 0 or note >= CELLS then return end
  if level < 0 then level = 0 elseif level > 15 then level = 15 end
  grid_led(note % COLS + 1, math.floor(note / COLS) + 1, level)
  dirty = true
end

-- ------------------------------------------------------------------ teclas

function event_grid(x, y, z)
  local note = (y - 1) * COLS + (x - 1)
  if z == 1 then
    midi_tx(NOTE_ON, note, 127)
  else
    midi_tx(NOTE_OFF, note, 0)
  end
end

-- ------------------------------------------------------------ MIDI entrada
-- midi.c entrega cada paquete USB-MIDI como 3 bytes (sin el byte CIN). El
-- SysEx llega troceado de 3 en 3 y con ceros de relleno al final del ultimo
-- paquete: se reensambla hasta F7 y los ceros de despues se ignoran.

local SYSEX_MFR, SYSEX_ID = 0x7D, 0x01
local SYSEX_PAYLOAD = 2 + CELLS -- cabecera (7D 01) + un nivel por celda
local SYSEX_MAX = SYSEX_PAYLOAD + 8

local in_sysex = false
local sx_buf, sx_n = {}, 0
local status, got, d1 = 0, 0, 0

local function sysex_done()
  if sx_n == SYSEX_PAYLOAD and sx_buf[1] == SYSEX_MFR and sx_buf[2] == SYSEX_ID then
    for i = 0, CELLS - 1 do
      led_note(i, sx_buf[3 + i])
    end
  end
  sx_n = 0
end

local function rx_byte(b)
  if in_sysex then
    if b == 0xF7 then
      in_sysex = false
      sysex_done()
    elseif b >= 0x80 then
      -- otro status aborta el SysEx
      in_sysex = false
      sx_n = 0
      if b < 0xF8 then status, got = b, 0 end
    elseif sx_n < SYSEX_MAX then
      sx_n = sx_n + 1
      sx_buf[sx_n] = b
    end
    return
  end

  if b == 0xF0 then
    in_sysex, sx_n = true, 0
    status, got = 0, 0
  elseif b >= 0xF8 then
    -- reloj y realtime: no aplican
  elseif b >= 0x80 then
    status, got = b, 0
  elseif status ~= 0 then
    got = got + 1
    if got == 1 then
      d1 = b
    elseif got == 2 then
      if status == NOTE_ON then
        led_note(d1, b)
      elseif status == NOTE_OFF then
        led_note(d1, 0)
      end
      status = 0 -- sin running status: el relleno a cero no cuenta
    end
  end
end

function event_midi(b1, b2, b3)
  rx_byte(b1)
  rx_byte(b2)
  rx_byte(b3)
end

-- ------------------------------------------------------------------ arranque
-- la pantalla en negro mientras norns no pinte nada

grid_led_all(0)
grid_refresh()
