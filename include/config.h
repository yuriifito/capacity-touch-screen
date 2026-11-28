#pragma once
// ============================================================================
//  Touch matrix configuration: 6 horizontal + 6 vertical copper lines.
//  Edit the values below to match your wiring.
// ============================================================================
//
//  Every line goes straight to its own touch-capable GPIO (no resistor):
//
//            C0  C1  C2  C3  C4  C5     <- vertical lines   (COL_PINS)
//            |   |   |   |   |   |
//     R0 ----+---+---+---+---+---+--
//     R1 ----+---+---+---+---+---+--
//     R2 ----+---+---+---+---+---+--    <- horizontal lines (ROW_PINS)
//     R3 ----+---+---+---+---+---+--
//     R4 ----+---+---+---+---+---+--
//     R5 ----+---+---+---+---+---+--
//
//  The ESP32-S3 touch sensor measures the self-capacitance of each line to
//  ground. A finger adds capacitance to the row AND the column under it, so
//  the (row, col) pair with the biggest increase is the finger position.
//  On ESP32-S3 the touchRead() value goes UP when a finger touches.
//
//  The touch FSM scans all configured channels in the background; lines that
//  are not being measured at the moment are connected to GND by the hardware.

// ---- Pins ------------------------------------------------------------------
// Touch-capable pins on ESP32-S3: GPIO1 .. GPIO14 (14 channels).
// GPIO3 is a strapping pin, so it is left free.
#define NUM_ROWS 6
#define NUM_COLS 6
#define ROW_PINS { 1,  2,  4,  5,  6,  7}   // R0 .. R5 (top -> bottom)
#define COL_PINS { 8,  9, 10, 11, 12, 13}   // C0 .. C5 (left -> right)

// ---- Measurement -----------------------------------------------------------
// One frame = one touchRead() of every line. The hardware refreshes each
// channel only a few hundred times per second, so going much faster than
// this just repeats the same values.
#define FRAME_PERIOD_MS 10

// Touch sensor timing (ESP32-S3), passed to touchSetCycles():
//   TOUCH_MEAS_CYCLES  - charge/discharge cycles per measurement of one line.
//                        More cycles = bigger values and less noise (better
//                        signal-to-noise for weak lines), but a slower scan.
//                        Default 500; try 1000..4000 if a line is too weak.
//   TOUCH_SLEEP_CYCLES - pause between scans (RTC slow clock ticks). Default 0xF.
#define TOUCH_MEAS_CYCLES  500
#define TOUCH_SLEEP_CYCLES 0xF

// ---- Serial ----------------------------------------------------------------
// Protocol (one line per frame, text, readable in any serial monitor):
//   M <r0> .. <r5> <c0> .. <c5>      raw touchRead() values, rows first
//   # ...                            info / status messages
#define SERIAL_BAUD 921600
