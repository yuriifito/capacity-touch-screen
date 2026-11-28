#include <Arduino.h>
#include "config.h"

// Touch matrix readout: measure the capacitance of every row and column line
// with the ESP32-S3 hardware touch sensor and stream the raw values.
// Finding the finger position is done on the PC side for now
// (tools/plot_discharge_matrix.py).

static constexpr uint8_t kRowPins[NUM_ROWS] = ROW_PINS;
static constexpr uint8_t kColPins[NUM_COLS] = COL_PINS;
static constexpr int kNumLines = NUM_ROWS + NUM_COLS;

// ---- Compile-time checks of the pin lists ----------------------------------
// (recursive constexpr: the framework builds with C++11, no loops allowed)
constexpr bool allTouchPins(const uint8_t* p, int n) {
  return n == 0 || (p[0] >= 1 && p[0] <= 14 && p[0] != 3 && allTouchPins(p + 1, n - 1));
}
constexpr bool contains(const uint8_t* p, int n, uint8_t v) {
  return n > 0 && (p[0] == v || contains(p + 1, n - 1, v));
}
constexpr bool allDistinct(const uint8_t* p, int n) {
  return n <= 1 || (!contains(p + 1, n - 1, p[0]) && allDistinct(p + 1, n - 1));
}
constexpr bool noCommon(const uint8_t* a, int na, const uint8_t* b, int nb) {
  return na == 0 || (!contains(b, nb, a[0]) && noCommon(a + 1, na - 1, b, nb));
}

static_assert(sizeof(kRowPins) == NUM_ROWS, "ROW_PINS must list exactly NUM_ROWS pins");
static_assert(sizeof(kColPins) == NUM_COLS, "COL_PINS must list exactly NUM_COLS pins");
static_assert(allTouchPins(kRowPins, NUM_ROWS) && allTouchPins(kColPins, NUM_COLS),
              "every line must be on a touch pin: GPIO1..GPIO14, except strapping GPIO3");
static_assert(allDistinct(kRowPins, NUM_ROWS) && allDistinct(kColPins, NUM_COLS) &&
                  noCommon(kRowPins, NUM_ROWS, kColPins, NUM_COLS),
              "each line needs its own pin");

static void printPins(const char* name, const uint8_t* pins, int n) {
  Serial.printf("# %s pins:", name);
  for (int i = 0; i < n; i++) Serial.printf(" %u", pins[i]);
  Serial.print("\n");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);

  // Must come before the first touchRead(): that call initialises the sensor
  // with these values.
  touchSetCycles(TOUCH_MEAS_CYCLES, TOUCH_SLEEP_CYCLES);

  // The first touchRead() of a pin configures its touch channel and adds it
  // to the background scan (~20 ms each), so do it for all lines up front.
  for (int i = 0; i < NUM_ROWS; i++) touchRead(kRowPins[i]);
  for (int i = 0; i < NUM_COLS; i++) touchRead(kColPins[i]);
  delay(100);  // let the FSM finish a full scan with every channel enabled

  Serial.printf("# touch matrix ready: %d rows x %d cols, %d meas cycles\n",
                NUM_ROWS, NUM_COLS, TOUCH_MEAS_CYCLES);
  printPins("row", kRowPins, NUM_ROWS);
  printPins("col", kColPins, NUM_COLS);
}

void loop() {
  static uint32_t values[kNumLines];
  for (int i = 0; i < NUM_ROWS; i++) values[i] = touchRead(kRowPins[i]);
  for (int i = 0; i < NUM_COLS; i++) values[NUM_ROWS + i] = touchRead(kColPins[i]);

  // "M r0 .. r5 c0 .. c5"
  char buf[16 * kNumLines + 4];
  int len = snprintf(buf, sizeof(buf), "M");
  for (int i = 0; i < kNumLines; i++)
    len += snprintf(buf + len, sizeof(buf) - len, " %lu", (unsigned long)values[i]);
  buf[len++] = '\n';
  Serial.write(buf, len);

  delay(FRAME_PERIOD_MS);
}
