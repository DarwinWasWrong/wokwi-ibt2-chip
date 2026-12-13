// IBT-2 (BTS7960 43 A H-bridge module) - Wokwi custom chip
// For docs and examples see: https://docs.wokwi.com/chips-api/getting-started
//
// SPDX-License-Identifier: MIT
// Copyright 2026 Darwin WasWrong
//
// Pins (must match chip-ibt2.chip.json), named as on the IBT-2 module:
//   logic header: RPWM LPWM R_EN L_EN R_IS L_IS VCC GND
//   power:        B+ B- (motor supply), M+ M- (motor)
//
// The module is two BTS7960 half-bridges:
//   right half-bridge: RPWM (IN) + R_EN (INH) -> M+
//   left  half-bridge: LPWM (IN) + L_EN (INH) -> M-
// Each half-bridge, per the Infineon BTS7960 datasheet:
//   EN = L          -> sleep, both switches off (output high impedance)
//   EN = H, PWM = H -> high-side switch on  (output = B+)
//   EN = H, PWM = L -> low-side switch on   (output = B-)
//
// So, with both EN high:
//   RPWM = PWM, LPWM = L   -> forward, M+ - M- = duty x supply
//   RPWM = L,   LPWM = PWM -> reverse
//   RPWM = LPWM            -> brake (both outputs low, or both high)
// With either EN low no current can flow through the motor: it coasts.
//
// Outputs are analog levels: each half-bridge gives its average voltage,
// (supply - drop) x its duty, so the motor chip (wokwi-motor-chip), which
// measures M1 - M2, sees the average voltage across the motor. Brake and
// coast both give 0 V across the motor; this chip's display tells them apart.
//
// RPWM / LPWM can be driven with analogWrite / ledc, or held HIGH / LOW with
// digitalWrite. A steady level is detected by a watchdog timer (no edges for
// PWM_TIMEOUT_NS) and treated as 100 % / 0 %. All logic inputs have
// pull-downs (the module has them on the EN lines; unconnected = off).
//
// R_IS / L_IS current sense: the BTS7960 sources a current of
// I_load / 8500 from IS while its high-side switch conducts; the module turns
// that into a voltage across a resistor. This chip gives
//   V_IS = I_motor / 8500 x senseResistor x (that side's duty)
// on the side that is driving, where I_motor = motorCurrent x |V_motor| /
// supply, clipped to 5 V. It is a simple model for testing current-limit
// code, not a motor simulation.
//
// Attributes / controls:
//   supplyVoltage (default 12 V)   motor supply B+ (BTS7960: 5.5 .. 27 V)
//   voltageDrop   (default 0.2 V)  loss across the bridge (16 mOhm switches)
//   motorCurrent  (default 2 A)    motor current at full voltage
//   senseResistor (default 1000 Ohm) IS resistor on the module
//
// Display (80 x 60): the red module with its heatsink, per half-bridge an EN
// LED and a duty bar (R left, L right), and a motor-state LED in the middle:
//   green = forward, yellow = reverse, red = brake, off = coast.

#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>

#define DEFAULT_SUPPLY_V   12.0f
#define DEFAULT_DROP_V      0.2f
#define DEFAULT_CURRENT_A   2.0f
#define DEFAULT_SENSE_OHM 1000.0f
#define K_ILIS           8500.0f       // BTS7960 typical load / sense current ratio
#define IS_MAX_V            5.0f
#define WATCHDOG_US     10000          // watchdog period: 10 ms
#define PWM_TIMEOUT_NS  50000000ULL    // no PWM edge for 50 ms => steady level

enum { ST_COAST = 0, ST_FWD = 1, ST_REV = -1, ST_BRAKE = 2, ST_NONE = -2 };

typedef struct rgba { uint8_t r, g, b, a; } rgba_t;

struct chip_state;

typedef struct {
  struct chip_state *chip;
  uint8_t side;              // 0 = right half-bridge (R, M+), 1 = left (L, M-)
  const char *name;
  pin_t pwm, en, out, is;

  bool     have_rise, have_fall;
  uint64_t last_rise, last_fall, last_edge;
  uint64_t high_ns, low_ns;

  int duty;                  // 0..100 %
  int drawn_duty;            // -1 = not drawn
  int8_t drawn_en;
} half_t;

typedef struct chip_state {
  half_t r, l;
  pin_t vcc, gnd, bp, bn;
  uint32_t supply_attr, drop_attr, current_attr, sense_attr;
  buffer_t framebuffer;
  uint32_t fb_w, fb_h;
  timer_t  watchdog;

  // last written values
  int   last_state, last_net;
  float last_vr, last_vl, last_isr, last_isl;
} chip_state_t;

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

static const rgba_t C_PCB      = { 0xB0, 0x1E, 0x1E, 0xFF };   // red module
static const rgba_t C_PCB_EDGE = { 0x6A, 0x10, 0x10, 0xFF };
static const rgba_t C_BLACK    = { 0x14, 0x14, 0x14, 0xFF };
static const rgba_t C_SINK     = { 0x2C, 0x2C, 0x30, 0xFF };
static const rgba_t C_FIN      = { 0x48, 0x48, 0x50, 0xFF };
static const rgba_t C_GOLD     = { 0xC8, 0xA0, 0x30, 0xFF };
static const rgba_t C_TERM     = { 0x20, 0x60, 0xC0, 0xFF };   // blue screw terminals
static const rgba_t C_SCREW    = { 0xB4, 0xB4, 0xB4, 0xFF };
static const rgba_t C_WHITE    = { 0xF0, 0xF0, 0xF0, 0xFF };
static const rgba_t C_LED_OFF  = { 0x40, 0x40, 0x40, 0xFF };
static const rgba_t C_BAR_BG   = { 0x28, 0x28, 0x28, 0xFF };
static const rgba_t C_EN       = { 0x30, 0xE8, 0x30, 0xFF };
static const rgba_t C_BAR      = { 0x40, 0xC0, 0xFF, 0xFF };
static const rgba_t C_FWD      = { 0x30, 0xE8, 0x30, 0xFF };
static const rgba_t C_REV      = { 0xFF, 0xC8, 0x00, 0xFF };
static const rgba_t C_BRAKE    = { 0xFF, 0x20, 0x20, 0xFF };

#define BAR_TOP 30
#define BAR_H   22

static void px(struct chip_state *c, int x, int y, rgba_t col) {
  if (x < 0 || y < 0 || (uint32_t)x >= c->fb_w || (uint32_t)y >= c->fb_h) return;
  buffer_write(c->framebuffer, ((uint32_t)y * c->fb_w + (uint32_t)x) * 4, &col, 4);
}

static void rect(struct chip_state *c, int x, int y, int w, int h, rgba_t col) {
  for (int j = y; j < y + h; j++)
    for (int i = x; i < x + w; i++) px(c, i, j, col);
}

// 3x5 glyphs, drawn at 2x
static void glyph(struct chip_state *c, int x, int y, const uint8_t rows[5], rgba_t col) {
  for (int r = 0; r < 5; r++)
    for (int b = 0; b < 3; b++)
      if (rows[r] & (4 >> b)) rect(c, x + b * 2, y + r * 2, 2, 2, col);
}
static const uint8_t GLYPH_R[5] = { 6, 5, 6, 5, 5 };
static const uint8_t GLYPH_L[5] = { 4, 4, 4, 4, 7 };

static int bar_x(struct chip_state *c, int side) { return side == 0 ? 4 : (int)c->fb_w - 10; }

static void draw_board(struct chip_state *c) {
  int W = (int)c->fb_w, H = (int)c->fb_h;

  rect(c, 0, 0, W, H, C_PCB_EDGE);
  rect(c, 1, 1, W - 2, H - 2, C_PCB);

  // heatsink across the top, with fins
  rect(c, 2, 2, W - 4, 20, C_SINK);
  for (int x = 4; x < W - 4; x += 4) rect(c, x, 3, 2, 18, C_FIN);

  // screw terminals (B+ B- M+ M-) under the heatsink
  for (int i = 0; i < 4; i++) {
    int x = 14 + i * 14;
    rect(c, x, 23, 10, 5, C_TERM);
    rect(c, x + 3, 24, 4, 3, C_SCREW);
  }

  // the two BTS7960 (TO-263) beside the bars
  for (int s = 0; s < 2; s++) {
    int x = s == 0 ? 16 : W - 30;
    rect(c, x, 33, 14, 10, C_BLACK);
    for (int i = 0; i < 4; i++) rect(c, x + 1 + i * 4, 43, 1, 2, C_SCREW);
  }

  // half-bridge labels
  glyph(c, 19, 45, GLYPH_R, C_WHITE);
  glyph(c, W - 27, 45, GLYPH_L, C_WHITE);

  // logic header along the bottom
  for (int i = 0; i < 8; i++) {
    int x = W / 2 - 16 + i * 4;
    rect(c, x, H - 5, 3, 3, C_GOLD);
    px(c, x + 1, H - 4, C_BLACK);
  }

  // bar and EN LED surrounds
  for (int s = 0; s < 2; s++) {
    int x = bar_x(c, s);
    rect(c, x, BAR_TOP - 1, 6, BAR_H + 2, C_BLACK);
    rect(c, x, BAR_TOP - 8, 6, 6, C_BLACK);
  }

  // motor-state LED surround, in the middle
  rect(c, W / 2 - 4, 34, 8, 8, C_BLACK);

  c->r.drawn_duty = c->l.drawn_duty = -1;
  c->r.drawn_en = c->l.drawn_en = -1;
}

static void draw_half(half_t *h, bool en, int duty) {
  struct chip_state *c = h->chip;
  if (h->drawn_en == (int8_t)en && h->drawn_duty == duty) return;
  int x = bar_x(c, h->side) + 1;
  int pct = en ? duty : 0;
  int fill = (pct * BAR_H + 50) / 100;
  for (int i = 0; i < BAR_H; i++)                   // bar fills from the bottom
    rect(c, x, BAR_TOP + i, 4, 1, (BAR_H - i) <= fill ? C_BAR : C_BAR_BG);
  rect(c, x, BAR_TOP - 7, 4, 4, en ? C_EN : C_LED_OFF);
  h->drawn_en = (int8_t)en;
  h->drawn_duty = duty;
}

static void draw_state(struct chip_state *c, int state) {
  rgba_t col = state == ST_FWD   ? C_FWD
             : state == ST_REV   ? C_REV
             : state == ST_BRAKE ? C_BRAKE
             :                     C_LED_OFF;
  rect(c, (int)c->fb_w / 2 - 3, 35, 6, 6, col);
}

// ---------------------------------------------------------------------------
// Bridge logic
// ---------------------------------------------------------------------------

static const char *state_name(int s) {
  switch (s) {
    case ST_FWD:   return "forward";
    case ST_REV:   return "reverse";
    case ST_BRAKE: return "brake";
    default:       return "coast (outputs off)";
  }
}

static float clamp_is(float v) { return v < 0 ? 0 : v > IS_MAX_V ? IS_MAX_V : v; }

static void update_outputs(chip_state_t *c) {
  bool en_r = pin_read(c->r.en);
  bool en_l = pin_read(c->l.en);
  bool on = en_r && en_l;

  float drop = attr_read_float(c->drop_attr);
  if (drop < 0) drop = 0;
  float supply = attr_read_float(c->supply_attr) - drop;
  if (supply < 0) supply = 0;

  int net = on ? c->r.duty - c->l.duty : 0;       // -100..100 %
  int state;
  if (!on)          state = ST_COAST;
  else if (net > 0) state = ST_FWD;
  else if (net < 0) state = ST_REV;
  else              state = ST_BRAKE;

  // each half-bridge's average output voltage; a disabled bridge floats, and
  // with one side floating no current flows, so both read 0 V
  float vr = on ? supply * (float)c->r.duty / 100.0f : 0.0f;
  float vl = on ? supply * (float)c->l.duty / 100.0f : 0.0f;

  // current sense on the driving side
  float full = attr_read_float(c->supply_attr);
  float i_motor = full > 0 ? attr_read_float(c->current_attr) * (vr > vl ? vr - vl : vl - vr) / full : 0;
  float k = attr_read_float(c->sense_attr) / K_ILIS;
  float isr = state == ST_FWD ? clamp_is(i_motor * k * (float)c->r.duty / 100.0f) : 0.0f;
  float isl = state == ST_REV ? clamp_is(i_motor * k * (float)c->l.duty / 100.0f) : 0.0f;

  if (vr != c->last_vr)   pin_dac_write(c->r.out, vr);
  if (vl != c->last_vl)   pin_dac_write(c->l.out, vl);
  if (isr != c->last_isr) pin_dac_write(c->r.is, isr);
  if (isl != c->last_isl) pin_dac_write(c->l.is, isl);

  if (state != c->last_state || net != c->last_net) {
    if (state == ST_FWD || state == ST_REV)
      printf("IBT-2: %s %d%% (M+ %.2f V, M- %.2f V, motor %.2f V, IS %.2f V)\n",
             state_name(state), net < 0 ? -net : net, vr, vl, vr - vl,
             state == ST_FWD ? isr : isl);
    else if (state == ST_BRAKE)
      printf("IBT-2: brake (RPWM = LPWM = %d%%)\n", c->r.duty);
    else
      printf("IBT-2: coast (R_EN %d, L_EN %d)\n", en_r, en_l);
    draw_state(c, state);
  }

  draw_half(&c->r, en_r, c->r.duty);
  draw_half(&c->l, en_l, c->l.duty);

  c->last_state = state;
  c->last_net = net;
  c->last_vr = vr;   c->last_vl = vl;
  c->last_isr = isr; c->last_isl = isl;
}

// PWM pin edge: measure high / low times
static void on_pwm_change(void *user_data, pin_t pin, uint32_t value) {
  half_t *h = (half_t *)user_data;
  uint64_t now = get_sim_nanos();

  if (value) {
    if (h->have_fall) h->low_ns = now - h->last_fall;
    h->last_rise = now;
    h->have_rise = true;
  } else {
    if (h->have_rise) h->high_ns = now - h->last_rise;
    h->last_fall = now;
    h->have_fall = true;
  }
  h->last_edge = now;

  // need one full high + low period before the duty is valid
  if (h->high_ns && h->low_ns) {
    uint64_t total = h->high_ns + h->low_ns;
    h->duty = (int)((h->high_ns * 100 + total / 2) / total);
    update_outputs(h->chip);
  }
}

static void on_en_change(void *user_data, pin_t pin, uint32_t value) {
  update_outputs((chip_state_t *)user_data);
}

// PWM has not toggled for a while -> it is a steady level (digitalWrite / wire)
static void check_steady(half_t *h, uint64_t now, bool force) {
  if (!force && now - h->last_edge < PWM_TIMEOUT_NS) return;
  h->duty = pin_read(h->pwm) ? 100 : 0;
  h->high_ns = h->low_ns = 0;
  h->have_rise = h->have_fall = false;
}

static void on_watchdog(void *user_data) {
  chip_state_t *c = (chip_state_t *)user_data;
  uint64_t now = get_sim_nanos();
  check_steady(&c->r, now, false);
  check_steady(&c->l, now, false);
  update_outputs(c);   // also picks up control changes
}

// ---------------------------------------------------------------------------

static void half_init(chip_state_t *c, uint8_t side, half_t *h, const char *name,
                      const char *pwm, const char *en, const char *out, const char *is) {
  h->chip = c;
  h->side = side;
  h->name = name;
  h->pwm  = pin_init(pwm, INPUT_PULLDOWN);
  h->en   = pin_init(en,  INPUT_PULLDOWN);
  h->out  = pin_init(out, ANALOG);
  h->is   = pin_init(is,  ANALOG);

  const pin_watch_config_t pwm_watch = {
    .edge = BOTH,
    .pin_change = on_pwm_change,
    .user_data = h,
  };
  pin_watch(h->pwm, &pwm_watch);

  const pin_watch_config_t en_watch = {
    .edge = BOTH,
    .pin_change = on_en_change,
    .user_data = c,
  };
  pin_watch(h->en, &en_watch);
}

void chip_init(void) {
  printf("*** IBT-2 (BTS7960) chip initialising...\n");
  chip_state_t *c = calloc(1, sizeof(chip_state_t));

  c->vcc = pin_init("VCC", INPUT);
  c->gnd = pin_init("GND", INPUT);
  c->bp  = pin_init("B+",  INPUT);
  c->bn  = pin_init("B-",  INPUT);

  c->supply_attr  = attr_init_float("supplyVoltage", DEFAULT_SUPPLY_V);
  c->drop_attr    = attr_init_float("voltageDrop",   DEFAULT_DROP_V);
  c->current_attr = attr_init_float("motorCurrent",  DEFAULT_CURRENT_A);
  c->sense_attr   = attr_init_float("senseResistor", DEFAULT_SENSE_OHM);
  printf("IBT-2 supply %.1f V, drop %.1f V, motor %.1f A, IS resistor %.0f Ohm\n",
         attr_read_float(c->supply_attr), attr_read_float(c->drop_attr),
         attr_read_float(c->current_attr), attr_read_float(c->sense_attr));

  c->framebuffer = framebuffer_init(&c->fb_w, &c->fb_h);
  draw_board(c);

  half_init(c, 0, &c->r, "R", "RPWM", "R_EN", "M+", "R_IS");
  half_init(c, 1, &c->l, "L", "LPWM", "L_EN", "M-", "L_IS");

  c->last_state = ST_NONE;
  c->last_vr = c->last_vl = c->last_isr = c->last_isl = -1.0f;   // force the first write
  check_steady(&c->r, 0, true);
  check_steady(&c->l, 0, true);
  update_outputs(c);

  const timer_config_t wd_config = {
    .callback = on_watchdog,
    .user_data = c,
  };
  c->watchdog = timer_init(&wd_config);
  timer_start(c->watchdog, WATCHDOG_US, true);
}
