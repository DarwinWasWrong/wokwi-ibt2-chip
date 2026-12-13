# IBT-2 / BTS7960 motor driver - Wokwi custom chip

Emulates the **IBT-2** module: two Infineon **BTS7960** half-bridges forming a
43 A H-bridge. Works with the [motor chip](https://github.com/DarwinWasWrong/wokwi-motor-chip)
(wire M+ / M- to the motor's M1 / M2).

## Use it in a Wokwi project

Add the chip to the `dependencies` in your project's `diagram.json`:

```json
"dependencies": {
  "chip-ibt2": "github:DarwinWasWrong/wokwi-ibt2-chip@1.0.0",
  "chip-motor": "github:DarwinWasWrong/wokwi-motor-chip@2.2.0"
}
```

then add a part of type `chip-ibt2` (and a `chip-motor` part for the motor).
A complete example (Uno + one motor) is in [`example/`](example).

## Pins

| Pin | |
|---|---|
| RPWM | PWM / logic input, right half-bridge (drives M+) |
| LPWM | PWM / logic input, left half-bridge (drives M-) |
| R_EN, L_EN | half-bridge enables (LOW or unconnected = off); tie to 5 V or drive from the Arduino |
| R_IS, L_IS | current-sense outputs (analog) |
| VCC, GND | 5 V logic supply |
| M+, M- | motor outputs |
| B+, B- | motor supply (not simulated: use the `supplyVoltage` control) |

All logic inputs have pull-downs.

## Truth table (R_EN = L_EN = HIGH)

| RPWM | LPWM | Motor |
|---|---|---|
| PWM | L | forward, speed = duty |
| L | PWM | reverse |
| L | L | brake (both low-side switches on) |
| H | H | brake (both high-side switches on) |

With either EN low, the motor coasts.

PWM can come from `analogWrite` / `ledc`, or the pin can be held HIGH / LOW
with `digitalWrite`.

## Outputs

Each half-bridge gives its average voltage, `(supplyVoltage - voltageDrop) x duty`,
so the motor chip sees `M+ - M-`, the average voltage across the motor. Brake
and coast both give 0 V across the motor; the chip's own display tells them apart.

## Current sense

The BTS7960 sources `I_load / 8500` from IS while its high-side switch
conducts, and the module turns that into a voltage across a resistor. The chip
gives `V_IS = I_motor / 8500 x senseResistor x duty` on the driving side only,
with `I_motor = motorCurrent x |V_motor| / supplyVoltage`, clipped to 5 V. That
is a simple model for testing current-reading or current-limit code.

## Controls

| Control | Range | Default |
|---|---|---|
| Motor supply B+ (V) `supplyVoltage` | 5.5 - 27 | 12 |
| Bridge voltage drop (V) `voltageDrop` | 0 - 2 | 0.2 |
| Motor current at full voltage (A) `motorCurrent` | 0 - 43 | 2 |
| IS resistor (Ohm) `senseResistor` | 100 - 10000 | 1000 |

Set them as `attrs` on the part, or with the sliders while the simulation runs.

## Display

- Left bar: R duty. Right bar: L duty.
- The LED above each bar is green when that half-bridge is enabled.
- Middle LED: green = forward, yellow = reverse, red = brake, off = coast.

## Building

The GitHub workflow builds `chip.wasm` with
[wokwi-chip-clang-action](https://github.com/wokwi/wokwi-chip-clang-action).
Pushing a `v*` tag creates a release with `chip.zip`.

## Credits

Written by Claude (Anthropic's AI model, using Claude Code), working with
Darwin WasWrong.

## License

MIT
