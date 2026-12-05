# RSLK MSP432 Task Code

Practice and candidate solutions for the Lab 5 Low (L), Medium (M) and High (H) level tasks on the TI RSLK (MSP432P401R) robot.

## Files

| File | Purpose |
|------|---------|
| `lab5morepossiblecodes.c` | Complete, self-contained program: includes, helpers, init, all tasks, and a `main()`. This is the file to build and flash. |
| `lab5sj.c` | Earlier draft/notes: standalone task snippets only (no includes, no `main()`). Use it as a reference; it will not compile on its own. |

## Hardware / Driver Requirements

- TI MSP432P401R LaunchPad with the RSLK chassis
- Drivers in the `../CE2007 2/inc/` folder: `Clock`, `LaunchPad`, `Motor`, `Bump`, `Reflectance`, `ADC14`, `IRDistance`, `UART0`, `TA3InputCapture`, `CortexM`
- Serial terminal on the LaunchPad's back-channel UART (typically 115200 baud, 8N1)

## Helpers (in `lab5morepossiblecodes.c`)

- `UARTSend(str, mode)` – `SEND` prints the string followed by `\r\n`; `REPLACE` prints `\r` first so the line overwrites itself.
- `toByte(val)` – converts a `uint8_t` to an 8-character binary string (returns a static buffer, so don't hold on to the pointer).
- `IR_ReadCenter()` – returns the raw ADC sample from the centre IR distance sensor (used with `CenterConvert()` to get mm).
- `ConvertToRPM(period)` – converts a Timer A3 capture period to wheel RPM.
- `AllPeripherals_Init()` – clock, LaunchPad, bump, reflectance, ADC, motor, UART, then enables interrupts.

## Tasks

### L-Tasks (Low)

| Function | What it does |
|----------|--------------|
| `LTask_BlinkPattern` | Three quick LED blinks, a pause, then a two-blink "heartbeat". |
| `LTask_MoveForwardAndStop` | Drives forward and stops when the centre IR sensor reads under 100 mm. |
| `LTask_DisplayBumpBinary` | Shows bump switch state as binary over UART and on the LEDs. Exits on SW1. |
| `LTask_BlinkLED_ReflectanceSensor` *(lab5sj)* | Blinks the red LED when the reflectance sensor sees a black line. |
| `LTask_DisplayBumpers` *(lab5sj)* | Prints raw bump data in hex every 500 ms. |

### M-Tasks (Medium)

| Function | What it does |
|----------|--------------|
| `MTask_MoveTurnOnLine` | Drives forward until the centre sensors see black, then turns ~90°. |
| `MTask_BumperAvoidance` | On any bump: stop, reverse, turn left, continue. Exits on SW1. |
| `MTask_LineFollowing` | Proportional-style line following using `Reflectance_Position()`. |
| `MTask_MoveTurn_Reflectance` *(lab5sj)* | Line follows and turns right ~90° when sensor #1 sees black. |

### H-Tasks (High)

| Function | What it does |
|----------|--------------|
| `HTask_MazeNavigation` | Follows the line and stops on a bump. |
| `HTask_BinaryToDecimal_Converter` | Reads the 6 bump switches as a 6-bit number (Bump0 = bit 0) and prints binary, decimal and hex over UART. |
| `HTask_SearchPattern` | Drives forward, turns right when the IR sensor sees an obstacle under 10 cm. |
| `LineFollowWithEndDetection` | Line follows and stops when all sensors read white. |
| `LineFollowWithBumpEndDetection` | Line follows and stops when a bump switch is hit at the end of the line. |
| `DisplayTachometerWhileMoving` | Drives forward and prints left/right wheel RPM once per second. |

`lab5sj.c` also contains a set of number-conversion helpers (binary ↔ decimal ↔ hex ↔ float, binary → ASCII) and a combined demo, `HTask_Conversions`.

## Building and Running

1. Create a CCS (or Keil) project for the MSP432P401R and add the RSLK driver sources.
2. Add `lab5morepossiblecodes.c` and check the `#include` paths match your folder layout.
3. Build, flash, and open a serial terminal.
4. `main()` currently runs `LTask_BlinkPattern()` only. To run a different task, replace that call in `main()`, e.g.:

```c
int main(void) {
    AllPeripherals_Init();
    MTask_LineFollowing();   // pick the task to demo
    while (1) { WaitForInterrupt(); }
}
```

Define `LAB5_MENU_ACTIVE` if you want to supply your own `main()` and keep this file as a library of tasks.

## Notes and Known Issues

- **Bump logic is negative:** `Bump_Read()` returns `0x3F` when nothing is pressed. `lab5morepossiblecodes.c` handles this (`hit = ~raw & 0x3F`); the older `lab5sj.c` snippets do not, so their output will be inverted.
- **Duplicate definitions in `lab5sj.c`:** `HTask_BinaryToDecimal_Converter` appears twice, and `HTask_MazeNavigation` also exists in the other file. Keep only one version per build.
- **Undefined symbols in `lab5sj.c`:** `BumpDetected`, `IsCollidedFlag`, `TimedPause`, `REPLACE`/`SEND` and `toByte` are not defined there; they come from other lab code or from `lab5morepossiblecodes.c`.
- **Reflectance timing:** the argument to `Reflectance_Read()` is the sensor charge/integration time in microseconds, not a polling interval.
- **Sensor #1 bit:** in `lab5sj.c`, `sensorData & 0x01` tests the outermost sensor on one edge of the array. Use `0x18` for the two centre sensors.
- **Turn timing:** the 90° turns use fixed delays (`Clock_Delay1ms(800)`). Tune them for your battery level and floor surface, or use the tachometer for encoder-based turns.
- **Tachometer clock:** `SMCLK_FREQ` is set to 12 MHz. If your Timer A3 clock source differs, update it or the RPM values will be off.
- **Buffer sizes:** some `snprintf` buffers are small (30 bytes). Increase them if output looks truncated.
