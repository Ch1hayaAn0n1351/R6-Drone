# R6 TM4C Phase 3 v1.3.3 — CCS build note

Project: `R6_TM4C_Phase3_CCS` (TM4C123GH6PM, CCS 12.8.1).

- Compiler: TI ARM 20.2.7.LTS, C99, Cortex-M4F, Thumb, little-endian, FPv4SPD16.
- CPR/sign: left 4342.3 / +1; right 4350.1 / -1.
- Current vehicle-forward PH mapping: left LOW, right LOW (`R6_M0_DIR_INVERT=1`, `R6_M1_DIR_INVERT=1`).
- Direction guard: enabled for open-loop and PI outputs; see `board_config.h`, `motor_control.c`, `safety_manager.h`.
- Q3 protocol identifier: `v=133`.

Import this directory into CCS 12.8.1 and build the Debug configuration. Or run `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\build.ps1` after setting `R6_TI_COMPILER` to the TI ARM 20.2.7.LTS compiler root.

The release archive intentionally does not include a v1.3.0 prebuilt `.out/.hex` under a v1.3.3 name. Rebuild this source before flashing. No hardware flash or motor test has been performed for v1.3.3.

## Phone RC closed-loop behavior

This build changes the ESP32 phone RC path from open-loop PWM mapping to
independent left/right PI speed control. While remotely armed,
`rc_control_task()` calls `motor_ctrl_set_mix()` using the received linear
RPM and turn percentage. The `0x92` status flags use bit `0x20` for closed-loop
capability and bit `0x40` for active remote PI mode. The ESP32 sketch requires
these bits before it enables motion.

Flash the paired `esp32/cam_rc_v3_fixed_500ms_closed_loop.ino` to the ESP32-CAM.
Do not test this sketch with an older open-loop-only TM4C image: the page will
intentionally keep ARM disabled.
