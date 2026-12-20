# Change Log — R6 Encoder Calibration Bench

## v1.1.1 — Phase 2 parser hotfix — 2026-12-06

- Fixed PowerShell 5.1 parsing errors caused by typographic quotation marks inside double-quoted UI strings; replaced them with Chinese square brackets.
- Fixed the detailed-status `uptime` recognizer from a literal double-backslash pattern to the intended `\s*` whitespace regex, so fresh `S` snapshots can begin correctly.
- Preserved the v1.1.0 calibration workflow, v1.0.1 open-loop controls, serial connection behavior, safety gates, and profile format.

# Change Log — R6 Encoder Calibration Bench

## v1.1.1 — Phase 2 — 2026-12-06

- Based on the user's confirmed working v1.0.1 application.
- Added a modal encoder calibration wizard for left QEI0/M0 and right QEI1/M1.
- Captures fresh detailed status snapshots using `S` only; requires a new `uptime` header followed by both encoder position lines.
- Measures QEI quadrature counts per gearbox output-shaft revolution from manually counted turns.
- Uses signed 32-bit wrap-safe position subtraction.
- Supports repeated independent trials, median, mean, standard deviation, max/min spread, sign consistency and recommended encoder invert flags.
- Requires at least 3 trials per motor, consistent direction sign and <=5% spread before saving a stable profile.
- Saves separate left/right calibration values and raw trial data to `%LOCALAPPDATA%\R6MotorBench\encoder_calibration.json`.
- Does not send `K`, `E`, `I`, `D`, `B`, `X`, `F`, `T` or `M` from the calibration wizard; only `S` status queries are sent.
- Documents that v1.2.1 `K <cpr>` is a single shared runtime CPR for both encoders, so independent results are retained and not automatically applied.
- Keeps RPM as N/A until a later firmware phase consumes calibrated per-wheel CPR.
- Retains v1.0.1 COM connection fix, read-only diagnostics, open-loop PWM controls and all motion safety gates.

## v1.0.1 — 2026-12-06

- Fixed reproduced callback scope isolation and COM connection behavior.
- Preserved v1.2.1 command semantics and safety interlocks.

## v1.0 — 2026-12-06

- Initial open-loop PWM bench.
