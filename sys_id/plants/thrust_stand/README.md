# Thrust stand validation and static map

Complete the [shared project setup](../../../../README.md) first. Run shell commands from the repository root and use MATLAB Desktop.

## 1. Configure the plant

Set the MCU host, ESC pin and operating limit in `firmware/plants/thrust_stand/config.json`. Set the requested `manualThrustMap.voltageRangeVolts` (currently 8–12 V), sweep spacing, cycles, dwell, scale resolution and the fixed `manualThrustMap.maximumThrustErrorGrams` (initially 1 g) in `sys_id/plants/thrust_stand/config.json`. The error limit must be at least the scale resolution.

Electrical configuration is inherited from `firmware/plants/aeropendulum/config.json`: SDA 21, SCL 22, INA226 address `0x40`, 8 A calibration range and a 0.01 ohm shunt. Both plants use the same sensor library, calibration, units and sampling rate. Measure the ESC supply through the INA226; bus voltage is supply voltage at the sensor, not the shunt voltage drop.

The stand continuously streams MCU timestamps, applied ESC pulse width, `busVoltageVolts` (V) and `currentMilliamps` (mA), during acquisition, including the settling dwell and manual scale-entry window. MATLAB saves this stream in `ElectricalTelemetry` in each acquisition/checkpoint MAT file. Each entered thrust reading records a settled electrical window, its mean bus voltage/current, spread and source sample bounds. Dwell timing starts from the MCU command echo. Entry time is the latest observed MCU sample when Record is clicked; samples received afterward are excluded from that reading's average. Bus voltage has the `disturbance` role and current the `auxiliary` predicted-output role, matching the aeropendulum. The static map predicts thrust from command and measured ESC bus voltage. Supply setpoints identify sessions; they are not substituted for measured voltage.

After the existing settling dwell, acquisition pairs the manual entry with the most recent accepted observation window, ending at the recorded entry time. It uses the existing fast-stage observation sample count, with no additional averaging setting or extra wait. The interval must contain at least two samples, the same applied command and no sampling gap; otherwise acquisition fails explicitly. The summary sample count counts logged packets, not statistically independent ADC conversions.

`PairedReadings` retains each measured command/thrust/mean-voltage/mean-current tuple and its source sample bounds; `thrust_stand_open_loop_paired_readings.csv` exports them without grouping away supply variation. The main map CSV also includes command-level voltage/current means. Every up/down command now requires an actual scale entry; lower levels are not filled with inferred readings. Calibration sessions remain separate by supply condition. Their measured voltage curves and PCHIP command/thrust curves define the static command/voltage map; transient thrust is not identified by these manual entries.

Both plants log at the configured MCU rate (currently 200 Hz). The INA226 uses continuous bus/shunt conversion, 1100 microseconds per conversion and 16-sample averaging: one electrical update takes about 35.2 ms, so consecutive logged samples can repeat register values. Bus and current registers are read sequentially, not as simultaneous ADC conversions. Initialization/calibration failure, invalid electrical reads or telemetry queue overflow stop the ESC. No sensor telemetry uses Serial.

Rebuild the firmware and use the updated MATLAB scripts together. The stand uses the same versioned `OpenLoopCommandServer` / `OpenLoopExperimentRunner` protocol and `acquisition.Firmware` transport as the other actuator plants. The channel contract carries uint32 microseconds, uint16 applied command and two float32 outputs in bus-voltage/current order. There is no separate thrust-stand command/acknowledgement protocol. Shared firmware logs and host timing logs are available for connection failures. Both interactive captures retain the shared protocol startup command lead during streaming; a transfer chunk size is not the command lead. Closing acquisition stops the runner even with commands queued.

## 2. Upload the mapper firmware

Connect the ESP32 over USB and run this after changing the thrust-stand configuration, including ESC limits:

```sh
firmware/plants/thrust_stand/upload.sh usb
```

Wait for the serial monitor to open, then exit it with **Ctrl+C**.

## 3. Fast stage: staged electrical validation

Run from the repository root:

```matlab
run("sys_id/plants/thrust_stand/open_loop/scripts/run_thrust_stand_validation.m")
```

The script prompts for five source settings derived from the requested range: currently 8, 9, 10, 11 and 12 V. A recorded motor-off voltage probe checks each setting before powered qualification. The complete staged workflow runs at every setting. `fastValidation` is an ordered array of supply-session results, and `supplyProbes` preserves their motor-off evidence. Single-supply qualification cannot qualify the new voltage range.

The stand calls the same `run_plant_validation` workflow used by DC motor velocity and self-balancing motor validation. Current is selected explicitly as the response; it retains its `auxiliary` role. Voltage retains its `disturbance` role and is recorded with every experiment. Raw diagnostic channels are excluded from response validation.

| Stage | Electrical interpretation |
| --- | --- |
| OutputSanity | Shared staircase checks on current, with finite/physical V/I checks on the full capture. |
| SystemDynamics | Existing FOPDT step fitting of the local current response, including observed transport/filter/actuator dynamics. |
| SampleRateAudit | Sampling checks against that measured current response. |
| NoiseProfile | Fresh steady-hold captures; total and in-band noise are assessed against the fitted response bandwidth. Holds cover fitted settling and the required spectral window. |
| Repeatability | Fresh full-range two-tone experiments, independent of the noise captures. |
| PoweredRepeatability | Fresh two-tone experiments restricted to measured powered commands, with powered preconditioning and tails. |
| OutputRange | One continuous staircase across the configured ESC range; every static point must pass measured settling checks. No inferred thrust range or thrust deadzone. |

The local electrical probe sets electrical experiment timing. Aeropendulum modelling continues to use its nonlinear plant model. No sensor-specific lag or averaging-window parameter is introduced.

Output range uses the existing interactive acquisition stream. Each command stays active until its echo is observed and fitted settling plus two measured observation windows pass `PlateauAnalysis` drift, mean-agreement and spread checks. Window length comes from the independent noise profile; tolerance comes from its measured noise band. The maximum hold comes from the recorded output-sanity hold duration. A command that does not settle within that budget stops the run with an explicit timeout. All selected outputs must settle before simultaneous commands advance. The received trace is retained on timeout or measurement failure. Final analysis rechecks terminal windows before plotting a static characteristic. `RawRuns.OutputRange` contains one full continuous capture; `SteadySampleBounds` index that capture directly for both current and voltage context. Old restarted-per-level captures cannot qualify the range and must be reacquired.

The powered interval comes from the output-sanity staircase: every observed approach must exceed measured idle current plus the existing response floor. At least two contiguous upper command levels must qualify; the turnaround level may have only one hold. Both excitation bounds are measured levels. The powered lower bound is also the preconditioning/tail command, using the existing fitted settling duration. For the ESC, powered repeatability gates qualification; full-range repeatability is diagnostic. Both complete reports and their rejections are retained, with `QualificationRequired` marking the policy decision and `CommandRange` recording each report's active command domain. A diagnostic full-range rejection does not block output-range acquisition or manual calibration after all required stages pass. Acquisition, measurement-integrity and safety failures stop immediately. This qualifies repeatability only within the measured powered domain, without establishing repeatable stop/start behavior. Existing full-range captures cannot substitute for fresh powered captures.

Both plants use `BLDCCurrentSanityPolicy` for electrical output sanity. Large current changes must follow an observed command transition, move in the expected direction, and precede a settled tail. Powered transitions stay within their settled endpoint envelope. Startup from measured idle current may overshoot its endpoint, but must remain within the measured settled operating-current envelope. BLDC current repeatability uses a 6% limit relative to measured response span; other repeatability policies retain their own limits. Unexplained and steady-window jumps retain the existing rejection limit; isolated-spike checks remain active. `DeltaAssessment` records accepted and rejected jump indices. This is a plausibility check, not a motor/ESC peak-current safety rating.

The script saves `cfg`, `fastValidation` and `validationSavedAt` to `thrust_stand_validation.mat` on success or a caught stage failure. Each `fastValidation` member records its target supply, failure and full V/I hardware records. An incomplete or rejected voltage session prevents slow calibration. No manual scale readings are requested. Stage plots and reports use the same shared analyses as the other plants.

`ElectricalContext` reports supply mean, noise and drift from the actual steady windows selected by noise and output-range analysis. Its source bounds reference the full recorded V/I runs. Supply voltage is treated as operating context, without requiring it to follow ESC commands proportionally. This stage establishes electrical measurement quality and response repeatability; it does not establish thrust accuracy.

The scalar stage analyses use an explicit current-channel projection while the original wire/logging contract remains unchanged. The old single-sweep assessment and its fixed-dwell fast-stage decisions have been removed. A historical raw sweep cannot qualify this staged workflow: new stage-specific hardware captures are required.

## 4. Slow stage: manual thrust calibration

After the fast stage passes, keep the same hardware and electrical configuration. In MATLAB, set the current folder to the repository root and run:

```matlab
run("sys_id/plants/thrust_stand/open_loop/scripts/run_thrust_stand_open_loop.m")
```

The manual stage first collects calibration at 8, 10 and 12 V. Set the source when prompted and tare only while motor-off. The GUI shows the measured voltage and acceptable capture interval. Low-voltage calibration entries must cover at or below 8 V; high-voltage entries must cover at or above 12 V, while staying inside fast-qualified coverage. This allows the map to cover the requested measured-voltage range despite wiring/supply sag. Adjust the source during a hold if needed, then wait for electrical stability and scale settling. The guard disables entry while these conditions are unmet.

On connection, MATLAB validates the shared firmware protocol, sampling rate, plant identity and ordered channel contract. Firmware enforces its compiled ESC limits; rebuild after changing them. Acquisition runs five powered minimum-to-maximum-to-minimum cycles, configured by `manualThrustMap.cycles`. The motor stays powered between levels; it stops on completion, cancellation or failure. Do not tare while powered. Close the reading window or press Ctrl+C to stop. Enter each reading in the window and click **Record (g)** only after the scale has settled. Entry is enabled after the larger of the configured minimum dwell and the fast stage's measured settling time, and when the rolling filtered V/I window passes the manual electrical-quality limits. The observation length comes from the shared noise-profile steady samples; electrical scales come from the qualified current response and recorded supply; no sensor-specific lag or extra averaging wait is introduced. Electrical quality is checked again at the source sample corresponding to the click. Electrical stability does not establish scale stability: confirm that the scale has settled yourself. Acquisition continues while you enter the value. `manualThrustMap.settlingTimeSeconds` is a minimum dwell (initially 2 seconds). The fitted electrical settling time can increase it, and the operator must still confirm the scale has settled. `manualThrustMap.electricalQuality` controls the slow stage's consecutive-window drift/spread guard; the fast stage uses the shared validation criteria under `validation`.

Each cycle and every entered reading is saved. Each voltage slice uses its own command-level means. Different supply sessions are never pooled into a command-only average. Individual map deviations, within-direction repeated-reading ranges, upward/downward mean differences, peak-reference drift and independent prediction errors must each stay within the fixed thrust-error limit. Turnaround endpoints do not claim an unobserved approach direction. Observed scatter cannot enlarge any acceptance allowance.

`resolutionAllowanceGrams` describes the configured display-resolution allowance. `observedEnvelopeGrams` separately reports the largest observed deviation plus that allowance; neither is a calibrated confidence interval. Scale absolute accuracy has not been established by check weights, so `ScaleAccuracyEstablished` remains false. The 1 g gate establishes agreement between actual scale readings, not a verified absolute thrust accuracy.

The final map is published only after fast qualification at all supply settings and manual calibration/verification pass. Independent intermediate-command readings are collected at all five settings, including 9 and 11 V excluded from fitting. Each verification session has its own measured before/after powered references. Both reference predictions must meet the error limit, and reference drift is checked after accounting for the measured voltage change. A raw thrust difference caused by supply sag is not silently classified as scale drift. The accepted artifact retains a snapshot of the fast-stage evidence, measurement configuration, source samples and observed calibration voltage coverage.

Equal thrust at adjacent commands is allowed. The resolution report lists observed powered plateaus, including saturation, without attributing them to the ESC or scale. A usable map requires at least three positive thrust levels distinguishable at the configured scale resolution. Small differences within that resolution do not count as separate levels.

`ThrustStandThrustMap` preserves measured PCHIP command/thrust curves for each calibration supply. At a queried command, the matching measured voltage curves provide voltage support; thrust is interpolated between the bracketing supply slices using actual measured voltage. Voltage extrapolation is prohibited. The common measured support must contain the requested operating-voltage range. Motor-off thrust is fixed at its measured zero reference. This is a static estimate, not an identified transient thrust signal or proof that each microsecond increases thrust.

The final `thrust_stand_open_loop.mat` contains `thrustMap`, `mapTable`, `acquisitionRecords`, `verificationRecords`, `thrustMapValidation`, the conservative all-voltage deadband bound and the fast evidence. Per-supply acquisition and verification checkpoints preserve incomplete/rejected work. The CSV retains measured V/I and supply-session labels. The viewer shows the measured command curves and prediction residuals against measured voltage; absolute scale accuracy remains unverified.

Aeropendulum requires the accepted command/voltage map, matching actuator/sensor configuration and complete voltage qualification. Its existing nonlinear physics-informed NLARX uses calibrated thrust at the measured delayed command/voltage pair in every powered regressor. Candidate models compare additional fitted voltage corrections; neither candidate removes voltage from the static calibration. Nonlinear history, mechanical terms, measured delays and current prediction remain in the active model family. The calibration map's command axis is shifted to motor-off coordinates without changing its coefficients.

Old command-only artifacts are not compatible with this contract. Collect the new fast and manual sessions before refitting the [aeropendulum workflow](../aeropendulum/README.md). Static verification does not establish transient robustness across supply voltage; that still requires independent aeropendulum recordings under changing supply. Use the same physical motor, propeller and ESC configuration.
