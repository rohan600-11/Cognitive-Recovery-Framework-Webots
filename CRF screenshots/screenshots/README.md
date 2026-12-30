# Selected CRF Screenshots

This folder contains a small, curated set of screenshots for the Cognitive Recovery Framework (CRF) repository. The images were selected to show the simulation setup, dashboard, Phase II yaw monitoring and experimental logging without duplicating every image from the review presentation.

## 01_Core_System

- `webots_bmw_x5_controller_and_telemetry.webp` — Webots city simulation with the BMW X5, the `autonomous_vehicle_test` controller selected, and console confirmation that gyroscope acquisition and dashboard telemetry are connected.
- `dashboard_normal_operation_and_steering_monitor.webp` — Dashboard snapshot showing vehicle speed, requested/applied steering, steering discrepancy, gyroscope-Z rate, speed profile and monitoring panels during normal operation.

## 02_Phase_II

- `phase2_dashboard_yaw_shadow_mode_overview.webp` — Dashboard overview showing the gyroscope X/Y/Z traces and the yaw-model residual card. The screenshot explicitly labels yaw monitoring as shadow mode.
- `phase2_expected_vs_measured_yaw_and_steering_signal.webp` — Expected yaw rate from the bicycle-model reference compared with measured Gyro-Z, alongside the steering-discrepancy signal and 0.05 rad threshold.
- `phase2_yaw_residual_and_event_history.webp` — Yaw residual plot and the dashboard's decision, recovery and event-history panels.
- `phase2_trial_outcome_audit.webp` — Example Phase II outcome-audit snapshot. At the time of this capture it shows one recorded fault-injection attempt marked SUCCESS. This is a single-run snapshot, not a statistical reliability claim. The original local Windows path shown in the unedited screenshot has been cropped out.

## Important scope note

The Phase II yaw monitor is observational (shadow mode) in the current implementation. It records and visualises the difference between the expected yaw rate and measured Gyro-Z rate; it does not independently trigger fault declaration or recovery. The active controlled safe-stop mechanism is based on the steering-command discrepancy detector.

These screenshots are supporting evidence. Refer to the main README and `docs/` files for implementation details, assumptions, experimental scope and limitations.
