# Technical overview

## Simulation and sensing

The submitted `city.wbt` world uses Webots R2025a and a BMW X5 vehicle model. The vehicle node has a front SICK LMS 291 device and centre-slot GPS, Gyro and Display devices; a camera is mounted at the top. The controller samples CRF signals at a 50 ms interval (20 Hz). The world file uses the `autonomous_vehicle_test` controller name in this repository package so it matches the supplied Makefile target.

## Phase I: command discrepancy and recovery

The injected test scales the applied steering command to 20% of the requested command. The detector uses:

`e_delta = abs(delta_requested - delta_applied)`

A fault is declared when `e_delta > 0.05 rad`. The controller then commands zero cruising speed and applies 0.8 brake intensity while decelerating. It verifies the safe state when GPS speed is below `0.5 km/h` continuously for at least one second, then maintains brake intensity at 1.0.

This detects a mismatch between the requested and applied command values inside the controller. It is not an independent physical measurement of steering actuator angle.

## Phase II: yaw-rate reference and shadow residual

The expected yaw rate is calculated using the kinematic bicycle model:

`r_expected = -(v / L) * tan(delta_requested)`

The sign follows the current Webots Gyro-Z sign convention. The residual is:

`r_residual = r_gyro_z - r_expected`

The requested steering command is used for the nominal reference so that an applied-command reduction can appear in the vehicle-response residual. The current monitor is shadow-only: it records and plots the residual but does not make a fault decision or trigger recovery.

The proposed next step is to estimate normal-operation residual distributions and validate filtering, thresholds and persistence against repeated normal and fault-injected runs before enabling yaw-based decisions.

## Data flow

At each controller sampling step, the C controller reads available sensors, updates the steering detector and yaw reference, executes the Phase I recovery state machine, and writes telemetry rows. The Python dashboard reads `crf_telemetry.csv`, `experiment_results.csv` and `trial_outcomes.csv`, then refreshes the displayed plots and tables once per second.

## Research limitations

The review presentation describes the work as software-in-the-loop simulation. The project does not claim physical-vehicle or hardware-in-the-loop validation, certification, measured real-BMW actuator behaviour, or production safety performance. The bicycle model assumes planar motion, negligible tyre sideslip, no transient tyre relaxation, and an equivalent road-wheel steering angle.
