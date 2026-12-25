# Communication and energy strategy

The firmware uses K-CAN4 (500 kbit/s) through the iDrive controller connection. CAN is normally listen-only; at a validated zero-speed stop, the software can perform a bounded ATM02 D0E1 diagnostic query for time/location and restore listen-only operation. No periodic general diagnostic scan is intended.

The paired LIN transceivers are electrically interposed between the OEM Driving Experience Control panel and vehicle. The bridge observes physical selections and state feedback; the algorithm requests the OEM mode preference rather than directly commanding propulsion torque. The physical button handling, feedback checks, and recovery timing are part of the `BMW_AutoLin`, `BMW_LinBridge`, `BMW_Lin08Inject`, `BMW_LinModeFeedback` and related headers.

The algorithm uses battery SOC, road speed, demand/torque candidates, thermal information, battery power, distance, traffic/stop patterns and an adaptive daily budget. The driver-selected SPORT INDIVIDUAL setup determines which OEM sport settings apply. Neither COMFORT nor SPORT forces the engine or electric motor in every circumstance. Vehicle-side control retains authority. Some decoded fields remain candidates and need independent validation.

The leading comment of the sketch documents decoded CAN signal identifiers, offsets, scaling and current sign convention. `BMW_CanObservers.h`, `BMW_GpsClockParser.h`, `BMW_DailyPlan.h`, `BMW_EnergyWallet.h`, `BMW_AdaptiveEv.h` and the decision functions in the sketch contain the corresponding implementation and calibration. This snapshot starts with empty daily history on a fresh module. Local plan, timezone and regional/traffic assumptions have not been generalized or validated internationally.

The private prototype reported telemetry to an Internet dashboard, including location. In this candidate, networking is inactive. Future independent deployments need per-device credentials, secure authenticated communication, explicit location consent, and their own broker/dashboard; no shared defaults or remote commands should be enabled by default.
