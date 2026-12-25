# BMW 530e – Adaptive Hybrid Energy Management

**Experimental DIY project – source review candidate, not an installation-ready release.**

![Assembled prototype](photos/controller-prototype.webp)

I developed this controller after acquiring a 2019 BMW G30 530e. Rather than exhausting the high-voltage battery early in the day, the project aims to distribute electric energy across a full driving day. It automates the driver's preference for electric or combustion-engine propulsion by selecting the existing COMFORT and configured SPORT/SPORT INDIVIDUAL modes. BMW's own powertrain controller remains responsible for actual drivetrain operation.

The prototype has been used in Bucharest ride-hailing traffic. The design target is to spread the available battery energy across roughly 100 km of mixed urban driving—not a claim of 100 km of purely electric range, nor a controlled fuel-economy result.

## Architecture

- ESP32-C6-WROOM-1-N8 on the custom PCB; K-CAN4 at the iDrive controller and two LIN transceivers at the Driving Experience Control panel.
- CAN data provide vehicle speed, displayed battery state of charge, battery current, distance and other observations. A bounded stop-only diagnostic read is also used for GPS/time; the CAN controller is otherwise configured in listen-only mode.
- The LIN bridge normally forwards the OEM panel traffic. Automatic mode preference is requested through the panel interface; existing feedback, freshness and physical-driver-priority checks remain in the algorithm.
- The original private prototype includes telemetry, local web UI, weather and signed OTA. This review snapshot intentionally disables all Wi-Fi, MQTT, web endpoints, remote commands and OTA; it does not contact the author's server. It retains the source architecture so those facilities can be redesigned for independent installations later.

## Contents

- [Firmware and build requirements](firmware/README.md) – based on 2.9.35, including host regression tests.
- [Hardware design](hardware/README.md) – KiCad 4.2 files and historical BOM reference.
- [Vehicle communication and algorithm](docs/architecture.md).
- [Review and validation status](docs/validation.md).
- [Draft license](LICENSE) – permitted use includes taxi and ride-hailing; commercialization of the module/project is excluded.

## Status and safety

This offline review candidate has been successfully compiled for the ESP32-C6 using the author’s existing custom SDK. A limited linked-ELF IRAM audit also passed its direct-call and static-data checks; it has not been installed or tested on a vehicle. See [linked IRAM review](docs/IRAM-audit.md). It is not a certified automotive product, and is only a development reference. The earlier prototype was developed on a 2019 G30 530e; compatibility with other model years and builds has not been demonstrated. Do not install or activate this review build on a road-going vehicle. A qualified review, bench simulation, verified timing and electrical validation, and controlled testing are required before any road use. Keep the original vehicle controls and a verified means of restoring the factory wiring.

The project is independent and is not affiliated with or endorsed by BMW. BMW names are used only to identify the vehicle and its interface.

Author: **ngorgan**.
