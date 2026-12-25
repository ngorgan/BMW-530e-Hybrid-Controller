BMW530e Controller KiCad v4.2

Based on v4.1 + DRC report created 2026-10-05 21:45:15.

v4.1 DRC:
- 3 DRC violations
- 0 unconnected pads
- all 3 violations were caused by the explicit U5 GND escape:
  * GND via too close/shorting CAN_TX on B.Cu
  * GND F.Cu segment crossing +12V_PROT
  * U5 pad 2 starved thermal (only one spoke)

v4.2 fixes:
1. Removed the explicit U5 GND segment from pad 2 to via (81.3,30.6).
2. Removed that GND via entirely.
3. U5 pad 2 is now set to SOLID connection to the F.Cu GND zone
   (zone_connect 3). This is cleaner than forcing a local via through the
   very crowded buck area and removes the thermal-spoke problem.
4. Moved the "BBI" silkscreen text exactly 2.0 mm to the left:
   X=101.0 -> X=99.0 mm.
5. No component positions, signal routing, power routing, or board outline
   were otherwise changed.

Open in KiCad -> press B (Fill All Zones) -> run DRC.
