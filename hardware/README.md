# Hardware revision 4.2

The editable KiCad board, schematic and project-specific footprints are preserved from the author's original archive, without private Git history, local IDE state, or historical backups. The actual board design and source code use an **MCP2562FD CAN transceiver**, dual TLIN1029A LIN transceivers, and ESP32-C6-WROOM-1-N8. The 12 V feed is from the LIN panel harness power and ground—not the data conductor. Connector labels and nets must be verified against a specific car's wiring diagrams and actual harness before use.

The original Mouser CSV has a v3.7 filename and is provided as a historical BOM reference, not a verified revision 4.2 purchase list. The board and schematic must take precedence pending component-by-component reconciliation.

Two-layer PCB; see the attached KiCad project. The design has not been changed to suppress any warnings. A new review using KiCad 10 found no PCB DRC errors and no unconnected items, but found library footprint warnings and schematic ERC errors. No fabrication Gerber pack is included pending review; do not treat these sources as production-ready. See [validation](../docs/validation.md).
