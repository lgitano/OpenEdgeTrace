# OpenEdgeTrace Host Bridges (Mach3 / Mach4 / UCCNC)

Windows CNC controllers without an open network jogging API communicate with OpenEdgeTrace over a lightweight local UDP socket (`127.0.0.1:5055`).

## Protocol Specification
- **Incoming (from OpenEdgeTrace -> Host):**
  - `{"cmd":"ping"}` — Request current XY work coordinates.
  - `{"cmd":"jog","vx":1.500,"vy":-0.250}` — Continuous Cartesian velocity in `mm/s`.
  - `{"cmd":"stop"}` — Immediate axis deceleration stop.
  - `{"cmd":"raw","line":"$H"}` — Optional raw command (e.g., homing).
- **Outgoing (from Host -> OpenEdgeTrace):**
  - `{"x":12.3450,"y":67.8900,"state":"Ready"}`

## Included Examples
- **`mach4_bridge.lua`**: Drop into your Mach4 screen script and call `OpenEdgeTrace_Poll()` from the PLC loop.
- **`uccnc_bridge.cs`**: Reference C# UDP listener using `AS3jog` and `GetXpos()` / `GetYpos()`.
- **Mach3**: Can be connected via a small Python/C# COM bridge (`Mach4.Document` / `GetOEMDRO(800)` & `DoOEMButton`) listening on UDP port `5055`.
