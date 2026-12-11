# Servo Hardware: CubeMars AK80-64 — Version Confirmed

**Confirmed hardware version: V2 (silkscreen on driver board reads "v2.1")**

Checked by removing the motor's rear cover and reading the version silkscreened on the driver PCB — this is the authoritative way to tell V2 vs V3 CubeMars AK-series actuators, since the AK80-64 isn't sold as a separately labeled V2/V3 SKU and both generations use the same outward model name.

## Implications for Felix's code / wiring

- **Config/tuning software**: use the V1.x "Upper Computer" tool built for AK 2.0 motors (not the V3.23 tool, which targets AK 3.0 hardware and may not identify/communicate correctly with these units).
- **CAN bus electrical**: V2 driver boards use a non-isolated CAN transceiver. CubeMars advises against mixing V2 and V3 actuators on the same physical CAN bus segment (isolated vs non-isolated CAN). If V3 actuators are ever added to the walker, put them on a separate CAN segment/bus.
- **CAN control protocol**: the motor-control frame format (duty cycle, current, speed, position modes) is shared across V2/V3, so existing CAN control code shouldn't need changes for this. No documented CAN command exists to query firmware/hardware version in-band — the `COMM_FW_VERSION` command in the AK manual is serial (UART) only, and undocumented in terms of response format. Physical inspection is the reliable check.

## Reference

- CubeMars FAQ: https://www.cubemars.com/faq (silkscreen version check; isolated vs non-isolated CAN warning)
- CubeMars software downloads: https://www.cubemars.com/technical-support-and-software-download.html (separate Upper Computer builds per generation)
- AK Series Module Driver User Manual: https://www.cubemars.com/images/file/20240611/1718085712815162.pdf
