# WS03 placeholders (not in this package, not in the image)

Nothing extracted from a camera is shipped here. These are the pieces a
running WS03 still needs, and this profile does not include them:

| Piece | Why it is missing | What the image does instead |
|---|---|---|
| Sensor module (`sensor_sc4336` / the factory `sensor_sc3b2aq.ko`) | No source in OpenIPC or in the SDK sensor tree. The factory module self-identifies as sc4336, chip id 0xdc42. | `load_anyka` logs "No driver for sensor"; `/usr/share/openipc/anyka-board.sh` loads `/local_only/sensor_sc4336.ko` (project GPL module) or `sensor_sc3b2aq.ko` (local test file) when one is there. |
| ISP tuning (`isp_sc3b2aq_mipi_2lane_av130.conf` or equivalent) | No compliant source. Not copied. | `S95ws03` looks for `/local_only/sensor_isp.conf` and does nothing if it is absent. |
| `ak_saradc.ko` | Not in `anyka-osdrv-ak3918av130`. The in-tree `ak39-saradc` driver does not match `anyka,ak3918av130-sar-adc`. | Not loaded. The reset button (GPIO 70) has no in-tree driver here. |
| `ak_pwm_char.ko` | Not in the package and not in the kernel tree. | Not loaded. pwm3 is enabled in the DTS; there is no character device for it. |
| `ws03-motor`, `ws03-led`, `ws03-buttond`, `ws03-audio` | Sources live outside this package. `S95ws03` starts each only if the binary is present. | Skipped. |

Installed marker: `/usr/share/ws03/PLACEHOLDERS` (same text).
