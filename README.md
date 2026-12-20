# fupdateota

Firmware update (OTA) helper for ESP-IDF (ESP32 chips) and ESP8266_RTOS_SDK.

## Configuration (menuconfig → Firmware update)

| Option | Default | Description |
|---|---|---|
| `CONFIG_FIRMWARE_UPGRADE_URL` | — | the firmware image (https) |
| `CONFIG_SKIP_COMMON_NAME_CHECK` | y | skip the CN check of the server certificate |
| `CONFIG_USE_CERT_BUNDLE` | y | the ESP-IDF certificate bundle instead of `server_certs/ca_cert.pem` |
| `CONFIG_SKIP_VERSION_CHECK` | n | install also a version that is not newer |
| HomeKit guard (choice) | not during pairing | see below; without HomeKit in the project there is nothing to guard |
| `CONFIG_OTA_RECV_TIMEOUT` | 5000 | receive timeout, ms |

## HomeKit guard (menuconfig → Firmware update → HomeKit guard)

| Choice | Behaviour |
|---|---|
| `CONFIG_FUPDATEOTA_HAP_NOT_DURING_PAIRING` (default; ESP32) | `otaUpdate()` does not start while a HomeKit pairing runs or within 60 s after a new pairing (the Home app still sets the accessory up). A pairing that starts during the download holds `FW_UPG_STATUS_SUCCESS` — the application restarts on it — until it is over. The device updates whether it is paired or not. |
| `CONFIG_FUPDATEOTA_HAP_PAIRED_ONLY` (the only one on the ESP8266) | `otaUpdate()` does nothing while the accessory is not paired (esp-homekit-sdk) — the behaviour until 2026-12. An accessory used without the Home app is never updated. |
| `CONFIG_FUPDATEOTA_HAP_NONE` | no guard |

How the pairing is seen — no HomeKit requirement, both through weak references:

- **esp-homekit-sdk:** its events `HAP_EVENT_PAIRING_STARTED`, `HAP_EVENT_PAIRING_ABORTED` and
  `HAP_EVENT_CTRL_PAIRED`. Call `otaInit()` once early (after the default event loop exists, before
  HomeKit starts); otherwise they are followed from the first `otaUpdate()`. A pairing without an end
  counts as over after 5 min.
- **Apple HomeKit ADK:** the application provides `bool ADKIsPairingInProgress(void)` — true while a
  pairing runs (the accessory server's pair setup) and for 60 s after a new pairing. It is called
  from `otaUpdate()` and from the OTA task.

An existing `sdkconfig` with `CONFIG_FUPDATEOTA_HAP_PAIRED_ONLY=y` keeps that choice; a new one gets
the default.

## Status

- After `otaUpdate()` returns `true` (ESP32): `FW_UPG_STATUS_UPGRADING` at once, so any other status
  read later means the check / the download is over (until 2026-12 it was set only when the task
  ran, and a quick check could end before a caller ever saw it).
- No newer firmware on the server: an information line (`No newer firmware: running …, on the
  server …`), the status goes back to `FW_UPG_STATUS_IDLE` (until 2026-12: an error and
  `FW_UPG_STATUS_FAIL` for 5 s).
- A failed download: `FW_UPG_STATUS_FAIL` for 5 s, then `FW_UPG_STATUS_IDLE`; the running firmware
  stays.
- Success: `FW_UPG_STATUS_SUCCESS`; the application restarts (ESP32).
