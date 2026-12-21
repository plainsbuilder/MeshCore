# Wio Tracker L1 1W variant for MeshCore

Board files for the Seeed Wio Tracker L1 Pro 1W, taken unchanged from
[meshcore-dev/MeshCore](https://github.com/meshcore-dev/MeshCore) `dev`. They include the 1W radio power
control fix and SX1262 drive cap from PR #4108 and its follow-up TX diagnostics change.

## Use

Copy `variants/wio-tracker-l1-1w` over the same folder in a MeshCore tree, then build:

```bash
pio run -e WioTrackerL1-1W_companion_radio_ble
```

Built and flashed against IoTThinks/MeshCore `PowerSaving-v19` (commit `aed28b9`). Radio transmit and
receive power saving have not been tested together on air.
