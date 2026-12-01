# `ha_wifi_fw_keepalive`: stay connected to Home Assistant in standby

Home Assistant sends a ping on the API connection when it has heard nothing from a device for 20 seconds. On an
XR806 in standby every such ping wakes the CPU, so a battery device that stays connected would wake three times a
minute.

With this option the WLAN core of the XR806 answers for the CPU. Before standby the CPU encrypts a list of
`PingResponse` messages and hands them to the WLAN firmware, which sends one every `ping_interval`. Home Assistant
keeps hearing from the device and does not ping. When the list ends, Home Assistant's next ping wakes the CPU, which
takes the connection back and prepares the next list.

The entities stay available in Home Assistant the whole time. A command from Home Assistant, a browser opening the
web server and an OTA upload each wake the device at once.

## Configuration

```yaml
xr806:
  board: wxu
  wlan:
    stay_connected: true
  standby:
    enabled: true
    wake_after: 270s
  ha_wifi_fw_keepalive:
    enabled: true
    ping_interval: 10s

api:
  encryption:
    key: !secret api_key
```

| Option | Default | Meaning |
|---|---|---|
| `enabled` | `false` | Switches the feature on. A block with `enabled: false` behaves as if it were not there. |
| `ping_interval` | `10s` | Time between two frames from the WLAN firmware, 1 to 12 seconds. |
| `load_at_boot` | `false` | When the changed WLAN firmware is loaded; see "Safety net" below. |
| `host_sleep` | `true` | Lets the WLAN firmware drop packets that do not need the CPU. Leave it on. |

Requirements, checked when the configuration is validated:

- `xr806.wlan.stay_connected: true`, so the WLAN stays associated in standby.
- `api:` with an encryption key.

## How long the device sleeps

The WLAN firmware sends frames until 40 seconds before `wake_after`. Home Assistant then pings on its 20-second
grid, and that ping wakes the CPU. With `ping_interval: 10s` and `wake_after: 270s` the firmware sends 23 frames
and the device sleeps about 258 seconds at a time. On a TRV16 it is then awake for about 1.2 seconds per cycle,
0.5 % of the time, with the settings below.

A wake by Home Assistant, a browser or OTA does not move the planned wake: the next frame list only covers the
time left until it, so the MCU is still read about every `wake_after`.

The frame list holds 29 frames. The longest sleep is therefore 40 seconds plus 29 times `ping_interval`: 330
seconds at 10 seconds, 388 seconds at 12 seconds. A longer `wake_after` is accepted with a warning, and the device
wakes when the list ends.

A `ping_interval` of 10 seconds is the recommended value. With 12 seconds the CPU usually has to send one more
`PingResponse` and wait two seconds before every standby, which costs more than the two frames it saves.

## Shorter time awake

Most of the time awake is spent waiting, not working: after a planned wake the device has read the WLAN firmware,
sent the spare frame, read the MCU and quieted its services in about 0.6 seconds. Two settings outside this option
help:

```yaml
wifi:
  post_connect_roaming: false  # one access point: no scan for a better one after connecting
xr806:
  standby:
    min_awake_time: 1s         # the shortest time awake after a wake; the default is 5s
```

- With `post_connect_roaming` left on, ESPHome scans up to three times after each connection. The WLAN driver
  stays awake for a while after a scan, so the next one or two standby attempts are refused, and each refusal costs
  about a second.
- `min_awake_time` is the lower limit of every cycle; 1 second is the smallest value accepted. It doubles for
  every unexpected wake in a row, so a short value does not let the device fall asleep during a burst of traffic.

## Measuring where the time goes

`diagnose_wlan_sleep: true` under `xr806:` logs the state of the WLAN core around every standby and, from the
second standby on, where the time awake went:

```
[I][xr806.standby]: Awake 1176 ms before this standby: resumed 112, MCU synced 271, sleep requested 342,
                    services idle 563, first attempt 1073 (1 attempts), last commit 1073
```

The numbers are milliseconds after the wake: until the WLAN firmware was read and the held frames were sent
(`resumed`), until the MCU was read (`MCU synced`), until the MCU asked to sleep, until all services were idle,
until the first and the last standby attempt. More than one attempt means an attempt was postponed. The diagnostic
lines themselves cost about 100 ms per cycle; turn the option off for battery measurements.

## Safety net

The option changes the firmware of the WLAN core. The build takes the stock `wlan_fw.bin` of the SDK, adds the
keepalive and writes the result to the build directory. Only the known stock file (version 02.132) is accepted.

- **Default (`load_at_boot: false`):** the device boots with the stock WLAN firmware and loads the changed one 60
  seconds after the WLAN connected. If the WLAN does not connect again within two minutes, the stock firmware is
  loaded back and used until the next boot. Every boot therefore leaves at least a minute for an OTA update.
- **`load_at_boot: true`:** the changed firmware is loaded at boot, which avoids the short WLAN restart a minute
  after every boot. After three starts in a row without a confirmed connection the stock firmware is used until the
  next firmware update.

If something unexpected happens to the API connection during standby (Home Assistant restarts, a frame is not
acknowledged), the WLAN firmware wakes the CPU, the device closes the connection, and Home Assistant connects again
by itself.

## What the log shows

A normal cycle:

```
[I][xr806.api_offload]: Armed: 24 frames of 23 bytes every 10 s, ...
[I][xr806.api_offload]: Woke after 253886 ms (wlan=1 timer=1 gpio=0): firmware sent 23 of 24 frames, ...
[D][xr806.standby]: Planned wake by the peer's ping
```

- `Standby waited N ms for the WLAN driver's stay-awake timer` and `The suspend waited N ms ...` are normal: the
  WLAN driver refuses standby for a short time after some beacons, and the device waits for it.
- `Standby waits: ... sending a ping response first` is normal when the device was awake for longer.
- `firmware sent 3 of 24 frames, one still unacknowledged` followed by `Closing the API connection` means Home
  Assistant did not answer, for example because it restarted.

## Limits

- Tested on one device type (Tuya WXU module in a TRV16 thermostat) with one access point and a DTIM period of 3.
- Only the API connection to Home Assistant is kept alive, and only one connection. MQTT is not.
- The technical background is in `docs/WLAN_FIRMWARE_NOTES.md` of the xr806-sdk repository.
