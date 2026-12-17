# project_kavka – Direct Remote ID receiver for ESP32-S3

A portable receiver for **Direct Remote ID** of drones (unmanned aircraft).
It listens to Remote ID messages sent by drones over Wi-Fi and Bluetooth,
checks and decodes them, and keeps a table of drones nearby.

The project is part of my bachelor thesis at the University of Ostrava
(Applied Informatics): *Implementation of a Portable Receiver for Direct
Remote Identification of Unmanned Aircraft*.

Message format: **EN 4709-002** (ASTM F3411). Decoding uses the
[opendroneid-core-c](https://github.com/opendroneid/opendroneid-core-c) library.

## Features

- Receives all four broadcast methods of EN 4709-002:
  - Wi-Fi Beacon (all channels 1–13, channel hopping)
  - Wi-Fi NAN
  - Bluetooth 4 (legacy advertising)
  - Bluetooth 5 Long Range (extended advertising, Coded PHY)
- Wi-Fi and Bluetooth work at the same time (RF coexistence)
- Duplicate frames are found by MAC address and message counter and are not decoded again
- Frames are checked (length and structure) before decoding
- Drone table for up to 32 drones; records of one drone seen over
  Wi-Fi and Bluetooth are merged by UAS ID; old drones expire after 60 s
- Unit tests in Unity (ESP-IDF test framework)

**Planned:** display, buttons, GPS (distance and direction to the drone),
logging to an SD card, service mode.

## How it works

```
wifi_rx ─┐
         ├─► queue ─► rid_task:  drone_tracker_update ─► rid_parser ─► drone_tracker_merge_data
ble_rx ──┘                       (new or duplicate?)     (check +       (store in drone table)
                                                          decode)
```

| Component | Role |
|---|---|
| `wifi_rx` | Wi-Fi sniffer, finds Remote ID in Beacon and NAN frames |
| `ble_rx` | Bluetooth scanner (NimBLE), finds Remote ID in BLE 4 and BLE 5 advertising |
| `rid_parser` | checks a frame and decodes it with the opendroneid library |
| `drone_tracker` | drone table: duplicates, merging, expiry |
| `opendroneid` | wrapper component for the opendroneid-core-c library (git submodule) |
| `main` | `rid_task` takes frames from the queue and calls the modules |

## Requirements

- ESP32-S3 board (tested with 16 MB flash)
- [ESP-IDF v6.1.1](https://docs.espressif.com/projects/esp-idf/en/v6.1.1/esp32s3/)

## Build and flash

The library is a git submodule, so clone with `--recursive`:

```
git clone --recursive https://github.com/Surkov58/project_kavka.git
cd project_kavka
idf.py set-target esp32s3
idf.py build
idf.py -p COM5 flash monitor
```

Replace `COM5` with your serial port.

## Unit tests

The tests are in the `test` folder of each component. The test app is in `test/`:

```
idf.py -C test set-target esp32s3
idf.py -C test -p COM5 flash monitor
```

The board prints `PASS` or `FAIL` for each test and a summary at the end.

## Test transmitters

- `tools/rid_ble5_tx/` – Arduino sketch, sends Remote ID over Bluetooth 5 Long Range
- Wi-Fi and Bluetooth 4 tests use `id_open` from
  [uav_electronic_ids](https://github.com/sxjack/uav_electronic_ids) by Steve Jack

## License

Copyright 2026 Martin Hájek

Licensed under the Apache License 2.0 – see [LICENSE](LICENSE).
The opendroneid-core-c library is also under Apache 2.0.

## Author

Martin Hájek, University of Ostrava, 2026