# SmartGardener · Node Firmware (ESP32)

A small indoor greenhouse that takes care of itself. This repository holds the **firmware of the node**: the ESP32 that reads the sensors, sends the data to a server and moves the "arms" (pump, fan and grow lamp) when it receives an order.

> **This is part 1 of a two part project.**
> **Part 1 (this repo):** the hardware and the firmware of the node.
> **Part 2 (coming next):** the server, the AI that makes the decisions and the web app that shows the data and sends orders back to the node.

## Video

Watch the full walkthrough of the build (hardware, circuit and firmware) on YouTube:

[![SmartGardener part 1 on YouTube](https://img.youtube.com/vi/HjnZTu2s9HE/maxresdefault.jpg)](https://youtu.be/HjnZTu2s9HE)

**▶ https://youtu.be/HjnZTu2s9HE**

The node follows one simple rule: **it measures, reports and obeys, but it never decides.** All the intelligence lives on the server.

---

## What it does

* Reads **air temperature and humidity** (DHT11), **soil moisture** (capacitive probe) and **light** (the camera used as a light meter).
* Takes a **photo of the plant** with the OV3660 camera.
* Sends every reading over **WiFi and HTTPS** to the server, where it is stored in a **PostgreSQL** database.
* Listens for orders over **MQTT** and moves its arms:
  * **Pump** (12 V) to water the plants.
  * **Fan** (12 V) to move the air and take out the humidity.
  * **Grow lamp**, controlled by **infrared**: the node learns the buttons of the lamp's remote and repeats them.
* Confirms every order back to the server, so the server knows that **this exact order** was done.

## Hardware

| Part | Role |
|---|---|
| ESP32 classic (ESP32 D0WD V3, 4 MB flash, 4 MB PSRAM) | The brain of the node |
| SunFounder ESP32 expansion board with OV3660 camera | Screw terminals and camera, nothing is soldered to it |
| DHT11 | Air temperature and humidity |
| Capacitive soil moisture probe v1.2 | Soil moisture |
| 12 V fan and 12 V pump | Arms, each one switched by an S8050 transistor |
| IR receiver and IR transmitter modules | Learn and repeat the lamp's remote buttons |
| 12 V 5 A power supply (S 60 12) | Powers the motors |
| LM2596 buck converter, set to 5.05 V | Powers the ESP32 from the 12 V supply |
| Breadboard, 220 Ω and 10 kΩ resistors, jumper wires | Prototype assembly |

## Wiring

![Full breadboard: power, sensors, IR modules, pump, fan and ESP32](docs/breadboard.png)

**Interactive diagram, step by step:** https://gardener.olinix.studio/components/classic/banco.html
(click any wire, screw or hole to see what goes there; that page is in Spanish, the image above is the English version).

With the camera installed, the expansion board has only **six free pins**, and the node uses all of them:

| GPIO | Use | Note |
|---|---|---|
| IO12 | Pump (S8050 base) | Boot pin, held low by a 10 kΩ resistor |
| IO2 | Fan (S8050 base) | Boot pin, held low by a 10 kΩ resistor |
| IO15 | IR receiver | Boot pin, the module keeps it high |
| IO4 | IR transmitter | |
| IO13 | DHT11 data | 10 kΩ pull up to 3.3 V |
| IO14 | Soil probe | On ADC2, see below |

Things learned the hard way:

* **Never power the board from USB and from the 5V screw at the same time.** The expansion board joins them without a diode.
* **The microSD card must stay out**, because its slot pins are the six pins in use.
* **The soil probe lives on IO14 and not IO13.** The board has a pull up on IO13 that hides the weak signal of the probe (it read 4095 with nothing connected).
* **IO14 is on ADC2, which the WiFi radio takes over.** While WiFi is on, the reading is 0. The firmware stops the radio only for the moment it takes the 32 samples, then turns it back on and reconnects.
* **S8050 and S8550 look exactly the same.** With the wrong one, the motor starts on its own. Read the letters first.

## How it works

```
   ┌─────────── NODE (this repo) ───────────┐            ┌────── SERVER (part 2) ──────┐
   │                                         │   HTTPS    │                             │
   │  1. measure + photo  ────────────────────────────────▶  2. save in PostgreSQL     │
   │                                         │  readings  │  3. AI decides              │
   │  5. move the arm  ◀──────────────────────────────────── 4. send an order          │
   │                                         │ MQTT cmd   │                             │
   │  6. confirm  ────────────────────────────────────────▶  7. mark the order as done  │
   │                                         │ MQTT ack   │                             │
   └─────────────────────────────────────────┘            └─────────────────────────────┘
```

**Why two protocols?**

* **Up (node to server): HTTPS.** The node starts the conversation and carries heavy data like the photo.
* **Down (server to node): MQTT.** The node lives behind a home router with no public address. So the node opens the connection to the broker and stays listening.

### Sending data

Every reading carries a **reading_id** (a UUID made by the node). If the WiFi drops and the node tries again, it sends the **same** reading_id, so the server knows it is the same reading and never saves it twice.

Simplified example of a reading:

```json
{
  "reading_id": "6f1c0c8e-2a4b-4f7e-9a51-0d3e8b7c9f12",
  "ts_device": 1764072000,
  "reading": {
    "air_temp": 22.4,
    "air_humidity": 61,
    "soil_moisture": 43
  }
}
```

The server tells the node when to measure next (every 30 minutes by default, up to every 48 hours), aligned to the clock thanks to NTP.

### Receiving orders

The node subscribes to `jardinero/{device_id}/cmd` and answers on `jardinero/{device_id}/ack`:

```json
cmd: { "decision_id": "d-123", "arm": "valve", "action": "on", "value": 10 }
ack: { "decision_id": "d-123", "executed": true, "result": "ok", "duration_ms": 10000 }
```

In the protocol the pump arm is called `valve` (the same name a solenoid valve will use later), and `value` is the run time in seconds. The arms are `valve`, `fan` and `light`.

Before moving anything, the node checks the order against its own limits. Every arm has a **maximum value compiled into the firmware**, so even if the server fails, an absurd order (like watering for an hour) is rejected. The pump and the fan are switched off by a hardware timer, not by the main loop, so a busy loop can never leave the pump running longer than asked.

### Reliability

* **Setup from the phone.** Without saved WiFi credentials, the node opens its own access point and a small setup page, where you choose your network and paste the pairing code.
* **Reconnects by itself** to WiFi and MQTT.
* **Over the air updates** with automatic rollback: if a new version does not start well, the node goes back to the previous one on its own.
* **Self test** at boot, reported to the server.

## Project structure

```
src/
├── main.cpp        # boot, self test and the main cycle
├── config/         # config.h, pin map (pins_classic.h), CA certificates, secrets template
├── sensors/        # DHT11, soil probe and its calibration, light math
├── camera/         # photo and the camera as a light meter
├── arms/           # pump, fan, IR lamp, safety limits and the arm registry
├── net/            # WiFi, setup portal, HTTPS client, MQTT, NTP, OTA, NVS storage
├── protocol/       # the messages exchanged with the server (pure logic, tested)
└── ui/             # status button and LED (not available on this board)
test/               # unit tests that run on the computer, without the board
```

## Build and flash

You need [PlatformIO](https://platformio.org/) (the VS Code extension is the easiest way).

```bash
# compile, flash and open the serial monitor
pio run -e classic-node -t upload -t monitor

# run the unit tests on your computer (no board needed)
pio test -e native
```

### Configuration

This repository contains **no real server address, key or certificate of my own**. To run the node against your own server:

1. Copy the template and fill in your values (server address, MQTT user and password, brand key, and for development your WiFi):

   ```bash
   cp src/config/secrets.example.h src/config/secrets.h
   ```

   `secrets.h` is ignored by git. **Never commit it.**

2. Paste the root CA of your MQTT broker into `src/config/root_ca_mqtt.h`. While it is empty, the TLS connection to the broker fails on purpose.

3. Flash the node. Without saved WiFi credentials it opens its own access point and setup page, where you choose your network and paste the pairing code.

### Calibration

The soil probe was measured on this board: **2485 dry and 615 wet** (32 samples each). These values live in `src/config/config.h`. Every probe is a little different, so measure yours.

## Roadmap

* Custom PCB to replace the breadboard wiring.
* 3D printed cases for the node and the sensors.
* More sensors (soil temperature, nutrients) and more arms.
* **Part 2:** the server, the web app (PWA), the AI that decides and a 3D simulation of the greenhouse with three.js.
