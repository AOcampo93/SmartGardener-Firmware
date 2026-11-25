// ===========================================================================
// pins_classic.h — Pinout of the node with the CLASSIC ESP32
//
// Board: ESP32-D0WD-V3 (rev 3.1), 4 MB of flash and 4 MB of PSRAM, plugged
//        into the SunFounder expansion board with camera, microSD slot and two
//        14-screw terminal strips. Camera: OV3660.
//
// Used by [env:classic-node] (BOARD_CLASSIC); pins_prod.h includes this file.
//
// Sources:
//   - Chip and flash: esptool flash_id.
//   - Camera, microSD and PSRAM: a pin audit of the board. SunFounder's camera
//     mapping is the AI-Thinker one, with RESET on 33.
//   - With the camera fitted, this board has only six free GPIOs left, those
//     of the microSD slot (2, 4, 12, 13, 14 and 15). The node uses all six, so
//     the microSD card has to be REMOVED.
// ===========================================================================
#pragma once

// ---------------------------------------------------------------------------
// OV3660 CAMERA (16 pins: all the grey screws of the terminal strips)
// ---------------------------------------------------------------------------
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  33
#define XCLK_GPIO_NUM    0      // also the BOOT button: see PIN_BUTTON
#define SIOD_GPIO_NUM   26      // SCCB SDA
#define SIOC_GPIO_NUM   27      // SCCB SCL
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

// ---------------------------------------------------------------------------
// THE SIX PINS OF THE BUILD (those of the microSD slot, with no card)
// ---------------------------------------------------------------------------
// Sensors
#define PIN_SOIL_MOISTURE  14   // Capacitive probe (AOUT). It goes on 14 because that
                                // is the microSD CLOCK line and the expansion board
                                // puts no pull-up on it. Measured: 2, 4 and 13 carry
                                // a pull-up of tens of kΩ to 3.3 V (the microSD data
                                // lines) that overpowers the probe's weak output
                                // (13 read 4095 with the screw terminal empty). 14 is
                                // not a boot pin. IT IS ADC2: on the classic ESP32
                                // WiFi hogs ADC2, so sensors/soil_moisture.cpp stops
                                // the radio for a few milliseconds on every reading
                                // and reconnects it afterwards. There is no free ADC1
                                // pin: all six (32-39) belong to the camera.
#define PIN_DHT11          13   // DHT11 data, with a 10 kΩ pull-up to 3.3 V on the
                                // breadboard (the board's own pull-up does no harm:
                                // the data line needs to idle high). No boot
                                // function.
// Light (grow lamp driven through its infrared remote protocol)
#define PIN_IR_TX           4   // 38 kHz emitter (DAT). If the board had a flash
                                // LED on 4, it would blink while emitting.
#define PIN_IR_RX          15   // Receiver (DAT). A boot pin (MTDO) that must be
                                // high at power-up: the receiver idles high.
// 12 V motors, each switched by a low-side S8050 transistor with 220 Ω on the
// base and 10 kΩ from the base to ground.
#define PIN_PUMP          12   // Boot pin (MTDI): if HIGH at power-up the chip
                                // sets the flash to 1.8 V and will not boot. The
                                // transistor and its 10 kΩ keep it low.
#define PIN_FAN            2   // Boot pin: it has to be low for flashing, and
                                // the transistor keeps it low.

// ---------------------------------------------------------------------------
// Features this board does not have
// ---------------------------------------------------------------------------
#define PIN_WS2812_STRIP    -1   // no LED strip on this board; the macros stay
#define NUM_LEDS_STRIP       8   // defined in case some code still names them
#define PIN_LED_RGB        -1   // no RGB status LED: there is no free pin left
#define PIN_BUTTON          -1   // this board's BOOT button is on GPIO 0, which is
                                // the camera clock (XCLK): reading it as a button
                                // would leave the camera without a clock. No
                                // button reset.

// ---------------------------------------------------------------------------
// Board data, for the self-test and the capabilities report
// ---------------------------------------------------------------------------
#define BOARD_NAME          "ESP32 classic + SunFounder CAM (PSRAM 4 MB)"
#define CAMERA_MODEL        "OV3660"
#define EXPANDER_MODEL      "none"
