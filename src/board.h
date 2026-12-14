#ifndef BOARD_H
#define BOARD_H

// --- FlexRay transceivers (NXP TJA1082) ---
#define TXD_FR_1_PIN   28
#define TXEN_FR_1_PIN  27
#define RXD_FR_1_PIN   26
#define ERRN_FR_1_PIN  17

#define TXD_FR_2_PIN   4
#define TXEN_FR_2_PIN  5
#define RXD_FR_2_PIN   6
#define ERRN_FR_2_PIN  16

// Shared between both transceivers.
#define BGE_PIN        2    // bus guardian enable: low = transmitter disabled
#define STBN_PIN       3    // standby, active low: high = normal mode

// --- Bypass relays ---
// Low (and during reset / unpowered) = de-energized = NC contacts bridge the two bus
// halves: the car behaves as if the box weren't there. High = split the bus (MITM)
#define RELAY_GATE_PIN 7

// --- TI TCAN4550 CAN-FD controller + transceiver, to the comma (panda bus 1) ---
#define TCAN_SPI       spi1
#define TCAN_SCK_PIN   10
#define TCAN_MOSI_PIN  11
#define TCAN_MISO_PIN  12
#define TCAN_CS_PIN    9
#define TCAN_RST_PIN   20   // active high, no external pull: drive low ASAP at boot
#define TCAN_NINT_PIN  21   // active low, 10k external pull-up
#define TCAN_CLOCK_HZ  40000000u

// --- Misc ---
#define STATUS_LED_PIN PICO_DEFAULT_LED_PIN
#define BOARD_HW_ID    0x01 // hw version reported in the heartbeat

#endif // BOARD_H
