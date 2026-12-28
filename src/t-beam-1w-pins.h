#pragma once

#define Button_Pin      0  // BOOT button

// GPS (L76K)
#define GPS_UART UART_NUM_1
#define GPS_PinTx       6
#define GPS_PinRx       5
#define GPS_PinPPS      7
#define GPS_PinEna     16

// SX1262 and its 1 W PA. LoRa shares the SPI bus with the TF card.
#define Radio_PinRST    3
#define Radio_PinSCK   13
#define Radio_PinMOSI  11
#define Radio_PinMISO  12
#define Radio_PinCS    15
#define Radio_PinIRQ1   1
#define Radio_PinBusy  38
#define Radio_PinRXEN  21 // LNA control: high while receiving
#define Radio_PinLDOEN 40 // radio and PA power enable
#define Radio_DIO2_RF_SWITCH // SX1262 DIO2 controls the PA RF switch
#define Radio_TCXO_Voltage 1.8

// OLED and AXP2101 share the I2C bus.
#define I2C_PinSCL      9
#define I2C_PinSDA      8
#define OLED_PinRST    -1

// Battery and onboard status LED.
#define Battery_Pin     4
#define Flasher_Pin    18
