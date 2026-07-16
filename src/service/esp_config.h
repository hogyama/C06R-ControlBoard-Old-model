#pragma once
// UART 
#define RASP_UART_NUM UART_NUM_0
#define TWE_UART_NUM UART_NUM_1
#define GPS_UART_NUM UART_NUM_2
#define RASP_UART_BAUD 1200
#define TWE_UART_BAUD 115200
#define GPS_UART_BAUD 9600

// GPIO pin definitions
#define SEQUENCE 1

#define RASP_EN 2
//#define RASP_SCLK 38
//#define RASP_CS 39
#define RASP_UART_TX 41 // Raspberry Pi TX -> ESP32 RX input
//#define RASP_MISO 40 
#define RASP_SHUTDOWN_REQ 6
#define RASP_SHUTDOWN_ACK 7

#define CAN_TX 4
#define CAN_RX 9

#define TWE_EN 5
#define TWE_TX 17
#define TWE_RX 18

#define FLASH_CS 10
#define FLASH_MOSI 11
#define FLASH_MISO 13
#define FLASH_SCLK 12

//#define FLASH_ERASE 8
#define DEBUG_START 8

#define LED_MAP 47
#define LED_STATE 48

#define GPS_EN 21
#define GPS_TX 16
#define GPS_RX 15







