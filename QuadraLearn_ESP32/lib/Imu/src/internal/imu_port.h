/* Private hardware boundary; desktop tests replace these functions with a fake UART. */
#ifndef QUADRALEARN_IMU_PORT_H
#define QUADRALEARN_IMU_PORT_H
#include "imu.h"
int imu_port_initialize(const ImuSettings *settings);
int imu_port_read_byte(void);       //Available byte, or -1; never wait.
int imu_port_write_byte(uint8_t value); //1 sent, 0 busy; never wait for TX space.
unsigned int imu_port_rx_pending(void);
unsigned int imu_port_take_errors(void); //Inspect a bounded number of driver events.
uint64_t imu_port_clock_us(void);
#endif
