#pragma once

#include <errno.h>     // to look at return codes
#include "bmi2.h"      // from Bosch driver (given to us)
#include "bmi270.h"    // from Bosch driver (given to us)
#include <time.h>


// defines 
#define AXI_IIC_BASE 0x800e0000     // physical memory address of the AXI IIC controller on the Kria's programmable logic
#define MAP_SIZE     0x10000        // size of memory to map ~64KB

#define REG_SOFTR    0x40           // offset from the base address to the AXI IIC soft reset register
#define REG_CR       0x100          // offset to the control register (writing 1 enables the AXI IIC controller)
#define REG_SR       0x104          // offset to the status register
#define REG_TX_FIFO  0x108          // offset to the transmit FIFO (write I2C transactions here)
#define REG_RX_FIFO  0x10C          // offset to the receive FIFO (can read incoming data from here)

extern volatile uint32_t *iic_base; // pointer to the mmap'd AXI IIC base address

// context struct that holds hardware-specific info for the IMU
typedef struct {
    uint8_t port;      // can get rid of probably (used for the ESP)
    uint8_t addr;      // 7-bit I2C address (0x68)
} bmi270_i2c_ctx_t;

int8_t bmi270_kria_init(bmi270_i2c_ctx_t *ctx, struct bmi2_dev *dev);   // Initialize device + enable accel+gyro + set configs
int8_t bmi270_kria_read_ag(struct bmi2_dev *dev, struct bmi2_sens_axes_data *acc, struct bmi2_sens_axes_data *gyr); // Read accel+gyro

void bmi270_read_reg(uint8_t reg, uint8_t addr, uint8_t *data, uint32_t data_len);          // low level MMIO read function (Sends a write-then-read I2C transaction through the AXI IIC registers)
void bmi270_write_reg(uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t data_len);   // low level MMIO write function (Sends a write I2C transaction with the register address)
void bmi270_delay_us(uint32_t period, void* intf_ptr);      // delay function
void axi_iic_init(void);    // declaration for the one-time AXI IIC controller initialization ()
// int8_t bmi2_i2c_write(uint8_t reg_addr, const uint8_t *data, uint32_t len, void *intf_ptr);
// int8_t bmi2_i2c_read(uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr);
