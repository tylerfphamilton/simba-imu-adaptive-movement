// #include <pthread.h>
// #include <unistd.h>

#include "bmi270_port.h"

// globals for this file
volatile uint32_t *iic_base;                // actual definition of the global pointer to the mmap'd AXI IIC base address
extern const uint8_t bmi270_config_file[];  //  forward declaration (telling the compiler that this array exists somewhere)

// takes a register offset and value and writes it to the AXI IIC controller
// steps byte by byte to the correct register, then casts to volatile uint32_t* to do a 32-bit write as required by the AXI bus.
void iic_write(uint32_t offset, uint32_t val) {
    *((volatile uint32_t*)((uint8_t*)iic_base + offset)) = val;
}

// same as iic_write but it returns the 32-bit register value instead of writing.
uint32_t iic_read(uint32_t offset) {
    return *((volatile uint32_t*)((uint8_t*)iic_base + offset));
}

// delay function
void bmi270_delay_us(uint32_t period, void *intf_ptr){
    (void)intf_ptr;
    struct timespec ts = {0, period * 1000};
    nanosleep(&ts, NULL);
}

/*
  axi_iic_init()
  - resets and enables the AXI IIC controller once at startup before any I2C transactions begin
  - must be called before any bmi270_read_reg() or bmi270_write_reg() calls — controller is in
    an undefined state after power-on and requires a soft reset before it can drive the I2C bus
  - the AXI IIC controller is mapped via /dev/mem to iic_base at AXI_IIC_BASE address in the PL fabric
  - RPi header pins 3 (SDA) and 5 (SCL) route through the PL fabric to the BMI270 breakout board
  - note: the Linux xiic-i2c driver is bypassed entirely — it held SCL low after failed I2C scans
          making the bus unusable, so direct MMIO register access is used instead
*/
void axi_iic_init(void) {
    iic_write(REG_SOFTR, 0xA);      // reset the AXI IIC controller
    bmi270_delay_us(50000, NULL);
    iic_write(REG_CR, 0x1);         // writes 1 to enable the control register
    bmi270_delay_us(10000, NULL);
}

/*
  bmi270_read_reg():
  - performs an I2C read transaction to read data_len bytes from a BMI270 register over the AXI IIC controller
  - implements the standard I2C register read sequence:
     1. START condition + device address + write bit — tells the bus which device and that we are writing the register pointer
     2. register address byte — points the BMI270 to the register we want to read from
     3. repeated START + device address + read bit — switches the bus direction to read without releasing the bus
     4. STOP + byte count — tells the AXI IIC controller how many bytes to clock in before generating a STOP
     5. read loop — polls RX FIFO status bit and reads each byte as it arrives
  - 0x100 prefix in TX FIFO write sets the START bit in the AXI IIC TX FIFO entry format
  - 0x200 prefix sets the STOP bit — the AXI IIC controller generates the STOP condition after the final byte
  - addr is shifted left by 1 because I2C addresses are 7 bits — the LSB is the read/write direction bit
  - 0xFF mask on RX FIFO read discards the upper status bits — only the lower 8 bits contain the data byte
  - timeout in the read loop prevents infinite blocking if the BMI270 does not respond
*/
void bmi270_read_reg(uint8_t reg, uint8_t addr, uint8_t *data, uint32_t data_len) {
    
    // START + address + write
    iic_write(REG_TX_FIFO, 0x100 | (addr << 1));    
    bmi270_delay_us(100, NULL);
    
    // Register address
    iic_write(REG_TX_FIFO, reg);
    bmi270_delay_us(100, NULL);
    
    // Repeated START + address + read
    iic_write(REG_TX_FIFO, 0x100 | (addr << 1) | 1);
    bmi270_delay_us(100, NULL);
    
    // STOP + read data_len bytes
    iic_write(REG_TX_FIFO, 0x200 | data_len);
    bmi270_delay_us(100, NULL);

    // loop through and write data to data array
    for (uint32_t i = 0; i < data_len; i++){
        uint32_t timeout = 1000;
        while ((iic_read(REG_SR) & 0x40) && timeout--);
        data[i] = iic_read(REG_RX_FIFO) & 0xFF;     // mask with 0xFF because you only want to write the byte to the index (it is a uint8_t)
    }
}

/*
  bmi270_write_reg():
  - performs an I2C write transaction to write data_len bytes to a BMI270 register over the AXI IIC controller
  - implements the standard I2C register write sequence:
     1. START condition + device address + write bit — selects the BMI270 and signals a write
     2. register address byte — points the BMI270 to the register to write to
     3. data bytes — sent one at a time, last byte gets the STOP bit set to terminate the transaction
  - 0x100 prefix sets START bit, 0x200 prefix sets STOP bit in the AXI IIC TX FIFO entry format
  - the STOP bit must only be set on the last byte — setting it early terminates the transaction prematurely
    longer delay after the final byte (500us vs 100us) gives the BMI270 time to process the write
    before the next transaction begins — important during config file upload which writes 8192 bytes
*/
void bmi270_write_reg(uint8_t addr, uint8_t reg,const uint8_t* data, uint32_t data_len) {
    
    // START + address + write
    iic_write(REG_TX_FIFO, 0x100 | (addr << 1));
    bmi270_delay_us(100, NULL);

    // Register address
    iic_write(REG_TX_FIFO, reg);
    bmi270_delay_us(100, NULL);

    // loop through and send data
    for (uint32_t i = 0; i < data_len; i++){
        if ((data_len - 1) == i){
            
            // STOP
            iic_write(REG_TX_FIFO, 0x200 | data[i]);
            bmi270_delay_us(500, NULL);
        }
        else{

            // not the last, write data
            iic_write(REG_TX_FIFO, data[i]);
            bmi270_delay_us(100, NULL);
        }
    }
}

/* 
  bmi2_i2c_read():
  - callback function registered with the Bosch BMI270 driver as the I2C read interface
    the Bosch driver calls this internally whenever it needs to read registers from the BMI270
    bridges the Bosch driver API to the custom AXI IIC register-level implementation in bmi270_port.c
  - intf_ptr is cast to bmi270_i2c_ctx_t to extract the device address configured at init time
  - always returns BMI2_OK (0) (error handling is done at the register read level in bmi270_read_reg())
  - note: direct /dev/mem register access is used instead of the Linux xiic-i2c driver
          the Linux driver held SCL low after failed scans making it unreliable for bring-up
*/
int8_t bmi2_i2c_read(uint8_t reg_addr, uint8_t *data, uint32_t len, void *intf_ptr){

    bmi270_i2c_ctx_t *ctx = (bmi270_i2c_ctx_t*)intf_ptr;
    uint8_t dev_addr = ctx->addr;
    bmi270_read_reg(reg_addr, dev_addr, data, len);
    return 0;   // BMI2_OK
}

/*
  bmi2_i2c_write():
  - callback function registered with the Bosch BMI270 driver as the I2C write interface
  - the Bosch driver calls this internally whenever it needs to write configuration or commands to the BMI270
    bridges the Bosch driver API to the custom AXI IIC register-level implementation in bmi270_port.c
  - intf_ptr is cast to bmi270_i2c_ctx_t to extract the device address configured at init time
  - always returns BMI2_OK (0) — error handling is done at the register write level in bmi270_write_reg()
  - note: same /dev/mem direct access rationale as bmi2_i2c_read() above
*/
int8_t bmi2_i2c_write(uint8_t reg_addr, const uint8_t *data, uint32_t len, void *intf_ptr){

    bmi270_i2c_ctx_t *ctx = (bmi270_i2c_ctx_t*)intf_ptr;
    uint8_t dev_addr = ctx->addr;
    bmi270_write_reg(dev_addr, reg_addr, data, len);
    return 0;   // BMI2_OK
}

/*
  bmi270_kria_init():
  - initializes the BMI270 IMU for use on the Kria KR260 via the AXI IIC soft IP
  - performs four steps in order:
     1. hooks the Bosch driver interface — registers the I2C read/write callbacks, delay function,
        and config file pointer so the Bosch driver knows how to communicate with the hardware
     2. runs the Bosch bmi270_init() — uploads the 8192 byte config file to the BMI270 internal memory
        and verifies the chip ID — this must complete before any sensor data can be read
     3. enables accelerometer and gyroscope — both sensors are off by default after power-on
     4. configures ODR, range, and bandwidth for both sensors:
          accelerometer: 100Hz ODR, ±4g range, OSR2 bandwidth filter
          gyroscope:     100Hz ODR, ±2000 dps range, OSR2 bandwidth filter
        100Hz ODR matches the correction loop rate — no benefit to sampling faster than the loop consumes data
        ±4g accelerometer range chosen to capture dynamic motion while maintaining resolution for 1g gravity measurement
        ±2000 dps gyroscope range chosen to capture fast rotation during large disturbances and terrain events
  - 20ms delay at the end allows the sensor to produce its first valid sample before the caller reads data
  - returns BMI2_OK (0) on success, Bosch error code on any step failure
  - note: read_write_len of 32 is the safe default for burst I2C transfers per Bosch driver documentation
*/
int8_t bmi270_kria_init(bmi270_i2c_ctx_t *ctx, struct bmi2_dev *dev) {
    if (!ctx || !dev) return BMI2_E_INVALID_INPUT;

    // Hook interface (calls the functions)
    dev->intf = BMI2_I2C_INTF;
    dev->read = bmi2_i2c_read;
    dev->write = bmi2_i2c_write;
    dev->delay_us = bmi270_delay_us;
    dev->intf_ptr = ctx;
    dev->read_write_len = 32;   // safe default (Bosch uses it for burst transfers)
    dev->config_file_ptr = bmi270_config_file;
    dev->config_size = 8192;        // can make it a macro later

    // 1) Bosch init
    printf("Starting bmi270_init...\n");
    fflush(stdout);
    int8_t rslt = bmi270_init(dev);
    // printf("bmi270_init returned: %d\n", rslt);
    // fflush(stdout);
    if (rslt != BMI2_OK) return rslt;

    // 2) Enable accel + gyro
    uint8_t sens_list[2] = { BMI2_ACCEL, BMI2_GYRO };
    rslt = bmi2_sensor_enable(sens_list, 2, dev);
    if (rslt != BMI2_OK) return rslt;

    // 3) Configure accel + gyro (ODR/range/bw)
    struct bmi2_sens_config cfg[2];

    cfg[0].type = BMI2_ACCEL;
    cfg[1].type = BMI2_GYRO;

    rslt = bmi2_get_sensor_config(cfg, 2, dev);
    if (rslt != BMI2_OK) return rslt;

    // Accel config
    cfg[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
    cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
    cfg[0].cfg.acc.bwp = BMI2_ACC_OSR2_AVG2;     // bandwidth / filter
    cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

    // Gyro config
    cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_2000;
    cfg[1].cfg.gyr.bwp = BMI2_GYR_OSR2_MODE;     // bandwidth / filter
    cfg[1].cfg.gyr.filter_perf = BMI2_GYR_OSR4_MODE;

    rslt = bmi2_set_sensor_config(cfg, 2, dev);
    if (rslt != BMI2_OK) return rslt;

    // Give it a moment to start producing samples
    bmi270_delay_us(20000, NULL);

    return BMI2_OK;
}
/*
  bmi270_kria_read_ag():
  - reads one sample of accelerometer and gyroscope data from the BMI270 via the Bosch driver
  - wraps bmi2_get_sensor_data() to provide a cleaner interface that returns acc and gyr separately
    rather than requiring the caller to interact with the bmi2_sens_data struct directly
  - both acc and gyr pointers are null-checked before writing — either can be passed as NULL
    if only one axis is needed without allocating an unused struct on the caller side
  - raw data is returned in the Bosch bmi2_sens_axes_data format — x, y, z as int16_t values
  - caller is responsible for converting raw values to physical units:
      acceleration: raw / (32768.0f / 4.0f) → g's         (±4g range configured in bmi270_kria_init)
      gyroscope:    raw / (32768.0f / 2000.0f) → dps       (±2000 dps range configured in bmi270_kria_init)
  - returns BMI2_OK (0) on success, Bosch error code if the underlying sensor read fails
*/
int8_t bmi270_kria_read_ag(struct bmi2_dev *dev, struct bmi2_sens_axes_data *acc, struct bmi2_sens_axes_data *gyr) {
    
    // zero-initialize sens struct 
    struct bmi2_sens_data sens = {0};

    // read both accelerometer and gyroscope in a single I2C transaction via the Bosch driver
    int8_t rslt = bmi2_get_sensor_data(&sens, dev);
    if (rslt != BMI2_OK) return rslt;

    if (acc) *acc = sens.acc;
    if (gyr) *gyr = sens.gyr;

    // copy results to caller pointers
    return BMI2_OK;
}
