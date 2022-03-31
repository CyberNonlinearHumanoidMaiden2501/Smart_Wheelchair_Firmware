/*---------------------------------------------------------------------------*
 Includes
*---------------------------------------------------------------------------*/
#include "bno055.h"
#include "stm32l4xx_hal.h"
//#include "stm32l4xx_hal_i2c.h"

#define BNO055_API

extern I2C_HandleTypeDef* i2c_imu;

s8 BNO055_I2C_bus_read(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt);
s8 BNO055_I2C_bus_write(u8 dev_addr, u8 reg_addr, u8 *reg_data, u8 cnt);
s8 I2C_routine(void);
void BNO055_delay_msek(u32 msek);
s32 bno055_data_readout_template(void);


