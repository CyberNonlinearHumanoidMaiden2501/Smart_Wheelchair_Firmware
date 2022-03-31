/*
 * encoder_driver.h
 *
 *  Created on: Jul 22, 2019
 *      Author: gqy
 */

#ifndef INC_ENCODER_DRIVER_H_
#define INC_ENCODER_DRIVER_H_

#include "stm32l4xx_hal.h"

/***MDR0 configuration data - the configuration byte is formed with***
***single segments taken from each group and ORing all together.***/

//Count modes
#define NQUAD 0x00			//non-quadrature mode
#define QUADRX1 0x01		//X1 quadrature mode
#define QUADRX2 0x02		//X2 quadrature mode
#define QUADRX4 0x03		//X4 quadrature mode

//Running modes
#define FREE_RUN 0x00
#define SINGE_CYCLE 0x04
#define RANGE_LIMIT 0x08
#define MODULO_N 0x0C

//Index modes
#define DISABLE_INDX 0x00	//index_disabled
#define INDX_LOADC 0x10		//index_load_CNTR
#define INDX_RESETC 0x20	//index_rest_CNTR
#define INDX_LOADO 0x30		//index_load_OL
#define ASYNCH_INDX 0x00	//asynchronous index
#define SYNCH_INDX 0x80 	//synchronous index

//Clock filter modes
#define FILTER_1 0x00		//filter clock frequncy division factor 1
#define FILTER_2 0x80 		//filter clock frequncy division factor 2

/* **MDR1 configuration data; any of these***
***data segments can be ORed together***/

//Flag modes
#define NO_FLAGS 0x00		//all flags disabled
#define IDX_FLAG 0x10		//IDX flag
#define CMP_FLAG 0x2		//CMP flag
#define BW_FLAG 0x40		//BW flag
#define CY_FLAG 0x80		//CY flag

//1 to 4 bytes data-width
#define BYTE_4 0x00			//four byte mode
#define BYTE_3 0x01			//three byte mode
#define BYTE_2 0x02			//two byte mode
#define BYTE_1 0x03			//one byte mode

//Enable/disable counter
#define EN_CNTR 0x00;		//counting enabled
#define DIS_CNTR 0x04; 		//counting disabled

/* LS7366R op-code list */
#define CLR_MDR0 0x08
#define CLR_MDR1 0x10
#define CLR_CNTR 0x20
#define CLR_STR 0x30
#define READ_MDR0 0x48
#define READ_MDR1 0x50
#define READ_CNTR 0x60
#define READ_OTR 0x68
#define READ_STR 0x70
#define WRITE_MDR1 0x90
#define WRITE_MDR0 0x88
#define WRITE_DTR 0x98
#define LOAD_CNTR 0xE0
#define LOAD_OTR 0xE4

extern SPI_HandleTypeDef* hspix;

struct CounterStruct{
	/*counter configuration*/
	//MDR0
	uint8_t count_mode;
	uint8_t running_mode;
	uint8_t index_mode;
	uint8_t clock_filter_mode;
	//MDR1
	uint8_t flag_mode;
	uint8_t data_width;
	uint8_t enable_counter;

	/*cs pin*/
	uint32_t pin;
	GPIO_TypeDef* port;
	uint32_t dtr_value;
	uint32_t counter_value;
};

/*initialize the encoder using the encoder_registers struct*/
int encoder_init(struct CounterStruct*);
void read_counter(struct CounterStruct*);

/*read write and clear functions*/
void clear(struct CounterStruct*, uint8_t);
void write_reg(struct CounterStruct*, uint8_t, uint8_t);
void read_reg(struct CounterStruct*, uint8_t, uint8_t, uint8_t*);
void load(struct CounterStruct*, uint8_t);

void write_mdr0(struct CounterStruct*, uint8_t);
void write_mdr1(struct CounterStruct*, uint8_t);
void write_dtr(struct CounterStruct*, uint8_t);

void read_mdr0(struct CounterStruct*, uint8_t*);
void read_mdr1(struct CounterStruct*, uint8_t*);
void read_otr(struct CounterStruct*, uint8_t, uint32_t*);
void read_str(struct CounterStruct*, uint8_t*);
void read_cntr(struct CounterStruct*, uint8_t, uint32_t*);

void load_cntr(struct CounterStruct*);
void load_otr(struct CounterStruct*);

#endif /* INC_ENCODER_DRIVER_H_ */
