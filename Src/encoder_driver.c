/*
 * encoder_driver.c
 *
 *  Created on: Jul 22, 2019
 *      Author: gqy
 */

#include "encoder_driver.h"

SPI_HandleTypeDef* hspix;

int encoder_init(struct CounterStruct* counter){
	uint8_t MDR0 = counter->count_mode|counter->running_mode|counter->index_mode|counter->clock_filter_mode;
	uint8_t MDR1 = counter->flag_mode|counter->data_width|counter->enable_counter;
	uint8_t DTR = counter->dtr_value;
	uint8_t a, b;

	clear(counter, CLR_CNTR);//clear all the register
	write_mdr0(counter, MDR0);//MDR0
	read_mdr0(counter, &a);
	write_mdr1(counter, MDR1);//MDR1
	read_mdr1(counter, &b);
	write_dtr(counter, DTR);//DTR

	if ((a!=MDR0)||(b!=MDR1)) return 1;
	else return 0;
}

void read_counter(struct CounterStruct* counter){
	/*read OTR*/
	uint32_t data = 0;
	switch (counter->data_width){
		case BYTE_1:
			read_cntr(counter, 1, &data);
			break;
		case BYTE_2:
			read_cntr(counter, 2, &data);
			break;
		case BYTE_4:
			read_cntr(counter, 4, &data);
			break;
		default:
			break;
	}
	counter->counter_value = data;
}

void clear(struct CounterStruct* counter, uint8_t op_code){
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
}

void write_reg(struct CounterStruct* counter, uint8_t op_code, uint8_t reg){
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_SPI_Transmit(hspix, &reg, 1, 2);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
}

void read_reg(struct CounterStruct* counter, uint8_t op_code, uint8_t size, uint8_t* data){
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_SPI_Receive(hspix, data, size, 2*size);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
}

void load(struct CounterStruct* counter, uint8_t op_code){
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
}

void write_mdr0(struct CounterStruct* counter, uint8_t MDR0){
	write_reg(counter, WRITE_MDR0, MDR0);
}

void write_mdr1(struct CounterStruct* counter, uint8_t MDR1){
	write_reg(counter, WRITE_MDR1, MDR1);
}

void write_dtr(struct CounterStruct* counter, uint8_t DTR){
	write_reg(counter, WRITE_DTR, DTR);
}

void read_mdr0(struct CounterStruct* counter, uint8_t* MDR0){
	read_reg(counter, READ_MDR0, 1, MDR0);
}

void read_mdr1(struct CounterStruct* counter, uint8_t* MDR1){
	read_reg(counter, READ_MDR1, 1, MDR1);
}

void read_str(struct CounterStruct* counter, uint8_t* STR){
	read_reg(counter, READ_STR, 1, STR);
}

void read_otr(struct CounterStruct* counter, uint8_t size, uint32_t* data){
	uint8_t data_array[4] = {0, 0, 0, 0};
	read_reg(counter, READ_OTR, size, data_array);
	for(int i=0; i<4; i++) *data = (*data<<8)|(uint32_t)data_array[i];
}

void read_cntr(struct CounterStruct* counter, uint8_t size, uint32_t* data){
	uint8_t data_array[4] = {0, 0, 0, 0};
	read_reg(counter, READ_CNTR, size, data_array);
	for(int i=0; i<4; i++) *data = (*data<<8)|(uint32_t)data_array[i];
}

void load_otr(struct CounterStruct* counter){
	load(counter, LOAD_OTR);
}
