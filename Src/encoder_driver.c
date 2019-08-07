/*
 * encoder_driver.c
 *
 *  Created on: Jul 22, 2019
 *      Author: gqy
 */

#include "encoder_driver.h"

int encoder_init(struct CounterStruct* counter){
	uint8_t MDR0 = counter->count_mode|counter->running_mode|counter->index_mode|counter->clock_filter_mode;
	uint8_t MDR1 = counter->flag_mode|counter->data_width|counter->enable_counter;
	uint8_t DTR = counter->dtr_value;
	uint8_t a, b;
	/*release chip*/
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);

	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	clear();//clear all the register
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	write_mdr0(MDR0);//MDR0
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	read_mdr0(&a);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	write_mdr1(MDR1);//MDR1
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	read_mdr1(&b);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	write_dtr(DTR);//DTR

	/*release chip*/
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);

	if ((a!=MDR0)||(b!=MDR1)) return 1;
	else return 0;
}

void read_counter(struct CounterStruct* counter){
	/*release chip*/
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);

	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_RESET);
	/*read OTR*/
	uint32_t data = 0;
	switch (counter->data_width){
		case BYTE_1:
			read_cntr(1, &data);
			break;
		case BYTE_2:
			read_cntr(2, &data);
			break;
		case BYTE_4:
			read_cntr(4, &data);
			break;
		default:
			break;
	}
	counter->counter_value = data;

	/*release chip*/
	HAL_GPIO_WritePin(counter->port, counter->pin, GPIO_PIN_SET);
}

void clear(){
	uint8_t op_code = CLR_CNTR;
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
}

void write_reg(uint8_t op_code, uint8_t reg){
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_SPI_Transmit(hspix, &reg, 1, 2);
}

void read_reg(uint8_t op_code, uint8_t size, uint8_t* data){
	HAL_SPI_Transmit(hspix, &op_code, 1, 2);
	HAL_SPI_Receive(hspix, data, size, 2*size);
}

void load(uint8_t op_code){
	if(HAL_SPI_Transmit(hspix, &op_code, 1, 2)!=HAL_OK){
		HAL_Delay(10000);
	}
}

void write_mdr0(uint8_t MDR0){
	write_reg(WRITE_MDR0, MDR0);
}

void write_mdr1(uint8_t MDR1){
	write_reg(WRITE_MDR1, MDR1);
}

void write_dtr(uint8_t DTR){
	write_reg(WRITE_DTR, DTR);
}

void read_mdr0(uint8_t* MDR0){
	read_reg(READ_MDR0, 1, MDR0);
}

void read_mdr1(uint8_t* MDR1){
	read_reg(READ_MDR1, 1, MDR1);
}

void read_cntr(uint8_t size, uint32_t* data){
	uint8_t data_array[4] = {0, 0, 0, 0};
	read_reg(READ_CNTR, size, data_array);
	for(int i=0; i<4; i++) *data = (*data<<8)|(uint32_t)data_array[i];
}

void read_otr(uint8_t size, uint32_t* data){
	uint8_t data_array[4] = {0, 0, 0, 0};
	read_reg(READ_OTR, size, data_array);
	for(int i=0; i<4; i++) *data = (*data<<8)|(uint32_t)data_array[i];
}

void load_otr(){
	load(LOAD_OTR);
}
