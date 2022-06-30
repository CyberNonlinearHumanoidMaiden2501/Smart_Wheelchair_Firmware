//
// Created by Jmarcus2004 on 11/12/2019.
//
#include "Control.h"
#include <stdlib.h>
#include <math.h>

void ControllerInit(Controller *VelCtrl, float *num, float *denom, int numSize, int denomSize, int PWM_constraint){
	VelCtrl->num = num;
	VelCtrl->denom = denom;
	VelCtrl->numSize = numSize;
	VelCtrl->denomSize = denomSize;
	VelCtrl->PWM_constraint = PWM_constraint;
}

float ControllerStep(Controller *VelCtrl, float input){

}

