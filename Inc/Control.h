//
// Created by Jmarcus2004 on 11/12/2019.
//

#ifndef UNTITLED_CONTROL_H
#define UNTITLED_CONTROL_H

typedef struct Controller {
    float *num; // numerator coefficient.
    float *denom; // denominator coefficient
    float inputMem[16];
    float outputMem[16];
    int numSize; // order for numerator
    int denomSize; // order for denominator
    int PWM_constraint;//the highest PWM duty cycle that is allowed to generate
} Controller;

void ControllerInit(Controller *, float *num, float *denom, int numSize, int denomSize, int PWM_constraint);
float ControllerStep(Controller *, float input);

#endif //UNTITLED_CONTROL_H
