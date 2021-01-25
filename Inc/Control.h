//
// Created by Jmarcus2004 on 11/12/2019.
//

#ifndef UNTITLED_CONTROL_H
#define UNTITLED_CONTROL_H
typedef struct ControllerInt {
    int num[8];
    int denom[8];
    int inputMem[7];
    int outputMem[7];
    int numSize;
    int denomSize;
    int numOfLoops;
    int maxChange;
    int maxValue;
} ControllerInt;

typedef struct ControllerFloat {
    float num[8]; // numerator coefficient.
    float denom[8]; // denominator coefficient
    float inputMem[7];
    float outputMem[7];
    int numSize; // order for numerator
    int denomSize; // order for denominator
    int numOfLoops;

    // sets how much controller can change magnitide every sensor read
    // value of 0 is no limit
    int maxChange;
    // should also have a decelerate
    int maxValue;
} ControllerFloat;

void DefineControllerInt(ControllerInt *, const int * num, const int * denom, int nSize, int dSize, const int maxC, const int maxV);
void DefineControllerFloat(ControllerFloat *, const float * num, const float * denom, int nSize, int dSize, const int maxC, const int maxV);
float CalcOutputInt(ControllerInt *, const float input);
float CalcOutputFloat(ControllerFloat *, const float input);
#endif //UNTITLED_CONTROL_H
