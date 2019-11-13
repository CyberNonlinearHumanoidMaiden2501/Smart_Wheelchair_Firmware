//
// Created by Jmarcus2004 on 11/12/2019.
//

#ifndef UNTITLED_CONTROL_H
#define UNTITLED_CONTROL_H
typedef struct ControllerInt {
    int * num;
    int * denom;
    int * inputMem;
    int * outputMem;
    int numSize;
    int denomSize;
    int numOfLoops;
    int maxChange;
} ControllerInt;

typedef struct ControllerFloat {
    float * num;
    float * denom;
    float * inputMem;
    float * outputMem;
    int numSize;
    int denomSize;
    int numOfLoops;
    int maxChange;
} ControllerFloat;

ControllerInt * CreateControllerInt(const int * num, const int * denom, const int nSize, const int dSize, const int maxC);
ControllerFloat * CreateControllerFloat(const float * num, const float * denom, const int nSize, const int dSize, const int maxC);
float CalcOutputInt(ControllerInt *, const float input);
float CalcOutputFloat(ControllerFloat *, const float input);
#endif //UNTITLED_CONTROL_H
