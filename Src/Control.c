//
// Created by Jmarcus2004 on 11/12/2019.
//
#include "Control.h"
#include <stdlib.h>
#include <math.h>
void DefineControllerInt(ControllerInt * controller, const int * num, const int * denom, int nSize, int dSize, const int maxC, const int maxV)
{

    //allocate space for the controller struct
   // ControllerInt * controller = malloc(sizeof(ControllerInt));
//    int nSize = (int)sizeof(num)/sizeof(num[0]);
 //   int dSize = (int)sizeof(denom)/sizeof(denom[0]);
    //controller->numOfLoops = 0;
    controller->maxChange = maxC;
    controller->maxValue = maxV;

    controller->numOfLoops = (nSize > dSize) ? nSize: dSize;
    //allocate space for the numArray and set size
    controller->numSize = nSize;
    //controller->num = malloc(sizeof(int)*nSize);
    //if(nSize > controller ->numOfLoops) controller->numOfLoops = nSize;

    //allocate space for denomArray and set size
    controller->denomSize = dSize;
    //controller->denom = malloc(sizeof(int)*dSize);
    //if(dSize > controller ->numOfLoops) controller->numOfLoops = dSize;

    //allocating space for input memory
    //controller->inputMem = malloc(sizeof(int)*nSize - 1);

    //allocating space for output memory
   //controller->outputMem = malloc(sizeof(int)*(dSize - 1));

    //setting the values for the arrays
    for(int i = 0; i < controller->numOfLoops; ++i)
    {
        if(i < nSize) *(controller->num + i) = *(num + (nSize - 1 - i));
        if(i < nSize - 1) *(controller->inputMem + i) = 0;

        if(i < dSize) *(controller->denom + i) = *(denom + (dSize - 1 - i));
        if(i < dSize - 1) *(controller->outputMem + i) = 0;
    }


   // return controller;
}

void DefineControllerFloat(ControllerFloat * controller, const float * num, const float * denom, int nSize, int dSize, const int maxC, const int maxV)
{
   // ControllerFloat * controller = malloc(sizeof(ControllerFloat));
  //  controller->numOfLoops = 0;
    //int nSize = 3;//sizeof(num);//sizeof(num[0]);
    //int dSize = 4;//sizeof(denom);//sizeof(denom[0]);
    controller->maxChange = maxC;
    controller->maxValue = maxV;
    controller->numOfLoops = (nSize > dSize) ? nSize: dSize;

    //allocate space for the numArray and set size
    controller->numSize = nSize;
    //controller->num = malloc(sizeof(float)*nSize);
    //if(nSize > controller ->numOfLoops) controller->numOfLoops = nSize;

    //allocate space for denomArray and set size
    controller->denomSize = dSize;
    //controller->denom = malloc(sizeof(float)*dSize);
    //if(dSize > controller ->numOfLoops) controller->numOfLoops = dSize;

    //allocating space for input memory
    //controller->inputMem = malloc(sizeof(float)*nSize - 1);

    //allocating space for output memory
   // controller->outputMem = malloc(sizeof(float)*(dSize - 1));

    //setting the values for the arrays
    for(int i = 0; i < controller->numOfLoops; ++i)
    {
        if(i < nSize) *(controller->num + i) = *(num + (nSize - 1 - i));
        if(i < nSize - 1) *(controller->inputMem + i) = 0;

        if(i < dSize) *(controller->denom + i) = *(denom + (dSize - 1 - i));
        if(i < dSize - 1) *(controller->outputMem + i) = 0;
    }


    //return controller;
}

float CalcOutputInt(ControllerInt * controller, float input)
{
    float Output = 0;
    float diff;
    //  int currNum;
    // int currDenom;
    //int currInput;
    //int currOutput;
    for(int i = 0; i < controller->numOfLoops; ++i)
    {
        if( i < controller->numSize)
        {
            //  currNum = *(controller->num + i);
            //  currInput = *(controller->inputMem + i);
            if(i == controller->numSize - 1)
            {
                Output += *(controller->num + i)* input;
                *(controller->inputMem + i - 1) = input;
            }
            else
            {
                Output += *(controller->num + i)* *(controller->inputMem + i);
                if(i < controller->numSize - 2)*(controller->inputMem + i) = *(controller->inputMem + i + 1);
            }
        }
        if(i < controller->denomSize){
            // currDenom = *(controller->denom + i);
            // currOutput = *(controller->outputMem + i);

            if(i == controller->denomSize - 1)
            {
                Output /= *(controller->denom + i);
            }
            else
            {
                Output -= *(controller->denom + i)* *(controller->outputMem + i);
                if(i < controller->denomSize - 2) *(controller->outputMem + i) = *(controller->outputMem + i + 1);
            }
        }

    }
    if(controller->maxChange > 0)
    {
        if(controller-> denomSize > 1)
        {
            diff = Output - *(controller->outputMem + controller->denomSize - 2);
            if(fabsf(diff) > controller->maxChange)
            {
             //   if((diff < 0 && Output < 0) || (diff > 0 && Output > 0))
             //   {
                    Output = (diff > 0)? *(controller->outputMem + controller->denomSize - 2) + controller->maxChange
                                       : *(controller->outputMem + controller->denomSize - 2) - controller->maxChange;
              //  }
            }
        }

    }
    if(fabsf(Output) > controller->maxValue && controller->maxValue > 0)
        Output = (Output > 0) ? controller->maxValue:-controller->maxValue;
    if(controller->denomSize > 1)
        *(controller->outputMem + controller->denomSize - 2) = (int)Output;
    return Output;
}

float CalcOutputFloat(ControllerFloat * controller, float input)
{
    float Output = 0;
    float diff;
    //float currNum;
    //float currDenom;
    //float currInput;
    //float currOutput;
    for(int i = 0; i < controller->numOfLoops; ++i)
    {
        if( i < controller->numSize)
        {
            //currNum = *(controller->num + i);
            //currInput = *(controller->inputMem + i);
            if(i == controller->numSize - 1)
            {
                Output += *(controller->num + i)* input;
                *(controller->inputMem + i - 1) = input;
            }
            else
            {
                Output += *(controller->num + i)* *(controller->inputMem + i);
                if(i < controller->numSize - 2)*(controller->inputMem + i) = *(controller->inputMem + i + 1);
            }
        }
        if(i < controller->denomSize){
            // currDenom = *(controller->denom + i);
            // currOutput = *(controller->outputMem + i);

            if(i == controller->denomSize - 1)
            {
                Output /= *(controller->denom + i);
            }
            else
            {
                Output -= *(controller->denom + i)* *(controller->outputMem + i);
                if(i < controller->denomSize - 2) *(controller->outputMem + i) = *(controller->outputMem + i + 1);
            }
        }

    }
    if(controller->maxChange > 0)
    {
        if(controller-> denomSize > 1)
        {
            diff = Output - *(controller->outputMem + controller->denomSize - 2);
            if(fabsf(diff) > controller->maxChange)
            {
             //   if((diff < 0 && Output < 0) || (diff > 0 && Output > 0))
            //    {
                    Output = (diff > 0)? *(controller->outputMem + controller->denomSize - 2) + controller->maxChange
                                       : *(controller->outputMem + controller->denomSize - 2) - controller->maxChange;
              //  }
            }
        }

    }
    if(fabsf(Output) > controller->maxValue && controller->maxValue > 0)
        Output = (Output > 0) ? controller->maxValue:-controller->maxValue;
    if(controller->denomSize > 1)
        *(controller->outputMem + controller->denomSize - 2) = Output;
    return Output;
}
