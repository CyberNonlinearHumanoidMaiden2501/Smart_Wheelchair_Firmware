//
// Created by Jmarcus2004 on 11/12/2019.
//
#include "Control.h"
#include <stdlib.h>
ControllerInt * CreateControllerInt(const int * num, const int * denom, const int nSize, const int dSize, const int maxC)
{

    //allocate space for the controller struct
    ControllerInt * controller = malloc(sizeof(ControllerInt));
    controller->numOfLoops = 0;
    controller->maxChange = maxC;
    int loops = (nSize > dSize) ? nSize: dSize;
    //allocate space for the numArray and set size
    controller->numSize = nSize;
    controller->num = malloc(sizeof(int)*nSize);
    if(nSize > controller ->numOfLoops) controller->numOfLoops = nSize;

    //allocate space for denomArray and set size
    controller->denomSize = dSize;
    controller->denom = malloc(sizeof(int)*dSize);
    if(dSize > controller ->numOfLoops) controller->numOfLoops = dSize;

    //allocating space for input memory
    controller->inputMem = malloc(sizeof(int)*nSize - 1);

    //allocating space for output memory
    controller->outputMem = malloc(sizeof(int)*(dSize - 1));

    //setting the values for the arrays
    for(int i = 0; i < loops; ++i)
    {
        if(i < nSize) *(controller->num + i) = *(num + (nSize - 1 - i));
        if(i < nSize - 1) *(controller->inputMem + i) = 0;

        if(i < dSize) *(controller->denom + i) = *(denom + (dSize - 1 - i));
        if(i < dSize - 1) *(controller->outputMem + i) = 0;
    }


    return controller;
}

ControllerFloat * CreateControllerFloat(const float * num, const float * denom, const int nSize, const int dSize, const int maxC)
{
	/*
	// pvPortMalloc seems to work better when I tested, but changing them all still did not work completely
    ControllerFloat * controller = malloc(sizeof(ControllerFloat));
    if (controller == NULL)
    	return NULL;
    controller->numOfLoops = 0;
    controller->maxChange = maxC;
    int loops = (nSize > dSize) ? nSize: dSize;
    //allocate space for the numArray and set size
    controller->numSize = nSize;
    controller->num = malloc(sizeof(float)*nSize);
    if(nSize > controller ->numOfLoops) controller->numOfLoops = nSize;

    //allocate space for denomArray and set size
    controller->denomSize = dSize;
    controller->denom = malloc(sizeof(float)*dSize);
    if(dSize > controller ->numOfLoops) controller->numOfLoops = dSize;

    //allocating space for input memory
    controller->inputMem = malloc(sizeof(float)*nSize - 1);

    //allocating space for output memory
    controller->outputMem = malloc(sizeof(float)*(dSize - 1));

    //setting the values for the arrays
    for(int i = 0; i < loops; ++i)
    {
        if(i < nSize) *(controller->num + i) = *(num + (nSize - 1 - i));
        if(i < nSize - 1) *(controller->inputMem + i) = 0;

        if(i < dSize) *(controller->denom + i) = *(denom + (dSize - 1 - i));
        if(i < dSize - 1) *(controller->outputMem + i) = 0;
    }


    return controller;
    */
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
                if(controller->maxChange > 0)
                {
                    diff = Output - *(controller->outputMem + i - 2);
                    if(abs(diff) > controller->maxChange)
                    {
                        if((diff < 0 && Output < 0) || (diff > 0 && Output > 0))
                        {
                            Output = (diff > 0)? *(controller->outputMem + i - 2) + controller->maxChange :
                                    *(controller->outputMem + i - 2) - controller->maxChange;
                        }
                    }

                }
                *(controller->outputMem + i - 1) = Output;
            }
            else
            {
                Output -= *(controller->denom + i)* *(controller->outputMem + i);
                if(i < controller->denomSize - 2) *(controller->outputMem + i) = *(controller->outputMem + i + 1);
            }
        }

    }


    return Output;
}

float CalcOutputFloat(ControllerFloat * controller, float input)
{
    double Output = 0;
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
                if(controller->maxChange > 0)
                {
                    diff = Output - *(controller->outputMem + i - 1);
                    if(abs(diff) > controller->maxChange)
                    {
                        if((diff < 0 && Output < 0) || (diff > 0 && Output > 0))
                        {
                            Output = (diff > 0)? *(controller->outputMem + i - 1) + controller->maxChange
                                    : *(controller->outputMem + i - 1) - controller->maxChange;
                        }
                    }
                }
//                if(Output > 160) Output = 160;
//                if(Output < -160) Output = -160;
                if(Output > 90) Output = 90;
                if(Output < -90) Output = -90;
                *(controller->outputMem + i - 1) = (int)Output;
            }
            else
            {
                Output -= *(controller->denom + i)* *(controller->outputMem + i);
                if(i < controller->denomSize - 2) *(controller->outputMem + i) = *(controller->outputMem + i + 1);
            }
        }

    }
//    if(Output > 160) Output = 160;
//    if(Output < -160) Output = -160;
    // limit for initial runs
//    if(Output > 90) Output = 90;
//    if(Output < -90) Output = -90;

    return Output;
}
