#include "../include/freertos_objects.hpp"

using namespace std;

QueueHandle_t imuQueue = nullptr;

QueueHandle_t txQueue = nullptr;

QueueHandle_t motorCommandQueue = nullptr;

QueueHandle_t logDataQueue = nullptr;

SemaphoreHandle_t commandMutex = nullptr;

extern "C" void vApplicationStackOverflowHook(TaskHandle_t xTask,char* pcTaskName){
    (void)xTask;
    (void)pcTaskName;

    cerr << "FreeRTOS: stack overflow detected in task: "<< pcTaskName << endl;
    while (true){
    }
}

extern "C" void vApplicationMallocFailedHook(){
    cerr << "FreeRTOS: malloc failed!" << endl;

    while (true){
    }
}