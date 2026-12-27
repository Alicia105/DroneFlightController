#ifndef LOGGERTASK_HPP
#define LOGGERTASK_HPP

#include <iostream>
#include <fstream>
#include "../../../external/FreeRTOS/Source/include/FreeRTOS.h"
#include "../../common/include/freertos_objects.hpp"
void loggerTask(void* parameter);
#endif //LOGGERTASK_HPP