#include "../include/loggertask.hpp"

using namespace std;


/**/
void loggerTask(void* parameter){
    auto* params = static_cast<LoggerTaskParameters*>(parameter);
    ofstream& f = *params->file;

    LogData log{};

    while (true){
        if(xQueueReceive(logDataQueue,&log, portMAX_DELAY) == pdTRUE){
            printLine(f,log);
        }
    
    }
}