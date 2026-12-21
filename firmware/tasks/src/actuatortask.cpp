#include "../include/actuatortask.hpp"

using namespace std;
/*
application des commandes
*/
void actuatorTask(void* parameter){
    (void)parameter;
    auto* param = static_cast<ActuatorTaskParameters*>(parameter);
    DroneState& drone = *param->droneState;
    MotorCommand& motorCommands=*param->motorCommand;
    
    MotorCommand commands{0,0,0,0};

    int i=0;

    while (true){
        //cout << "[Actuator] Waiting..." << endl;

        BaseType_t ok = xQueueReceive(motorCommandQueue,&commands,portMAX_DELAY);

        cout << "[ActuatorTask] Received " << ok << endl;

        //cout << "[ActuatorTask] Before xQueueReceive" << endl;
        if(ok == pdTRUE){
            cout<< "[ActuatorTask] Motor Commands #"<<i<<" : m1=" << commands.motor1<< " m2=" << commands.motor2<< " m3=" << commands.motor3<< " m4=" << commands.motor4<<endl;
            xSemaphoreTake(commandMutex, portMAX_DELAY);
            motorCommands=commands;
            xSemaphoreGive(commandMutex);
            
            //cout << "[ActuatorTask] Applying motor commands #"<<i<<" ..." << endl;
            i++;
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        
    }
}