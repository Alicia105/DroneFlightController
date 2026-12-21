#include "../include/physicstask.hpp"

using namespace std;


/*
Cette tâche représente le travail qui serait effectué par le microcontrôleur pour récupérer les données des capteurs.
*/
void physicsTask(void* parameter){
    
    auto* param =static_cast<PhysicsTaskParameters*>(parameter);

    IMU& imu = *param->imu;
    MotionGenerator& motionGen = *param->motionGen;
    DroneState& drone = *param->droneState;
    MotorCommand& motorCommands=*param->motorCommand;

    PacketBuilder builder;
    PacketValidator packetValidator;

    MotorCommand commands{0,0,0,0};
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);

    float dt=0.01f;

    int i = 0;

    while (true){
        //motionGen.hover(drone,30,0,0);
        //imu.updateMeasures(drone);

        //cout << "[PhysicsTask] Drone state :";
        //drone.printFullDroneStateData();

        xSemaphoreTake(commandMutex, portMAX_DELAY);
        commands=motorCommands;
        xSemaphoreGive(commandMutex);

        dynamics.update(drone,motorCommands,dt);
        imu.updateMeasures(drone);

        float thrust = (commands.motor1 + commands.motor2 + commands.motor3 + commands.motor4) / 4.0f;
        cout << "[PhysicsTask] Applied thrust #"<<i<<" :"<< thrust << endl;

       //motionGen.update();

        ImuPacket packet = builder.createImuPacket(imu);
        bool isPacketValid = packetValidator.validate(packet);

        if(isPacketValid){
            xQueueSend(imuQueue,&packet,portMAX_DELAY);
            //cout << "[PhysicsTask] IMU measures #"<<i<<" generated..." <<endl;   
        }
        //cout << "[PhysicsTask] Sending IMU #"<<i<<" generated..."<<endl;
        
        motionGen.update();       

        i++; 
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}