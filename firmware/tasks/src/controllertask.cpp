#include "../include/controllertask.hpp"


using namespace std;

/**
 * @brief 
    C'est probablement la tâche la plus importante. Elle reçoit les mesures de l'IMU.
    Elle peut ensuite :
    -désérialiser/interpréter les données ;
    -estimer l'état du drone ;
    -comparer l'état actuel à la consigne ;
    -calculer les erreurs ;
    -appliquer les contrôleurs PID ;
    -produire les commandes moteurs.
 * 
 */

void controllerTask(void* parameter){
    auto* params = static_cast<ControllerTaskParameters*>(parameter);

    PacketValidator packetValidator;
    
    UARTDriver& driver = *params->driver;
    DroneState& desiredState = *params->desired;
    DroneState& originalState = *params->original;

    //PID initialization

    PController p(3);
    IController i(3);
    DController d(3);
    PIDController pid(p,i,d);
    pid.initializeControllers(true,true,true);
    float dt=0.01f;

    MotorMixer motor;
    
    int j = 0;

    DroneState estimated;
    DroneState error;

    while (true){

        ImuPacket packet = driver.readFreeRTOS();

        bool isPacketValid=packetValidator.validate(packet);

        if (isPacketValid){

            estimated.computePosition(packet,dt);
            error.computeError(desiredState,estimated);

            vector<float> errorOrientation = error.getOrientation();
            vector<float> errorPosition = error.getPosition();
            vector<float> errorVelocity = error.getVelocity();

            float thrustCorrection = pid.computeThrust(errorPosition[2],errorVelocity[2],dt);
            float rollCorrection = pid.computeRoll(errorOrientation[0],0,dt);
            float pitchCorrection = pid.computePitch(errorOrientation[1],0,dt);
            float yawCorrection = pid.computeYaw(errorOrientation[2],0,dt);

            MotorCommand commands = motor.mix(thrustCorrection,rollCorrection,pitchCorrection,yawCorrection);
            
            cout<<"[ControllerTask] Computed errors #"<<j<<" :"<<endl;
            cout << "Desired Z : " << desiredState.getPosition()[2] << endl;
            cout << "Estimated Z : " << estimated.getPosition()[2] << endl;
            cout << "Error Z : " << error.getPosition()[2] << endl;
            cout << "Thrust correction : " << thrustCorrection << endl;
            cout<<"[ControllerTask] Commands #"<<j<<" :"<<endl;
            printMotorCommand(commands);

            BaseType_t ok = xQueueSend(motorCommandQueue,&commands,pdMS_TO_TICKS(100));
            j++;

        }
        
    }
}
