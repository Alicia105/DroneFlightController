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
    pid.initializeControllers(true,false,true);
    float dt=0.01f;

    //LogData
    LogData log{};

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
            vector<float> errorAngularVelocity = error.getAngularVelocity();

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
            
            //for log
            float p_output_thrust=pid.getPController().getThrust()*errorPosition[2];
            float p_output_roll=pid.getPController().getRoll()*errorOrientation[0];
            float p_output_pitch=pid.getPController().getPitch()*errorOrientation[1];
            float p_output_yaw=pid.getPController().getYaw()*errorOrientation[2];

            float i_output_thrust=pid.getIController().getThrust()*pid.getIController().getThrustIntegral();
            float i_output_roll=pid.getIController().getRoll()*pid.getIController().getRollIntegral();
            float i_output_pitch=pid.getIController().getPitch()*pid.getIController().getPitchIntegral();
            float i_output_yaw=pid.getIController().getYaw()*pid.getIController().getYawIntegral();

            float d_output_thrust=pid.getDController().getThrust()*errorVelocity[2];
            float d_output_roll=pid.getDController().getRoll()*errorAngularVelocity[0];
            float d_output_pitch=pid.getDController().getPitch()*errorAngularVelocity[1];
            float d_output_yaw=pid.getDController().getYaw()*errorAngularVelocity[2];

            log=createLogData(j,j*dt,desiredState.getPosition()[2],estimated.getPosition()[2],error.getPosition()[2],
            desiredState.getVelocity()[2],estimated.getVelocity()[2],error.getVelocity()[2],
            desiredState.getAngularVelocity()[0],estimated.getAngularVelocity()[0],errorAngularVelocity[0],
            desiredState.getAngularVelocity()[1],estimated.getAngularVelocity()[1],errorAngularVelocity[1],
            desiredState.getAngularVelocity()[2],estimated.getAngularVelocity()[2],errorAngularVelocity[2],
            p_output_thrust,p_output_roll,p_output_pitch,p_output_yaw,
            i_output_thrust,i_output_roll,i_output_pitch,i_output_yaw,
            d_output_thrust,d_output_roll,d_output_pitch,d_output_yaw,
            thrustCorrection,rollCorrection,pitchCorrection,yawCorrection,estimated.getAcceleration()[2]);

            BaseType_t check = xQueueSend(logDataQueue,&log,pdMS_TO_TICKS(100));

            //end logging

            BaseType_t ok = xQueueSend(motorCommandQueue,&commands,pdMS_TO_TICKS(100));
            j++;

        }
        
    }
}
