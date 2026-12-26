#include <iostream>
#include <fstream>
#include <cmath>

#include "simulator/sensors/include/imu.hpp"
#include "simulator/sensors/include/sensorSaturation.hpp"
#include "simulator/sensors/include/sensorError.hpp"
#include "simulator/motion/include/motiongenerator.hpp"

#include "shared/state/include/dronestate.hpp"
#include "shared/state/include/dronedynamics.hpp"

#include "shared/controller/include/motorcommand.hpp"
#include "shared/controller/include/motormixer.hpp"

#include "simulator/communication/uart/include/uart_serializer.hpp"
#include "simulator/communication/uart/include/uart_channel.hpp"
#include "simulator/communication/uart/include/uart_driver.hpp"
#include "simulator/communication/uart/include/packet_builder.hpp"
#include "simulator/communication/uart/include/packet_validator.hpp"

#include "simulator/logging/include/csvlogger.hpp"

#include "external/FreeRTOS/Source/include/FreeRTOS.h"
#include "firmware/common/include/freertos_objects.hpp"
#include "firmware/tasks/include/physicstask.hpp"
#include "firmware/tasks/include/controllertask.hpp"
#include "firmware/tasks/include/actuatortask.hpp"
#include "firmware/tasks/include/communicationtask.hpp"
#include "firmware/tasks/include/loggertask.hpp"

#include "shared/controller/include/pcontroller.hpp"
#include "shared/controller/include/icontroller.hpp"
#include "shared/controller/include/dcontroller.hpp"
#include "shared/controller/include/pidcontroller.hpp"

using namespace std;

int main(){
    DroneState droneState;
    DroneState desiredState;
    DroneState estimated;
    DroneState error;

    estimated.initializeDrone();
    desiredState.setPosition(0,0,20);
    desiredState.setOrientation(10,20,30);

    error.computeError(desiredState,estimated);

    int j=0;

    //PID initialization

    PController p(3);
    IController i(3);
    DController d(3);
    PIDController pid(p,i,d);
    pid.initializeControllers(true,true,true);
    float dt=0.01f;

    //Log file
    ofstream f=createFile(pid.isPActive(),pid.isIActive(),pid.isDActive());
    printHeader(f);

    //LogData
    LogData log{};

    vector<float> errorOrientation = error.getOrientation();
    vector<float> errorPosition = error.getPosition();
    vector<float> errorVelocity = error.getVelocity();
    vector<float> errorAngularVelocity = error.getAngularVelocity();

    float thrustCorrection = pid.computeThrust(errorPosition[2],errorVelocity[2],dt);
    float rollCorrection = pid.computeRoll(errorOrientation[0],0,dt);
    float pitchCorrection = pid.computePitch(errorOrientation[1],0,dt);
    float yawCorrection = pid.computeYaw(errorOrientation[2],0,dt);
    
    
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

    printLine(f,log);

    float g = 9.81;

}


/*
int main(){
    float g = 9.81;

    //queue
    imuQueue = xQueueCreate(10, sizeof(ImuPacket));
    txQueue = xQueueCreate(340, sizeof(uint8_t));
    motorCommandQueue = xQueueCreate(100, sizeof(MotorCommand));
    logDataQueue = xQueueCreate(100, sizeof(LogData));
    
    //mutex
    commandMutex = xSemaphoreCreateMutex();    
    
    if (imuQueue == nullptr){
cerr << "Failed to create IMU queue" << endl;
return 1;
    }
     if (txQueue == nullptr){
cerr << "Failed to create tx queue" << endl;
return 1;
    }
    if (motorCommandQueue == nullptr){
cerr << "Failed to create motor command queue" << endl;
return 1;
    }
    if (logDataQueue == nullptr){
cerr << "Failed to create log data queue" << endl;
return 1;
    }
    if (commandMutex == nullptr){
cerr << "Failed to create motor command mutex" << endl;
return 1;
    }
  
    UARTChannel ch1(txQueue);
    UARTChannel& channel1 = ch1;
    UARTDriver driver1(channel1);

    IMU imu;
    MotionGenerator motionGen;
    
    DroneState droneState;
    DroneState desiredState;

    MotorCommand motorCommands{0,0,0,0};

    //Log file
    ofstream f=createFile(true,false,false);
    printHeader(f);

    //sensors implementation
    imu.setAccelSensorSaturation(-2*g,2*g);
    imu.setGyroSensorSaturation(-250,250);
    
    //motiongenerator implementation
    float dt=0.01f;
    motionGen.setDeltaTime(dt);
    
    //set drone start position
    droneState.initializeDrone();
    //droneState.setPosition(0,0,0);
    //droneState.setVelocity(1,1,1);

    desiredState.setPosition(0,0,20);
    desiredState.setOrientation(10,20,30);

    cout << "[Initial] Drone state :" ;
    droneState.printFullDroneStateData();
    cout << "[Initial] Desired state :" ;
    desiredState.printFullDroneStateData();
    
    CommunicationTaskParameters communicationParams{&driver1};
    PhysicsTaskParameters physicsParams{&droneState,&imu,&motionGen,&motorCommands};
    ControllerTaskParameters controllerParams{&driver1,&droneState,&desiredState};
    ActuatorTaskParameters actuatorParams{&droneState,&motorCommands};
    LoggerTaskParameters loggerParams{&f};

    xTaskCreate(physicsTask,"PhysicsTask",configMINIMAL_STACK_SIZE,&physicsParams,1,nullptr);
    xTaskCreate(communicationTask,"CommunicationTask",configMINIMAL_STACK_SIZE,&communicationParams,1,nullptr);
    xTaskCreate(controllerTask,"ControllerTask",configMINIMAL_STACK_SIZE,&controllerParams,1,nullptr);
    xTaskCreate(actuatorTask,"ActuatorTask",configMINIMAL_STACK_SIZE,&actuatorParams,1,nullptr);
    xTaskCreate(loggerTask,"LoggerTask",configMINIMAL_STACK_SIZE,&loggerParams,1,nullptr);
    
    vTaskStartScheduler();

    cout << "Scheduler stopped!" << endl;

    return 0;
}
*/

/*
// Compare deux valeurs flottantes
bool approximatelyEqual(float actual, float expected)
{
    return fabs(actual - expected) < 0.0001f;
}
*/

/*
*Boucle de test du Pcontroller
int main(){
    float g = 9.81;

    UARTChannel ch1(txQueue);
    UARTChannel& channel1 = ch1;
    UARTDriver driver1(channel1);

    PacketBuilder builder;
    PacketValidator packetValidator;

    IMU imu;
    MotionGenerator motionGen;
    
    DroneState droneState;
    DroneState desiredState;

    DroneState estimated;
    DroneState error;

    PController pid(2,2,2,2);
    MotorMixer motor;

    //sensors implementation
    imu.setAccelSensorSaturation(-2*g,2*g);
    imu.setGyroSensorSaturation(-250,250);

    imu.activateAccelNoise(false);
    imu.activateGyroNoise(false);
    
    //motiongenerator implementation
    float dt=0.01f;
    motionGen.setDeltaTime(dt);
    
    //set drone start position
    //droneState.setPosition(0,0,);
    //droneState.setOrientation(0,0,60);
   
    desiredState.setPosition(0,0,19.62f);
    desiredState.setOrientation(0,0,40);

    cout << "[Initial] Original Drone state :"<<endl ;
    droneState.printFullDroneStateData();
    cout << "[Initial] Desired state :"<<endl ;
    desiredState.printFullDroneStateData();

    //DroneState estimated(droneState);
    
    estimated.setPosition(
droneState.getPosition()[0],
droneState.getPosition()[1],
droneState.getPosition()[2]
    );

    estimated.setVelocity(
droneState.getVelocity()[0],
droneState.getVelocity()[1],
droneState.getVelocity()[2]
    );

    estimated.setAcceleration(0, 0, 0);

    estimated.setOrientation(
droneState.getOrientation()[0],
droneState.getOrientation()[1],
droneState.getOrientation()[2]
    );

    estimated.setAngularVelocity(0, 0, 0);
    estimated.setAngularAcceleration(0, 0, 0);

    int i=0;

    while(motionGen.getCurrentTime()<=8){

motionGen.takeoffHoverLandingScenario(droneState,30,0,0,10);

imu.updateMeasures(droneState);

ImuPacket packet = builder.createImuPacket(imu);
bool isPacketValid = packetValidator.validate(packet);

if(isPacketValid){

    estimated.computePosition(packet,dt);
    //error.computeError(desiredState,estimated);
    //error.computeError(desiredState,droneState);
    error.computeError(droneState,estimated);


    cout<<"[Original state] #"<<i<<" : curentTime ="<<motionGen.getCurrentTime()<<" s"<<endl;
    droneState.printFullDroneStateData();

    cout<<"[Estimated state] #"<<i<<" : curentTime ="<<motionGen.getCurrentTime()<<" s"<<endl;
    estimated.printFullDroneStateData();

    //cout<<"[Error state] #"<<i<<" : curentTime ="<<motionGen.getCurrentTime()<<" s"<<endl;
    //error.printFullDroneStateData();

    vector<float> errorOrientation = error.getOrientation();
    vector<float> errorPosition = error.getPosition();


    float thrustCorrection = pid.computeThrust(errorPosition[2]);
    float rollCorrection = pid.computeRoll(errorOrientation[0]);
    float pitchCorrection = pid.computePitch(errorOrientation[1]);
    float yawCorrection = pid.computeYaw(errorOrientation[2]);

    MotorCommand commands = motor.mix(thrustCorrection,rollCorrection,pitchCorrection,yawCorrection);

    //cout<<"[Motor mix] Commands #"<<i<<" : curentTime ="<<motionGen.getCurrentTime()<<" s"<<endl;
    //printMotorCommand(commands);
    i++;
    motionGen.update();

}
    }
    

    return 0;
}*/


