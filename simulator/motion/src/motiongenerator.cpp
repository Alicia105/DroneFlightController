#include <iostream>
#include <algorithm>
#include <cmath>
#include "../include/motiongenerator.hpp"

using namespace std;

MotionGenerator::MotionGenerator(){
    currentTime=0;
    simulationDurationTime=0;
    dt=0;
    deceleration=0;
    decelerationTime=0;
    isDecelerationComputed = false;  
}

MotionGenerator::~MotionGenerator(){

}

//getters

float MotionGenerator::getDeltaTime(){
    return dt;
}

float MotionGenerator::getSimulationTime(){
    return simulationDurationTime;
}

float MotionGenerator::getCurrentTime(){
    return currentTime;
}

//setters
void MotionGenerator::setDeltaTime(float deltaTime){
    dt=deltaTime;
}

void MotionGenerator::setSimulationTime(float simuTime){
    simulationDurationTime=simuTime;
}

//update
void MotionGenerator::update(){
    currentTime+=dt; 
}

//scenarios

//hover (stationery)
void MotionGenerator::hover(DroneState& drone,float r, float p, float y){
    drone.setVelocity(0,0,0);
    drone.setAcceleration(0,0,0);
    drone.setOrientation(r,p,y);
    drone.setAngularVelocity(0,0,0);
    drone.setAngularAcceleration(0,0,0);
}

//Constant Roll
void MotionGenerator::constantRoll(DroneState& drone,float rollRate){
    float roll = drone.getOrientation()[0]+rollRate*dt;
    drone.setOrientation(roll,0,0);
    drone.setAngularVelocity(rollRate,0,0);
    drone.setAngularAcceleration(0,0,0);
}

//Constant Pitch
void MotionGenerator::constantPitch(DroneState& drone,float pitchRate){
    float pitch = drone.getOrientation()[1]+pitchRate*dt;
    drone.setOrientation(0,pitch,0);
    drone.setAngularVelocity(0,pitchRate,0);
    drone.setAngularAcceleration(0,0,0);
}

//Constant yaw
void MotionGenerator::constantYaw(DroneState& drone,float yawRate){
    float yaw = drone.getOrientation()[2]+yawRate*dt;
    drone.setOrientation(0,0,yaw);
    drone.setAngularVelocity(0,0,yawRate);
    drone.setAngularAcceleration(0,0,0);
}

//Sinusoidal Roll
void MotionGenerator::sinusoidalRoll(DroneState& drone, float amplitude, float frequency){
    float roll= amplitude*sin(2*M_PI*frequency*currentTime);
    float rollRate = amplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float rollAcceleration =-amplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);
    
    drone.setOrientation(roll,0,0);
    drone.setAngularVelocity(rollRate,0,0);    
    drone.setAngularAcceleration(rollAcceleration,0,0);      
}

//Sinusoidal Pitch
void MotionGenerator::sinusoidalPitch(DroneState& drone, float amplitude, float frequency){
    float pitch= amplitude*sin(2*M_PI*frequency*currentTime);
    float pitchRate = amplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float pitchAcceleration =-amplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);
    
    drone.setOrientation(0,pitch,0);
    drone.setAngularVelocity(0,pitchRate,0);    
    drone.setAngularAcceleration(0,pitchAcceleration,0);  
}

//Roll + Pitch
void MotionGenerator::rollAndPitch(DroneState& drone,float rollAmplitude,float pitchAmplitude,float frequency){
    float roll = rollAmplitude*sin(2*M_PI*frequency*currentTime);
    float rollRate = rollAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float rollAcceleration = -rollAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float pitch = pitchAmplitude*sin(2*M_PI*frequency*currentTime);
    float pitchRate = pitchAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float pitchAcceleration = -pitchAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);
    
    drone.setOrientation(roll,pitch,0);
    drone.setAngularVelocity(rollRate,pitchRate,0);    
    drone.setAngularAcceleration(rollAcceleration,pitchAcceleration,0);   
}

//Roll + Yaw
void MotionGenerator::rollAndYaw(DroneState& drone,float rollAmplitude,float yawAmplitude,float frequency){
    float roll = rollAmplitude*sin(2*M_PI*frequency*currentTime);
    float rollRate = rollAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float rollAcceleration = -rollAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float yaw = yawAmplitude*sin(2*M_PI*frequency*currentTime);
    float yawRate = yawAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float yawAcceleration = -yawAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);
    
    drone.setOrientation(roll,0,yaw);
    drone.setAngularVelocity(rollRate,0,yawRate);    
    drone.setAngularAcceleration(rollAcceleration,0,yawAcceleration);   
}

//Roll + Pitch + Constant Yaw
void MotionGenerator::rollAndPitchAndConstantYaw(DroneState& drone,float rollAmplitude,float pitchAmplitude,float yawRate, float frequency){
    float roll = rollAmplitude*sin(2*M_PI*frequency*currentTime);
    float rollRate = rollAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float rollAcceleration = -rollAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float pitch = pitchAmplitude*sin(2*M_PI*frequency*currentTime);
    float pitchRate = pitchAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float pitchAcceleration = -pitchAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float yaw = drone.getOrientation()[2]+yawRate*dt;
    
    drone.setOrientation(roll,pitch,yaw);
    drone.setAngularVelocity(rollRate,pitchRate,yawRate);    
    drone.setAngularAcceleration(rollAcceleration,pitchAcceleration,0);   
}

//Roll + Pitch + Yaw
void MotionGenerator::rollAndPitchAndYaw(DroneState& drone,float rollAmplitude,float pitchAmplitude,float yawAmplitude, float frequency){
    float roll = rollAmplitude*sin(2*M_PI*frequency*currentTime);
    float rollRate = rollAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float rollAcceleration = -rollAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float pitch = pitchAmplitude*sin(2*M_PI*frequency*currentTime);
    float pitchRate = pitchAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float pitchAcceleration = -pitchAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);

    float yaw = yawAmplitude*sin(2*M_PI*frequency*currentTime);
    float yawRate = yawAmplitude*2*M_PI*frequency*cos(2*M_PI*frequency*currentTime);
    float yawAcceleration = -yawAmplitude*pow(2*M_PI*frequency,2)*sin(2*M_PI*frequency*currentTime);
    
    drone.setOrientation(roll,pitch,yaw);
    drone.setAngularVelocity(rollRate,pitchRate,yawRate);    
    drone.setAngularAcceleration(rollAcceleration,pitchAcceleration,yawAcceleration);   
}

//Takeoff simplifié
void MotionGenerator::takeOff(DroneState& drone){
    float g=-9.81;
    
    float az = 2;
    float vz = drone.getVelocity()[2] + az*dt;
    float z = drone.getPosition()[2] + drone.getVelocity()[2]*dt+0.5f*az*dt*dt;

    drone.setAcceleration(0,0,az);
    drone.setVelocity(0,0,vz);
    drone.setPosition(0,0,z);
    return;    
}

//landing simplifié
void MotionGenerator::landing(DroneState& drone){
    float g=-9.81;

    float az = g;
    float vz = drone.getVelocity()[2] + az*dt;
    float z = drone.getPosition()[2] + drone.getVelocity()[2]*dt+0.5*az*dt*dt;

    if(z<=0){
        z=0;
        vz=0;
        az=0;
    }

    drone.setAcceleration(0,0,az);
    drone.setVelocity(0,0,vz);
    drone.setPosition(0,0,z);
    return;
  
}

void MotionGenerator::computeDecelerationToAltitude(DroneState& drone,float targetAltitude){
    float z = drone.getPosition()[2];
    float vz = drone.getVelocity()[2];

    float distance = targetAltitude - z;

    if (distance <= 0.0f || vz <= 0.0f) {
        deceleration = 0.0f;
        decelerationTime = 0.0f;
        return;
    }

    deceleration =
        -(vz * vz) / (2.0f * distance);

    decelerationTime =
        -vz / deceleration;
}

void MotionGenerator::decelerate(DroneState& drone){
    vector<float> position = drone.getPosition();
    vector<float> velocity = drone.getVelocity();

    float vz = velocity[2];

    float newVz = vz + deceleration * dt;

    if (newVz < 0.0f)
        newVz = 0.0f;

    float newZ =
        position[2]
        + vz * dt
        + 0.5f * deceleration * dt * dt;

    drone.setAcceleration(
        0.0f,
        0.0f,
        deceleration
    );

    drone.setVelocity(
        velocity[0],
        velocity[1],
        newVz
    );

    drone.setPosition(
        position[0],
        position[1],
        newZ
    );
    cout << "[Deceleration] "
     << "z=" << position[2]
     << " vz=" << vz
     << " az=" << deceleration
     << " newVz=" << newVz
     << " newZ=" << newZ
     << endl;
}

//print
void MotionGenerator::printMotionGeneratorData(){
    cout<<"simulation time : "<<simulationDurationTime<<" s"<<endl;
    cout<<"dt : "<<dt<<" s"<<endl;
    cout<<"current time : "<<currentTime<<" s"<<endl;
}


//scenario

//lands after 12.77s
void MotionGenerator::takeoffHoverLandingScenario(DroneState& drone,float r, float p, float y, float altitude){
    //isDecelerationComputed = false;
    if(currentTime<=2){
        takeOff(drone);
    }
    if(!isDecelerationComputed && currentTime>2){
        computeDecelerationToAltitude(drone,altitude);
        cout << "[Deceleration] "
        << "z=" << drone.getPosition()[2]
        << " vz=" << drone.getVelocity()[2]
        << " a=" << deceleration
        << " time=" << decelerationTime
        << endl;

        isDecelerationComputed = true;
    }
    //decelerationTime=2.96513
    if(currentTime>2 && currentTime<=2+decelerationTime){
        decelerate(drone);
    }
    if(currentTime>2+decelerationTime && currentTime<=8){
        float progress = (currentTime - 2-decelerationTime) / (8-2-decelerationTime);
        float roll = r * progress;
        float pitch = p * progress;
        float yaw = y * progress;

        drone.setOrientation(roll, pitch, yaw);
    }
    if(currentTime>8 && currentTime<=14){
        hover(drone,r,p,y);
    }
    if(currentTime>14){
        landing(drone);
    }
    /*if(drone.getPosition()[2]==0 && currentTime>=10){
        return;
    }*/
}
//to modify
void MotionGenerator::linearMovementScenario(DroneState& drone,float r, float p, float y, float altitude){
    //isDecelerationComputed = false;
    if(currentTime<=2){
        takeOff(drone);
    }
    if(!isDecelerationComputed && currentTime>2){
        computeDecelerationToAltitude(drone, altitude);
        isDecelerationComputed = true;
        cout << "[Deceleration] "
        << "z=" << drone.getPosition()[2]
        << " vz=" << drone.getVelocity()[2]
        << " a=" << deceleration
        << " time=" << decelerationTime
        << endl;
    }//decelerationTime=2.96513
    if(currentTime>2 && currentTime<=2+decelerationTime){
        decelerate(drone);
    }
    if(currentTime>2+decelerationTime && currentTime<=8){
        float progress = (currentTime - 8.0f) / (8-2-decelerationTime);
        float roll = r * progress;
        float pitch = p * progress;
        float yaw = y * progress;

        drone.setOrientation(roll, pitch, yaw);
    }
    if(currentTime>8 && currentTime<=12){
        hover(drone,r,p,y);
    }
    if(currentTime>12 && currentTime<=16){
        // Transition progressive vers -30° de pitch
        float progress = (currentTime - 6.0f) / 4.0f;
        float pitch = -30.0f * progress;

        drone.setOrientation(0.0f, pitch, 0.0f);

        drone.setVelocity(0.0f, 0.0f, 0.0f);
    }
    if(currentTime>16 && currentTime<=19){
        // Translation with constant velocity of 5 m/s
        float vx = 5.0f;

        vector<float> position = drone.getPosition();

        position[0] += vx * dt;

        drone.setPosition(position[0],position[1],position[2]);
        drone.setVelocity(vx, 0.0f, 0.0f);
    }
    if(currentTime>20 && currentTime<=23){
        // Retour progressif de -30° vers 0°
        float progress = (currentTime - 15.0f) / 4.0f;
        float pitch = -30.0f * (1.0f - progress);

        drone.setOrientation(0.0f, pitch, 0.0f);

        drone.setVelocity(0.0f, 0.0f, 0.0f);
    }
    if(currentTime>23 && currentTime<=28){
        hover(drone,r,p,y);
    }
    if(currentTime>28){
        landing(drone);
    }
    /*if(drone.getPosition()[2]==0 && currentTime>23){
        return;
    }*/
}

void MotionGenerator::sinusoidalRollScenario(DroneState& drone,float amplitude, float frequency){
    if(currentTime<=2){
        takeOff(drone);
    }
    if(currentTime>2 && currentTime<10){
        sinusoidalRoll(drone,amplitude,frequency);
    }
    if(currentTime>=10){
        landing(drone);
    }
    if(drone.getPosition()[2]==0 && currentTime>=10){
        return;
    }
}

void MotionGenerator::sinusoidalPitchScenario(DroneState& drone,float amplitude, float frequency){
    if(currentTime<=2){
        takeOff(drone);
    }
    if(currentTime>2 && currentTime<10){
        sinusoidalPitch(drone,amplitude,frequency);
    }
    if(currentTime>=10){
        landing(drone);
    }
    if(drone.getPosition()[2]==0 && currentTime>=10){
        return;
    }
}

void MotionGenerator::rollAndPitchAndYawScenario(DroneState& drone,float rollAmplitude,float pitchAmplitude,float yawAmplitude, float frequency){
    if(currentTime<=2){
        takeOff(drone);
    }
    if(currentTime>2 && currentTime<10){
        rollAndPitchAndYaw(drone,rollAmplitude,pitchAmplitude,yawAmplitude,frequency);        
    }
    if(currentTime>=10){
        landing(drone);
    }
    if(drone.getPosition()[2]==0 && currentTime>=10){
        return;
    }
}

void MotionGenerator::constantYawScenario(DroneState& drone,float yawRate){
    if(currentTime<=2){
        takeOff(drone);
    }
    if(currentTime>2 && currentTime<10){
        constantYaw(drone,yawRate);
    }
    if(currentTime>=10){
        landing(drone);
    }
    if(drone.getPosition()[2]==0 && currentTime>=10){
        return;
    }
}

void MotionGenerator::squareScenario(DroneState& drone){
    if(currentTime<=2){
        takeOff(drone);
    }
    if(currentTime>2 && currentTime<=7){
        // Side 1 : +X
        float vx = 5.0f;
        vector<float> position = drone.getPosition();
        position[0] += vx * dt;

        drone.setPosition(position[0],position[1],position[2]);

        drone.setVelocity(vx, 0.0f, 0.0f);
        drone.setOrientation(0.0f, 0.0f, 0.0f);
    }
    if(currentTime>7 && currentTime<=12){
        // Side 2 : +Y
        float vy = 5.0f;

        vector<float> position = drone.getPosition();

        position[1] += vy * dt;

        drone.setPosition(position[0],position[1],position[2]);

        drone.setVelocity(0.0f, vy, 0.0f);
        drone.setOrientation(0.0f, 0.0f, -90.0f);
        
    }
    if(currentTime>12 && currentTime<=17){
        // Side 3 : -X
        float vx = -5.0f;

        vector<float> position = drone.getPosition();

        position[0] += vx * dt;

        drone.setPosition(position[0],position[1],position[2]);

        drone.setVelocity(vx, 0.0f, 0.0f);
        drone.setOrientation(0.0f, 0.0f, -180.0f);
    }
    if(currentTime>17 && currentTime<=22){
        // Side 4 : -Y
        float vy = -5.0f;

        vector<float> position = drone.getPosition();

        position[1] += vy * dt;

        drone.setPosition(position[0],position[1],position[2]);

        drone.setVelocity(0.0f, vy, 0.0f);
        drone.setOrientation(0.0f, 0.0f, 90.0f);
    }
    if(currentTime>22){
        landing(drone);
    }
    /*if(drone.getPosition()[2]==0 && currentTime>22){
        return;
    }*/
}

void MotionGenerator::rollPerturbationScenario(DroneState& drone,float perturbation){
    bool rollPerturbationApplied;
    // Phase 1 : stabilisation / vol stationnaire
    if (currentTime <= 2.0f){
        hover(drone, 0.0f, 0.0f, 0.0f);
        rollPerturbationApplied = false;
    }

    // Phase 2 : perturbation + récupération
    else if (currentTime <= 8.0f){
        if (!rollPerturbationApplied)
        {
            vector<float> orientation = drone.getOrientation();

            orientation[0] += perturbation;

            // Normalisation [-180°, +180°]
            if (orientation[0] > 180.0f)
                orientation[0] -= 360.0f;

            if (orientation[0] < -180.0f)
                orientation[0] += 360.0f;

            drone.setOrientation(
                orientation[0],
                orientation[1],
                orientation[2]
            );

            rollPerturbationApplied = true;
        }

        // Rien d'autre :
        // le contrôleur doit maintenant corriger la perturbation.
    }

    // Phase 3 : atterrissage
    else
    {
        landing(drone);
    }
}

void MotionGenerator::altitudePerturbationScenario(DroneState& drone,float altitudeDrop){
    bool altitudePerturbationApplied;
    // Phase 1 : décollage
    if (currentTime <= 2.0f)
    {
        takeOff(drone);
        altitudePerturbationApplied = false;
    }

    // Phase 2 : perturbation + récupération
    else if (currentTime <= 8.0f)
    {
        if (!altitudePerturbationApplied)
        {
            vector<float> position = drone.getPosition();

            position[2] -= altitudeDrop;

            if (position[2] < 0.0f)
                position[2] = 0.0f;

            drone.setPosition(
                position[0],
                position[1],
                position[2]
            );

            altitudePerturbationApplied = true;
        }

        // Le contrôleur récupère l'altitude.
    }

    // Phase 3 : atterrissage
    else{
        landing(drone);
    }
}