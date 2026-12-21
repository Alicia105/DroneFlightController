#include "../include/dronestate.hpp"
#include "../include/dronedynamics.hpp"
#include "../../controller/include/motorcommand.hpp"

using namespace std;

DroneDynamics::DroneDynamics(float thrustGain,float rollGain,float pitchGain,float yawGain):thrustGain(thrustGain),rollGain(rollGain),pitchGain(pitchGain),yawGain(yawGain){}

DroneDynamics::~DroneDynamics(){}

void DroneDynamics::update(DroneState& drone,const MotorCommand& commands,float dt){
    float thrust,roll,pitch,yaw;

    thrust=(commands.motor1+commands.motor2+commands.motor3+commands.motor4)/4;
    roll=(commands.motor1+commands.motor4-2*thrust)/2;
    pitch=(commands.motor1+commands.motor2-2*thrust)/2;
    yaw=(commands.motor1+commands.motor3-2*thrust)/2;

    vector<float> position=drone.getPosition();
    vector<float> velocity=drone.getVelocity();
    vector<float> acceleration=drone.getAcceleration();

    vector<float> orientation=drone.getOrientation();
    vector<float> angularVel=drone.getAngularVelocity();
    
    float ax,ay,az;
    float vx,vy,vz;
    float x,y,z;

    ax=0;
    ay=0;
    az=thrustGain*thrust;

    vx=velocity[0]+ax*dt;
    vy=velocity[1]+ay*dt;
    vz=velocity[2]+az*dt;

    x=position[0]+velocity[0]*dt+0.5f*ax*dt*dt;
    y=position[1]+velocity[1]*dt+0.5f*ay*dt*dt;
    z=position[2]+velocity[2]*dt+0.5f*az*dt*dt;

    float awx,awy,awz;
    float wx,wy,wz;
    float ox,oy,oz;

    awx=rollGain*roll;
    awy=pitchGain*pitch;
    awz=yawGain*yaw;

    wx=angularVel[0]+awx*dt;
    wy=angularVel[1]+awy*dt;
    wz=angularVel[2]+awz*dt;

    ox=orientation[0]+angularVel[0]*dt+0.5f*awx*dt*dt;
    oy=orientation[1]+angularVel[1]*dt+0.5f*awy*dt*dt;
    oz=orientation[2]+angularVel[2]*dt+0.5f*awz*dt*dt;

    drone.setAcceleration(ax,ay,az);
    drone.setVelocity(vx,vy,vz);
    drone.setPosition(x,y,z);

    drone.setAngularAcceleration(awx,awy,awz);
    drone.setAngularVelocity(wx,wy,wz);
    drone.setOrientation(ox,oy,oz);
    cout <<"[in DroneDynamics update()] : Thrust = " << thrust
     << " | Thrust gain = " << thrustGain
     << " | Az = " << az << endl;

}
