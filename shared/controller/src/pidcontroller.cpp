#include <iostream>
#include "../include/pidcontroller.hpp"

PIDController::PIDController():p(),i(),d(){
    isPinit=true;
    isIinit=true;
    isDinit=true;
}

PIDController::PIDController(float Kp, float Ki, float Kd): p(Kp), i(Ki),d(Kd){
    isPinit=true;
    isIinit=true;
    isDinit=true;
}

PIDController::PIDController(PController& pc,IController& ic,DController& dc):p(pc), i(ic),d(dc){
    isPinit=true;
    isIinit=true;
    isDinit=true;
}

PIDController::~PIDController(){}

//getters
PController PIDController::getPController(){
    return p;
}

IController PIDController::getIController(){
    return i;
}

DController PIDController::getDController(){
    return d;
}

bool PIDController::isPActive(){return isPinit;}
bool PIDController::isIActive(){return isIinit;}
bool PIDController::isDActive(){return isDinit;}


//setters

void PIDController::setPController(float t, float r, float pitch, float y){
    p.setThrust(t);
    p.setRoll(r);
    p.setPitch(pitch);
    p.setYaw(y);
}

void PIDController::setIController(float t, float r, float pitch, float y){
    i.setThrust(t);
    i.setRoll(r);
    i.setPitch(pitch);
    i.setYaw(y);
}

void PIDController::setDController(float t, float r, float pitch, float y){
    d.setThrust(t);
    d.setRoll(r);
    d.setPitch(pitch);
    d.setYaw(y);
}

//functions

void PIDController::initializeControllers(bool a,bool b,bool c){
    isPinit=a;
    isIinit=b;
    isDinit=c;
}

float PIDController::computeThrust(float error, float derivativeError, float dt){
    float thrust=0;
    if(isPinit){
        thrust+=p.computeThrust(error);
    }
    if(isIinit){
        thrust+=i.computeThrust(error,dt);
    }
    if(isDinit){
        thrust+=d.computeThrust(derivativeError);
    }
    return thrust;
}

float PIDController::computeRoll(float error, float derivativeError, float dt){
    float roll=0;
    if(isPinit){
        roll+=p.computeRoll(error);
    }
    if(isIinit){
        roll+=i.computeRoll(error,dt);
    }
    if(isDinit){
        roll+=d.computeRoll(derivativeError);
    }
    return roll;
}

float PIDController::computePitch(float error, float derivativeError, float dt){
    float pitch=0;
    if(isPinit){
        pitch+=p.computePitch(error);
    }
    if(isIinit){
        pitch+=i.computePitch(error,dt);
    }
    if(isDinit){
        pitch+=d.computePitch(derivativeError);
    }
    return pitch;
}

float PIDController::computeYaw(float error, float derivativeError, float dt){
    float yaw=0;

    if(isPinit){
        yaw+=p.computeYaw(error);
    }
    if(isIinit){
        yaw+=i.computeYaw(error,dt);
    }
    if(isDinit){
        yaw+=d.computeYaw(derivativeError);
    }
    return yaw;
}

void PIDController::reset(){
    i.reset();
}
