#include <iostream>
#include "../include/icontroller.hpp"

IController::IController(){
    Ki_thrust = 0;
    Ki_roll = 0;
    Ki_pitch = 0;
    Ki_yaw = 0;
}

IController::IController(float t, float r, float p, float y){
    Ki_thrust = t;
    Ki_roll = r;
    Ki_pitch = p;
    Ki_yaw = y;
}

IController::IController(float ki){
    Ki_thrust = ki;
    Ki_roll = ki;
    Ki_pitch = ki;
    Ki_yaw = ki;
}

IController::~IController(){}

//getters
float IController::getThrust(){
    return Ki_thrust;
}

float IController::getRoll(){
    return Ki_roll;
}

float IController::getPitch(){
    return Ki_pitch;
}

float IController::getYaw(){
    return Ki_yaw;
}

//setters
void IController::setThrust(float t){
    Ki_thrust = t;
}

void IController::setRoll(float r){
    Ki_roll = r;
}

void IController::setPitch(float i){
    Ki_pitch = p;
}

void IController::setYaw(float y){
    Ki_yaw = y;
}


float IController::computeThrust(float error,float dt){
    return Ki_thrust * error;
}

float IController::computeRoll(float error, float dt){
    return Ki_roll * error;
}

float IController::computePitch(float error, float dt){
    return Ki_pitch * error;
}

float IController::computeYaw(float error, float dt){
    return Ki_yaw * error;
}

void IController::reset(){}

