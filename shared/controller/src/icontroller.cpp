#include <iostream>
#include "../include/icontroller.hpp"

IController::IController(){
    Ki_thrust = 0;
    Ki_roll = 0;
    Ki_pitch = 0;
    Ki_yaw = 0;
    
    integral_thrust = 0;
    integral_roll = 0;
    integral_pitch = 0;
    integral_yaw = 0;
}

IController::IController(float t, float r, float p, float y){
    Ki_thrust = t;
    Ki_roll = r;
    Ki_pitch = p;
    Ki_yaw = y;

    integral_thrust = 0;
    integral_roll = 0;
    integral_pitch = 0;
    integral_yaw = 0;
}

IController::IController(float ki){
    Ki_thrust = ki;
    Ki_roll = ki;
    Ki_pitch = ki;
    Ki_yaw = ki;

    integral_thrust = 0;
    integral_roll = 0;
    integral_pitch = 0;
    integral_yaw = 0;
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

float IController::getThrustIntegral(){
    return integral_thrust;
}

float IController::getRollIntegral(){
    return integral_roll;    
}

float IController::getPitchIntegral(){
    return integral_pitch;
}

float IController::getYawIntegral(){
    return integral_yaw;
}

//setters
void IController::setThrust(float t){
    Ki_thrust = t;
}

void IController::setRoll(float r){
    Ki_roll = r;
}

void IController::setPitch(float pgain){
    Ki_pitch = pgain;
}

void IController::setYaw(float y){
    Ki_yaw = y;
}


float IController::computeThrust(float error,float dt){
    integral_thrust+=error*dt;
    return Ki_thrust * integral_thrust;
}

float IController::computeRoll(float error, float dt){
    integral_roll+=error*dt;
    return Ki_roll * integral_roll;
}

float IController::computePitch(float error, float dt){
    integral_pitch+=error*dt;
    return Ki_pitch * integral_pitch;
}

float IController::computeYaw(float error, float dt){
    integral_yaw+=error*dt;
    return Ki_yaw * integral_yaw;
}

void IController::reset(){
    integral_thrust = 0;
    integral_roll = 0;
    integral_pitch = 0;
    integral_yaw = 0;
}

