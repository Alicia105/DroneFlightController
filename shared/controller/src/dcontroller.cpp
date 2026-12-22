#include <iostream>
#include "../include/dcontroller.hpp"

DController::DController(){
    Kd_thrust = 0;
    Kd_roll = 0;
    Kd_pitch = 0;
    Kd_yaw = 0;
}

DController::DController(float t, float r, float p, float y){
    Kd_thrust = t;
    Kd_roll = r;
    Kd_pitch = p;
    Kd_yaw = y;
}

DController::DController(float kd){
    Kd_thrust = kd;
    Kd_roll = kd;
    Kd_pitch = kd;
    Kd_yaw = kd;
}

DController::~DController(){}

//getters
float DController::getThrust(){
    return Kd_thrust;
}

float DController::getRoll(){
    return Kd_roll;
}

float DController::getPitch(){
    return Kd_pitch;
}

float DController::getYaw(){
    return Kd_yaw;
}

//setters
void DController::setThrust(float t){
    Kd_thrust = t;
}

void DController::setRoll(float r){
    Kd_roll = r;
}

void DController::setPitch(float p){
    Kd_pitch = p;
}

void DController::setYaw(float y){
    Kd_yaw = y;
}


float DController::computeThrust(float derivativeError){
    return Kd_thrust * derivativeError;
}

float DController::computeRoll(float derivativeError){
    return Kd_roll * derivativeError;
}

float DController::computePitch(float derivativeError){
    return Kd_pitch * derivativeError;
}

float DController::computeYaw(float derivativeError){
    return Kd_yaw * derivativeError;
}