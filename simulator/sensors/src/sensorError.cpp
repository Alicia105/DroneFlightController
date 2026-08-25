#include <iostream>
#include "../include/gaussianNoise.hpp"
#include "../include/sensorError.hpp"

using namespace std;

SensorError::SensorError(float mean,float sigma,float b): noise(mean,sigma),bias(b){
    isActive =true;
}

SensorError::~SensorError(){}

bool SensorError::getActivity(){
    return isActive;
}

void SensorError::setActivity(bool status){
    isActive = status;
}

void SensorError::configure(float mean,float sigma,float bias){
    noise.configure(mean,sigma);
    this->bias = bias;
}

float SensorError::apply(float rawValue){
    if(isActive){
        return rawValue+bias+noise.sample();
    }
    return rawValue;
}