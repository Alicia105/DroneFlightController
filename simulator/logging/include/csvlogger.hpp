#ifndef CSVLOGGER_HPP
#define CSVLOGGER_HPP

#include <iostream>
#include <fstream>

typedef struct LogData{   int iteration;
    float time;

    float desired_z;
    float estimated_z;
    float error_z;

    float desired_vz;
    float estimated_vz;
    float error_vz;

    float desired_wx;
    float estimated_wx;
    float error_wx;

    float desired_wy;
    float estimated_wy;
    float error_wy;

    float desired_wz;
    float estimated_wz;
    float error_wz;

    float p_output_thrust;
    float p_output_roll;
    float p_output_pitch;
    float p_output_yaw;

    float i_output_thrust;
    float i_output_roll;
    float i_output_pitch;
    float i_output_yaw;

    float d_output_thrust;
    float d_output_roll;
    float d_output_pitch;
    float d_output_yaw;

    float pid_output_thrust;
    float pid_output_roll;
    float pid_output_pitch;
    float pid_output_yaw;

    float az;

}LogData;

std::ofstream createFile(bool p,bool i,bool d);

void printHeader(std::ofstream& f);

void printLine(std::ofstream& f,LogData& l);

LogData createLogData(int iteration,float time,float desired_z,float estimated_z,float error_z,
    float desired_vz,float estimated_vz,float error_vz,
    float desired_wx,float estimated_wx,float error_wx,
    float desired_wy,float estimated_wy,float error_wy,
    float desired_wz,float estimated_wz,float error_wz,
    float p_output_thrust,float p_output_roll,float p_output_pitch,float p_output_yaw,
    float i_output_thrust,float i_output_roll,float i_output_pitch,float i_output_yaw,
    float d_output_thrust,float d_output_roll,float d_output_pitch, float d_output_yaw,
    float pid_output_thrust,float pid_output_roll,float pid_output_pitch,float pid_output_yaw,
    float az);


#endif //CSVLOGGER_HPP