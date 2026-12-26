#include <iostream>
#include <fstream>
#include <ctime>
#include <string>
#include <bits/stdc++.h>
#include <filesystem>
#include "../include/csvlogger.hpp"

using namespace std;

ofstream createFile(bool p,bool i,bool d){
    filesystem::path directory("../data");

    if (!filesystem::exists(directory)){
        filesystem::create_directories(directory);
    }

    string s = (directory / "simulation_").string();

    if(p){
        s+="P";
    }
    if(i){
        s+="I";
    }
    if(d){
        s+="D";
    }
    s+="_";

    time_t timestamp = time(nullptr);
    struct tm datetime;

    if (localtime_s(&datetime, &timestamp) != 0) {
        cerr << "ERROR: localtime_s() failed"<<endl;
    }

    char output[50];
    size_t count = strftime(output, sizeof(output), "%d-%m-%Y_%H-%M-%S", &datetime);
    if (count == 0) {
        cerr << "ERROR: strftime() failed"<<endl;
    }

    s+=string(output)+ ".csv";

    ofstream f(s.c_str());

    if(!f){
        cout << "ERREUR: Impossible d'ouvrir le fichier." << endl;
    }
    else{
        cout<<"File ''"<<s<<"'' was successfully created"<<endl;
    }

    return f;
}

void printHeader(ofstream& f){
    if(f){
        //Tout est OK, on peut utiliser le fichier
    
        f<<"iteration,"
        <<"time,"

        <<"desired_z,"
        <<"estimated_z,"
        <<"error_z,"

        <<"desired_vz,"
        <<"estimated_vz,"
        <<"error_vz,"

        <<"desired_wx,"
        <<"estimated_wx,"
        <<"error_wx,"

        <<"desired_wy,"
        <<"estimated_wy,"
        <<"error_wy,"

        <<"desired_wz,"
        <<"estimated_wz,"
        <<"error_wz,"

        <<"p_output_thrust,"
        <<"p_output_roll,"
        <<"p_output_pitch,"
        <<"p_output_yaw,"

        <<"i_output_thrust,"
        <<"i_output_roll,"
        <<"i_output_pitch,"
        <<"i_output_yaw,"

        <<"d_output_thrust,"
        <<"d_output_roll,"
        <<"d_output_pitch,"
        <<"d_output_yaw,"

        <<"pid_output_thrust,"
        <<"pid_output_roll,"
        <<"pid_output_pitch,"
        <<"pid_output_yaw,"

        <<"az"<<endl;
    }
    else{
        cout << "ERREUR: Impossible d'ouvrir le fichier." << endl;
    }
}

void printLine(ofstream& f,LogData& l){
    if(f){
        f<<l.iteration<<","
        <<l.time<<","

        <<l.desired_z<<","
        <<l.estimated_z<<","
        <<l.error_z<<","

        <<l.desired_vz<<","
        <<l.estimated_vz<<","
        <<l.error_vz<<","

        <<l.desired_wx<<","
        <<l.estimated_wx<<","
        <<l.error_wx<<","

        <<l.desired_wy<<","
        <<l.estimated_wy<<","
        <<l.error_wy<<","

        <<l.desired_wz<<","
        <<l.estimated_wz<<","
        <<l.error_wz<<","

        <<l.p_output_thrust<<","
        <<l.p_output_roll<<","
        <<l.p_output_pitch<<","
        <<l.p_output_yaw<<","

        <<l.i_output_thrust<<","
        <<l.i_output_roll<<","
        <<l.i_output_pitch<<","
        <<l.i_output_yaw<<","

        <<l.d_output_thrust<<","
        <<l.d_output_roll<<","
        <<l.d_output_pitch<<","
        <<l.d_output_yaw<<","

        <<l.pid_output_thrust<<","
        <<l.pid_output_roll<<","
        <<l.pid_output_pitch<<","
        <<l.pid_output_yaw<<","
        <<l.az<<endl;
    }
    else{
        cout << "ERREUR: Impossible d'ouvrir le fichier." << endl;
    }

}

LogData createLogData(int iteration,float time,float desired_z,float estimated_z,float error_z,
    float desired_vz,float estimated_vz,float error_vz,
    float desired_wx,float estimated_wx,float error_wx,
    float desired_wy,float estimated_wy,float error_wy,
    float desired_wz,float estimated_wz,float error_wz,
    float p_output_thrust,float p_output_roll,float p_output_pitch,float p_output_yaw,
    float i_output_thrust,float i_output_roll,float i_output_pitch,float i_output_yaw,
    float d_output_thrust,float d_output_roll,float d_output_pitch, float d_output_yaw,
    float pid_output_thrust,float pid_output_roll,float pid_output_pitch,float pid_output_yaw,
    float az)
{
    LogData l{};
    l.iteration=iteration;
    l.time=time;

    l.desired_z=desired_z;
    l.estimated_z=estimated_z;
    l.error_z=error_z;

    l.desired_vz=desired_vz;
    l.estimated_vz=estimated_vz;
    l.error_vz=error_vz;

    l.desired_wx=desired_wx;
    l.estimated_wx=estimated_wx;
    l.error_wx=error_wx;

    l.desired_wy=desired_wy;
    l.estimated_wy=estimated_wy;
    l.error_wy=error_wy;

    l.desired_wz=desired_wz;
    l.estimated_wz=estimated_wz;
    l.error_wz=error_wz;

    l.p_output_thrust=p_output_thrust;
    l.p_output_roll=p_output_roll;
    l.p_output_pitch=p_output_pitch;
    l.p_output_yaw=p_output_yaw;

    l.i_output_thrust=i_output_thrust;
    l.i_output_roll=i_output_roll;
    l.i_output_pitch=i_output_pitch;
    l.i_output_yaw=i_output_yaw;

    l.d_output_thrust=d_output_thrust;
    l.d_output_roll=d_output_roll;
    l.d_output_pitch=d_output_pitch;
    l.d_output_yaw=d_output_yaw;

    l.pid_output_thrust=pid_output_thrust;
    l.pid_output_roll=pid_output_roll;
    l.pid_output_pitch=pid_output_pitch;
    l.pid_output_yaw=pid_output_yaw;

    l.az=az;
    return l;
}