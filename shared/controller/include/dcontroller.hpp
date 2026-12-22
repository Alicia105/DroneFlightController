#ifndef DCONTROLLER_HPP
#define DCONTROLLER_HPP

#include <vector>

class DController {
    // DController class implementation
    private:
        float Kd_thrust;
        float Kd_pitch;
        float Kd_roll;
        float Kd_yaw;

    public:
        DController();
        DController(float t, float r, float p, float y);
        DController(float kd);
        ~DController();

        //getters
        float getThrust();
        float getRoll();
        float getPitch();
        float getYaw();

        //setters
        void setThrust(float t);
        void setRoll(float r);
        void setPitch(float p);
        void setYaw(float y);

        float computeThrust(float derivativeError);
        float computeRoll(float derivativeError);
        float computePitch(float derivativeError);
        float computeYaw(float derivativeError);
};


#endif // DCONTROLLER_HPP