#ifndef ICONTROLLER_HPP
#define ICONTROLLER_HPP

#include <vector>

class IController {
    // IController class implementation
    private:
        float integral_thrust;
        float integral_roll;
        float integral_pitch;
        float integral_yaw;

        float Ki_thrust;
        float Ki_pitch;
        float Ki_roll;
        float Ki_yaw;

    public:
        IController();
        IController(float t, float r, float p, float y);
        IController(float ki);
        ~IController();

        //getters
        float getThrust();
        float getRoll();
        float getPitch();
        float getYaw();

        float getThrustIntegral();
        float getRollIntegral();
        float getPitchIntegral();
        float getYawIntegral();

        //setters
        void setThrust(float t);
        void setRoll(float r);
        void setPitch(float p);
        void setYaw(float y);

        float computeThrust(float error,float dt);
        float computeRoll(float error,float dt);
        float computePitch(float error,float dt);
        float computeYaw(float error,float dt);

        //add reset
        void reset();
};

#endif // ICONTROLLER_HPP