#ifndef PIDCONTROLLER_HPP
#define PIDCONTROLLER_HPP

#include <vector>
#include "../include/pcontroller.hpp"
#include "../include/icontroller.hpp"
#include "../include/dcontroller.hpp"

class PIDController {
    // PIDController class implementation
    private:
       PController p;
       IController i;
       DController d;

       bool isPinit;
       bool isIinit;
       bool isDinit;

    public:
        PIDController();
        PIDController(float Kp, float Ki, float Kd);
        PIDController(PController& pc,IController& ic,DController& dc);
        ~PIDController();

        //getters

        PController getPController();
        IController getIController();
        DController getDController();
        
        bool isPActive();
        bool isIActive();
        bool isDActive();

        //setters
        void setPController(float t, float r, float pitch, float y);
        void setIController(float t, float r, float pitch, float y);
        void setDController(float t, float r, float pitch, float y);

        //functions
        void initializeControllers(bool a,bool b,bool c);

        float computeThrust(float error, float derivativeError, float dt);
        float computeRoll(float error, float derivativeError, float dt);
        float computePitch(float error, float derivativeError, float dt);
        float computeYaw(float error, float derivativeError, float dt);

        void reset();
};


#endif // PIDCONTROLLER_HPP