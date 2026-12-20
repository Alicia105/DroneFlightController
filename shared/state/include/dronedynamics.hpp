#ifndef DRONEDYNAMICS_HPP
#define DRONEDYNAMICS_HPP

#include "dronestate.hpp"
#include "../../controller/include/motorcommand.hpp"

class DroneDynamics{
    private:
        float thrustGain;
        float rollGain;
        float pitchGain;
        float yawGain;

    public:
        DroneDynamics(float thrustGain,float rollGain,float pitchGain,float yawGain);
        ~DroneDynamics();
        void update(DroneState& drone,const MotorCommand& commands,float dt);

};

#endif // DRONEDYNAMICS_HPP