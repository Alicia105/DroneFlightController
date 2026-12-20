#define CATCH_CONFIG_MAIN
#include "../../../external/Catch2/include/catch_amalgamated.hpp"
#include "../../../simulator/sensors/include/accelerometer.hpp"
#include "../include/dronestate.hpp"
#include "../include/dronedynamics.hpp"

using Catch::Matchers::WithinAbs;
using namespace std;

// Initialise un DroneState avec toutes ses grandeurs à zéro
void initializeDrone(DroneState& drone){
    drone.setPosition(0, 0, 0);
    drone.setVelocity(0, 0, 0);
    drone.setAcceleration(0, 0, 0);

    drone.setOrientation(0, 0, 0);
    drone.setAngularVelocity(0, 0, 0);
    drone.setAngularAcceleration(0, 0, 0);
}

// Compare deux valeurs flottantes
/*bool approximatelyEqual(float actual, float expected){
    return fabs(actual - expected) < 0.0001f;
}*/


TEST_CASE("Collective Thrust","[Drone dynamics]"){
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);
    const float dt = 0.1f;

    DroneState drone;
    initializeDrone(drone);

    MotorCommand commands{10, 10, 10, 10};

    dynamics.update(drone, commands, dt);
    
    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);
    
}

TEST_CASE("Angular acceleration around Ox(roll) (awx)","[Drone dynamics]"){
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);
    const float dt = 0.1f;

    DroneState drone;
    initializeDrone(drone);

    MotorCommand commands{10, -10, -10, 10};

    dynamics.update(drone, commands, dt);
    
    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getAngularAcceleration()[0]==20);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);
    
}

TEST_CASE("Angular acceleration around Oy(pitch) (awy)","[Drone dynamics]"){
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);
    const float dt = 0.1f;

    DroneState drone;
    initializeDrone(drone);

    MotorCommand commands{10, 10, -10, -10};

    dynamics.update(drone, commands, dt);
    
    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==30);
    REQUIRE(drone.getAngularAcceleration()[2]==0);
    
}

TEST_CASE("Angular acceleration around Oz(yaw) (awz)","[Drone dynamics]"){
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);
    const float dt = 0.1f;

    DroneState drone;
    initializeDrone(drone);

    MotorCommand commands{10, -10, 10, -10};

    dynamics.update(drone, commands, dt);
    
    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==40);
    
}

TEST_CASE("Velocity conservation","[Drone dynamics]"){
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);
    const float dt = 0.1f;

    DroneState drone;
    initializeDrone(drone);

    MotorCommand commands{0,0,0,0};

    dynamics.update(drone, commands, dt);
    
    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);
    
}

TEST_CASE("Constant Acceleration","[Drone dynamics]"){
    DroneState drone;
    initializeDrone(drone);
    const float dt = 0.1f;
    MotorCommand commands{10, 10, 10, 10};
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);

    dynamics.update(drone, commands, dt);
    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==1);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.05,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    dynamics.update(drone, commands, dt);
    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==2);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.2,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    dynamics.update(drone, commands, dt);
    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==3);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.45,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

}

TEST_CASE("Zero Command After Acceleration","[Drone dynamics]"){
    DroneState drone;
    initializeDrone(drone);
    const float dt = 0.1f;
    MotorCommand commands{10, 10, 10, 10};
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);

    dynamics.update(drone, commands, dt);

    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==1);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.05,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    dynamics.update(drone, commands, dt);

    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==2);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.2,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    MotorCommand zeroCommands{0, 0, 0, 0};
    dynamics.update(drone, zeroCommands, dt);

    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getVelocity()[2]==2);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.4,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    dynamics.update(drone, zeroCommands, dt);

    REQUIRE(drone.getAcceleration()[2]==0);
    REQUIRE(drone.getVelocity()[2]==2);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.6,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

}

TEST_CASE("Opposite Acceleration","[Drone dynamics]"){
    DroneState drone;
    initializeDrone(drone);
    const float dt = 0.1f;
    MotorCommand positiveCommands{10, 10, 10, 10};
    DroneDynamics dynamics(1.0f, 2.0f, 3.0f, 4.0f);

    for(int i = 0; i < 3; i++){
        dynamics.update(drone, positiveCommands, dt);
    }

    REQUIRE(drone.getAcceleration()[2]==10);
    REQUIRE(drone.getVelocity()[2]==3);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.45,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);

    MotorCommand negativeCommands{-10, -10, -10, -10};

    for(int i = 0; i < 4; i++){
        dynamics.update(drone, negativeCommands, dt);
    }
    REQUIRE(drone.getAcceleration()[2]==-10);
    REQUIRE(drone.getVelocity()[2]==-1);
    REQUIRE_THAT(drone.getPosition()[2],WithinAbs(0.85,1e-6));

    REQUIRE(drone.getAngularAcceleration()[0]==0);
    REQUIRE(drone.getAngularAcceleration()[1]==0);
    REQUIRE(drone.getAngularAcceleration()[2]==0);
    
}