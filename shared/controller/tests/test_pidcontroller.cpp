#define CATCH_CONFIG_MAIN
#include <vector>
#include "../../../external/Catch2/include/catch_amalgamated.hpp"
#include "../include/pidcontroller.hpp"


using namespace std;

/*TEST_CASE("PIDController implementation","[PIDController]"){
    PIDController pid;

    REQUIRE(pid.getThrust()==0);
    REQUIRE(pid.getRoll()==0);
    REQUIRE(pid.getPitch()==0);
    REQUIRE(pid.getYaw()==0);

    pid.setThrust(1);
    pid.setRoll(2);
    pid.setPitch(3);
    pid.setYaw(4);

    REQUIRE(pid.getThrust()==1);
    REQUIRE(pid.getRoll()==2);
    REQUIRE(pid.getPitch()==3);
    REQUIRE(pid.getYaw()==4);    
}

TEST_CASE("PID corrector","[PIDController]"){
    PIDController pid(2,4,5,6);
    
    REQUIRE(p.computeThrust(10)==20);
    REQUIRE(pid.computeRoll(10)==40);
    REQUIRE(pid.computePitch(10)==50);
    REQUIRE(pid.computeYaw(10)==60);

    REQUIRE(pid.computeThrust(0)==0);
    REQUIRE(pid.computeRoll(0)==0);
    REQUIRE(pid.computePitch(0)==0);
    REQUIRE(pid.computeYaw(0)==0);

}*/
