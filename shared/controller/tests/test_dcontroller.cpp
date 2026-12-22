#define CATCH_CONFIG_MAIN
#include <vector>
#include "../../../external/Catch2/include/catch_amalgamated.hpp"
#include "../include/dcontroller.hpp"


using namespace std;

TEST_CASE("DController implementation","[DController]"){
    DController d;

    REQUIRE(d.getThrust()==0);
    REQUIRE(d.getRoll()==0);
    REQUIRE(d.getPitch()==0);
    REQUIRE(d.getYaw()==0);

    d.setThrust(1);
    d.setRoll(2);
    d.setPitch(3);
    d.setYaw(4);

    REQUIRE(d.getThrust()==1);
    REQUIRE(d.getRoll()==2);
    REQUIRE(d.getPitch()==3);
    REQUIRE(d.getYaw()==4);    
}

TEST_CASE("Derivative corrector computation","[DController]"){
    DController d(2,4,5,6);
    
    REQUIRE(d.computeThrust(10)==20);
    REQUIRE(d.computeRoll(10)==40);
    REQUIRE(d.computePitch(10)==50);
    REQUIRE(d.computeYaw(10)==60);

    REQUIRE(d.computeThrust(0)==0);
    REQUIRE(d.computeRoll(0)==0);
    REQUIRE(d.computePitch(0)==0);
    REQUIRE(d.computeYaw(0)==0);

}

TEST_CASE("Derivative corrector with unique gain","[DController]"){
    DController d(2);
    
    REQUIRE(d.computeThrust(10)==20);
    REQUIRE(d.computeRoll(10)==20);
    REQUIRE(d.computePitch(10)==20);
    REQUIRE(d.computeYaw(10)==20);

    REQUIRE(d.computeThrust(0)==0);
    REQUIRE(d.computeRoll(0)==0);
    REQUIRE(d.computePitch(0)==0);
    REQUIRE(d.computeYaw(0)==0);

}