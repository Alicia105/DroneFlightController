#define CATCH_CONFIG_MAIN
#include <vector>
#include "../../../external/Catch2/include/catch_amalgamated.hpp"
#include "../include/icontroller.hpp"


using namespace std;

TEST_CASE("IController implementation","[IController]"){
    IController i;

    REQUIRE(i.getThrust()==0);
    REQUIRE(i.getRoll()==0);
    REQUIRE(i.getPitch()==0);
    REQUIRE(i.getYaw()==0);

    i.setThrust(1);
    i.setRoll(2);
    i.setPitch(3);
    i.setYaw(4);

    REQUIRE(i.getThrust()==1);
    REQUIRE(i.getRoll()==2);
    REQUIRE(i.getPitch()==3);
    REQUIRE(i.getYaw()==4);
    
    REQUIRE(i.getThrustIntegral()==0);
    REQUIRE(i.getRollIntegral()==0);
    REQUIRE(i.getPitchIntegral()==0);
    REQUIRE(i.getYawIntegral()==0);
}

TEST_CASE("Integral corrector","[IController]"){
    IController i(2,4,5,6);
    float dt=1;
    
    REQUIRE(i.computeThrust(10,dt)==20);
    REQUIRE(i.computeRoll(10,dt)==40);
    REQUIRE(i.computePitch(10,dt)==50);
    REQUIRE(i.computeYaw(10,dt)==60);

    REQUIRE(i.computeThrust(0,dt)==20);
    REQUIRE(i.computeRoll(0,dt)==40);
    REQUIRE(i.computePitch(0,dt)==50);
    REQUIRE(i.computeYaw(0,dt)==60);

}


TEST_CASE("Integral corrector with unique gain","[IController]"){
    IController i(2);
    float dt=0.1;
    
    REQUIRE(i.computeThrust(10,dt)==2);
    REQUIRE(i.computeRoll(10,dt)==2);
    REQUIRE(i.computePitch(10,dt)==2);
    REQUIRE(i.computeYaw(10,dt)==2);

    REQUIRE(i.computeThrust(0,dt)==2);
    REQUIRE(i.computeRoll(0,dt)==2);
    REQUIRE(i.computePitch(0,dt)==2);
    REQUIRE(i.computeYaw(0,dt)==2);

}

TEST_CASE("Integral corrector computation","[IController]"){
    IController i(2);
    float dt=0.1;
    
    REQUIRE(i.computeThrust(100,dt)==20);
    REQUIRE(i.computeRoll(100,dt)==20);
    REQUIRE(i.computePitch(100,dt)==20);
    REQUIRE(i.computeYaw(100,dt)==20);

}

TEST_CASE("Integral error computation over time","[IController]"){
    IController i(2,3,4,5);
    float dt=0.1;
    int n=4;
    
    for(int j=0;j<n;j++){
        i.computeThrust(10,dt);
        i.computeRoll(20,dt);
        i.computePitch(30,dt);
        i.computeYaw(40,dt);

    }

    REQUIRE(i.getThrustIntegral()==10*n*dt);//4
    REQUIRE(i.getRollIntegral()==20*n*dt);//8
    REQUIRE(i.getPitchIntegral()==30*n*dt);//12
    REQUIRE(i.getYawIntegral()==40*n*dt);//16

    REQUIRE(i.computeThrust(10,0)==8);
    REQUIRE(i.computeRoll(20,0)==24);
    REQUIRE(i.computePitch(30,0)==48);
    REQUIRE(i.computeYaw(40,0)==80);

}

TEST_CASE("Integral corrector reset","[IController]"){
    IController i(2);
    float dt=0.1;
    
    i.computeThrust(10,dt);
    i.computeRoll(10,dt);
    i.computePitch(10,dt);
    i.computeYaw(10,dt);

    i.reset();

    REQUIRE(i.getThrustIntegral()==0);
    REQUIRE(i.getRollIntegral()==0);
    REQUIRE(i.getPitchIntegral()==0);
    REQUIRE(i.getYawIntegral()==0);

}