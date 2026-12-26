#define CATCH_CONFIG_MAIN
#include <vector>
#include "../../../external/Catch2/include/catch_amalgamated.hpp"
#include "../include/pidcontroller.hpp"


using namespace std;

//Groupe D
TEST_CASE("PIDController default constructor","[PIDController]"){
    PIDController pid;

    REQUIRE(pid.getPController().getThrust()==0);
    REQUIRE(pid.getPController().getRoll()==0);
    REQUIRE(pid.getPController().getPitch()==0);
    REQUIRE(pid.getPController().getYaw()==0);

    REQUIRE(pid.getIController().getThrust()==0);
    REQUIRE(pid.getIController().getRoll()==0);
    REQUIRE(pid.getIController().getPitch()==0);
    REQUIRE(pid.getIController().getYaw()==0);

    REQUIRE(pid.getDController().getThrust()==0);
    REQUIRE(pid.getDController().getRoll()==0);
    REQUIRE(pid.getDController().getPitch()==0);
    REQUIRE(pid.getDController().getYaw()==0);

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==true);
    REQUIRE(pid.isDActive()==true);

}

TEST_CASE("PIDController with unique gain for each Controller","[PIDController]"){
    float Kp=1;
    float Ki=2;
    float Kd=3;
    PIDController pid(Kp,Ki,Kd);

    REQUIRE(pid.getPController().getThrust()==Kp);
    REQUIRE(pid.getPController().getRoll()==Kp);
    REQUIRE(pid.getPController().getPitch()==Kp);
    REQUIRE(pid.getPController().getYaw()==Kp);

    REQUIRE(pid.getIController().getThrust()==Ki);
    REQUIRE(pid.getIController().getRoll()==Ki);
    REQUIRE(pid.getIController().getPitch()==Ki);
    REQUIRE(pid.getIController().getYaw()==Ki);

    REQUIRE(pid.getDController().getThrust()==Kd);
    REQUIRE(pid.getDController().getRoll()==Kd);
    REQUIRE(pid.getDController().getPitch()==Kd);
    REQUIRE(pid.getDController().getYaw()==Kd);   
}

TEST_CASE("PIDController with pre-existing controllers","[PIDController]"){
    float Kp=1;
    float Ki=2;
    float Kd=3;

    PController p(Kp);
    IController i(Ki);
    DController d(Kd);

    PIDController pid(p,i,d);

    REQUIRE(pid.getPController().getThrust()==Kp);
    REQUIRE(pid.getPController().getRoll()==Kp);
    REQUIRE(pid.getPController().getPitch()==Kp);
    REQUIRE(pid.getPController().getYaw()==Kp);

    REQUIRE(pid.getIController().getThrust()==Ki);
    REQUIRE(pid.getIController().getRoll()==Ki);
    REQUIRE(pid.getIController().getPitch()==Ki);
    REQUIRE(pid.getIController().getYaw()==Ki);

    REQUIRE(pid.getDController().getThrust()==Kd);
    REQUIRE(pid.getDController().getRoll()==Kd);
    REQUIRE(pid.getDController().getPitch()==Kd);
    REQUIRE(pid.getDController().getYaw()==Kd);

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==true);
    REQUIRE(pid.isDActive()==true);
      
}

TEST_CASE("PIDController gains modification","[PIDController]"){
    PIDController pid;
    float t=2;
    float r=3;
    float p=4;
    float y=5;

    pid.setPController(t,r,p,y);
    pid.setIController(t,r,p,y);
    pid.setDController(t,r,p,y);

    REQUIRE(pid.getPController().getThrust()==t);
    REQUIRE(pid.getPController().getRoll()==r);
    REQUIRE(pid.getPController().getPitch()==p);
    REQUIRE(pid.getPController().getYaw()==y);

    REQUIRE(pid.getIController().getThrust()==t);
    REQUIRE(pid.getIController().getRoll()==r);
    REQUIRE(pid.getIController().getPitch()==p);
    REQUIRE(pid.getIController().getYaw()==y);

    REQUIRE(pid.getDController().getThrust()==t);
    REQUIRE(pid.getDController().getRoll()==r);
    REQUIRE(pid.getDController().getPitch()==p);
    REQUIRE(pid.getDController().getYaw()==y);

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==true);
    REQUIRE(pid.isDActive()==true);

}

//Groupe A
TEST_CASE("PIDController with only PController activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(true,false,false);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==false);
    REQUIRE(pid.isDActive()==false);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==20);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==20);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==20);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==20);

    error=-10;
    derivativeError=-100;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-20);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-20);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-20);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-20);

}

TEST_CASE("PIDController with only IController activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(false,true,false);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==false);
    REQUIRE(pid.isIActive()==true);
    REQUIRE(pid.isDActive()==false);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==3);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==3);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==3);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==3);

    error=-10;
    derivativeError=-100;
    dt=0.1;
    pid.reset();

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-3);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-3);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-3);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-3);

}

TEST_CASE("PIDController with only DController activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(false,false,true);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==false);
    REQUIRE(pid.isIActive()==false);
    REQUIRE(pid.isDActive()==true);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==400);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==400);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==400);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==400);

    error=-10;
    derivativeError=-100;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-400);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-400);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-400);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-400);

}

TEST_CASE("PIDController fully activated","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==423);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==423);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==423);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==423);

    error=-10;
    derivativeError=-100;
    pid.reset();

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-423);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-423);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-423);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-423);

}

TEST_CASE("PIDController with only P+I Controllers activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(true,true,false);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==true);
    REQUIRE(pid.isDActive()==false);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==23);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==23);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==23);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==23);

    error=-10;
    derivativeError=-100;
    pid.reset();
    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-23);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-23);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-23);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-23);

}

TEST_CASE("PIDController with only P+D Controllers activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(true,false,true);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==true);
    REQUIRE(pid.isIActive()==false);
    REQUIRE(pid.isDActive()==true);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==420);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==420);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==420);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==420);

    error=-10;
    derivativeError=-100;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==-420);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==-420);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==-420);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==-420);

}

TEST_CASE("PIDController with no Controllers activated","[PIDController]"){
    PIDController pid(2,3,4);
    pid.initializeControllers(false,false,false);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.isPActive()==false);
    REQUIRE(pid.isIActive()==false);
    REQUIRE(pid.isDActive()==false);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==0);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==0);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==0);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==0);

}

//Groupe B
TEST_CASE("Contribution of P Controller is zero","[PIDController]"){
    PIDController pid(0,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==403);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==403);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==403);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==403);

    REQUIRE(pid.getPController().getThrust()==0);
    REQUIRE(pid.getPController().getRoll()==0);
    REQUIRE(pid.getPController().getPitch()==0);
    REQUIRE(pid.getPController().getYaw()==0);

}

TEST_CASE("Contribution of I Controller is zero","[PIDController]"){
    PIDController pid(2,0,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==420);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==420);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==420);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==420);

    REQUIRE(pid.getIController().getThrust()==0);
    REQUIRE(pid.getIController().getRoll()==0);
    REQUIRE(pid.getIController().getPitch()==0);
    REQUIRE(pid.getIController().getYaw()==0);

}

TEST_CASE("Contribution of D Controller is zero","[PIDController]"){
    PIDController pid(2,3,0);
    float error=10;
    float derivativeError=100;
    float dt=0.1;

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==23);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==23);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==23);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==23);

    REQUIRE(pid.getDController().getThrust()==0);
    REQUIRE(pid.getDController().getRoll()==0);
    REQUIRE(pid.getDController().getPitch()==0);
    REQUIRE(pid.getDController().getYaw()==0);

}

TEST_CASE("PIDController with one gain per axis","[PIDController]"){
    float t=2;
    float r=3;
    float pitch=4;
    float y=5;

    float error=10;
    float derivativeError=100;
    float dt=0.1;

    PController p(t,r,pitch,y);
    IController i(t,r,pitch,y);
    DController d(t,r,pitch,y);

    PIDController pid(p,i,d);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==222);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==333);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==444);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==555);
      
}

TEST_CASE("UT-12 : Different gains for each axis", "[PIDController]")
{
    PIDController controller;
    controller.setPController(1.0f, 2.0f, 3.0f, 4.0f);
    controller.initializeControllers(true, false, false);

    REQUIRE(controller.computeThrust(2.0f, 0.0f, 0.1f) == Catch::Approx(2.0f));
    REQUIRE(controller.computeRoll(2.0f, 0.0f, 0.1f) == Catch::Approx(4.0f));
    REQUIRE(controller.computePitch(2.0f, 0.0f, 0.1f) == Catch::Approx(6.0f));
    REQUIRE(controller.computeYaw(2.0f, 0.0f, 0.1f) == Catch::Approx(8.0f));
}

//Groupe C
TEST_CASE("Several PID calls with constant error","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=4;

    for(int j=0;j<n;j++){
        pid.computeThrust(error,derivativeError,dt);
        pid.computeRoll(error,derivativeError,dt);
        pid.computePitch(error,derivativeError,dt);
        pid.computeYaw(error,derivativeError,dt);

    }

    REQUIRE(pid.getIController().getThrustIntegral()==4);
    REQUIRE(pid.getIController().getRollIntegral()==4);
    REQUIRE(pid.getIController().getPitchIntegral()==4);
    REQUIRE(pid.getIController().getYawIntegral()==4);

    REQUIRE(pid.getIController().computeThrust(error,dt)==15);
    REQUIRE(pid.getIController().computeRoll(error,dt)==15);
    REQUIRE(pid.getIController().computePitch(error,dt)==15);
    REQUIRE(pid.getIController().computeYaw(error,dt)==15);
}

TEST_CASE("UT-14 : Integral remains unchanged when error becomes zero", "[PIDController]")
{
    PIDController controller(0.0f, 2.0f, 0.0f);
    controller.initializeControllers(false, true, false);

    float firstOutput = controller.computeThrust(3.0f, 0.0f, 0.1f);
    float secondOutput = controller.computeThrust(0.0f, 0.0f, 0.1f);

    REQUIRE(firstOutput == Catch::Approx(0.6f));
    REQUIRE(secondOutput == Catch::Approx(0.6f));
}


TEST_CASE("UT-15 : Positive and negative errors compensate each other", "[PIDController]")
{
    PIDController controller(0.0f, 2.0f, 0.0f);
    controller.initializeControllers(false, true, false);

    float firstOutput = controller.computeThrust(3.0f, 0.0f, 0.1f);
    float secondOutput = controller.computeThrust(3.0f, 0.0f, 0.1f);
    float thirdOutput = controller.computeThrust(-3.0f, 0.0f, 0.1f);

    REQUIRE(firstOutput == Catch::Approx(0.6f));
    REQUIRE(secondOutput == Catch::Approx(1.2f));
    REQUIRE(thirdOutput == Catch::Approx(0.6f));
}


TEST_CASE("UT-16 : Integral correctly accounts for variable dt", "[PIDController]")
{
    PIDController controller(0.0f, 2.0f, 0.0f);
    controller.initializeControllers(false, true, false);

    float firstOutput = controller.computeThrust(2.0f, 0.0f, 0.1f);
    float secondOutput = controller.computeThrust(2.0f, 0.0f, 0.2f);
    float thirdOutput = controller.computeThrust(2.0f, 0.0f, 0.05f);

    REQUIRE(firstOutput == Catch::Approx(0.4f));
    REQUIRE(secondOutput == Catch::Approx(1.2f));
    REQUIRE(thirdOutput == Catch::Approx(1.4f));
}


TEST_CASE("Integral reset","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=4;

    for(int j=0;j<n;j++){
        pid.computeThrust(error,derivativeError,dt);
        pid.computeRoll(error,derivativeError,dt);
        pid.computePitch(error,derivativeError,dt);
        pid.computeYaw(error,derivativeError,dt);

    }

    pid.reset();

    REQUIRE(pid.getIController().getThrustIntegral()==0);
    REQUIRE(pid.getIController().getRollIntegral()==0);
    REQUIRE(pid.getIController().getPitchIntegral()==0);
    REQUIRE(pid.getIController().getYawIntegral()==0);

}

TEST_CASE("Integral consistency when IController toggled","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=4;

    for(int j=0;j<n;j++){
        pid.computeThrust(error,derivativeError,dt);
        pid.computeRoll(error,derivativeError,dt);
        pid.computePitch(error,derivativeError,dt);
        pid.computeYaw(error,derivativeError,dt);

    }
    pid.initializeControllers(true,false,true);

    REQUIRE(pid.getIController().getThrustIntegral()==4);
    REQUIRE(pid.getIController().getRollIntegral()==4);
    REQUIRE(pid.getIController().getPitchIntegral()==4);
    REQUIRE(pid.getIController().getYawIntegral()==4);

    pid.initializeControllers(true,true,true);

    REQUIRE(pid.getIController().getThrustIntegral()==4);
    REQUIRE(pid.getIController().getRollIntegral()==4);
    REQUIRE(pid.getIController().getPitchIntegral()==4);
    REQUIRE(pid.getIController().getYawIntegral()==4);

}

TEST_CASE("Integral reset after IController desactivated","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=4;

    for(int j=0;j<n;j++){
        pid.computeThrust(error,derivativeError,dt);
        pid.computeRoll(error,derivativeError,dt);
        pid.computePitch(error,derivativeError,dt);
        pid.computeYaw(error,derivativeError,dt);

    }
    pid.initializeControllers(true,false,true);
    
    REQUIRE(pid.getIController().getThrustIntegral()==4);
    REQUIRE(pid.getIController().getRollIntegral()==4);
    REQUIRE(pid.getIController().getPitchIntegral()==4);
    REQUIRE(pid.getIController().getYawIntegral()==4);

    pid.reset();
    error=0;

    REQUIRE(pid.getIController().getThrustIntegral()==0);
    REQUIRE(pid.getIController().getRollIntegral()==0);
    REQUIRE(pid.getIController().getPitchIntegral()==0);
    REQUIRE(pid.getIController().getYawIntegral()==0);

}
