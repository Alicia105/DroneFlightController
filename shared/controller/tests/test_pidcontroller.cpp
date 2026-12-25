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
    float p=4;
    float y=5;

    float error=10;
    float derivativeError=100;
    float dt=0.1;

    PController p(t,r,p,y);
    IController i(t,r,p,y);
    DController d(t,r,p,y);

    PIDController pid(p,i,d);

    REQUIRE(pid.computeThrust(error,derivativeError,dt)==222);
    REQUIRE(pid.computeRoll(error,derivativeError,dt)==333);
    REQUIRE(pid.computePitch(error,derivativeError,dt)==444);
    REQUIRE(pid.computeYaw(error,derivativeError,dt)==555);
      
}

//UT-12 missing

//Groupe C
TEST_CASE("Several PID calls with constant error","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=3;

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

    REQUIRE(pid.getIController().getThrust()==12);
    REQUIRE(pid.getIController().getRoll()==12);
    REQUIRE(pid.getIController().getPitch()==12);
    REQUIRE(pid.getIController().getYaw()==12);
}
/*
TEST_CASE("Several PID calls with constant error","[PIDController]"){
    PIDController pid(2,3,4);
    float error=10;
    float derivativeError=100;
    float dt=0.1;
    int n=3;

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

    REQUIRE(pid.getIController().getThrust()==12);
    REQUIRE(pid.getIController().getRoll()==12);
    REQUIRE(pid.getIController().getPitch()==12);
    REQUIRE(pid.getIController().getYaw()==12);
}

*/


/*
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
*/