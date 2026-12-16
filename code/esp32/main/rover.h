#pragma once
#include "height.h"
#include "rover_gains.h"

namespace rover {
constexpr float dt=.002f, radius=.0325f, track=.184f;
constexpr float radians=6.283185307f/4096;
struct State {
    float angle, speed, pitch, rate, yaw, yawRate, roll, rollRate;
    float length[2], swing[2], dl[2], da[2];
    float distance, velocity, rod;
};

class Estimate {
    Balance aligned{};
    WheelHistory history{};
    float heading=0, lastGyro=0, lastEncoder=0, origin=0, rod0[2]{}, rodRate=0;
    float bias=0, gyroSum=0, wheelSum=0;
    unsigned turning=0, calm=0;
    bool running=false;
public:
    State state{};
    unsigned samples() const { return aligned.evaluations; }
    bool update(const Attitude &a,const Sample &sample,const Height &height,bool rolling,bool yawCommand);
};

class Reference {
    MotionRequest command{};
    float end=0, endYaw=0;
    float first=0, acceleration=0;
    bool joystick=false;
    float cruise=0;
public:
    float position=0, yaw=0, speed=0, rate=0;
    float path=0, velocity=0, feedforward=0, swing=0, tiltError=0;
    float inputSpeed() const { return command.mode==MOTION_VELOCITY ? command.linear : 0; }
    float inputTurn() const { return command.mode==MOTION_VELOCITY ? command.angular : 0; }
    void advance(const MotionRequest *input,uint32_t now,bool park);
    bool stopped() const { return speed==0 && rate==0; }
    unsigned age(uint32_t now) const {
        int32_t elapsed=now-command.stamp;
        return command.mode==MOTION_VELOCITY && elapsed>0 ? elapsed/1000 : 0;
    }
};

class Controller {
    Estimate sensors;
    Reference reference;
    float origin=0, integral=0, yawIntegral=0;
    float common=0, difference=0, gainPosition=0, gainPitch=0, gainI=0;
    bool saturated=false;
public:
    LegTargets legs{};
    void output(Sample &sample,bool steering,DriveStatus &status);
    bool feedback(const Sample &sent,const Attitude &imu,const Height &height,
                  bool folding,int elapsed,bool steering,bool park,DriveStatus &status);
    bool stopped() const { return reference.stopped() && fabsf(reference.velocity)<.001f; }
};
}
