// Bluetooth manual control + true grid-based Flood Fill automatic mode.
// Adapted from the original MazeBot firmware and earlier flood-fill prototype.
// Arduino-ESP32 3.x; ESP32 board with Bluetooth Classic (SPP).
#include <Arduino.h>
#include "BluetoothSerial.h"
#include "FloodFill.h"

BluetoothSerial SerialBT;

// Original TB6612 connections, PWM and motion constants.
constexpr int AIN1=26, AIN2=27, PWMA=14;
constexpr int BIN1=32, BIN2=33, PWMB=25, STBY=13;
constexpr int PWM_FREQ=1000, PWM_RES=8, SPEED=150;
constexpr unsigned TIME_PER_INCH=50, TURN_TIME=320;

// Earlier Micromouse ultrasonic connections.
constexpr int F_TRIG=5, F_ECHO=18;
constexpr int L_TRIG=19, L_ECHO=21, R_TRIG=22, R_ECHO=23;
constexpr int WALL_DIST_CM=12;
constexpr float CELL_CM=16.0f;
// For a 16 cm cell, 50 ms/inch gives approximately 315 ms.
constexpr unsigned CELL_TIME=unsigned(CELL_CM/2.54f*TIME_PER_INCH+0.5f);
constexpr unsigned MANUAL_TIMEOUT_MS=800;

// Keep false until the actual wiring, motor directions, one-cell
// travel time and turn angle have been calibrated safely.
constexpr bool ENABLE_MOTION=false;

enum class Mode { Idle, Manual, Auto };
Mode mode=Mode::Idle;
FloodFill maze;
FloodFill::Cell pos={0,0};
const FloodFill::Cell goal={3,3};
int facing=FloodFill::North;
bool pwmReady=false, btReady=false;
unsigned long lastManualCmd=0, generation=0;
unsigned autoSteps=0;

void status(const char *message) {
    Serial.println(message);
    if (btReady && SerialBT.hasClient()) SerialBT.println(message);
}
void stopMotor() {
    // De-energize bridge first, even if PWM configuration failed.
    digitalWrite(STBY,LOW);
    if (pwmReady) { ledcWrite(PWMA,0); ledcWrite(PWMB,0); }
}
void idle(const char *message) {
    stopMotor();
    mode=Mode::Idle;
    ++generation;
    status(message);
}
bool setMotor(int left,int right) {
    if (!pwmReady || !ENABLE_MOTION) return false;
    digitalWrite(STBY,LOW);
    digitalWrite(AIN1,left>=0?HIGH:LOW);
    digitalWrite(AIN2,left>=0?LOW:HIGH);
    digitalWrite(BIN1,right>=0?HIGH:LOW);
    digitalWrite(BIN2,right>=0?LOW:HIGH);
    bool a=ledcWrite(PWMA,constrain(abs(left),0,255));
    bool b=ledcWrite(PWMB,constrain(abs(right),0,255));
    if (!a || !b) { idle("PWM error"); return false; }
    digitalWrite(STBY,HIGH);
    return true;
}

void startAuto() {
    // User must manually place the bot at the starting cell facing North.
    stopMotor();
    maze.reset();
    pos={0,0};
    facing=FloodFill::North;
    autoSteps=0;
    mode=Mode::Auto;
    ++generation;
    status("AUTO FLOOD FILL: start (0,0), facing North, goal (3,3)");
    if (!ENABLE_MOTION) status("DRY RUN: motors disabled");
}
void handleBluetooth() {
    if (!btReady || !SerialBT.hasClient()) {
        if (mode!=Mode::Idle) idle("Bluetooth disconnected: stopped");
        return;
    }
    while (SerialBT.available()) {
        char cmd=char(SerialBT.read());
        if (cmd=='A') {
            if (mode!=Mode::Auto) startAuto();
            continue;
        }
        if (cmd=='S') { idle("STOP"); continue; }
        if (cmd!='F' && cmd!='B' && cmd!='L' && cmd!='R') continue;

        // Manual drive overrides a running automatic step.
        if (mode==Mode::Auto) { stopMotor(); ++generation; }
        mode=Mode::Manual;
        lastManualCmd=millis();
        if (!ENABLE_MOTION) { idle("Dry run: manual motion disabled"); continue; }
        switch(cmd) {
            case 'F': setMotor(SPEED,SPEED); break;
            case 'B': setMotor(-SPEED,-SPEED); break;
            case 'L': setMotor(-SPEED,SPEED); break;
            case 'R': setMotor(SPEED,-SPEED); break;
        }
    }
    // App must repeat manual movement commands while held.
    if (mode==Mode::Manual && millis()-lastManualCmd>=MANUAL_TIMEOUT_MS)
        idle("Manual command expired: stopped");
}

// An epoch prevents an interrupted automatic action from continuing after
// the operator issues a new command, including a fresh A command.
bool autoStill(unsigned long epoch) {
    handleBluetooth();
    return mode==Mode::Auto && generation==epoch;
}
bool autoWait(unsigned long epoch,unsigned duration) {
    unsigned long began=millis();
    while (millis()-began<duration) {
        if (!autoStill(epoch)) return false;
        delay(5);
    }
    return autoStill(epoch);
}
bool autoMotion(unsigned long epoch,int left,int right,unsigned duration) {
    if (!autoStill(epoch) || !setMotor(left,right)) return false;
    if (!autoWait(epoch,duration)) return false; // override already handled
    stopMotor();
    return autoWait(epoch,120); // stop and settle, while listening for commands
}
int readUltra(int trig,int echo) {
    digitalWrite(trig,LOW); delayMicroseconds(2);
    digitalWrite(trig,HIGH); delayMicroseconds(10);
    digitalWrite(trig,LOW);
    unsigned long us=pulseIn(echo,HIGH,30000);
    if (!us) return -1;
    return int(us*0.0343f/2.0f);
}
bool sample(unsigned long epoch,int trig,int echo,int &result) {
    if (!autoStill(epoch)) return false;
    result=readUltra(trig,echo); // sampled only when stationary
    if (!autoStill(epoch)) return false;
    if (result<0) { idle("Invalid ultrasonic echo: stopped"); return false; }
    return autoWait(epoch,60); // separate ultrasonic pings
}
void rememberWall(int direction,int centimetres) {
    if (centimetres<WALL_DIST_CM) maze.setWall(pos,direction);
}
bool turnTo(unsigned long epoch,int next) {
    int diff=(next-facing+4)%4;
    if (diff==1 && !autoMotion(epoch,SPEED,-SPEED,TURN_TIME)) return false;
    if (diff==3 && !autoMotion(epoch,-SPEED,SPEED,TURN_TIME)) return false;
    if (diff==2 && !autoMotion(epoch,SPEED,-SPEED,2*TURN_TIME)) return false;
    facing=next;
    return true;
}
void updateAuto() {
    unsigned long epoch=generation;
    if (!autoStill(epoch)) return;
    if (pos.x==goal.x && pos.y==goal.y) { idle("GOAL REACHED"); return; }
    if (autoSteps>=512) { idle("Step limit reached; check pose and maze."); return; }

    int f,l,r;
    if (!sample(epoch,F_TRIG,F_ECHO,f) ||
        !sample(epoch,L_TRIG,L_ECHO,l) ||
        !sample(epoch,R_TRIG,R_ECHO,r)) return;

    rememberWall(facing,f);
    rememberWall((facing+3)%4,l);
    rememberWall((facing+1)%4,r);
    maze.recompute(goal);
    int next=maze.nextDirection(pos,facing);
    if (next<0) { idle("No reachable route"); return; }
    Serial.printf("Cell (%d,%d), F/L/R %d/%d/%d cm, next=%d, cost=%d\n",
                  pos.x,pos.y,f,l,r,next,maze.distance(pos));
    if (btReady && SerialBT.hasClient())
        SerialBT.printf("Cell (%d,%d), next=%d, cost=%d\n",pos.x,pos.y,next,maze.distance(pos));

    if (!ENABLE_MOTION) { idle("Dry run complete: no movement"); return; }
    if (!turnTo(epoch,next)) return;

    // Recheck the new forward direction from rest.
    int front;
    if (!sample(epoch,F_TRIG,F_ECHO,front)) return;
    rememberWall(facing,front);
    ++autoSteps;
    if (maze.blocked(pos,facing)) return; // plan again with newly found wall
    if (!autoMotion(epoch,SPEED,SPEED,CELL_TIME)) return;
    pos=FloodFill::neighbor(pos,facing); // open-loop estimated pose
    if (!FloodFill::inside(pos)) { idle("Pose out of bounds"); return; }
    if (pos.x==goal.x && pos.y==goal.y) idle("GOAL REACHED");
}
void setup() {
    Serial.begin(115200);
    pinMode(STBY,OUTPUT); digitalWrite(STBY,LOW);
    pinMode(AIN1,OUTPUT); pinMode(AIN2,OUTPUT);
    pinMode(BIN1,OUTPUT); pinMode(BIN2,OUTPUT);
    pinMode(F_TRIG,OUTPUT); pinMode(F_ECHO,INPUT);
    pinMode(L_TRIG,OUTPUT); pinMode(L_ECHO,INPUT);
    pinMode(R_TRIG,OUTPUT); pinMode(R_ECHO,INPUT);
    bool a=ledcAttach(PWMA,PWM_FREQ,PWM_RES);
    bool b=ledcAttach(PWMB,PWM_FREQ,PWM_RES);
    pwmReady=a && b;
    stopMotor();
    if (!pwmReady) { Serial.println("PWM initialization failed"); return; }
    btReady=SerialBT.begin("MazeBot");
    if (!btReady) { Serial.println("Bluetooth initialization failed"); return; }
    status("Ready: F B L R S A");
    if (!ENABLE_MOTION) status("DRY RUN: motors disabled until calibrated");
}
void loop() {
    handleBluetooth();
    if (mode==Mode::Auto) updateAuto();
    delay(5);
}
