#include "Servo.h"
#include <cassert>
#include <iostream>

unsigned long simulation::clock = 0;
std::vector<std::tuple<unsigned long, int, int>> simulation::writes;
std::function<void()> simulation::advanceHook;
SimSerial Serial;

namespace original {
void moveToPos(int, int, int, int);
void moveServo(Servo &, char, int, int);
void handleSerialCmd(char);
void executeSinglePoint(int);
#include "fixtures/sketch_dec25a.ino"
}
namespace integrated {
#include "../firmware/MeArm_AutoPad/MeArm_AutoPad.ino"
}

static void resetIntegrated() {
    Serial.reset();
    simulation::clock = 0;
    simulation::writes.clear();
    simulation::advanceHook = nullptr;
    for (auto servo : integrated::axes) *servo = Servo();
    integrated::currentMode = integrated::IDLE;
    integrated::currentPoint = integrated::handAxis = 0;
    integrated::handAxis = -1;
    integrated::lastStepTime = 0;
    integrated::lineLength = 0;
    integrated::discardLine = false;
    integrated::setup();
}

static void send(const std::string &line) {
    Serial.enqueue(line);
    integrated::loop();
}

static void advance(unsigned long duration) {
    simulation::clock += duration;
    integrated::loop();
}

static void testOriginalSequence() {
    original::setup();
    Serial.enqueue("1");
    original::loop();
    for (int i = 1; i < original::totalPoints; i++) {
        simulation::clock += original::stepInterval;
        original::loop();
    }
    assert(original::currentMode == original::IDLE);
    Serial.enqueue("3");
    original::loop();
    auto originalWrites = simulation::writes;
    auto originalDuration = millis();

    resetIntegrated();
    send("1\n");
    for (int i = 1; i < integrated::totalPoints; i++) advance(integrated::stepInterval);
    assert(integrated::currentMode == integrated::IDLE);
    send("3\n");
    assert(millis() == originalDuration);
    assert(simulation::writes == originalWrites);
    std::cout << "PASS: startup, all 28 original points, exact servo writes/timing, and original return\n";
}

static void testSingleStepAndFraming() {
    resetIntegrated();
    auto size = simulation::writes.size();
    send("90,64,25,21\n");
    send("12\n");
    send(std::string(80, '8') + "1\n");
    assert(integrated::currentMode == integrated::IDLE);
    assert(simulation::writes.size() == size);
    send("@HEL");
    assert(Serial.output.str().find(",STATUS") == std::string::npos);
    send("LO\r\n");
    assert(Serial.output.str().find("@MEARM,1,IDLE,90,64,25,20,0,28,STATUS") != std::string::npos);

    send("2\n");
    assert(integrated::currentMode == integrated::STEP && integrated::currentPoint == 0);
    assert(simulation::writes.size() == size);
    send("2\n");
    assert(integrated::currentPoint == 1 && integrated::atPose(integrated::autoPoints[0]));
    send("3\n");
    assert(integrated::currentMode == integrated::IDLE && integrated::atPose(integrated::initPos));
    std::cout << "PASS: line framing, legacy single-step and return\n";
}

static void testHandoff() {
    resetIntegrated();
    send("@AUTO\n");
    assert(integrated::currentPoint == 1);
    bool enteredDuringAuto = false;
    simulation::advanceHook = [&]() {
        if (!enteredDuringAuto) {
            enteredDuringAuto = true;
            Serial.enqueue("@HAND\n@MOVE,90,64,25,21\n");
        }
    };
    advance(integrated::stepInterval);
    simulation::advanceHook = nullptr;
    assert(integrated::currentPoint == 2 && integrated::currentMode == integrated::AUTO);
    const auto returnStart = millis();
    integrated::loop();
    assert(millis() >= returnStart + integrated::transitionDelay);
    assert(integrated::currentMode == integrated::HAND && integrated::atPose(integrated::initPos));
    assert(integrated::handAxis == -1);
    auto transcript = Serial.output.str();
    auto waiting = transcript.find(",RETURNING\n");
    auto ready = transcript.find(",HAND_READY\n");
    assert(waiting != std::string::npos && ready != std::string::npos && waiting < ready);

    send("@MOVE,91,65,25,20\n");
    assert(integrated::handAxis == -1);
    send("@MOVE,90,64,151,20\n");
    assert(integrated::handAxis == -1);
    send("@MOVE,100,64,25,20\n");
    assert(integrated::base.read() == 91 && integrated::handAxis == 0);
    send("@HOLD\n");
    advance(2000);
    assert(integrated::base.read() == 91 && integrated::handAxis == -1);
    send("@MOVE,103,64,25,20\n");
    advance(integrated::HAND_TIMEOUT + 1);
    assert(integrated::base.read() == 92 && integrated::handAxis == -1);
    assert(Serial.output.str().find(",HAND_TIMEOUT\n") != std::string::npos);
    std::cout << "PASS: hand request waits for point and original return, rejects early input, HOLD and watchdog\n";
}

static void testEmptyReturn() {
    resetIntegrated();
    send("@HAND\n");
    auto size = simulation::writes.size();
    send("@HOME,A\n");
    assert(integrated::currentMode == integrated::HAND && simulation::writes.size() == size);
    assert(Serial.output.str().find(",ERR_RETURN_POSE\n") != std::string::npos);

    for (const auto &caseInfo : {std::make_pair("A", 0), std::make_pair("B", 25)}) {
        const int *point = integrated::autoPoints[caseInfo.second];
        for (byte i = 0; i < 4; ++i) integrated::axes[i]->write(point[i]);
        integrated::enterHand();
        send(std::string("@HOME,") + caseInfo.first + "\n");
        assert(integrated::currentMode == integrated::IDLE && integrated::atPose(integrated::initPos));
        assert(Serial.output.str().find(",HOME_DONE\n") != std::string::npos);
        assert(integrated::currentPoint == 0);
    }
    send("@AUTO\n");
    assert(integrated::currentMode == integrated::AUTO);
    std::cout << "PASS: both explicit return entries, rejects other poses, return stays idle until start\n";
}

int main() {
    testOriginalSequence();
    testSingleStepAndFraming();
    testHandoff();
    testEmptyReturn();
}
