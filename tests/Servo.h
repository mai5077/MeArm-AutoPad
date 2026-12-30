#pragma once

#include <cstdint>
#include <cstdlib>
#include <deque>
#include <functional>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

using byte = uint8_t;
struct __FlashStringHelper;
#define F(text) reinterpret_cast<const __FlashStringHelper *>(text)

namespace simulation {
extern unsigned long clock;
extern std::vector<std::tuple<unsigned long, int, int>> writes;
extern std::function<void()> advanceHook;
}

inline unsigned long millis() { return simulation::clock; }

inline void delay(unsigned long amount) {
    simulation::clock += amount;
    if (simulation::advanceHook) simulation::advanceHook();
}

template <typename T>
T constrain(T value, T lower, T upper) {
    return value < lower ? lower : value > upper ? upper : value;
}

class Servo {
public:
    void attach(int pin) { pin_ = pin; }
    int read() const { return angle_; }
    void write(int angle) {
        angle_ = angle;
        simulation::writes.emplace_back(millis(), pin_, angle);
    }

private:
    int pin_ = -1;
    int angle_ = 90;
};

struct SimSerial {
    std::deque<char> input;
    std::ostringstream output;
    void begin(unsigned long) {}
    explicit operator bool() const { return true; }
    int available() const { return int(input.size()); }
    int read() {
        char value = input.front();
        input.pop_front();
        return static_cast<unsigned char>(value);
    }
    void enqueue(const std::string &text) {
        input.insert(input.end(), text.begin(), text.end());
    }
    void reset() {
        input.clear();
        output.str("");
        output.clear();
    }
    void print(const __FlashStringHelper *text) {
        output << reinterpret_cast<const char *>(text);
    }
    template <typename T> void print(T value) { output << value; }
    template <typename T> void println(T value) { print(value); output << '\n'; }
};
extern SimSerial Serial;
