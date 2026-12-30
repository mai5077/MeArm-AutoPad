#include <Servo.h>

Servo motor;

void setup() {
  Serial.begin(9600);
  Serial.println(F("Ready. Send c to center the unloaded servo on D11."));
}

void loop() {
  if (Serial.read() == 'c') {
    if (!motor.attached()) motor.attach(11);
    motor.writeMicroseconds(1500);
    Serial.println(F("D11: 1500 us sent"));
  }
}
