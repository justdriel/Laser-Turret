#include <Servo.h>

Servo servoX;

const int servoXPin = 9;
const int laserPin  = 7;

int angleX = 90;

void setup() {
  servoX.attach(servoXPin);
  servoX.write(angleX);
  pinMode(laserPin, OUTPUT);
  digitalWrite(laserPin, LOW);
  Serial.begin(9600);
  Serial.println("READY");
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    int comma1 = input.indexOf(',');
    int comma2 = input.lastIndexOf(',');
    if (comma1 > 0 && comma2 > comma1) {
      int newX  = input.substring(0, comma1).toInt();
      int laser = input.substring(comma2 + 1).toInt();
      angleX = constrain(newX, 0, 180);
      servoX.write(angleX);
      digitalWrite(laserPin, laser ? HIGH : LOW);
    }
  }
}