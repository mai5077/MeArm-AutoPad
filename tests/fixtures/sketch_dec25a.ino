#include <Servo.h>
Servo base, fArm, rArm, claw;

const int baseMin = 0;
const int baseMax = 180;
const int rArmMin = 0;
const int rArmMax = 180;
const int fArmMin = 0;
const int fArmMax = 120;
const int clawMin = 0;
const int clawMax = 100;

// ========== 新点位原样录入 ==========
int autoPoints[][4] = {
{90, 45, 90, 20},
{90, 64, 25, 20},
{77, 64, 25, 20},
{77, 80, 42, 20},
{77, 80, 42, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 99, 29, 70},
{123, 99, 29, 20},
{123, 64, 25, 20},
{77, 64, 25, 20},
{77, 94, 36, 20},
{77, 94, 36, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 86, 38, 70},
{123, 86, 38, 20},
{123, 64, 25, 20},
{77, 64, 25, 20},
{77, 105, 28, 20},
{77, 105, 28, 70},
{77, 45, 90, 70},
{123, 45, 90, 70},
{123, 74, 45, 70},
{123, 74, 45, 20},
{123, 64, 25, 20},
{90, 64, 25, 20},
{90, 45, 90, 20}
};

const int moveDelay = 25;
const int stepInterval = 600;
const int transitionDelay = 1000;
const int totalPoints = sizeof(autoPoints)/sizeof(autoPoints[0]);
const int transitionPos[4] = {90, 64, 25, 20};
const int initPos[4] = {90, 64, 25, 20};

bool isRunning = false;
int currentPoint = 0;
enum Mode {IDLE, AUTO, MANUAL};
Mode currentMode = IDLE;

void setup() {
  Serial.begin(9600);
  while (!Serial);
  delay(500);

  base.attach(11); delay(100);
  rArm.attach(10); delay(100);
  fArm.attach(9);  delay(100);
  claw.attach(6);  delay(100);

  moveToPos(initPos[0], initPos[1], initPos[2], initPos[3]);
  delay(500);

  Serial.println("=== MeArm 轨迹控制 ===");
  Serial.println("1:自动化  2:手动单步  3:终止回位");
  Serial.print("总点位数:"); Serial.println(totalPoints);
}

void loop() {
  if (Serial.available() > 0) {
    while (Serial.available() > 1) Serial.read();
    char cmd = Serial.read();
    handleSerialCmd(cmd);
  }

  if (currentMode == AUTO && isRunning) {
    static unsigned long lastStepTime = 0;
    if (millis() - lastStepTime >= stepInterval && currentPoint < totalPoints) {
      executeSinglePoint(currentPoint);
      currentPoint++;
      lastStepTime = millis();
      if (currentPoint >= totalPoints) {
        Serial.println("\n===全部点位执行完成===");
        currentMode = IDLE;
        isRunning = false;
        currentPoint = 0;
      }
    }
  }
}

void handleSerialCmd(char cmd) {
  switch(cmd) {
    case '1':
      if(isRunning){ Serial.println("已有程序运行，请输3终止"); return; }
      Serial.println("\n---启动自动化---");
      currentMode = AUTO;
      isRunning = true;
      currentPoint = 0;
      break;

    case '2':
      if(currentMode == AUTO){ Serial.println("自动化运行，请输3终止"); return; }
      if(!isRunning){
        Serial.println("\n---启动手动模式---");
        isRunning = true;
        currentMode = MANUAL;
        currentPoint = 0;
      }else{
        if(currentPoint < totalPoints){
          executeSinglePoint(currentPoint);
          currentPoint++;
          Serial.print("待执行点位:"); Serial.println(currentPoint+1);
          if(currentPoint >= totalPoints){
            Serial.println("\n===手动全部完成===");
            isRunning = false;
            currentMode = IDLE;
            currentPoint = 0;
          }
        }
      }
      break;

    case '3':
      Serial.println("\n---终止，执行回位流程---");
      isRunning = false;
      currentMode = IDLE;
      currentPoint = 0;

      Serial.println("移动到过渡点位 90,90,90,20");
      moveToPos(transitionPos[0],transitionPos[1],transitionPos[2],transitionPos[3]);
      Serial.print("停留 "); Serial.print(transitionDelay/1000.0); Serial.println(" s");
      delay(transitionDelay);

      Serial.println("移动到初始点位 90,90,90,20");
      moveToPos(initPos[0],initPos[1],initPos[2],initPos[3]);
      Serial.println("===已回到初始位置===");
      break;

    default:
      Serial.println("指令无效，可用 1 / 2 / 3");
  }
}

void executeSinglePoint(int pointIdx) {
  if(pointIdx >= totalPoints) return;
  Serial.print("\n点位 "); Serial.print(pointIdx+1);
  Serial.print("/"); Serial.print(totalPoints);
  Serial.print("  base="); Serial.print(autoPoints[pointIdx][0]);
  Serial.print(" rArm="); Serial.print(autoPoints[pointIdx][1]);
  Serial.print(" fArm="); Serial.print(autoPoints[pointIdx][2]);
  Serial.print(" claw="); Serial.println(autoPoints[pointIdx][3]);

  moveToPos(autoPoints[pointIdx][0], autoPoints[pointIdx][1],
            autoPoints[pointIdx][2], autoPoints[pointIdx][3]);
}

void moveToPos(int baseP, int rArmP, int fArmP, int clawP) {
  baseP = constrain(baseP, baseMin, baseMax);
  rArmP = constrain(rArmP, rArmMin, rArmMax);
  fArmP = constrain(fArmP, fArmMin, fArmMax);
  clawP = constrain(clawP, clawMin, clawMax);

  int fDelay = moveDelay;
  if(fArm.read()>60 && fArmP <=50) fDelay +=10;

  moveServo(base,'b',baseP,moveDelay);
  moveServo(rArm,'r',rArmP,moveDelay);
  moveServo(fArm,'f',fArmP,fDelay);
  moveServo(claw,'c',clawP,moveDelay);
}

void moveServo(Servo &s, char n, int to, int d) {
  int from = s.read();
  if(from <= to){
    for(int i=from;i<=to;i++){ s.write(i); delay(d); }
  }else{
    for(int i=from;i>=to;i--){ s.write(i); delay(d); }
  }
}