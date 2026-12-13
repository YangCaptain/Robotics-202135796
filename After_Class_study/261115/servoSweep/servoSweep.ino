// [ESP32] 서보 0도 -> 180도 -> 0도 부드럽게 왕복
// 배선: servoBasic 과 같음 (신호 GPIO14)
// 1도씩 10ms 간격으로 움직이므로 한쪽 방향에 약 1.8초 걸린다

#include <ESP32Servo.h>

#define SERVO_PIN 14
#define STEP_MS   10

Servo myServo;


void setup() {
    myServo.attach(SERVO_PIN);
    myServo.write(0);
}

void loop() {
    for (int angle = 0; angle <= 180; angle++) {
        myServo.write(angle);
        delay(STEP_MS);
    }

    for (int angle = 180; angle >= 0; angle--) {
        myServo.write(angle);
        delay(STEP_MS);
    }
}
