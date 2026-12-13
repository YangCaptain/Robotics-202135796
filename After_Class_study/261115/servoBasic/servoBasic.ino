// [ESP32] 서보 0도 <-> 180도 1초 간격 이동 (수업 제공 예제 servo_test 와 같은 동작)
// 배선: 서보 신호(주황) GPIO14, 전원(빨강) 5V, GND(갈색) GND
// 라이브러리: ESP32Servo

#include <ESP32Servo.h>

#define SERVO_PIN 14

Servo myServo;


void setup() {
    myServo.attach(SERVO_PIN);   // 50Hz 펄스 출력 시작
    myServo.write(0);
}

void loop() {
    myServo.write(0);
    delay(1000);
    myServo.write(180);          // 0 -> 180 을 한 번에 명령하면 서보가 낼 수 있는 최고 속도로 움직인다
    delay(1000);
}
