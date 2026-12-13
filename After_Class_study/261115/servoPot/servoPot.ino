// [ESP32] 가변저항을 돌린 만큼 서보 각도 바꾸기
// 배선: 가변저항 양끝 3.3V / GND, 가운데 -> GPIO39 (ESP32 핀은 3.3V 까지만!)
//       서보 신호 GPIO14, 전원 5V, GND
// GPIO39 는 입력 전용 핀이고 ADC1 에 연결되어 있다 (Wi-Fi 를 켜도 쓸 수 있는 ADC)

#include <ESP32Servo.h>

#define SERVO_PIN 14
#define POT_PIN   39

Servo myServo;
int lastAngle = -1;


void setup() {
    myServo.attach(SERVO_PIN);
    analogReadResolution(12);       // ESP32 ADC 12bit: 0 ~ 4095 (기본값이지만 명시)
}

void loop() {
    int value = analogRead(POT_PIN);
    int angle = map(value, 0, 4095, 0, 180);

    // ADC 값이 조금씩 흔들려서 서보가 떨리므로 2도 이상 바뀔 때만 움직인다
    if (lastAngle < 0 || abs(angle - lastAngle) >= 2) {
        myServo.write(angle);
        lastAngle = angle;
    }

    // 서보는 20ms(50Hz)마다 한 번 펄스를 받으므로 그보다 빨리 명령할 필요가 없다
    delay(20);
}
