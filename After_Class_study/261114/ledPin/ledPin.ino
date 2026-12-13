// LED 1초 간격 깜빡이기 (Arduino Uno, Tinkercad)
// 배선: D7 -> 220옴 저항 -> LED(+, 긴 다리) / LED(-, 짧은 다리) -> GND

const int ledPin = 7;
const unsigned long blinkMs = 1000;   // 켜짐 1초 + 꺼짐 1초 = 주기 2초


void setup() {
    pinMode(ledPin, OUTPUT);    // D7 을 출력으로 설정
}

void loop() {
    digitalWrite(ledPin, HIGH); // 5V 출력 -> LED 켜짐
    delay(blinkMs);
    digitalWrite(ledPin, LOW);  // 0V 출력 -> LED 꺼짐
    delay(blinkMs);
}
