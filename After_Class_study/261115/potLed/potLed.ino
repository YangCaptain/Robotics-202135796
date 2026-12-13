// [Uno] 가변저항으로 LED 밝기 조절 (ADC -> PWM)
// 배선(Tinkercad 사진 기준)
//   가변저항 양끝 5V / GND, 가운데(와이퍼) -> A2
//   D9(~ 표시 PWM 핀) -> 220옴 -> LED(+) / LED(-) -> GND

const int potPin = A2;
const int ledPin = 9;
const unsigned long printMs = 100;  // 시리얼은 0.1초마다만 출력 (너무 빠르면 읽기 힘듦)

unsigned long lastPrint = 0;


void setup() {
    pinMode(ledPin, OUTPUT);
    Serial.begin(115200);
}

void loop() {
    int value = analogRead(potPin);                 // Uno ADC 10bit: 0 ~ 1023 (0 ~ 5V)
    int brightness = map(value, 0, 1023, 0, 255);   // PWM 8bit: 0 ~ 255 (듀티 0 ~ 100%)
    analogWrite(ledPin, brightness);

    if (millis() - lastPrint >= printMs) {
        lastPrint = millis();
        Serial.print("ADC: ");
        Serial.print(value);
        Serial.print(" -> PWM: ");
        Serial.println(brightness);
    }

    delay(10);
}
