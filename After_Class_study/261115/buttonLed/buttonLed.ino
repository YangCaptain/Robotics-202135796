// [Uno] 버튼을 누르고 있는 동안 LED 켜기
// 배선(Tinkercad 사진 기준)
//   버튼 한쪽 5V, 반대쪽 D2 + 풀다운 저항 -> GND
//   D7 -> 220옴 -> LED(+) / LED(-) -> GND
// 원래 코드는 INPUT_PULLUP 이었는데 회로에는 외부 풀다운이 있어서 INPUT 으로 바꿨다.

const int ledPin = 7;
const int buttonPin = 2;


void setup() {
    pinMode(ledPin, OUTPUT);
    pinMode(buttonPin, INPUT);
}

void loop() {
    if (digitalRead(buttonPin) == HIGH) {   // 누르면 5V -> HIGH
        digitalWrite(ledPin, HIGH);
    } else {
        digitalWrite(ledPin, LOW);
    }
}
