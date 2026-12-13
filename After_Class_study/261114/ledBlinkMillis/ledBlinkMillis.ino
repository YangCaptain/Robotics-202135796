// delay() 없이 LED 깜빡이기 (millis 사용)
// ledPin.ino 와 회로, 동작(1초 켜짐 / 1초 꺼짐)은 같다.
// delay() 는 기다리는 동안 아무것도 못 하지만, 이 방식은 loop 가 계속 돌기 때문에
// 버튼 읽기나 시리얼 출력 같은 다른 일을 같이 할 수 있다.

const int ledPin = 7;
const unsigned long blinkMs = 1000;

bool ledOn = true;
unsigned long lastToggle = 0;


void setup() {
    pinMode(ledPin, OUTPUT);
    digitalWrite(ledPin, HIGH);    // ledPin.ino 처럼 켜진 상태로 시작
    lastToggle = millis();
}

void loop() {
    unsigned long now = millis();

    // 마지막으로 바꾼 뒤 1초가 지났으면 상태를 뒤집는다
    // (now - lastToggle 형태로 빼야 millis 가 약 49일 뒤 0으로 돌아가도 맞게 계산된다)
    if (now - lastToggle >= blinkMs) {
        lastToggle += blinkMs;    // now 를 넣지 않고 주기만큼 더해서 오차가 쌓이지 않게 함
        ledOn = !ledOn;
        digitalWrite(ledPin, ledOn ? HIGH : LOW);
    }

    // 여기에 다른 작업을 넣어도 깜빡이는 주기는 그대로 유지된다
}
