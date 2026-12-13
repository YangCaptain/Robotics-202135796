// [Uno] 버튼 상태를 시리얼로 출력
// 배선(Tinkercad 사진 기준): 버튼 한쪽 5V, 반대쪽 D2 + 10k옴 풀다운 -> GND
//   안 누름: D2 가 풀다운 저항으로 GND 에 연결 -> LOW
//   누름   : D2 가 5V 에 연결 -> HIGH

const int buttonPin = 2;
const unsigned long debounceMs = 30;    // 버튼이 붙었다 떨어졌다 하는 채터링 무시 시간

int lastReading = LOW;      // 바로 전에 읽은 값
int stableState = LOW;      // 채터링이 끝나고 확정된 값
unsigned long lastChange = 0;


void setup() {
    pinMode(buttonPin, INPUT);      // 외부 풀다운이 있으므로 내부 풀업은 쓰지 않는다
    Serial.begin(115200);           // Serial Monitor 도 115200 으로 맞춰야 글자가 안 깨진다
    Serial.println("Not Pressed");
}

void loop() {
    int reading = digitalRead(buttonPin);

    // 값이 바뀌면 시간을 다시 잰다
    if (reading != lastReading) {
        lastChange = millis();
        lastReading = reading;
    }

    // 30ms 동안 같은 값이 유지되면 그때 상태가 바뀐 것으로 본다
    if (millis() - lastChange >= debounceMs && reading != stableState) {
        stableState = reading;
        // 원래 코드는 50ms 마다 계속 출력했는데, 바뀔 때만 출력하게 했다
        Serial.println(stableState == HIGH ? "Pressed" : "Not Pressed");
    }
}
