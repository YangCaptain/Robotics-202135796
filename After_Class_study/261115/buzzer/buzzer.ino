// [ESP32] LEDC PWM 으로 부저 소리 크기 바꾸기 (수업 제공 예제 buzzer_test 와 같은 동작)
// 배선: 부저(+) -> GPIO5, 부저(-) -> GND
// esp32 보드 패키지 3.x 이상 필요 (ledcAttach 사용)

#define BUZZER_PIN  5
#define BUZZER_FREQ 2000    // 소리 높이 = PWM 주파수 2kHz
#define RESOLUTION  8       // 듀티 0 ~ 255


void setup() {
    ledcAttach(BUZZER_PIN, BUZZER_FREQ, RESOLUTION);
}

void loop() {
    // 듀티를 키우면 소리가 커진다. 다만 128(50%)이 가장 크고,
    // 그보다 키우면 다시 작아진다 (구형파에서 소리 성분이 50%일 때 최대이기 때문)
    ledcWrite(BUZZER_PIN, 32);     // 12.5% -> 작은 소리
    delay(1000);

    ledcWrite(BUZZER_PIN, 64);     // 25%   -> 중간 소리
    delay(1000);

    ledcWrite(BUZZER_PIN, 128);    // 50%   -> 큰 소리
    delay(1000);

    ledcWrite(BUZZER_PIN, 0);      // 0%    -> 끄기
    delay(1000);
}
