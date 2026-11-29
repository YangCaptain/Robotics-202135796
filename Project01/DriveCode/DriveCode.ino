#define LIDAR_RX 16

#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

#define STOP_DISTANCE 250
#define CLEAR_DISTANCE 400

uint8_t packet[47];

int frontDist[6] = {0};

bool blocked = false;
bool turning = false;
bool turnLeft = false;
unsigned long lastBlockedTime = 0;


void wheel(int in1, int in2, int dir) {
    digitalWrite(in1, dir == 1 ? HIGH : LOW);
    digitalWrite(in2, dir == -1 ? HIGH : LOW);
}

void drive(int left, int right) {
    wheel(FL_IN1, FL_IN2, left);
    wheel(RL_IN1, RL_IN2, left);
    wheel(FR_IN1, FR_IN2, right);
    wheel(RR_IN1, RR_IN2, right);
}


void setup() {
    Serial.begin(115200);
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, -1);

    int pins[8] = {FR_IN1, FR_IN2, FL_IN1, FL_IN2, RR_IN1, RR_IN2, RL_IN1, RL_IN2};
    for (int i = 0; i < 8; i++) {
        pinMode(pins[i], OUTPUT);
    }

    Serial.println("MOVE");
}


void loop() {
    if (Serial2.available() >= 47 && Serial2.read() == 0x54) {
        Serial2.readBytes(packet + 1, 46);

        float angle = (packet[4] | packet[5] << 8) / 100.0;

        if (packet[1] == 0x2C && angle > 150 && angle < 210) {
            int nearest = 99999;
            long sum = 0;
            int count = 0;

            for (int i = 0; i < 12; i++) {
                int distance = packet[6 + i * 3] | packet[7 + i * 3] << 8;

                if (distance > 0) {
                    sum += distance;
                    count++;

                    if (distance < nearest) {
                        nearest = distance;
                    }
                }
            }

            int slot = (angle - 150) / 10;
            frontDist[slot] = count > 0 ? sum / count : 12000;

            if (nearest < STOP_DISTANCE) {
                blocked = true;
            }

            if (nearest < CLEAR_DISTANCE) {
                lastBlockedTime = millis();
            }
        } else if (blocked) {
            blocked = false;

            if (!turning) {
                int leftAvg = (frontDist[0] + frontDist[1] + frontDist[2]) / 3;
                int rightAvg = (frontDist[3] + frontDist[4] + frontDist[5]) / 3;

                turning = true;
                turnLeft = leftAvg > rightAvg;

                Serial.print(turnLeft ? "TURN LEFT " : "TURN RIGHT");
                Serial.print("  left: ");
                Serial.print(leftAvg);
                Serial.print(" mm | right: ");
                Serial.print(rightAvg);
                Serial.println(" mm");
            }
        }
    }

    if (turning && millis() - lastBlockedTime > 300) {
        turning = false;
        Serial.println("MOVE");
    }

    if (!turning) {
        drive(1, 1);
    } else if (turnLeft) {
        drive(-1, 1);
    } else {
        drive(1, -1);
    }
}