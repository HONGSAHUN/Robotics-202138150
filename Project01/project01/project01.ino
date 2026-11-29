// Project01 - LiDAR 장애물 회피 주행

// Front Right
#define FR_IN1 26
#define FR_IN2 25

// Front Left
#define FL_IN1 19
#define FL_IN2 27

// Rear Right
#define RR_IN1 23
#define RR_IN2 12

// Rear Left
#define RL_IN1 0
#define RL_IN2 15

#define LIDAR_RX 16

#define MOTOR_CHECK 0

const bool FR_REVERSED = false;
const bool FL_REVERSED = false;
const bool RR_REVERSED = false;
const bool RL_REVERSED = false;

// Back 0, Left 90, Front 180, Right 270
const int FRONT_DEG = 180;

// 실측값 (mm)
const float ROBOT_WIDTH_MM    = 167.6;
const float ROBOT_LENGTH_MM   = 223.6;
const float LIDAR_TO_FRONT_MM = 52.5;
const float LIDAR_TO_REAR_MM  = 171.1;
const float BRAKE_DIST_MM     = 20.0;

const float STOP_MARGIN_MM = 100.0;
const float SIDE_MARGIN_MM = 30.0;

const float STOP_BY_BRAKE = LIDAR_TO_FRONT_MM + BRAKE_DIST_MM + STOP_MARGIN_MM;
const float CENTER_OFFSET = (LIDAR_TO_REAR_MM - LIDAR_TO_FRONT_MM) / 2.0;
const float SWEEP_RADIUS  = sqrt(sq(ROBOT_LENGTH_MM / 2.0) + sq(ROBOT_WIDTH_MM / 2.0));
const float STOP_BY_TURN  = SWEEP_RADIUS - CENTER_OFFSET + STOP_MARGIN_MM;

const int STOP_DIST  = (int)max(STOP_BY_BRAKE, STOP_BY_TURN);
const int CLEAR_DIST = STOP_DIST + 100;
const float CORRIDOR_HALF_MM = ROBOT_WIDTH_MM / 2.0 + SIDE_MARGIN_MM;
const int SIDE_DIST = 250;

const uint16_t MAX_VALID_MM = 10000;

// 몸체에 가려지는 각도
struct AngleRange { int from; int to; };
const AngleRange BODY_MASK[] = {
    { 219, 235 },
};
const int BODY_MASK_COUNT = sizeof(BODY_MASK) / sizeof(BODY_MASK[0]);

// PWM
const int FORWARD_SPEED = 140;
const int TURN_SPEED    = 170;
const int BACKUP_SPEED  = 130;
const int VEER_DELTA    = 60;

// ms
const unsigned long CONTROL_PERIOD_MS = 50;
const unsigned long TURN_TIMEOUT_MS   = 3000;
const unsigned long BACKUP_TIME_MS    = 500;
const unsigned long LIDAR_TIMEOUT_MS  = 500;
const unsigned long DEBUG_PERIOD_MS   = 200;

const int NO_DATA = 9999;


uint8_t packet[47];
uint16_t distances[360] = {0};

float previousAngle = -1.0;
bool scanReady = false;
unsigned long lastPacketMs = 0;

enum State { FORWARD, TURN, BACKUP };
State state = FORWARD;
int turnDir = 1;   // 1 = 왼쪽, -1 = 오른쪽
unsigned long stateStartMs = 0;

unsigned long lastControlMs = 0;
unsigned long lastDebugMs = 0;

int dbgFront, dbgFrontL, dbgFrontR, dbgLeft, dbgRight, dbgBack;


// ---------------- 모터 ----------------

void setWheel(int in1, int in2, int speed, bool reversed) {
    if (reversed) {
        speed = -speed;
    }
    speed = constrain(speed, -255, 255);

    if (speed > 0) {
        analogWrite(in1, speed);
        analogWrite(in2, 0);
    } else if (speed < 0) {
        analogWrite(in1, 0);
        analogWrite(in2, -speed);
    } else {
        analogWrite(in1, 0);
        analogWrite(in2, 0);
    }
}

void drive(int leftSpeed, int rightSpeed) {
    setWheel(FL_IN1, FL_IN2, leftSpeed,  FL_REVERSED);
    setWheel(RL_IN1, RL_IN2, leftSpeed,  RL_REVERSED);
    setWheel(FR_IN1, FR_IN2, rightSpeed, FR_REVERSED);
    setWheel(RR_IN1, RR_IN2, rightSpeed, RR_REVERSED);
}

void stopMotors() {
    drive(0, 0);
}

void motorCheck() {
    Serial.println("[CHECK] forward");     drive(FORWARD_SPEED, FORWARD_SPEED);   delay(1000);
    stopMotors(); delay(500);
    Serial.println("[CHECK] turn left");   drive(-TURN_SPEED, TURN_SPEED);        delay(1000);
    stopMotors(); delay(500);
    Serial.println("[CHECK] turn right");  drive(TURN_SPEED, -TURN_SPEED);        delay(1000);
    stopMotors(); delay(500);
    Serial.println("[CHECK] backward");    drive(-BACKUP_SPEED, -BACKUP_SPEED);   delay(1000);
    stopMotors();
    Serial.println("[CHECK] done");
}


// ---------------- LiDAR ----------------

uint16_t readUInt16(uint8_t low, uint8_t high) {
    return low | (high << 8);
}

bool readByte(uint8_t &out) {
    unsigned long start = micros();
    while (!Serial2.available()) {
        if (micros() - start > 2000) {
            return false;
        }
    }
    out = Serial2.read();
    return true;
}

bool readLidarPacket() {
    uint8_t b;

    if (!readByte(b) || b != 0x54) return false;
    if (!readByte(b) || b != 0x2C) return false;

    packet[0] = 0x54;
    packet[1] = 0x2C;

    for (int i = 2; i < 47; i++) {
        if (!readByte(packet[i])) return false;
    }

    uint16_t startRaw = readUInt16(packet[4], packet[5]);
    uint16_t endRaw   = readUInt16(packet[42], packet[43]);

    if (startRaw >= 36000 || endRaw >= 36000) return false;

    float startAngle = startRaw / 100.0;
    float endAngle   = endRaw / 100.0;
    if (endAngle < startAngle) {
        endAngle += 360.0;
    }
    float angleStep = (endAngle - startAngle) / 11.0;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;
        uint16_t distance = readUInt16(packet[index], packet[index + 1]);

        float angle = startAngle + angleStep * i;
        if (angle >= 360.0) {
            angle -= 360.0;
        }

        if (previousAngle > 300.0 && angle < 60.0) {
            scanReady = true;
        }
        previousAngle = angle;

        int degree = (int)(angle + 0.5);
        if (degree >= 360) {
            degree = 0;
        }

        // 0도 저장 (README 참고)
        distances[degree] = distance;
    }

    return true;
}


// ---------------- 거리 계산 ----------------
// rel: 정면 0, 왼쪽 +, 오른쪽 -

int rawIndex(int rel) {
    return ((FRONT_DEG - rel) % 360 + 360) % 360;
}

bool isMasked(int raw) {
    for (int i = 0; i < BODY_MASK_COUNT; i++) {
        if (raw >= BODY_MASK[i].from && raw <= BODY_MASK[i].to) {
            return true;
        }
    }
    return false;
}

bool isValidAt(int raw, uint16_t d) {
    if (isMasked(raw)) return false;
    return d > 0 && d <= MAX_VALID_MM;
}

int sectorMin(int fromRel, int toRel) {
    int result = NO_DATA;
    for (int rel = fromRel; rel <= toRel; rel++) {
        int raw = rawIndex(rel);
        uint16_t d = distances[raw];
        if (isValidAt(raw, d) && d < result) {
            result = d;
        }
    }
    return result;
}

int sectorAvg(int fromRel, int toRel) {
    long sum = 0;
    int count = 0;
    for (int rel = fromRel; rel <= toRel; rel++) {
        int raw = rawIndex(rel);
        uint16_t d = distances[raw];
        if (isValidAt(raw, d)) {
            sum += d;
            count++;
        }
    }
    if (count == 0) {
        return NO_DATA;
    }
    return sum / count;
}

// 로봇 폭 안에 들어오는 점 중 가장 가까운 x
int corridorFront() {
    float nearest = NO_DATA;
    for (int rel = -89; rel <= 89; rel++) {
        int raw = rawIndex(rel);
        uint16_t d = distances[raw];
        if (!isValidAt(raw, d)) continue;

        float rad = rel * DEG_TO_RAD;
        float x = d * cos(rad);
        float y = d * sin(rad);

        if (fabs(y) <= CORRIDOR_HALF_MM && x < nearest) {
            nearest = x;
        }
    }
    return (int)nearest;
}


// ---------------- 상태 머신 ----------------

void changeState(State next) {
    if (next != state) {
        stopMotors();
    }
    state = next;
    stateStartMs = millis();
}

int chooseTurnDir(int leftSpace, int rightSpace) {
    return (leftSpace >= rightSpace) ? 1 : -1;
}

void controlStep() {
    int front  = corridorFront();
    int frontL = sectorMin(26, 70);
    int frontR = sectorMin(-70, -26);
    int left   = sectorAvg(30, 100);
    int right  = sectorAvg(-100, -30);
    int back   = min(sectorMin(160, 180), sectorMin(-180, -160));

    dbgFront = front;  dbgFrontL = frontL;  dbgFrontR = frontR;
    dbgLeft = left;    dbgRight = right;    dbgBack = back;

    unsigned long elapsed = millis() - stateStartMs;

    switch (state) {

    case FORWARD:
        if (front < STOP_DIST) {
            if (left < STOP_DIST && right < STOP_DIST) {
                changeState(BACKUP);
            } else {
                turnDir = chooseTurnDir(left, right);
                changeState(TURN);
            }
        } else if (frontL < SIDE_DIST) {
            drive(FORWARD_SPEED, FORWARD_SPEED - VEER_DELTA);
        } else if (frontR < SIDE_DIST) {
            drive(FORWARD_SPEED - VEER_DELTA, FORWARD_SPEED);
        } else {
            drive(FORWARD_SPEED, FORWARD_SPEED);
        }
        break;

    case TURN:
        drive(-turnDir * TURN_SPEED, turnDir * TURN_SPEED);

        if (front > CLEAR_DIST) {
            changeState(FORWARD);
        } else if (elapsed > TURN_TIMEOUT_MS) {
            changeState(BACKUP);
        }
        break;

    case BACKUP:
        if (back < STOP_DIST) {
            stopMotors();
            turnDir = chooseTurnDir(left, right);
            changeState(TURN);
        } else if (elapsed < BACKUP_TIME_MS) {
            drive(-BACKUP_SPEED, -BACKUP_SPEED);
        } else {
            turnDir = chooseTurnDir(left, right);
            changeState(TURN);
        }
        break;
    }
}


// ---------------- 디버그 출력 ----------------

const char* stateName(State s) {
    switch (s) {
        case FORWARD: return "FORWARD";
        case TURN:    return "TURN";
        case BACKUP:  return "BACKUP";
    }
    return "?";
}

void printDebug() {
    Serial.print(stateName(state));
    if (state == TURN) {
        Serial.print(turnDir > 0 ? "(L)" : "(R)");
    }
    Serial.print(" | F:");   Serial.print(dbgFront);
    Serial.print(" FL:");    Serial.print(dbgFrontL);
    Serial.print(" FR:");    Serial.print(dbgFrontR);
    Serial.print(" | L:");   Serial.print(dbgLeft);
    Serial.print(" R:");     Serial.print(dbgRight);
    Serial.print(" B:");     Serial.println(dbgBack);
}


void setup() {
    Serial.begin(115200);
    Serial2.begin(230400, SERIAL_8N1, LIDAR_RX, -1);

    int motorPins[8] = { FR_IN1, FR_IN2, FL_IN1, FL_IN2, RR_IN1, RR_IN2, RL_IN1, RL_IN2 };
    for (int i = 0; i < 8; i++) {
        pinMode(motorPins[i], OUTPUT);
    }
    stopMotors();

#if MOTOR_CHECK
    delay(2000);
    motorCheck();
    while (true) {
        delay(1000);
    }
#endif

    Serial.println("Waiting for LiDAR...");
}

void loop() {
    // 한 패킷(47바이트)이 다 들어왔을 때만 읽기
    while (Serial2.available() >= 47) {
        if (readLidarPacket()) {
            lastPacketMs = millis();
        }
    }

    unsigned long now = millis();

    if (!scanReady || now - lastPacketMs > LIDAR_TIMEOUT_MS) {
        stopMotors();
        changeState(FORWARD);
        if (now - lastDebugMs >= 1000) {
            lastDebugMs = now;
            Serial.println(scanReady ? "LiDAR timeout -> stop" : "Waiting for LiDAR...");
        }
        return;
    }

    if (now - lastControlMs >= CONTROL_PERIOD_MS) {
        lastControlMs = now;
        controlStep();
    }

    if (now - lastDebugMs >= DEBUG_PERIOD_MS) {
        lastDebugMs = now;
        printDebug();
    }
}
