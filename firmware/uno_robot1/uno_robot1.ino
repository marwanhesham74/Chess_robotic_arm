#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ================= HARDWARE =================

const byte STEP[3] = {2, 3, 4};
const byte DIR[3]  = {5, 6, 7};
const byte EN = 8;

// This sketch enforces Z bounds with open-loop counters.

const float STEPS_DEG = 2560.0 / 360.0;
const uint32_t MAX_STEP_RATE = 300;
const uint32_t Z_MAX_STEP_RATE = 160;

// Z: 80 steps/cm, HOME = 0
const int16_t Z_MIN_STEPS = -761;
const int16_t Z_MAX_STEPS = 0;

// Timer1: one interrupt every 100 us.
const uint32_t TICKS_PER_MS = 10;

const uint16_t MAX_SEGMENTS = 128;

// ================= TRAJECTORY BUFFER =================

struct Segment {
    int16_t x;
    int16_t y;
    int16_t z;
    uint16_t ms;
};

Segment segments[MAX_SEGMENTS];

uint16_t expectedCount = 0;
uint16_t loadedCount = 0;

volatile uint16_t activeIndex = 0;

volatile bool running = false;
volatile bool donePending = false;

bool homed = false;
bool enabled = false;

volatile int16_t position[3] = {0, 0, 0};

uint32_t distance[3];
uint32_t accumulator[3];

int8_t direction[3];

uint32_t segmentTicks;
uint32_t elapsedTicks;

char buffer[80];
byte bufferIndex = 0;
bool overflow = false;

// ================= SAFETY =================

// Stop the step timer and invalidate the buffered move and software HOME.
// Driver-enable output and gripper PWM retain their current state.
void shutdownMotion() {

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        TIMSK1 &= ~_BV(OCIE1A);
        running = false;
        donePending = false;

    }

    digitalWrite(STEP[0], LOW);
    digitalWrite(STEP[1], LOW);
    digitalWrite(STEP[2], LOW);

    enabled = false;
    homed = false;

    expectedCount = 0;
    loadedCount = 0;
}

void fault(const char* reason) {

    shutdownMotion();

    Serial.print("FAULT ");
    Serial.println(reason);
}

// ================= TIMER =================

void setupTimer() {

    TCCR1A = 0;
    TCCR1B = 0;

    TCNT1 = 0;

    // 16 MHz / 8 / 200 = 10 kHz
    OCR1A = 199;

    TCCR1B = _BV(WGM12) | _BV(CS11);

    TIMSK1 &= ~_BV(OCIE1A);
}

// Convert absolute step targets into signed displacement from the last pulse.
// RUN initializes the first segment atomically. Timer1 loads subsequent segments.

void loadSegment(uint16_t index) {

    Segment &s = segments[index];

    int16_t target[3] = {s.x, s.y, s.z};

    segmentTicks = (uint32_t)s.ms * TICKS_PER_MS;

    elapsedTicks = 0;

    for (byte i = 0; i < 3; i++) {
        long delta = (long)target[i] - position[i];
        direction[i] = delta >= 0 ? 1 : -1;
        distance[i] = labs(delta);
        accumulator[i] = 0;
        // Z direction polarity is opposite to the two planar axes.
        digitalWrite(
            DIR[i],
            i == 2 ? (direction[i] > 0 ? HIGH : LOW) : (direction[i] < 0 ? HIGH : LOW)
        );
    }
}

// ================= MOTOR EXECUTION =================

ISR(TIMER1_COMPA_vect) {

    if (!running)
        return;

    // Integer error accumulation distributes each axis displacement across
    // the same segment duration with no floating-point arithmetic in the ISR.
    bool pulse[3] = {false, false, false};

    for (byte i = 0; i < 3; i++) {
        accumulator[i] += distance[i];
        if (accumulator[i] >= segmentTicks) {
            accumulator[i] -= segmentTicks;
            pulse[i] = true;
            digitalWrite(STEP[i], HIGH);
        }
    }

    if (pulse[0] || pulse[1] || pulse[2]) {
        delayMicroseconds(4);
        for (byte i = 0; i < 3; i++) {
            if (pulse[i]) {
                digitalWrite(STEP[i], LOW);
                position[i] += direction[i];
            }
        }
    }

    elapsedTicks++;

    if (elapsedTicks >= segmentTicks) {
        activeIndex++;
        if (activeIndex >= loadedCount) {
            running = false;
            TIMSK1 &= ~_BV(OCIE1A);
            donePending = true;
        } else {
            loadSegment(activeIndex);
        }
    }
}

// ================= VALIDATION =================

bool parseNumber(char* token, long &value) {

    if (!token)
        return false;

    char* end;

    value = strtol(token, &end, 10);

    return end != token && *end == '\0';
}

bool validSegment(long x, long y, long z, long ms) {

    if (ms < 1 || ms > 60000)
        return false;

    // Hardware-relative limits.
    if (x < lround(-235.0 * STEPS_DEG) ||
        x > lround(55.0 * STEPS_DEG))
        return false;

    if (y < lround(-155.0 * STEPS_DEG) ||
        y > lround(155.0 * STEPS_DEG))
        return false;

    long oldX = position[0];
    long oldY = position[1];
    long oldZ = position[2];

    if (z < Z_MIN_STEPS || z > Z_MAX_STEPS)
        return false;

    if (loadedCount > 0) {
        oldX = segments[loadedCount - 1].x;
        oldY = segments[loadedCount - 1].y;
        oldZ = segments[loadedCount - 1].z;
    }

    uint32_t dx = labs(x - oldX);
    uint32_t dy = labs(y - oldY);
    uint32_t dz = labs(z - oldZ);

    if (dz * 1000UL > Z_MAX_STEP_RATE * ms)
        return false;

    // No horizontal motion while Z is lowered.
    if ((dx || dy) && (oldZ != 0 || z != 0))
        return false;

    if (dx * 1000UL > MAX_STEP_RATE * ms)
        return false;

    if (dy * 1000UL > MAX_STEP_RATE * ms)
        return false;

    return true;
}

// ================= GRIPPER =================

const byte SERVO_PIN = 12;
const byte SERVO_PORT_BIT = PB4;

// Provisional pulse calibration.
// Adjust to the actual servo without forcing its stops.
const uint16_t SERVO_MIN_US = 1000;
const uint16_t SERVO_MAX_US = 2200;

// ================= EVENT-DRIVEN SERVO PWM =================

// Timer2 normal mode.
// Prescaler 256: one tick = 16 us at 16 MHz.
// 1250 ticks = 20 ms = 50 Hz.

const uint16_t SERVO_FRAME_TICKS = 1250;

volatile uint8_t servoWidthPending = 94;
volatile uint8_t servoPhase = 0;
volatile uint16_t servoLowRemaining = 0;
volatile bool servoActive = false;

// Schedule relative to the previous compare event.
// Timer2 wraps automatically at 256 ticks.
static inline void scheduleServo(uint8_t ticks) {
    OCR2A = (uint8_t)(OCR2A + ticks);
}

ISR(TIMER2_COMPA_vect) {

    if (!servoActive)
        return;

    // Phase 0: start the HIGH pulse.
    if (servoPhase == 0) {
        uint8_t width = servoWidthPending;
        servoLowRemaining =
            SERVO_FRAME_TICKS - width;
        PORTB |= _BV(SERVO_PORT_BIT);
        scheduleServo(width);
        servoPhase = 1;
        return;
    }

    // Phase 1: end the HIGH pulse.
    if (servoPhase == 1) {
        PORTB &= ~_BV(SERVO_PORT_BIT);
    }

    // Divide the LOW period into five intervals.
    // Each interval fits inside the 8-bit timer.
    uint8_t chunk;

    if (servoPhase < 5) {
        chunk = 240;
    } else {
        chunk = (uint8_t)servoLowRemaining;
    }

    servoLowRemaining -= chunk;

    scheduleServo(chunk);

    if (servoPhase == 5) {
        servoPhase = 0;
    } else {
        servoPhase++;
    }
}

void setupGripper() {

    pinMode(SERVO_PIN, OUTPUT);
    digitalWrite(SERVO_PIN, LOW);

    // Stop Timer2 during configuration.
    TCCR2A = 0;
    TCCR2B = 0;

    TIMSK2 &= ~_BV(OCIE2A);

    TCNT2 = 0;
    OCR2A = 0;

    TIFR2 = _BV(OCF2A);

    // Timer2 prescaler = 256.
    TCCR2B = _BV(CS22) | _BV(CS21);
}

void setGripper(byte angle) {

    uint16_t us = map(
        angle, 0, 180,
        SERVO_MIN_US,
        SERVO_MAX_US
    );

    uint8_t ticks = (us + 8) / 16;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        servoWidthPending = ticks;
        if (!servoActive) {
            servoPhase = 0;
            servoLowRemaining = 0;
            PORTB &= ~_BV(SERVO_PORT_BIT);
            OCR2A = (uint8_t)(TCNT2 + 16);
            TIFR2 = _BV(OCF2A);
            servoActive = true;
            TIMSK2 |= _BV(OCIE2A);
        }
    }
}

// Command parsing runs in the main loop. STOP and DISABLE take priority over
// the busy check so the host can abort an in-flight trajectory.
void processCommand(char* command) {

    if (!strcmp(command, "STOP") ||
        !strcmp(command, "DISABLE")) {
        shutdownMotion();
        Serial.println("ACK");
        return;
    }

    if (running) {
        fault("BUSY");
        return;
    }

    if (!strcmp(command, "SET_HOME")) {
        if (enabled) {
            Serial.println("FAULT BUSY");
            return;
        }

        // The host/operator verifies the physical reference before SET_HOME.
        position[0] = 0;
        position[1] = 0;
        position[2] = 0;
        expectedCount = 0;
        loadedCount = 0;
        homed = true;
        Serial.println("ACK");
        return;
    }

    if (!strcmp(command, "ENABLE")) {
        if (!homed) {
            Serial.println("FAULT NOT_READY");
            return;
        }

        enabled = true;
        digitalWrite(EN, LOW);
        Serial.println("ACK");
        return;
    }

    if (!strcmp(command, "STATUS")) {
        Serial.println("ACK");
        return;
    }

    if (!homed || !enabled) {
        fault("NOT_READY");
        return;
    }

    char* cmd = strtok(command, " \t");

    if (!cmd)
        return;

    if (!strcmp(cmd, "GRIP")) {
        long angle;
        if (!parseNumber(strtok(NULL, " \t"), angle) ||
            strtok(NULL, " \t") ||
            (angle < 0 || angle > 180)) {
            Serial.println("FAULT BAD_GRIP");
            return;
        }

        setGripper((byte)angle);
        Serial.println("ACK");
        return;
    }

    if (!strcmp(cmd, "BEGIN")) {
        long count;
        if (!parseNumber(strtok(NULL, " \t"), count) ||
            strtok(NULL, " \t") ||
            count < 1 || count > MAX_SEGMENTS) {
            fault("BAD_COUNT");
            return;
        }

        expectedCount = count;
        loadedCount = 0;
        Serial.println("ACK");
        return;
    }

    if (!strcmp(cmd, "SEG")) {
        long x, y, z, ms;
        if (!parseNumber(strtok(NULL, " \t"), x) ||
            !parseNumber(strtok(NULL, " \t"), y) ||
            !parseNumber(strtok(NULL, " \t"), z) ||
            !parseNumber(strtok(NULL, " \t"), ms) ||
            strtok(NULL, " \t") ||
            expectedCount == 0 ||
            loadedCount >= expectedCount ||
            !validSegment(x, y, z, ms)) {
            fault("BAD_SEGMENT");
            return;
        }

        segments[loadedCount].x = x;
        segments[loadedCount].y = y;
        segments[loadedCount].z = z;
        segments[loadedCount].ms = ms;
        loadedCount++;
        Serial.println("ACK");
        return;
    }

    if (!strcmp(cmd, "RUN")) {
        if (strtok(NULL, " \t") ||
            expectedCount == 0 ||
            loadedCount != expectedCount) {
            fault("INCOMPLETE_BUFFER");
            return;
        }

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            activeIndex = 0;
            donePending = false;
            loadSegment(0);
            TCNT1 = 0;
            TIFR1 = _BV(OCF1A);
            running = true;
            TIMSK1 |= _BV(OCIE1A);
        }

        return;
    }

    fault("UNKNOWN");
}

// ================= SETUP =================

void setup() {

    digitalWrite(EN, HIGH);
    pinMode(EN, OUTPUT);

    for (byte i = 0; i < 3; i++) {
        pinMode(STEP[i], OUTPUT);
        pinMode(DIR[i], OUTPUT);
        digitalWrite(STEP[i], LOW);
    }

    setupTimer();
    setupGripper();

    Serial.begin(115200);

    Serial.println("READY");
}

// ================= MAIN LOOP =================

void loop() {

    bool finished = false;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (donePending) {
            donePending = false;
            finished = true;
        }
    }

    // Report completion outside the ISR. Counters reflect emitted pulses.
    if (finished) {
        Segment &last = segments[loadedCount - 1];
        if (position[0] != last.x ||
            position[1] != last.y ||
            position[2] != last.z) {
            fault("POSITION");
        } else {
            expectedCount = 0;
            loadedCount = 0;
            Serial.println("DONE");
        }
    }

    if (Serial.available()) {
        char c = Serial.read();
        if (c == '\r')
            return;
        if (c == '\n') {
            if (overflow) {
                fault("BUFFER");
            } else if (bufferIndex > 0) {
                buffer[bufferIndex] = '\0';
                processCommand(buffer);
            }

            bufferIndex = 0;
            overflow = false;
        } else if (bufferIndex < sizeof(buffer) - 1) {
            buffer[bufferIndex++] = c;
        } else {
            overflow = true;
        }
    }
}
