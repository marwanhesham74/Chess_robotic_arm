#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ================= HARDWARE =================

const byte STEP[2] = {2, 3};
const byte DIR[2]  = {5, 6};
const byte EN = 8;

const float STEPS_DEG = 3200.0 / 360.0;
const uint32_t MAX_STEP_RATE = 300;

// Timer1: one interrupt every 100 us.
const uint32_t TICKS_PER_MS = 10;

const uint16_t MAX_SEGMENTS = 128;

// ================= TRAJECTORY BUFFER =================

struct Segment {
    int16_t x;
    int16_t y;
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

volatile int16_t position[2] = {0, 0};

uint32_t distance[2];
uint32_t accumulator[2];

int8_t direction[2];

uint32_t segmentTicks;
uint32_t elapsedTicks;

char buffer[80];
byte bufferIndex = 0;
bool overflow = false;

// ================= SAFETY =================

void shutdownMotion() {

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

        TIMSK1 &= ~_BV(OCIE1A);

        running = false;
        donePending = false;
    }

    digitalWrite(EN, HIGH);

    digitalWrite(STEP[0], LOW);
    digitalWrite(STEP[1], LOW);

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

// Load next segment without stopping motion.

void loadSegment(uint16_t index) {

    Segment &s = segments[index];

    int16_t target[2] = {s.x, s.y};

    segmentTicks = (uint32_t)s.ms * TICKS_PER_MS;

    elapsedTicks = 0;

    for (byte i = 0; i < 2; i++) {

        long delta = (long)target[i] - position[i];

        direction[i] = delta >= 0 ? 1 : -1;

        distance[i] = labs(delta);

        accumulator[i] = 0;

        // Preserve both corrected motor directions.
        digitalWrite(
            DIR[i],
            direction[i] < 0 ? HIGH : LOW
        );
    }
}

// ================= MOTOR EXECUTION =================

ISR(TIMER1_COMPA_vect) {

    if (!running)
        return;

    bool pulse[2] = {false, false};

    for (byte i = 0; i < 2; i++) {

        accumulator[i] += distance[i];

        if (accumulator[i] >= segmentTicks) {

            accumulator[i] -= segmentTicks;

            pulse[i] = true;

            digitalWrite(STEP[i], HIGH);
        }
    }

    if (pulse[0] || pulse[1]) {

        delayMicroseconds(4);

        for (byte i = 0; i < 2; i++) {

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

bool validSegment(long x, long y, long ms) {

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

    if (loadedCount > 0) {

        oldX = segments[loadedCount - 1].x;
        oldY = segments[loadedCount - 1].y;
    }

    uint32_t dx = labs(x - oldX);
    uint32_t dy = labs(y - oldY);

    if (dx * 1000UL > MAX_STEP_RATE * ms)
        return false;

    if (dy * 1000UL > MAX_STEP_RATE * ms)
        return false;

    return true;
}

// ================= COMMANDS =================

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

        position[0] = 0;
        position[1] = 0;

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

        long x, y, ms;

        if (!parseNumber(strtok(NULL, " \t"), x) ||
            !parseNumber(strtok(NULL, " \t"), y) ||
            !parseNumber(strtok(NULL, " \t"), ms) ||
            strtok(NULL, " \t") ||
            expectedCount == 0 ||
            loadedCount >= expectedCount ||
            !validSegment(x, y, ms)) {

            fault("BAD_SEGMENT");

            return;
        }

        segments[loadedCount].x = x;
        segments[loadedCount].y = y;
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

    for (byte i = 0; i < 2; i++) {

        pinMode(STEP[i], OUTPUT);
        pinMode(DIR[i], OUTPUT);

        digitalWrite(STEP[i], LOW);
    }

    setupTimer();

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

    if (finished) {

        Segment &last = segments[loadedCount - 1];

        if (position[0] != last.x ||
            position[1] != last.y) {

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
