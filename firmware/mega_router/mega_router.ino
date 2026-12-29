#include <Arduino.h>
#include <string.h>

const uint32_t BAUD = 115200;
const uint16_t BUFFER_SIZE = 160;

struct LineBuffer {
  char data[BUFFER_SIZE];
  uint16_t len;
  bool overflow;
};

LineBuffer pc = {};
LineBuffer r1 = {};
LineBuffer r2 = {};

void setup() {
  Serial.begin(BAUD);
  Serial1.begin(BAUD);
  Serial2.begin(BAUD);

  Serial.println("MEGA READY");
}

// Preserve a partial line between polls and discard an overlong line as a unit.
bool readLine(HardwareSerial &port, LineBuffer &b) {
  while (port.available()) {
    char c = port.read();

    if (c == '\r') continue;

    if (c == '\n') {
      if (b.overflow) {
        b.len = 0;
        b.overflow = false;
        continue;
      }

      b.data[b.len] = '\0';
      b.len = 0;
      return true;
    }

    if (b.len < BUFFER_SIZE - 1 && !b.overflow) {
      b.data[b.len++] = c;
    } else {
      b.overflow = true;
    }
  }

  return false;
}

// USB commands select a hardware UART. Each UNO owns its motion validation.
void routeCommand() {
  if (!readLine(Serial, pc)) return;

  if (strncmp(pc.data, "R1 ", 3) == 0) {
    Serial1.println(pc.data + 3);
  }
  else if (strncmp(pc.data, "R2 ", 3) == 0) {
    Serial2.println(pc.data + 3);
  }
  else if (strcmp(pc.data, "PING") == 0) {
    Serial.println("MEGA PONG");
  }
  else if (strcmp(pc.data, "STOP_ALL") == 0) {
    Serial1.println("STOP");
    Serial2.println("STOP");
  }
  else {
    Serial.println("MEGA ERROR INVALID COMMAND");
  }
}

// Reattach the controller address so the host can attribute feedback.
void forwardReply(HardwareSerial &port,
                  LineBuffer &buffer,
                  const char *id) {
  if (readLine(port, buffer)) {
    Serial.print(id);
    Serial.print(' ');
    Serial.println(buffer.data);
  }
}

void loop() {
  routeCommand();
  forwardReply(Serial1, r1, "R1");
  forwardReply(Serial2, r2, "R2");
}
