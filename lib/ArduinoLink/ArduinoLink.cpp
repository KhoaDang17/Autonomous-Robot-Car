#include "ArduinoLink.h"
#include <stdlib.h>
#include <string.h>

static char             rx_buf[64];
static size_t           rx_len        = 0;
static bool             rotate_done   = false;
static ArduinoTelemetry telemetry     = {false, false, false, DRIVER_MODE_IDLE, 0.0f, 0UL, 0UL, 0UL};

static constexpr unsigned long LINK_ALIVE_TIMEOUT_MS = 1000UL;

static void parseUnoLine(char* line) {
    char* tok = strtok(line, ", \t\r\n");
    if (tok == nullptr) {
        return;
    }

    unsigned long now_ms = millis();

    if (strcmp(tok, "RDY") == 0) {
        char* s_imu = strtok(nullptr, ", \t\r\n");
        telemetry.driver_ready = true;
        telemetry.link_alive   = true;
        telemetry.driver_mode  = DRIVER_MODE_IDLE;
        telemetry.imu_ready    = (s_imu != nullptr) ? (atoi(s_imu) != 0) : false;
        telemetry.last_rx_ms   = now_ms;
    } else if (strcmp(tok, "ST") == 0) {
        char* s_mode = strtok(nullptr, ", \t\r\n");
        char* s_yaw  = strtok(nullptr, ", \t\r\n");
        char* s_imu  = strtok(nullptr, ", \t\r\n");
        char* s_cnt  = strtok(nullptr, ", \t\r\n");
        char* s_raw  = strtok(nullptr, ", \t\r\n");
        if (s_mode != nullptr && s_yaw != nullptr) {
            telemetry.driver_ready = true;
            telemetry.link_alive   = true;
            telemetry.driver_mode  = s_mode[0];
            telemetry.yaw_deg      = static_cast<float>(atof(s_yaw));
            if (s_imu != nullptr) {
                telemetry.imu_ready = (atoi(s_imu) != 0);
            }
            if (s_cnt != nullptr) {
                telemetry.rx_count = static_cast<unsigned long>(atol(s_cnt));
            }
            if (s_raw != nullptr) {
                telemetry.raw_bytes = static_cast<unsigned long>(atol(s_raw));
            }
            telemetry.last_rx_ms = now_ms;
        }
    } else if (strcmp(tok, "DONE") == 0) {
        char* s_kind = strtok(nullptr, ", \t\r\n");
        char* s_yaw  = strtok(nullptr, ", \t\r\n");
        telemetry.driver_ready = true;
        telemetry.link_alive   = true;
        telemetry.driver_mode  = DRIVER_MODE_IDLE;
        if (s_yaw != nullptr) {
            telemetry.yaw_deg = static_cast<float>(atof(s_yaw));
        }
        if (s_kind != nullptr && s_kind[0] == 'R') {
            rotate_done = true;
        }
        telemetry.last_rx_ms = now_ms;
    }
}

void initArduinoLink() {
    Serial1.end();
    Serial1.begin(ARDUINO_UART_BAUD, SERIAL_8N1, ARDUINO_UART_RX_PIN, ARDUINO_UART_TX_PIN);
    delay(20);
    while (Serial1.available() > 0) {
        Serial1.read();
    }
    rx_len      = 0;
    rotate_done = false;
    telemetry   = {false, false, false, DRIVER_MODE_IDLE, 0.0f, 0UL, 0UL, 0UL};
}

void pollArduinoLink() {
    while (Serial1.available() > 0) {
        char ch = static_cast<char>(Serial1.read());
        if (ch == '\n' || ch == '\r') {
            if (rx_len > 0) {
                rx_buf[rx_len] = '\0';
                parseUnoLine(rx_buf);
                rx_len = 0;
            }
        } else if (rx_len < sizeof(rx_buf) - 1) {
            rx_buf[rx_len++] = ch;
        } else {
            rx_len = 0;
        }
    }

    if (telemetry.driver_ready && (millis() - telemetry.last_rx_ms > LINK_ALIVE_TIMEOUT_MS)) {
        telemetry.link_alive = false;
    }
}

void sendVelocityCmd(int vx, int vy, int omega, bool hold_heading) {
    vx    = constrain(vx, -255, 255);
    vy    = constrain(vy, -255, 255);
    omega = constrain(omega, -255, 255);

    Serial1.print("V,");
    Serial1.print(vx);
    Serial1.print(',');
    Serial1.print(vy);
    Serial1.print(',');
    Serial1.print(omega);
    Serial1.print(',');
    Serial1.println(hold_heading ? 1 : 0);
}

void sendRotateCmd(float delta_deg, uint8_t pwm) {
    rotate_done = false; // Clear any stale completion flag before starting a new turn
    Serial1.print("R,");
    Serial1.print(delta_deg, 1);
    Serial1.print(',');
    Serial1.println(pwm);
}

void sendStopCmd() {
    Serial1.println("S");
}

void sendZeroYawCmd() {
    Serial1.println("Z");
}

void sendHeartbeatCmd() {
    Serial1.println("H");
}

ArduinoTelemetry getArduinoTelemetry() {
    return telemetry;
}

bool consumeRotateDone() {
    if (rotate_done) {
        rotate_done = false;
        return true;
    }
    return false;
}
