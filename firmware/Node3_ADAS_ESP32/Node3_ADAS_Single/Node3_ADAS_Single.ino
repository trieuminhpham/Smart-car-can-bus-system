/*
 * Node 3 ADAS - ESP32-S3 | PTMCAN Manual 3 nodes, ICD v2.1.
 * Publishes standard 11-bit CAN data frames, cm (255 = invalid).
 * 0x050 [front brake, front cm] and 0x250 [front, left, right]: 50 ms + events.
 * 0x702 [0 healthy / 1 sensor fault]: 200 ms + validity changes.
 * Brake at <15 cm, clear after three consecutive new front samples >30 cm.
 * 254 cm = nothing within range (clear). 255 cm = sensor/I2C fault only.
 * Node 2 makes the final motor decision and checks side clearance while turning.
 * Lỗi đọc thoáng qua (nhiễu I2C / sụt áp lúc motor khởi động): giữ số đo tốt gần
 * nhất tối đa FAULT_HOLD_MS rồi mới báo 255. Lỗi kéo dài vẫn báo 255 như cũ;
 * mức này chặt hơn SAMPLE_MAX_AGE_MS (400 ms) mà hệ thống đã chấp nhận.
 * Tự phục hồi: cảm biến không khởi tạo được, hoặc không có số đo hợp lệ liên tục
 * RECOVER_AFTER_MS (vd. cảm biến bị reset vì sụt áp nên mất địa chỉ I2C / firmware),
 * thì nhả bus I2C và khởi tạo lại cả 3 cảm biến như lúc bật nguồn, tối đa 1 lần mỗi
 * RECOVER_RETRY_MS. Lúc đó Node 3 vốn đã báo lỗi (0x702 = 1) nên xe đang bị chặn.
 *
 * CAN 500 kbit/s: GPIO10 TX -> transceiver TXD/CTX,
 *                 GPIO11 RX <- transceiver RXD/CRX.
 * Shared I2C: GPIO8 SDA, GPIO9 SCL.
 * VL53L0X left XSHUT: GPIO1; right XSHUT: GPIO2.
 * VL53L5CX front LPn: GPIO4.
 *
 * Required Arduino libraries: Adafruit VL53L0X, SparkFun VL53L5CX.
 * The ESP32 Arduino core supplies Wire and driver/twai.h.
 * Use the breakout board logic levels and 3.3 V I2C pull-ups.
 * TJA1050: level-shift its 5 V RXD output before connecting to ESP32-S3.
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <SparkFun_VL53L5CX_Library.h>
#include <driver/twai.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#if defined(VL53L5CX_DISABLE_NB_TARGET_DETECTED) || \
    defined(VL53L5CX_DISABLE_TARGET_STATUS) || \
    defined(VL53L5CX_DISABLE_DISTANCE_MM)
#error Enable nb_target_detected, target_status and distance_mm in the SparkFun ULD.
#endif
#ifdef VL53L5CX_USE_RAW_FORMAT
#error Select standard millimeter output for the front sensor.
#endif

static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_10;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_11;
static constexpr int I2C_SDA_PIN = 8;
static constexpr int I2C_SCL_PIN = 9;
static constexpr int LEFT_XSHUT_PIN = 1;
static constexpr int RIGHT_XSHUT_PIN = 2;
static constexpr int FRONT_LPN_PIN = 4;
static constexpr uint8_t INVALID_CM = 255;
static constexpr uint8_t FAR_CM = 254;        // no target within sensor range = clear
// VL53L5CX: far targets often come back with a weak status (6, 10, 12...).
// Such a reading is trusted only as "something is close" when it is nearer
// than this; farther weak readings mean the path is clear.
static constexpr int FRONT_WEAK_NEAR_MM = 600;
static constexpr uint32_t SAMPLE_MAX_AGE_MS = 400;
static constexpr uint32_t FAULT_HOLD_MS = 150;      // bỏ qua lỗi đọc nếu số tốt gần nhất còn mới hơn mức này
static constexpr uint32_t DISTANCE_PERIOD_MS = 50;
static constexpr uint32_t RECOVER_AFTER_MS = 1000;  // không có số hợp lệ quá mức này -> khởi tạo lại
static constexpr uint32_t RECOVER_RETRY_MS = 3000;  // giãn cách giữa 2 lần khởi tạo lại

struct Frame {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
};

struct SampleTime {
    uint32_t at;
    bool seen;
};

struct Near {
    bool near;
    uint8_t clears;
};

static bool fresh(const SampleTime &sample, uint32_t now, uint32_t maxAgeMs);
static void stamp(SampleTime &sample, uint32_t now);
static void updateNear(Near &state, uint8_t distanceCm);

static bool fresh(const SampleTime &sample, uint32_t now, uint32_t maxAgeMs) {
    return sample.seen && (uint32_t)(now - sample.at) <= maxAgeMs;
}

static void stamp(SampleTime &sample, uint32_t now) {
    sample.at = now;
    sample.seen = true;
}

static void updateNear(Near &state, uint8_t distanceCm) {
    if (distanceCm < 15 || distanceCm == INVALID_CM) {
        state.near = true;
        state.clears = 0;
    } else if (distanceCm <= 30) {
        state.clears = 0;
    } else if (state.clears < 3 && ++state.clears == 3) {
        state.near = false;
    }
}

class CanPort {
public:
    bool installed = false;
    bool online = false;
    SampleTime installAt{};
    uint32_t rxCount = 0;
    uint32_t txCount = 0;
    uint32_t busOffCount = 0;
    uint32_t txFailedCount = 0;
    int state = -1;

    bool begin() {
        twai_general_config_t general =
            TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
        twai_timing_config_t timing = TWAI_TIMING_CONFIG_500KBITS();
        twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
        general.tx_queue_len = 0;
        general.rx_queue_len = 64;
        general.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_RX_QUEUE_FULL |
                                 TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED;

        stamp(installAt, millis());
        installed = twai_driver_install(&general, &timing, &filter) == ESP_OK;
        if (!installed) {
            return false;
        }
        online = (twai_start() == ESP_OK);
        return online;
    }

    bool service() {
        if (!installed) {
            if (!fresh(installAt, millis(), 999)) begin();
            return false;
        }
        twai_status_info_t info = {};
        if (twai_get_status_info(&info) != ESP_OK) {
            online = false;
            return false;
        }

        uint32_t alerts = 0;
        twai_read_alerts(&alerts, 0);
        state = info.state;
        txFailedCount = info.tx_failed_count;
        if (info.state == TWAI_STATE_BUS_OFF) {
            if (twai_initiate_recovery() == ESP_OK) {
                ++busOffCount;
            }
            online = false;
            return false;
        }
        if (info.state == TWAI_STATE_STOPPED) {
            twai_start();
            online = false;
            return false;
        }
        online = info.state == TWAI_STATE_RUNNING;
        return online && !(alerts & (TWAI_ALERT_BUS_OFF | TWAI_ALERT_RX_QUEUE_FULL));
    }

    bool send(const Frame &frame) {
        if (!online) {
            return false;
        }
        twai_message_t message = {};
        message.identifier = frame.id;
        message.data_length_code = frame.len;
        message.ss = 1;
        memcpy(message.data, frame.data, frame.len);
        if (twai_transmit(&message, 0) != ESP_OK) {
            return false;
        }
        ++txCount;
        return true;
    }


};

static CanPort canBus;
static SparkFun_VL53L5CX frontSensor;
static Adafruit_VL53L0X sideSensors[2];
// Last completed VL53L0X read. age distinguishes a fresh sample from a stale one.
struct SideDiagnostic {
    SampleTime received{};
    uint16_t mm = 0;
    uint8_t rangeStatus = 255;
    int api = 0;
};
static SideDiagnostic sideDiag[2];
static VL53L5CX_ResultsData frontResults;
static const int sideXshutPins[2] = {LEFT_XSHUT_PIN, RIGHT_XSHUT_PIN};
static bool sensorReady[3] = {false, false, false};
static uint8_t distanceCm[3] = {INVALID_CM, INVALID_CM, INVALID_CM};
static Near proximity[3] = {{true, 0}, {true, 0}, {true, 0}};
static SampleTime measuredAt[3], lastAeb, lastDistance, lastHeartbeat;
static bool pendingAeb = true;
static bool pendingDistance = true;
static bool pendingHeartbeat = true;
static bool frontReadError = false;
static uint32_t heldErrors[3] = {0, 0, 0};    // số lỗi đọc đã bỏ qua (xem Serial log)
static SampleTime lastGood[3], lastRecover;   // chỉ sensorTask (và setup) đọc/ghi
static uint32_t recoverCount = 0;
static SemaphoreHandle_t sampleMutex;

static void onFrontError(SF_VL53L5CX_ERROR_TYPE, uint32_t) {
    frontReadError = true;
}

static uint8_t toCentimeters(unsigned millimeters) {
    return millimeters >= 2540 ? 254 : millimeters / 10;
}

static void recordSampleLocked(int index, uint8_t newDistance, uint32_t now) {
    if (newDistance != INVALID_CM) stamp(lastGood[index], now);
    // Lỗi đọc khi đang có số đo tốt còn mới: giữ nguyên, không stamp thời gian,
    // để lỗi kéo dài vẫn chuyển sang 255 sau FAULT_HOLD_MS (hoặc 400 ms ở loop()).
    if (newDistance == INVALID_CM && distanceCm[index] != INVALID_CM &&
        fresh(measuredAt[index], now, FAULT_HOLD_MS)) {
        ++heldErrors[index];
        return;
    }
    bool invalidChanged = (distanceCm[index] == INVALID_CM) !=
                          (newDistance == INVALID_CM);
    bool wasNear = proximity[index].near;
    distanceCm[index] = newDistance;
    stamp(measuredAt[index], now);
    updateNear(proximity[index], newDistance);

    bool changed = invalidChanged || wasNear != proximity[index].near;
    pendingDistance |= changed;
    pendingAeb |= index == 0 && changed;
    pendingHeartbeat |= invalidChanged;
}

static void recordSample(int index, uint8_t newDistance, uint32_t now) {
    xSemaphoreTake(sampleMutex, portMAX_DELAY);
    recordSampleLocked(index, newDistance, now);
    xSemaphoreGive(sampleMutex);
}

static void initSensors() {
    // All three devices start at 0x29. Keep the front sensor off the I2C bus
    // until both side sensors have their own addresses (0x30 and 0x31).
    pinMode(FRONT_LPN_PIN, OUTPUT);
    digitalWrite(FRONT_LPN_PIN, LOW);
    for (int pin : sideXshutPins) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    bool i2cReady = Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
    Wire.setTimeOut(25);
    delay(10);

    for (int side = 0; side < 2 && i2cReady; ++side) {
        digitalWrite(sideXshutPins[side], HIGH);
        delay(10);
        uint8_t address = 0x30 + side;
        sensorReady[side + 1] =
            sideSensors[side].begin(address, false, &Wire);
        if (!sensorReady[side + 1]) {
            digitalWrite(sideXshutPins[side], LOW);
        }
        Serial.printf("VL53L0X %s: %s (0x%02X)\n",
                      side == 0 ? "left" : "right",
                      sensorReady[side + 1] ? "OK" : "FAIL", address);
    }

    digitalWrite(FRONT_LPN_PIN, HIGH);
    delay(10);
    // begin() của thư viện SparkFun cấp phát Dev và VL53L5CX_i2c bằng new mỗi lần gọi
    // mà không giải phóng: xóa bản cũ trước khi khởi tạo lại, kẻo hết RAM.
    delete frontSensor.Dev;
    frontSensor.Dev = nullptr;
    delete frontSensor.VL53L5CX_i2c;
    frontSensor.VL53L5CX_i2c = nullptr;
    frontSensor.setErrorCallback(onFrontError);
    sensorReady[0] = i2cReady && frontSensor.begin(0x29, Wire) &&
                     frontSensor.setResolution(16) &&
                     frontSensor.setRangingFrequency(15) &&
                     frontSensor.startRanging();
    Serial.printf("VL53L5CX front: %s (0x29)\n", sensorReady[0] ? "OK" : "FAIL");

    uint32_t now = millis();
    for (SampleTime &good : lastGood) stamp(good, now);   // cho cảm biến vừa khởi tạo 1 khoảng chờ
    stamp(lastRecover, now);
}

// Cảm biến bị reset giữa lúc truyền có thể giữ SDA ở mức thấp làm treo cả bus:
// nhả bằng tối đa 9 xung SCL rồi tạo điều kiện STOP. initSensors() mở lại Wire.
static void releaseI2CBus() {
    Wire.end();
    pinMode(I2C_SDA_PIN, INPUT_PULLUP);
    pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
    for (int pulse = 0; pulse < 9 && digitalRead(I2C_SDA_PIN) == LOW; ++pulse) {
        digitalWrite(I2C_SCL_PIN, LOW);
        delayMicroseconds(5);
        digitalWrite(I2C_SCL_PIN, HIGH);
        delayMicroseconds(5);
    }
    pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(I2C_SDA_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SDA_PIN, HIGH);
    delayMicroseconds(5);
    pinMode(I2C_SDA_PIN, INPUT);
    pinMode(I2C_SCL_PIN, INPUT);
}

static const char *const sensorNames[3] = {"front", "left", "right"};

static bool needsRecovery(uint32_t now) {
    for (int index = 0; index < 3; ++index) {
        if (!sensorReady[index] || !fresh(lastGood[index], now, RECOVER_AFTER_MS)) return true;
    }
    return false;
}

static void recoverSensors(uint32_t now) {
    ++recoverCount;
    Serial.printf("ToF loi keo dai, khoi tao lai lan %lu:", (unsigned long)recoverCount);
    for (int index = 0; index < 3; ++index) {
        Serial.printf(" %s=%s", sensorNames[index],
                      !sensorReady[index] ? "chua khoi tao duoc"
                      : !fresh(lastGood[index], now, RECOVER_AFTER_MS) ? "mat so do"
                      : "ok");
    }
    Serial.println();
    releaseI2CBus();
    initSensors();
}

static void pollFront(uint32_t now) {
    if (!sensorReady[0]) {
        return;
    }
    frontReadError = false;
    bool ready = frontSensor.isDataReady();
    if (frontReadError) {
        recordSample(0, INVALID_CM, now);
        return;
    }
    if (!ready) {
        return;
    }
    if (!frontSensor.getRangingData(&frontResults) || frontReadError) {
        recordSample(0, INVALID_CM, now);
        return;
    }

    int minimumMm = -1;
    // Same central 2 x 2 ROI as the supplied Node3 sketch (4 x 4 sensor mode).
    for (int zone = 0; zone < 16; ++zone) {
        if (zone != 5 && zone != 6 && zone != 9 && zone != 10) {
            continue;
        }
        for (int target = 0; target < frontResults.nb_target_detected[zone] &&
                             target < VL53L5CX_NB_TARGET_PER_ZONE; ++target) {
            int index = zone * VL53L5CX_NB_TARGET_PER_ZONE + target;
            int mm = frontResults.distance_mm[index];
            uint8_t status = frontResults.target_status[index];
            bool reliable = status == 5 || status == 9;
            bool weakButNear = status != 255 && mm > 0 && mm < FRONT_WEAK_NEAR_MM;
            if ((reliable || weakButNear) && mm >= 0 && (minimumMm < 0 || mm < minimumMm)) {
                minimumMm = mm;
            }
        }
    }
    // A successful read with no usable target in the central ROI = nothing in
    // range = clear. Only bus/driver errors above report INVALID_CM.
    uint8_t cm = minimumMm >= 0 ? toCentimeters(minimumMm) : FAR_CM;
    recordSample(0, cm, now);
}

static void pollSide(int side, uint32_t now) {
    if (!sensorReady[side + 1]) {
        return;
    }
    Adafruit_VL53L0X &sensor = sideSensors[side];
    VL53L0X_RangingMeasurementData_t measurement = {};
    VL53L0X_Error result = sensor.rangingTest(&measurement, false);
    uint32_t measuredNow = millis();
    xSemaphoreTake(sampleMutex, portMAX_DELAY);
    SideDiagnostic &diag = sideDiag[side];
    diag.api = result;
    diag.mm = measurement.RangeMilliMeter;
    diag.rangeStatus = measurement.RangeStatus;
    stamp(diag.received, measuredNow);
    // VL53L0X RangeStatus: 0 valid, 1 sigma / 2 signal (keep raw value as the
    // test sketch did), 3 min-range fail = target too close, 4 phase fail =
    // nothing within range (clear), 5 hardware fail. API errors stay invalid.
    uint8_t cm = INVALID_CM;
    if (result == VL53L0X_ERROR_NONE) {
        switch (measurement.RangeStatus) {
            case 3: cm = 0; break;
            case 4: cm = FAR_CM; break;
            case 5: cm = INVALID_CM; break;
            default: cm = toCentimeters(measurement.RangeMilliMeter); break;
        }
    }
    recordSampleLocked(side + 1, cm, measuredNow);
    xSemaphoreGive(sampleMutex);
}

static void publish(uint32_t now) {
    if (pendingAeb || !fresh(lastAeb, now, DISTANCE_PERIOD_MS - 1)) {
        Frame frame = {0x050, 2, {(uint8_t)proximity[0].near, distanceCm[0]}};
        if (!canBus.send(frame)) {
            return;
        }
        pendingAeb = false;
        stamp(lastAeb, now);
    }
    if (pendingDistance || !fresh(lastDistance, now, DISTANCE_PERIOD_MS - 1)) {
        Frame frame = {0x250, 3, {distanceCm[0], distanceCm[1], distanceCm[2]}};
        if (!canBus.send(frame)) {
            return;
        }
        pendingDistance = false;
        stamp(lastDistance, now);
    }
    if (pendingHeartbeat || !fresh(lastHeartbeat, now, 199)) {
        uint8_t error = distanceCm[0] == INVALID_CM ||
                        distanceCm[1] == INVALID_CM ||
                        distanceCm[2] == INVALID_CM;
        Frame frame = {0x702, 1, {error}};
        if (canBus.send(frame)) {
            pendingHeartbeat = false;
            stamp(lastHeartbeat, now);
        }
    }
}

static void sensorStep() {
    pollFront(millis());
    pollSide(0, millis());
    pollFront(millis());
    pollSide(1, millis());
    uint32_t now = millis();
    if (needsRecovery(now) && !fresh(lastRecover, now, RECOVER_RETRY_MS)) {
        recoverSensors(now);
    }
}

static void sensorTask(void *) {
    for (;;) {
        sensorStep();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void setup() {
    Serial.begin(115200);
    sampleMutex = xSemaphoreCreateMutex();
    if (!sampleMutex) {
        Serial.println("Sensor mutex failed");
        while (true) delay(1000);
    }
    initSensors();
    if (xTaskCreate(sensorTask, "tof", 8192, nullptr, 1, nullptr) != pdPASS) {
        Serial.println("Sensor task failed");
    }
    Serial.printf("CAN 500 kbit/s, TX GPIO%d, RX GPIO%d: %s\n",
                  (int)CAN_TX_PIN, (int)CAN_RX_PIN,
                  canBus.begin() ? "STARTED" : "FAILED");
}

void loop() {
    uint32_t now = millis();
    bool online = canBus.service();


    // Drain received frames; a crash frame is useful in the serial log.
    twai_message_t incoming = {};
    for (int count = 0; count < 24 && online &&
                        twai_receive(&incoming, 0) == ESP_OK; ++count) {
        ++canBus.rxCount;
        if (!incoming.extd && !incoming.rtr && incoming.identifier == 0x020 &&
            incoming.data_length_code == 2 && incoming.data[0] == 0xAA) {
            Serial.println("Crash event received");
        }
    }

    now = millis();
    xSemaphoreTake(sampleMutex, portMAX_DELAY);
    if (!online) pendingAeb = pendingDistance = pendingHeartbeat = true;
    for (int index = 0; index < 3; ++index) {
        if (distanceCm[index] != INVALID_CM &&
            !fresh(measuredAt[index], now, SAMPLE_MAX_AGE_MS)) {
            recordSampleLocked(index, INVALID_CM, now);
        }
    }
    if (online) {
        publish(now);
    }

    static uint32_t lastLogMs = 0;
    if ((uint32_t)(now - lastLogMs) >= 1000) {
        lastLogMs = now;
        Serial.printf("CAN online=%d state=%d rx=%lu tx=%lu tx_fail=%lu busoff=%lu | cm F/L/R=%u/%u/%u AEB=%u | held err F/L/R=%lu/%lu/%lu | ready F/L/R=%d/%d/%d reinit=%lu\n",
                      online, canBus.state, (unsigned long)canBus.rxCount,
                      (unsigned long)canBus.txCount,
                      (unsigned long)canBus.txFailedCount,
                      (unsigned long)canBus.busOffCount,
                      distanceCm[0], distanceCm[1], distanceCm[2],
                      (unsigned)proximity[0].near,
                      (unsigned long)heldErrors[0], (unsigned long)heldErrors[1],
                      (unsigned long)heldErrors[2],
                      sensorReady[0], sensorReady[1], sensorReady[2],
                      (unsigned long)recoverCount);
        for (int side = 0; side < 2; ++side) {
            const SideDiagnostic &diag = sideDiag[side];
            Serial.printf("  %s init=%d api=%d last_mm=%u range_status=%u age_ms=%ld\n",
                          side == 0 ? "L" : "R", sensorReady[side+1], diag.api,
                          (unsigned)diag.mm, (unsigned)diag.rangeStatus,
                          diag.received.seen ? (long)(now-diag.received.at) : -1L);
        }
    }
    xSemaphoreGive(sampleMutex);
    delay(1);
}
