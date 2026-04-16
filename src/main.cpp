#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include "tdma_protocol.h"

#define WIFI_CHANNEL 1
#define NODE_ID 1 // Cambia a 1..10 para cada nodo
#define BASESTATION_MAC {0xB8, 0xF8, 0x62, 0x04, 0x5F, 0x98} // MAC actualizada de la base station

static uint8_t basestation_mac[6] = BASESTATION_MAC;
static uint32_t tdma_epoch_us = 0;
static uint16_t tdma_cycle_us = 0;
static uint16_t tdma_slot_us = 0;
static uint16_t tdma_guard_us = 0;
static uint64_t tdma_unix_time_us = 0;
static bool tdma_ready = false;
static bool sync_started = false;
static uint32_t next_sample_us = 0;
static uint16_t sample_buffer[TDMA_MAX_SAMPLES_PER_PACKET] = {0};
static uint32_t sample_local_ts_buffer[TDMA_MAX_SAMPLES_PER_PACKET] = {0};
static uint8_t buffered_samples = 0;
static uint32_t first_sample_ts_us = 0;
static uint32_t dropped_sample_count = 0;
static uint16_t packet_seq = 1;
static uint32_t last_sent_cycle = UINT32_MAX;

// Generador de onda triangular simulada: 0 -> 10000 -> 0
static int32_t triangleValue = 0;
static bool triangleRising = true;
static const int32_t TRIANGLE_MIN = 0;
static const int32_t TRIANGLE_MAX = 10000;
static const int32_t TRIANGLE_STEP = 1;

static inline uint16_t readSensorValue() {
    if (triangleRising) {
        triangleValue += TRIANGLE_STEP;
        if (triangleValue >= TRIANGLE_MAX) {
            triangleValue = TRIANGLE_MAX;
            triangleRising = false;
        }
    } else {
        triangleValue -= TRIANGLE_STEP;
        if (triangleValue <= TRIANGLE_MIN) {
            triangleValue = TRIANGLE_MIN;
            triangleRising = true;
        }
    }

    return static_cast<uint16_t>(triangleValue);
}

static bool isMySlot(uint32_t now_us) {
    if (!tdma_ready || tdma_cycle_us == 0) {
        return false;
    }
    uint32_t offset = ((uint32_t)(NODE_ID - 1) * tdma_slot_us);
    uint32_t phase = (now_us - tdma_epoch_us) % tdma_cycle_us;
    uint32_t slot_start = offset + tdma_guard_us / 2;
    uint32_t slot_end = offset + tdma_slot_us - tdma_guard_us / 2;
    return (phase >= slot_start) && (phase < slot_end);
}

static uint32_t currentSlotCycle(uint32_t now_us) {
    if (!tdma_ready || tdma_cycle_us == 0) {
        return UINT32_MAX;
    }
    return (now_us - tdma_epoch_us) / tdma_cycle_us;
}

static inline uint64_t localMicrosToUnixUs(uint32_t sample_local_us) {
    // Convierte micros() local al tiempo absoluto tomando como ancla el ultimo SYNC TDMA.
    int32_t delta_us = static_cast<int32_t>(sample_local_us - tdma_epoch_us);
    int64_t sample_unix = static_cast<int64_t>(tdma_unix_time_us) + static_cast<int64_t>(delta_us);
    return sample_unix > 0 ? static_cast<uint64_t>(sample_unix) : 0;
}

static void sendDataPacket() {
    if (buffered_samples == 0) {
        return;
    }

    DataPacket packet;
    memset(&packet, 0, sizeof(packet));
    packet.type = PKT_DATA;
    packet.sender_id = NODE_ID;
    packet.packet_seq = packet_seq++;
    packet.base_ts_us = first_sample_ts_us;
    packet.sample_count = buffered_samples;
    for (uint8_t i = 0; i < buffered_samples; i++) {
        packet.samples[i] = sample_buffer[i];
    }

    size_t length = TDMA_DATA_HEADER_SIZE + buffered_samples * sizeof(uint16_t);
    esp_err_t result = esp_now_send(basestation_mac, reinterpret_cast<uint8_t*>(&packet), length);
    if (result == ESP_OK) {
        Serial.print("NODE: enviado paquete ");
        Serial.print(packet.packet_seq);
        Serial.print(" con ");
        Serial.print(buffered_samples);
        Serial.print(" muestras");
        if (tdma_ready) {
            uint64_t first_unix_us = localMicrosToUnixUs(sample_local_ts_buffer[0]);
            uint64_t last_unix_us = localMicrosToUnixUs(sample_local_ts_buffer[buffered_samples - 1]);
            bool unix_increasing = true;
            for (uint8_t i = 1; i < buffered_samples; i++) {
                uint64_t prev_unix = localMicrosToUnixUs(sample_local_ts_buffer[i - 1]);
                uint64_t curr_unix = localMicrosToUnixUs(sample_local_ts_buffer[i]);
                if (curr_unix <= prev_unix) {
                    unix_increasing = false;
                    break;
                }
            }
            Serial.printf(" | unix_first=%llu unix_last=%llu", static_cast<unsigned long long>(first_unix_us), static_cast<unsigned long long>(last_unix_us));
            Serial.print(" | abs_ts=");
            Serial.print(unix_increasing ? "OK" : "REV");
        }
        if (dropped_sample_count > 0) {
            Serial.print(" | drop=");
            Serial.print(dropped_sample_count);
            dropped_sample_count = 0;
        }
        Serial.println();
        buffered_samples = 0;
        first_sample_ts_us = 0;
    } else {
        Serial.print("NODE: error al enviar paquete ");
        Serial.println(result);
    }
}

static void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    Serial.print("NODE: ESP-NOW send status = ");
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "OK" : "ERROR");
}

static void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
    if (len != sizeof(SyncPacket)) {
        return;
    }
    SyncPacket packet;
    memcpy(&packet, incomingData, sizeof(packet));
    if (packet.type != PKT_SYNC || packet.version != TDMA_SYNC_VERSION) {
        return;
    }
    tdma_epoch_us = packet.epoch_us;
    tdma_cycle_us = packet.cycle_us;
    tdma_slot_us = packet.slot_us;
    tdma_guard_us = packet.guard_us;
    tdma_unix_time_us = packet.unix_time_us;
    tdma_ready = true;

    if (!sync_started) {
        // El muestreo arranca solo cuando llega el primer SYNC valido del basestation.
        sync_started = true;
        next_sample_us = micros();
        buffered_samples = 0;
        first_sample_ts_us = 0;
        dropped_sample_count = 0;
        last_sent_cycle = UINT32_MAX;
        Serial.println("NODE: primer SYNC recibido, inicio de muestreo habilitado");
    }

    Serial.print("NODE: sync recibido, ciclo= ");
    Serial.print(tdma_cycle_us);
    Serial.print(" us, slot= ");
    Serial.print(tdma_slot_us);
    Serial.print(" us, guard= ");
    Serial.print(tdma_guard_us);
    Serial.printf(" us, unix=%llu\n", static_cast<unsigned long long>(tdma_unix_time_us));
}

void setup() {
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    delay(100);
    esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.println("\n=== Nodo transmisor ESP32-C3 TDMA ===");
    Serial.printf("Node ID: %u\n", NODE_ID);
    Serial.print("Base Station MAC: ");
    for (int i = 0; i < 6; i++) {
        Serial.printf("%02X", basestation_mac[i]);
        if (i < 5) Serial.print(":");
    }
    Serial.println();

    if (esp_now_init() != ESP_OK) {
        Serial.println("NODE: error inicializando ESP-NOW");
        while (true) {
            delay(1000);
        }
    }
    esp_now_register_recv_cb(OnDataRecv);
    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, basestation_mac, 6);
    peerInfo.channel = WIFI_CHANNEL;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("NODE: error agregando peer del basestation");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("NODE: esperando sincronizacion TDMA...");
}

void loop() {
    uint32_t now_us = micros();

    if (!sync_started) {
        delay(0);
        return;
    }

    if ((int32_t)(now_us - next_sample_us) >= 0) {
        if (buffered_samples < TDMA_MAX_SAMPLES_PER_PACKET) {
            uint32_t sample_local_us = now_us;
            if (buffered_samples == 0) {
                first_sample_ts_us = sample_local_us;
            }
            sample_local_ts_buffer[buffered_samples] = sample_local_us;
            sample_buffer[buffered_samples++] = readSensorValue();
        } else {
            dropped_sample_count++;
        }
        next_sample_us += 1000; // Muestreo cada 1000us (1ms)
    }

    if (tdma_ready && isMySlot(now_us)) {
        uint32_t cycle = currentSlotCycle(now_us);
        if (cycle != last_sent_cycle && buffered_samples > 0) {
            sendDataPacket();
            last_sent_cycle = cycle;
        }
    }

    delay(0);
}
