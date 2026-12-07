#include <cstddef>
#include <cstdint>
#include <cstring>

#include "agribot_protocol.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace {

constexpr char kTag[] = "field_node";
constexpr uint32_t kOutboxMagic = 0x4147424e;
constexpr uint16_t kOutboxVersion = 1;
constexpr size_t kOutboxCapacity = 32;
constexpr uint32_t kSamplePeriodMs = 60 * 1000;
constexpr uint8_t kEspNowChannel = 1;
constexpr gpio_num_t kSoilAdcGpio = GPIO_NUM_2;
constexpr adc_channel_t kSoilAdcChannel = ADC_CHANNEL_2;
constexpr uint8_t kAdcSamples = 16;
constexpr uint8_t kSendAttempts = 3;
constexpr uint32_t kAckTimeoutMs = 450;
constexpr uint32_t kSendWindowMs = 5000;
constexpr uint32_t kSensorWarmupMs = 60;
constexpr uint8_t kBroadcastMac[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

struct StoredSample {
  uint32_t boot_id;
  uint32_t sequence;
  uint64_t uptime_ms;
  uint16_t soil_raw;
  uint8_t moisture_pct;
  uint8_t flags;
};

struct PersistentOutbox {
  uint32_t magic;
  uint16_t version;
  uint16_t head;
  uint16_t count;
  uint16_t reserved;
  uint32_t next_sequence;
  uint32_t dropped_samples;
  StoredSample samples[kOutboxCapacity];
};

struct ReceivedAck {
  uint32_t boot_id;
  uint32_t sequence;
};

RTC_DATA_ATTR uint32_t rtc_boot_id = 0;
RTC_DATA_ATTR uint64_t rtc_uptime_ms = 0;

nvs_handle_t nvsHandle;
PersistentOutbox outbox = {};
QueueHandle_t ackQueue;
uint8_t nodeMac[6] = {};
adc_oneshot_unit_handle_t adcHandle = nullptr;

esp_err_t persistOutbox(const PersistentOutbox& candidate) {
  esp_err_t err = nvs_set_blob(nvsHandle, "outbox", &candidate, sizeof(candidate));
  if (err != ESP_OK) return err;
  err = nvs_commit(nvsHandle);
  if (err == ESP_OK) outbox = candidate;
  return err;
}

esp_err_t loadOutbox() {
  esp_err_t err = nvs_open("field_node", NVS_READWRITE, &nvsHandle);
  if (err != ESP_OK) return err;

  size_t size = sizeof(outbox);
  err = nvs_get_blob(nvsHandle, "outbox", &outbox, &size);
  if (err == ESP_ERR_NVS_NOT_FOUND) {
    outbox = {};
    outbox.magic = kOutboxMagic;
    outbox.version = kOutboxVersion;
    outbox.next_sequence = 1;
    return persistOutbox(outbox);
  }
  if (err != ESP_OK) return err;
  if (size != sizeof(outbox) || outbox.magic != kOutboxMagic ||
      outbox.version != kOutboxVersion || outbox.head >= kOutboxCapacity ||
      outbox.count > kOutboxCapacity || outbox.next_sequence == 0) {
    ESP_LOGE(kTag, "Stored outbox format is invalid; refusing to overwrite it");
    return ESP_ERR_INVALID_STATE;
  }
  return ESP_OK;
}

esp_err_t appendSample(uint16_t raw, uint64_t uptimeMs) {
  PersistentOutbox next = outbox;
  if (next.count == kOutboxCapacity) {
    next.head = (next.head + 1) % kOutboxCapacity;
    --next.count;
    ++next.dropped_samples;
    ESP_LOGE(kTag, "Outbox full; oldest unacknowledged sample will be dropped");
  }

  const size_t tail = (next.head + next.count) % kOutboxCapacity;
  StoredSample sample = {};
  sample.boot_id = rtc_boot_id;
  sample.sequence = next.next_sequence++;
  sample.uptime_ms = uptimeMs;
  sample.soil_raw = raw;
  sample.moisture_pct = AGRIBOT_SOIL_PERCENT_UNAVAILABLE;
  next.samples[tail] = sample;
  ++next.count;
  if (next.next_sequence == 0) next.next_sequence = 1;
  return persistOutbox(next);
}

esp_err_t removeAcknowledged(uint32_t bootId, uint32_t sequence) {
  if (outbox.count == 0) return ESP_ERR_NOT_FOUND;
  const StoredSample& oldest = outbox.samples[outbox.head];
  if (oldest.boot_id != bootId || oldest.sequence != sequence) return ESP_ERR_NOT_FOUND;

  PersistentOutbox next = outbox;
  next.head = (next.head + 1) % kOutboxCapacity;
  --next.count;
  return persistOutbox(next);
}

esp_err_t initializeAdc() {
  adc_oneshot_unit_init_cfg_t unitConfig = {};
  unitConfig.unit_id = ADC_UNIT_1;
  unitConfig.ulp_mode = ADC_ULP_MODE_DISABLE;
  esp_err_t err = adc_oneshot_new_unit(&unitConfig, &adcHandle);
  if (err != ESP_OK) return err;

  adc_oneshot_chan_cfg_t channelConfig = {};
  channelConfig.atten = ADC_ATTEN_DB_12;
  channelConfig.bitwidth = ADC_BITWIDTH_DEFAULT;
  return adc_oneshot_config_channel(adcHandle, kSoilAdcChannel, &channelConfig);
}

esp_err_t readSoilRaw(uint16_t* result) {
  vTaskDelay(pdMS_TO_TICKS(kSensorWarmupMs));
  uint32_t total = 0;
  for (uint8_t i = 0; i < kAdcSamples; ++i) {
    int raw = 0;
    esp_err_t err = adc_oneshot_read(adcHandle, kSoilAdcChannel, &raw);
    if (err != ESP_OK) return err;
    if (raw < 0 || raw > 4095) return ESP_ERR_INVALID_RESPONSE;
    total += static_cast<uint32_t>(raw);
    if (i + 1 < kAdcSamples) vTaskDelay(pdMS_TO_TICKS(2));
  }
  *result = static_cast<uint16_t>((total + kAdcSamples / 2) / kAdcSamples);
  return ESP_OK;
}

void receiveAck(const uint8_t* sourceMac, const uint8_t* data, int length) {
  if (length != sizeof(AgribotFieldAckFrame)) return;
  AgribotFieldAckFrame frame = {};
  std::memcpy(&frame, data, sizeof(frame));
  if (frame.header.version != AGRIBOT_PROTOCOL_VERSION ||
      frame.header.type != AGRIBOT_MSG_FIELD_ACK ||
      frame.header.payload_length != sizeof(AgribotFieldAckFrame) - sizeof(AgribotFrameHeader) ||
      std::memcmp(frame.header.sender_mac, sourceMac, sizeof(frame.header.sender_mac)) != 0) {
    return;
  }
  ReceivedAck ack = {frame.acknowledged_boot_id, frame.acknowledged_sequence};
  if (ackQueue) xQueueSend(ackQueue, &ack, 0);
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void espNowReceiveCallback(const esp_now_recv_info_t* info, const uint8_t* data, int length) {
  if (info) receiveAck(info->src_addr, data, length);
}
#else
void espNowReceiveCallback(const uint8_t* sourceMac, const uint8_t* data, int length) {
  if (sourceMac) receiveAck(sourceMac, data, length);
}
#endif

esp_err_t initializeEspNow() {
  esp_err_t err = esp_netif_init();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
  err = esp_event_loop_create_default();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

  wifi_init_config_t wifiConfig = WIFI_INIT_CONFIG_DEFAULT();
  err = esp_wifi_init(&wifiConfig);
  if (err != ESP_OK) return err;
  if ((err = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK) return err;
  if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK) return err;
  if ((err = esp_wifi_start()) != ESP_OK) return err;
  if ((err = esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE)) != ESP_OK) return err;
  if ((err = esp_now_init()) != ESP_OK) return err;

  ackQueue = xQueueCreate(8, sizeof(ReceivedAck));
  if (!ackQueue) return ESP_ERR_NO_MEM;
  if ((err = esp_now_register_recv_cb(espNowReceiveCallback)) != ESP_OK) return err;

  esp_now_peer_info_t peer = {};
  std::memcpy(peer.peer_addr, kBroadcastMac, sizeof(kBroadcastMac));
  peer.channel = kEspNowChannel;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  err = esp_now_add_peer(&peer);
  if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) return err;
  return ESP_OK;
}

AgribotFieldSampleFrame makeSampleFrame(const StoredSample& sample) {
  AgribotFieldSampleFrame frame = {};
  frame.header.version = AGRIBOT_PROTOCOL_VERSION;
  frame.header.type = AGRIBOT_MSG_FIELD_SAMPLE;
  frame.header.payload_length = sizeof(frame) - sizeof(frame.header);
  std::memcpy(frame.header.sender_mac, nodeMac, sizeof(nodeMac));
  frame.header.boot_id = sample.boot_id;
  frame.header.sequence = sample.sequence;
  frame.header.uptime_ms = sample.uptime_ms;
  frame.soil_raw = sample.soil_raw;
  frame.soil_moisture_pct = sample.moisture_pct;
  frame.sample_flags = sample.flags;
  frame.dropped_samples = outbox.dropped_samples;
  if (outbox.dropped_samples > 0) frame.header.flags |= AGRIBOT_OUTBOX_OVERFLOWED;
  return frame;
}

bool waitForAck(const StoredSample& sample) {
  const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(kAckTimeoutMs);
  for (;;) {
    const TickType_t now = xTaskGetTickCount();
    if (now >= deadline) return false;
    ReceivedAck ack = {};
    if (xQueueReceive(ackQueue, &ack, deadline - now) != pdTRUE) return false;
    if (ack.boot_id == sample.boot_id && ack.sequence == sample.sequence) return true;
  }
}

void sendPendingSamples() {
  const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(kSendWindowMs) * 1000;
  while (outbox.count > 0 && esp_timer_get_time() < deadline) {
    const StoredSample sample = outbox.samples[outbox.head];
    bool acknowledged = false;
    AgribotFieldSampleFrame frame = makeSampleFrame(sample);

    for (uint8_t attempt = 0; attempt < kSendAttempts && !acknowledged; ++attempt) {
      const uint32_t jitterMs = esp_random() % 160;
      vTaskDelay(pdMS_TO_TICKS(jitterMs));
      esp_err_t err = esp_now_send(kBroadcastMac,
                                   reinterpret_cast<const uint8_t*>(&frame),
                                   sizeof(frame));
      if (err != ESP_OK) {
        ESP_LOGW(kTag, "ESP-NOW send failed: %s", esp_err_to_name(err));
        continue;
      }
      acknowledged = waitForAck(sample);
    }

    if (!acknowledged) {
      ESP_LOGI(kTag, "No Rover-A acknowledgement; retaining sequence %lu",
               static_cast<unsigned long>(sample.sequence));
      break;
    }
    esp_err_t err = removeAcknowledged(sample.boot_id, sample.sequence);
    if (err != ESP_OK) {
      ESP_LOGE(kTag, "Could not persist acknowledgement: %s", esp_err_to_name(err));
      break;
    }
  }
}

void sleepUntilNextSample() {
  const uint64_t awakeMs = static_cast<uint64_t>(esp_timer_get_time() / 1000);
  const uint64_t sleepMs = awakeMs < kSamplePeriodMs ? kSamplePeriodMs - awakeMs : 1000;
  rtc_uptime_ms += awakeMs + sleepMs;
  ESP_LOGI(kTag, "Sleeping for %llu ms", static_cast<unsigned long long>(sleepMs));
  ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(sleepMs * 1000ULL));
  esp_deep_sleep_start();
}

void failAndSleep(const char* stage, esp_err_t err) {
  ESP_LOGE(kTag, "%s failed: %s", stage, esp_err_to_name(err));
  sleepUntilNextSample();
}

}  // namespace

extern "C" void app_main() {
  const esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  if (wakeCause != ESP_SLEEP_WAKEUP_TIMER || rtc_boot_id == 0) {
    rtc_boot_id = esp_random();
    if (rtc_boot_id == 0) rtc_boot_id = 1;
    rtc_uptime_ms = 0;
  }

  esp_err_t err = nvs_flash_init();
  if (err != ESP_OK) failAndSleep("NVS init", err);
  err = loadOutbox();
  if (err != ESP_OK) failAndSleep("Outbox init", err);
  err = esp_read_mac(nodeMac, ESP_MAC_WIFI_STA);
  if (err != ESP_OK) failAndSleep("Station MAC read", err);
  err = initializeAdc();
  if (err != ESP_OK) failAndSleep("ADC init", err);

  uint16_t raw = 0;
  err = readSoilRaw(&raw);
  if (err != ESP_OK) failAndSleep("Soil ADC read", err);
  const uint64_t sampleUptimeMs = rtc_uptime_ms + esp_timer_get_time() / 1000;
  err = appendSample(raw, sampleUptimeMs);
  if (err != ESP_OK) {
    ESP_LOGE(kTag, "Could not persist soil sample: %s", esp_err_to_name(err));
    return;
  }
  ESP_LOGI(kTag, "Node MAC %02x:%02x:%02x:%02x:%02x:%02x, raw ADC %u, outbox %u",
           nodeMac[0], nodeMac[1], nodeMac[2], nodeMac[3], nodeMac[4], nodeMac[5],
           raw, outbox.count);

  err = initializeEspNow();
  if (err != ESP_OK) failAndSleep("ESP-NOW init", err);
  ESP_LOGW(kTag, "Development mode: broadcast ESP-NOW is unencrypted");
  sendPendingSamples();
  sleepUntilNextSample();
}
