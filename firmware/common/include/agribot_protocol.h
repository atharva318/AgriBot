#pragma once

#include <stdint.h>

static constexpr uint8_t AGRIBOT_PROTOCOL_VERSION = 1;
static constexpr uint8_t AGRIBOT_MSG_FIELD_SAMPLE = 1;
static constexpr uint8_t AGRIBOT_MSG_FIELD_ACK = 2;
static constexpr uint8_t AGRIBOT_SOIL_CALIBRATED = 1 << 0;
static constexpr uint8_t AGRIBOT_OUTBOX_OVERFLOWED = 1 << 1;
static constexpr uint8_t AGRIBOT_SOIL_PERCENT_UNAVAILABLE = 0xff;

#pragma pack(push, 1)
struct AgribotFrameHeader {
  uint8_t version;
  uint8_t type;
  uint8_t payload_length;
  uint8_t flags;
  uint8_t sender_mac[6];
  uint32_t boot_id;
  uint32_t sequence;
  uint64_t uptime_ms;
};

struct AgribotFieldSampleFrame {
  AgribotFrameHeader header;
  uint16_t soil_raw;
  uint8_t soil_moisture_pct;
  uint8_t sample_flags;
  uint32_t dropped_samples;
};

struct AgribotFieldAckFrame {
  AgribotFrameHeader header;
  uint32_t acknowledged_boot_id;
  uint32_t acknowledged_sequence;
};
#pragma pack(pop)
