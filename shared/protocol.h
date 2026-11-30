#ifndef YKM_FC_SHARED_PROTOCOL_H
#define YKM_FC_SHARED_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

static const uint8_t RC_DATA = 0x01;

#pragma pack(push, 1)
struct MessageRc {
  uint8_t type;
  uint16_t ch1;
  uint16_t ch2;
  uint16_t ch3;
  uint16_t ch4;
  int8_t ch5;
  int8_t ch6;
  int8_t ch7;
  int8_t ch8;
  uint8_t csum;
};
#pragma pack(pop)

static_assert(sizeof(MessageRc) == 14, "MessageRc must remain 14 bytes");
static_assert(offsetof(MessageRc, ch1) == 1 && offsetof(MessageRc, ch2) == 3 &&
                  offsetof(MessageRc, ch3) == 5 &&
                  offsetof(MessageRc, ch4) == 7 &&
                  offsetof(MessageRc, ch5) == 9 &&
                  offsetof(MessageRc, ch6) == 10 &&
                  offsetof(MessageRc, ch7) == 11 &&
                  offsetof(MessageRc, ch8) == 12,
              "MessageRc channel offsets must remain fixed");
static_assert(offsetof(MessageRc, csum) == 13,
              "MessageRc checksum must follow the first 13 bytes");

inline uint8_t calcChecksum(const MessageRc &message) {
  const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&message);
  uint8_t checksum = 0;
  for (size_t i = 0; i < 13; ++i) {
    checksum ^= bytes[i];
  }
  return checksum;
}

inline uint16_t decodeLittleEndianU16(const uint8_t *bytes) {
  return static_cast<uint16_t>(bytes[0]) |
         (static_cast<uint16_t>(bytes[1]) << 8);
}

inline int8_t encodeAux(uint16_t pulseUs) {
  if (pulseUs < 1000) pulseUs = 1000;
  if (pulseUs > 2000) pulseUs = 2000;
  return static_cast<int8_t>(
      (static_cast<int32_t>(pulseUs - 1000) * 200 / 1000) - 100);
}

#endif
