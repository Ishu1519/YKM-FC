#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "../shared/protocol.h"

int main() {
  assert(sizeof(MessageRc) == 14);
  assert(encodeAux(1000) == -100);
  assert(encodeAux(1250) == -50);
  assert(encodeAux(1499) == -1);
  assert(encodeAux(1500) == 0);
  assert(encodeAux(1501) == 0);
  assert(encodeAux(1750) == 50);
  assert(encodeAux(2000) == 100);
  assert(encodeAux(0) == -100);
  assert(encodeAux(65535) == 100);

  const uint8_t phoneFrame[16] = {
      0xDC, 0x05, 0xDC, 0x05, 0xE8, 0x03, 0xDC, 0x05,
      0xD0, 0x07, 0xE8, 0x03, 0xE8, 0x03, 0xE8, 0x03};
  const uint16_t expectedChannels[8] = {
      1500, 1500, 1000, 1500, 2000, 1000, 1000, 1000};
  for (uint8_t i = 0; i < 8; ++i) {
    assert(decodeLittleEndianU16(phoneFrame + i * 2) == expectedChannels[i]);
  }

  MessageRc packet = {};
  packet.type = RC_DATA;
  packet.ch1 = 1000;
  packet.ch2 = 1500;
  packet.ch3 = 2000;
  packet.ch4 = 1750;
  packet.ch5 = encodeAux(2000);
  packet.ch6 = encodeAux(1000);
  packet.csum = calcChecksum(packet);
  assert(packet.csum == calcChecksum(packet));

  MessageRc received;
  memcpy(&received, &packet, sizeof(packet));
  assert(memcmp(&packet, &received, sizeof(packet)) == 0);
  received.ch3++;
  assert(received.csum != calcChecksum(received));
  return 0;
}
