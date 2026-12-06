// Golden pulse vectors for the portable TX parser and envelope generator.
#include "../../src/ir/Adafruit_seesawPeripheral_ir.h"
#include <assert.h>

using namespace SeesawIR;

static void pulse(Transmitter &tx, bool mark, uint16_t us) {
  Pulse p = tx.next();
  assert(p.mark == mark && p.us == us);
}

int main() {
  Transmitter tx;
  const uint8_t one = 1, two = 2;
  // Same transaction as the protocol example, changing the carrier to 56 kHz.
  uint8_t config[] = {0,    0,    0xDA, 0xC0, 25,   LSB_FIRST, 0x23,
                      0x28, 0x11, 0x94, 2,    0x30, 2,         0x30,
                      2,    0x30, 6,    0x9A, 2,    0x30};
  assert(tx.profile().carrierHz == 38000);
  assert(tx.write(CONFIG, config, sizeof(config)) == OK);
  assert(tx.profile().carrierHz == 56000 && tx.profile().dutyPercent == 25);
  const uint8_t first = 1, second = 0x80;
  assert(tx.write(TX_DATA, &first, 1) == OK);
  assert(tx.write(TX_DATA, &second, 1) == OK);
  pulse(tx, false, 0); // I2C chunk boundaries must not start a transmission.
  assert(tx.write(TX_SEND, &two, 1) == OK);
  pulse(tx, true, 9000);
  assert(tx.write(TX_CLEAR, &one, 1) == BUSY); // Does not cut off the frame.
  pulse(tx, false, 4500);
  for (int bit = 0; bit < 16; ++bit) {
    pulse(tx, true, 560);
    pulse(tx, false, (bit == 0 || bit == 15) ? 1690 : 560);
  }
  pulse(tx, true, 560);
  assert(tx.busy());
  pulse(tx, false, 0);
  assert(!tx.busy() && tx.queued() == 0 && tx.error() == BUSY);
  assert(tx.write(TX_CLEAR, &one, 1) == OK);

  // Differentiate bits by mark width instead. Omit both leader and trailer.
  uint8_t shortProfile[] = {0, 0, 0x94, 0x70, 33, MSB_FIRST, 0, 0, 0, 0,
                            0, 8, 0,    5,    0,  16,        0, 5, 0, 0};
  assert(tx.write(CONFIG, shortProfile, sizeof(shortProfile)) == OK);
  assert(tx.write(TX_DATA, &second, 1) == OK);
  assert(tx.write(TX_SEND, &one, 1) == OK);
  for (int bit = 0; bit < 8; ++bit) {
    pulse(tx, true, bit == 0 ? 16 : 8);
    pulse(tx, false, 5);
  }
  pulse(tx, false, 0);

  // Reject malformed configs and partial frames, without mutating old data.
  config[4] = 0;
  assert(tx.write(CONFIG, config, sizeof(config)) == BAD_COMMAND);
  assert(tx.profile().order == MSB_FIRST && tx.profile().dutyPercent == 33);
  assert(tx.write(TX_CLEAR, &one, 1) == OK);
  assert(tx.write(TX_DATA, &first, 1) == OK);
  assert(tx.write(TX_SEND, &two, 1) == BAD_LENGTH && !tx.busy());
  assert(tx.write(TX_CLEAR, &one, 1) == OK);
  uint8_t chunk[maxChunk] = {};
  assert(tx.write(TX_DATA, chunk, maxChunk) == OK);
  assert(tx.write(TX_DATA, chunk, maxChunk) == OK);
  assert(tx.write(TX_DATA, chunk, 4) == OK);
  assert(tx.write(TX_DATA, &first, 1) == FULL && tx.queued() == capacity);
  const uint8_t count = capacity;
  assert(tx.write(TX_SEND, &count, 1) == FULL && !tx.busy());
  assert(tx.write(TX_CLEAR, &one, 1) == OK && tx.queued() == 0);
  assert(tx.write(TX_DATA, chunk, maxChunk) == OK);
  assert(tx.write(TX_DATA, chunk, maxChunk) == OK);
  assert(tx.write(TX_DATA, chunk, 4) == OK);
  assert(tx.write(TX_SEND, &count, 1) == OK);
  uint8_t status[4];
  tx.readStatus(status);
  assert(status[0] == 1 && status[1] == 64 && status[2] == OK &&
         status[3] == 64);
  for (int bit = 0; bit < 512; ++bit) {
    pulse(tx, true, 8);
    pulse(tx, false, 5);
  }
  pulse(tx, false, 0);
  tx.readStatus(status);
  assert(status[0] == 0 && status[1] == 0);

  // The wire format is Hz, not a 16-bit frequency or a 38 kHz selector.
  shortProfile[1] = 1;
  shortProfile[2] = 0x86;
  shortProfile[3] = 0xA0;
  assert(tx.write(CONFIG, shortProfile, sizeof(shortProfile)) == OK);
  assert(tx.profile().carrierHz == 100000);
}
