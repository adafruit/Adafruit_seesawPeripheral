/*! @file Adafruit_seesawPeripheral_ir.h
 * Provisional seesaw IR command set and hardware-independent TX frame builder.
 */
#pragma once

#include <stdint.h>
#include <string.h>

namespace SeesawIR {
constexpr uint8_t module = 0x14; ///< Proposed module; not advertised yet.
enum Register : uint8_t {
  STATUS = 0x00,   ///< Read: busy, queued bytes, error, capacity.
  CONFIG = 0x01,   ///< Write carrier, duty, bit order, and envelope timings.
  TX_DATA = 0x02,  ///< Append one chunk, without emitting any pulses.
  TX_SEND = 0x03,  ///< Commit the frame by writing its expected byte count.
  TX_CLEAR = 0x04, ///< Write 1 to discard a staged frame and clear an error.
};
enum Error : uint8_t {
  OK,          ///< No error.
  BAD_COMMAND, ///< Unknown register, malformed payload or invalid setting.
  FULL,        ///< Whole chunk rejected; no partial frame will be sent.
  BUSY,        ///< An active transmission owns the frame.
  BAD_LENGTH,  ///< Expected byte count does not match the queued frame.
};
/*! Order of the eight bits within each IR byte (never reverses byte order). */
enum BitOrder : uint8_t { LSB_FIRST = 0, MSB_FIRST = 1 };
constexpr uint8_t capacity = 64; ///< Two or more I2C writes can form one frame.
constexpr uint8_t maxChunk =
    30; ///< 32-byte Wire packet minus two header bytes.

/*! Timings in microseconds. A mark gates the transmit carrier on. */
struct Symbol {
  uint16_t mark, space;
};
/*! Carrier and envelope settings shared by every byte of a frame. */
struct Profile {
  uint32_t carrierHz; ///< Requested TX carrier; independent of RX hardware.
  uint8_t dutyPercent;
  BitOrder order;
  Symbol leader, zero, one;
  uint16_t trailerMark;
};
/*! One timed output interval, not one cycle of the carrier. */
struct Pulse {
  bool mark;
  uint16_t us; ///< Zero means end of frame, not an extra space.
};

/*! Feed writes and advance pulses from one execution context. The transport
 * must serialize calls; the timer backend owns real-time pulse scheduling.
 */
class Transmitter {
public:
  Profile profile() const { return settings; }
  bool busy() const { return sending; }
  uint8_t queued() const { return length; }
  Error error() const { return lastError; }

  /*! Encode the four-byte STATUS reply without consuming any data. */
  void readStatus(uint8_t out[4]) const {
    out[0] = sending;
    out[1] = length;
    out[2] = lastError;
    out[3] = capacity;
  }

  /*! Handle one complete register payload (module/register already removed). */
  Error write(uint8_t reg, const uint8_t *data, uint8_t size) {
    if (sending)
      return lastError = BUSY;
    if (size && !data)
      return lastError = BAD_COMMAND;
    if (reg == TX_CLEAR && size == 1 && data[0] == 1) {
      length = 0;
      return lastError = OK;
    }
    if (lastError != OK)
      return lastError; // Never send a truncated or otherwise rejected frame.
    switch (reg) {
    case CONFIG: {
      if (size != 20 || length != 0)
        return lastError = BAD_COMMAND;
      Profile p;
      p.carrierHz = (uint32_t)be16(data) << 16 | be16(data + 2);
      p.dutyPercent = data[4];
      if (!p.carrierHz || !p.dutyPercent || p.dutyPercent >= 100 ||
          data[5] > MSB_FIRST)
        return lastError = BAD_COMMAND;
      p.order = (BitOrder)data[5];
      p.leader = {be16(data + 6), be16(data + 8)};
      p.zero = {be16(data + 10), be16(data + 12)};
      p.one = {be16(data + 14), be16(data + 16)};
      p.trailerMark = be16(data + 18);
      if (!p.zero.mark || !p.zero.space || !p.one.mark || !p.one.space ||
          (p.zero.mark == p.one.mark && p.zero.space == p.one.space))
        return lastError = BAD_COMMAND;
      settings = p;
      return OK;
    }
    case TX_DATA:
      if (!size || size > maxChunk)
        return lastError = BAD_COMMAND;
      if (size > capacity - length)
        return lastError = FULL;
      memcpy(bytes + length, data, size);
      length += size;
      return OK;
    case TX_SEND:
      if (size != 1 || !length || data[0] != length)
        return lastError = BAD_LENGTH;
      phase = 0;
      sending = true;
      return OK;
    default:
      return lastError = BAD_COMMAND;
    }
  }

  /*! Call once to start and again after each returned duration has elapsed.
   * End-of-frame releases the buffer; the backend must leave the carrier off.
   */
  Pulse next() {
    const uint16_t trailer = 2 + 16 * (uint16_t)length;
    while (sending && phase <= trailer) {
      uint16_t n = phase++;
      bool mark = (n % 2 == 0);
      uint16_t us = 0;
      if (n < 2) {
        us = mark ? settings.leader.mark : settings.leader.space;
      } else if (n == trailer) {
        us = settings.trailerMark;
      } else {
        uint16_t bit = (n - 2) / 2;
        uint8_t shift = bit % 8;
        if (settings.order == MSB_FIRST)
          shift = 7 - shift;
        // The I2C byte order never changes; only bits within a byte reverse.
        const Symbol &s =
            ((bytes[bit / 8] >> shift) & 1) ? settings.one : settings.zero;
        us = mark ? s.mark : s.space;
      }
      if (us)
        return {mark, us};
    }
    if (sending) {
      sending = false;
      length = 0;
    }
    return {false, 0};
  }

private:
  static uint16_t be16(const uint8_t *p) { return (uint16_t)p[0] << 8 | p[1]; }
  Profile settings = {38000,      33,          LSB_FIRST, {9000, 4500},
                      {560, 560}, {560, 1690}, 560};
  uint8_t bytes[capacity];
  uint8_t length = 0;
  uint16_t phase = 0;
  bool sending = false;
  Error lastError = OK;
};
} // namespace SeesawIR
