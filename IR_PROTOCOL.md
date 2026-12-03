# Proposed I²C infrared module (0x14)

The host supplies a timing profile and data bytes. Seesaw turns each bit into
a mark (carrier on) and a space (carrier off). This covers pulse-distance and
pulse-width encodings; it is not a Manchester encoder. Bytes are sent in the
order written. The host supplies any address, checksum or complemented bytes
its remote protocol requires.

This first slice implements the TX command parser and envelope generator.
No shipped firmware advertises the module or drives an IR pin yet. A target
with the eventual backend will advertise option bit 20.

Every write starts with the module and register bytes. Multi-byte integers
are big-endian; the bit-order setting affects only the IR data on the wire.

| Register | Payload |
| --- | --- |
| `00 STATUS` | Read 4 bytes: TX busy (0/1), staged byte count, error, capacity. |
| `01 CONFIG` | Write 20 bytes: carrier Hz (u32), duty percent (u8, 1–99), bit order (u8, 0 LSB first / 1 MSB first), then seven u16 durations in µs: leader mark/space, zero mark/space, one mark/space, trailer mark. |
| `02 TX_DATA` | Append 1–30 payload bytes per write, up to 64 bytes per frame. No output yet. |
| `03 TX_SEND` | Write the expected total byte count (1–64). A mismatch rejects the frame. |
| `04 TX_CLEAR` | Write 1 while idle to discard staged bytes and clear the error. Keeps the profile. |

At reset the carrier is 38,000 Hz at 33% duty, LSB first, with timings
`9000, 4500, 560, 560, 560, 1690, 560`. A zero leader duration or trailer
mark omits that interval. Data durations must all be nonzero and the zero and
one symbols must differ. CONFIG changes the whole profile or nothing, and is
accepted only with an empty buffer. The carrier is a separate TX setting, not
tied to the receiver. Hardware backends must reject unsupported carrier
settings rather than silently substituting 38 kHz.

For example, these complete I²C writes would send four bytes as **one** frame.
Pauses between writes don't become gaps in the IR signal:

```text
14 01 00 00 94 70 21 00 23 28 11 94 02 30 02 30 02 30 06 9A 02 30
14 02 00 FF
14 02 34 CB
14 03 04
```

Poll STATUS with a timeout. On completion, busy and the staged byte count
both return to zero. Errors: 0 OK, 1 invalid command/config, 2 buffer full,
3 busy, 4 length mismatch. An invalid write does not partially append data or
alter an active frame. A nonzero error blocks a new send until TX_CLEAR.

**Receive direction (next):** use the active-low output of an external
38 kHz demodulating receiver. Seesaw should measure the envelope, recognize
the configured mark/space timings within tolerance and return decoded bytes
over I²C. The host won't need to sample edges, and the receiver neither
measures nor tracks the programmable TX carrier.
