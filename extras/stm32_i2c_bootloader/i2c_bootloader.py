"""Update an STM32 seesaw through the bundled USB-to-I2C bridge.

Without --image, identify the factory ROM and read the application vectors.
With --image, back up flash, update application pages, and verify every byte.
C011 Rev Z and C031 device 0x10016453 return the same 20-byte GET frame.
"""

import argparse
import hashlib
import time
from pathlib import Path

import serial

PROFILES = {
    "c011": {"rom": 0x64, "id": 0x0443, "hwid": 0x90, "ram_end": 0x20001800, "get_length": 20, "flash_kib": 32, "size_addr": 0x1FFF75A0},
    "c031": {"rom": 0x63, "id": 0x0453, "hwid": 0x91, "ram_end": 0x20003000, "get_length": 20, "flash_kib": 32, "size_addr": 0x1FFF75A0},
    "c051": {"rom": 0x76, "id": 0x044C, "hwid": 0x92, "ram_end": 0x20003000, "get_length": 20, "flash_kib": 64, "size_addr": 0x1FFF75A0},
    "g071": {"rom": 0x51, "id": 0x0460, "hwid": 0x93, "ram_end": 0x20009000, "get_length": 20, "flash_kib": 128, "size_addr": 0x1FFF75E0},
}
FLASH_BASE = 0x08000000
PAGE_SIZE = 2048
OPTION_BYTES = 0x1FFF7800
OPTION_SIZE = 128
BOOTLOAD_KEY = bytes.fromhex("B0 07 10 AD")
ACK = 0x79
BUSY = 0x76
# AN4221 command numbers and packet checksums are wire-protocol encodings.
GET = 0x00
GET_ID = 0x02
READ_MEMORY = 0x11
GO = 0x21
WRITE_NO_STRETCH = 0x32
ERASE_NO_STRETCH = 0x45


def report(message):
    print(message, end="\n\r", flush=True)


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def checksum(data):
    value = 0
    for byte in data:
        value ^= byte  # AN4221 appends the XOR of the packet bytes.
    return bytes(data) + bytes([value])


class SerialBridge:
    """The W/R/U ASCII protocol used by serial_i2c_bridge.ino."""

    def __init__(self, port, address=0x49):
        self.serial = serial.Serial(port, 115200, timeout=3, write_timeout=2)
        self.address = address
        time.sleep(2)  # Opening a classic Nano's USB port resets the bridge.
        self.serial.reset_input_buffer()

    def command(self, operation, values):
        # Commands are LF-delimited; replies use human-readable LF then CR.
        line = operation + " " + " ".join(f"{value:02X}" for value in values) + "\n"
        self.serial.write(line.encode("ascii"))
        answer = self.serial.readline().decode("ascii", errors="replace").strip()
        check(answer and not answer.startswith("ERR"),
              f"{line.strip()}: {answer or 'serial timeout'}")
        return answer

    def write(self, base, register, data):
        check(self.command("W", [self.address, base, register, *data]) == "OK",
              "Seesaw write failed")

    def read(self, base, register, length):
        answer = self.command("R", [self.address, base, register, length])
        check(answer.startswith("DATA "), answer)
        data = bytes.fromhex(answer[5:])
        check(len(data) == length, "Short seesaw response")
        return data

    def reset(self):
        self.write(0, 0x7F, [0xFF])
        time.sleep(0.1)


class Bootloader:
    def __init__(self, bridge, target="c011"):
        self.bridge = bridge
        self.profile = PROFILES[target]
        self.flash_size = self.profile["flash_kib"] * 1024
        self.app_size = self.flash_size - PAGE_SIZE

    def write(self, data):
        check(2 <= len(data) <= 32, "Packet exceeds the AVR Wire buffer")
        check(self.bridge.command("W", [self.profile["rom"], *data]) == "OK",
              "ROM I2C write failed")

    def read(self, length):
        check(1 <= length <= 32, "Read exceeds the AVR Wire buffer")
        answer = self.bridge.command("U", [self.profile["rom"], length])
        check(answer.startswith("DATA "), answer)
        data = bytes.fromhex(answer[5:])
        check(len(data) == length, "Short ROM response")
        return data

    def ack(self):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            result = self.read(1)[0]
            if result == ACK:
                return
            check(result == BUSY, f"ROM returned 0x{result:02X}, expected ACK")
            time.sleep(0.005)
        raise TimeoutError("ROM stayed busy for more than five seconds")

    def command(self, code):
        self.write(bytes([code, code ^ 0xFF]))  # Command and its complement.
        self.ack()

    def identify(self):
        self.command(GET_ID)
        product = self.read(3)
        self.ack()
        check(product == bytes([1]) + self.profile["id"].to_bytes(2, "big"),
              f"Wrong STM32 product ID for selected target: {product.hex()}")
        self.command(GET)
        # Both observed C011/C031 ROMs return 18 commands at protocol 0x11.
        # Read the complete 20-byte frame in one transaction.
        data = self.read(self.profile["get_length"])
        report(f"GET count {data[0]}, protocol 0x{data[1]:02X}; "
               f"expected count {self.profile['get_length'] - 2}")
        self.ack()
        versions = (0x11,) if self.profile["flash_kib"] == 32 else (0x11, 0x12)
        if self.profile == PROFILES["c051"]:
            versions += (0x20,)
        check(data[0] == self.profile["get_length"] - 2 and data[1] in versions,
              "Unsupported ROM version or command-frame length; no write attempted")
        required = (READ_MEMORY, GO, WRITE_NO_STRETCH, ERASE_NO_STRETCH)
        check(all(code in data[2:] for code in required),
              "ROM is missing required read/go/no-stretch write/erase commands")
        size = self.read_memory(self.profile["size_addr"], 2)
        check(int.from_bytes(size, "little") == self.profile["flash_kib"],
              "Factory flash size differs from selected part; no write attempted")
        report(f"ROM ID 0x{self.profile['id']:04X}, protocol 0x{data[1]:02X}")

    def address(self, address):
        self.write(checksum(address.to_bytes(4, "big")))
        self.ack()

    def read_memory(self, address, length):
        result = bytearray()
        while len(result) < length:
            count = min(32, length - len(result))
            self.command(READ_MEMORY)
            self.address(address + len(result))
            self.write(bytes([count - 1, (count - 1) ^ 0xFF]))
            self.ack()
            result.extend(self.read(count))
        return bytes(result)

    def erase(self, length):
        pages = (length + PAGE_SIZE - 1) // PAGE_SIZE
        check(1 <= pages <= self.app_size // PAGE_SIZE, "Refusing to erase the EEPROM page")
        for page in range(pages):
            self.command(ERASE_NO_STRETCH)
            self.write(checksum(bytes(2)))  # One page; fits even a 32-byte Wire buffer.
            self.ack()
            self.write(checksum(page.to_bytes(2, "big")))
            self.ack()
            if self.profile == PROFILES["g071"]:
                time.sleep(0.040)  # ST AN2606: G071 ROM V11.3 erase workaround.
        report(f"Erased application pages 0 through {pages - 1}; EEPROM excluded")

    def program(self, image):
        check(8 <= len(image) <= self.app_size, "Image overlaps reserved EEPROM")
        # C011 programs aligned 64-bit doublewords. A 24-byte data block plus
        # length/checksum fits the Nano's 32-byte Wire buffer.
        padded = image + bytes([0xFF]) * (-len(image) % 8)
        for offset in range(0, len(padded), 24):
            block = padded[offset:offset + 24]
            try:
                self.command(WRITE_NO_STRETCH)
                self.address(FLASH_BASE + offset)
                self.write(checksum(bytes([len(block) - 1]) + block))
                self.ack()
            except Exception as error:
                raise RuntimeError(
                    f"Programming failed at offset 0x{offset:04X}; "
                    "no automatic retry or Go attempted. Use SWD recovery."
                ) from error
            if offset % 3072 == 0:
                report(f"Programmed {offset + len(block)} / {len(padded)} bytes")
        return padded

    def go(self):
        self.command(GO)
        self.address(FLASH_BASE)


def validate_image(image, target="c011"):
    check(8 <= len(image) <= PROFILES[target]["flash_kib"] * 1024 - PAGE_SIZE,
          "Image must fit below the EEPROM page")
    stack = int.from_bytes(image[:4], "little")
    entry = int.from_bytes(image[4:8], "little")
    check(0x20000000 < stack <= PROFILES[target]["ram_end"] and stack % 8 == 0,
          "Image has an invalid selected-target stack pointer")
    check(entry & 1 and FLASH_BASE <= entry < FLASH_BASE + len(image),
          "Image has an invalid selected-target reset vector")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="USB serial port of the Arduino bridge")
    parser.add_argument("--target", choices=PROFILES, default="c011", help="MCU family, not inferred from the image")
    parser.add_argument("--rom", action="store_true", help="Target is already in ROM (including factory-blank chips)")
    parser.add_argument("--address", type=lambda value: int(value, 0), default=0x49)
    parser.add_argument("--image", type=Path, help="Application-only .bin, at most 30 KiB")
    parser.add_argument("--backup", type=Path, help="New full-flash backup; required with --image")
    parser.add_argument("--go", action="store_true", help="Restart seesaw after successful checks")
    args = parser.parse_args()
    check(8 <= args.address <= 0x77, "Use a non-reserved 7-bit seesaw address")
    image = None
    if args.image:
        image = args.image.read_bytes()
        validate_image(image, args.target)
        check(args.backup is not None and not args.backup.exists(),
              "Provide a new --backup filename before any erase")
    report(f"Adafruit STM32 {args.target.upper()} I2C bootloader demo")
    bridge = SerialBridge(args.port, args.address)
    try:
        expected_hwid = bytes([PROFILES[args.target]["hwid"]])
        if not args.rom:
            check(bridge.read(0, 1, 1) == expected_hwid, "Wrong seesaw hardware ID")
            bridge.write(0, 0x7E, BOOTLOAD_KEY)
            time.sleep(0.5)
        rom = Bootloader(bridge, args.target)
        rom.identify()
        report(f"Application vectors: {rom.read_memory(FLASH_BASE, 8).hex()}")
        if image is not None:
            options = rom.read_memory(OPTION_BYTES, OPTION_SIZE)
            report("Reading the full flash backup over I2C")
            original = rom.read_memory(FLASH_BASE, rom.flash_size)
            with args.backup.open("xb") as backup:
                backup.write(original)
            check(args.backup.read_bytes() == original, "Backup did not verify")
            report(f"Backed up all {rom.flash_size} flash bytes")
            rom.erase(len(image))
            padded = rom.program(image)
            check(rom.read_memory(FLASH_BASE, len(padded)) == padded,
                  "Application readback mismatch; refusing Go")
            check(rom.read_memory(FLASH_BASE + rom.app_size, PAGE_SIZE) == original[rom.app_size:],
                  "Reserved EEPROM page changed; refusing Go")
            check(rom.read_memory(OPTION_BYTES, OPTION_SIZE) == options,
                  "Option bytes changed; refusing Go")
            report(f"Verified image SHA256 {hashlib.sha256(image).hexdigest()}")
            report("EEPROM page and option bytes are unchanged")
        if args.go:
            rom.go()
            time.sleep(0.5)
            check(bridge.read(0, 1, 1) == expected_hwid, "Seesaw did not restart after ROM Go")
            bridge.reset()
            check(bridge.read(0, 1, 1) == expected_hwid, "Seesaw software reset failed after Go")
            report("Seesaw restarted and passed hardware-ID/software-reset checks")
    finally:
        bridge.serial.close()


if __name__ == "__main__":
    main()
