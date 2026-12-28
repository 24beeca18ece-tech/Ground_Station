"""
tools/test_firmware.py
=========================

Runs the flight firmware on the PC: V1Rocket.ino in full, and the EJECT logic of
FC.ino and FC_basic.ino. Each sketch is compiled unchanged against small Arduino stubs with a fake clock, fake sensors and a fake SD card, then
flown through a short mission. This checks the logic, not the hardware.

Skipped when no C++ compiler (g++ or clang++) is installed.

    python -m pytest tools/test_firmware.py -v
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
SKETCH = os.path.join(ROOT, "V1Rocket", "V1Rocket.ino")
CXX = shutil.which("g++") or shutil.which("clang++")

pytestmark = pytest.mark.skipif(CXX is None, reason="no C++ compiler")

ARDUINO_H = r"""
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <cstdarg>
#include <deque>
#include <string>
using std::isfinite;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define BUILTIN_SDCARD 254
extern uint32_t g_ms;
extern int g_pin[64];
inline uint32_t millis() { return g_ms; }
inline void delay(uint32_t ms) { g_ms += ms; }
inline void delayMicroseconds(unsigned) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { g_pin[p] = v; }
inline void digitalWriteFast(int p, int v) { g_pin[p] = v; }
inline int  digitalRead(int) { return HIGH; }
inline int  analogRead(int) { return 2000; }
inline void analogReadResolution(int) {}
inline void analogReadAveraging(int) {}
struct Port {
  std::deque<uint8_t> rx;
  std::string tx;
  void begin(long) {}
  void end() {}
  void addMemoryForRead(void*, size_t) {}
  void addMemoryForWrite(void*, size_t) {}
  int available() { return (int)rx.size(); }
  int read() { int b = rx.front(); rx.pop_front(); return b; }
  int availableForWrite() { return 4096; }
  size_t write(const uint8_t* p, size_t n) { tx.append((const char*)p, n); return n; }
  void print(const char* s) { tx += s; }
  void println(const char*) {}
  int printf(const char*, ...) { return 0; }
  operator bool() const { return true; }
};
extern Port Serial, Serial2, Serial7, Serial8;
"""

WIRE_H = r"""
#pragma once
#include <Arduino.h>
extern float g_pa, g_accG;
struct TwoWire {
  uint8_t dev = 0, reg = 0, buf[16]; int n = 0, pos = 0, wrote = 0;
  void begin() {} void end() {} void setClock(int) {} void setTimeout(int) {}
  void beginTransmission(uint8_t d) { dev = d; wrote = 0; }
  void write(uint8_t v) { if (wrote++ == 0) reg = v; }
  int endTransmission(bool = true) { return 0; }
  int requestFrom(uint8_t d, uint8_t count) {
    memset(buf, 0, sizeof buf); n = count; pos = 0;
    if (d == 0x6A && reg == 0x0F) buf[0] = 0x6C;
    if (d == 0x47 && reg == 0x01) buf[0] = 0x50;
    if (d == 0x6A && reg == 0x22) {
      int16_t z = (int16_t)(g_accG * 1024.0f);
      buf[10] = (uint8_t)z; buf[11] = (uint8_t)(z >> 8);
    }
    if (d == 0x47 && reg == 0x1D) {
      uint32_t t = 25u << 16, p = (uint32_t)(g_pa * 64.0f);
      for (int i = 0; i < 3; i++) { buf[i] = t >> (8 * i); buf[3 + i] = p >> (8 * i); }
    }
    return count;
  }
  int available() { return n - pos; }
  int read() { return buf[pos++]; }
};
extern TwoWire Wire;
"""

SD_H = r"""
#pragma once
#include <Arduino.h>
#define FILE_WRITE 1
extern std::string g_sd;
struct File {
  bool ok = false;
  size_t write(uint8_t b) { g_sd += (char)b; return 1; }
  size_t write(const uint8_t* p, size_t n) { g_sd.append((const char*)p, n); return n; }
  void println(const char* s) { g_sd += s; g_sd += "\n"; }
  void flush() {}
  operator bool() const { return ok; }
};
struct SDClass {
  bool begin(int) { return true; }
  File open(const char*, int) { File f; f.ok = true; return f; }
};
extern SDClass SD;
"""

EEPROM_H = r"""
#pragma once
#include <Arduino.h>
struct EEPROMClass {
  uint8_t mem[4096] = {0};
  template <class T> void get(int a, T& t) { memcpy(&t, mem + a, sizeof t); }
  template <class T> void put(int a, const T& t) { memcpy(mem + a, &t, sizeof t); }
};
extern EEPROMClass EEPROM;
"""

DRIVER = r"""
#include "sketch.inc"
#include <EEPROM.h>
uint32_t g_ms = 0; int g_pin[64]; float g_pa = 98000, g_accG = 1; std::string g_sd;
Port Serial, Serial2, Serial7, Serial8; TwoWire Wire; SDClass SD; EEPROMClass EEPROM;

static void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) { g_ms++; loop(); } }
static void setAgl(float m) { g_pa = 98000.0f * powf(1.0f - m / 44330.0f, 1.0f / 0.190294957f); }
static void receive(const std::string& body) {
  uint8_t sum = 0;
  Serial2.rx.push_back(0x7E);
  Serial2.rx.push_back(body.size() >> 8);
  Serial2.rx.push_back(body.size() & 0xFF);
  for (unsigned char c : body) { Serial2.rx.push_back(c); sum += c; }
  Serial2.rx.push_back(0xFF - sum);
}
static void command(char c) { receive(std::string("\x81\x00\x01\x28\x00", 5) + c); }
static void climbTo(float top) {
  g_accG = 8; run(200); g_accG = 1;
  for (float h = 0; h <= top; h += 1) { setAgl(h); run(20); }
}
static void land(float top) {
  for (float h = top; h >= 0; h -= 1) { setAgl(h); run(20); }
  run(8000);
}
#define SAY(name, value) printf("%s=%ld\n", name, (long)(value))

int main(int, char** argv) {
  std::string what = argv[1];
  setup();
  run(5000);
  SAY("pad_state", fsmState); SAY("pad_hold", g_pin[22]);
  if (what == "eject_then_fly") {
    // Two pad tests, then a normal flight with no further command.
    for (int i = 0; i < 2; i++) { command('E'); run(100); SAY("during", g_pin[22]); run(1500); }
    SAY("after", g_pin[22]); SAY("after_state", fsmState);
    climbTo(300); SAY("ascent_state", fsmState); SAY("ascent_hold", g_pin[22]);
    for (float h = 300; h >= 250; h -= 1) { setAgl(h); run(20); }
    SAY("apogee_state", fsmState); SAY("apogee_pin", g_pin[22]);
    land(250); SAY("landed_state", fsmState);
    command('E'); run(3000); SAY("landed_pin", g_pin[22]);
  } else if (what == "launch_during_test") {
    command('E'); run(300); climbTo(300);
    SAY("ascent_state", fsmState); SAY("ascent_hold", g_pin[22]);
  } else if (what == "pad_eject") {
    command('E'); run(100); SAY("during", g_pin[22]);
    run(1500); SAY("after", g_pin[22]);
  } else if (what == "flight") {
    climbTo(300); SAY("ascent_state", fsmState); SAY("ascent_hold", g_pin[22]);
    land(300); SAY("landed_state", fsmState); SAY("landed_pin", g_pin[22]);
    command('E'); run(100); SAY("during", g_pin[22]);
    run(3000); SAY("after", g_pin[22]);
  } else if (what == "flight_eject") {
    climbTo(300); command('E'); run(50);
    SAY("state", fsmState); SAY("pin", g_pin[22]);
    run(3000); SAY("after", g_pin[22]);
#ifdef SKETCH_V1
  } else if (what == "sd") {
    gLat = -89.123456; gLon = -179.123456;
    g_sd.clear(); run(20000); fputs(g_sd.c_str(), stdout);
  } else if (what == "gnss_fix") {
    // Everything sent to the radio over one second with a fix, as hex.
    Serial2.tx.clear();
    for (int i = 0; i < 1000; i++) {
      gQuality = 1; gSats = 12; gLastGgaMs = g_ms; strcpy(gTime, "082043.00");
      gLat = 26.721863; gLon = 84.307782; gAlt = 480.7f;
      run(1);
    }
    for (unsigned char c : Serial2.tx) printf("%02x", c);
  } else if (what == "long_frame") {
    // Valid frames longer than the 128-byte buffer, then a normal command.
    for (int n = 129; n <= 300; n++) {
      receive(std::string("\x81\x00\x01\x28\x00", 5) + std::string(n - 5, ' '));
      run(3);
    }
    SAY("bad", xbeeRxBadCks); SAY("frames", xbeeRxFrames); SAY("ignored", cmdIgnored);
    command('B'); run(5); SAY("tx", txEnabled);
#endif
  }
}
"""


def compile_sketch(build, sketch, *flags):
    for name, text in {"Arduino.h": ARDUINO_H, "Wire.h": WIRE_H, "SD.h": SD_H,
                       "EEPROM.h": EEPROM_H, "SPI.h": "", "main.cpp": DRIVER}.items():
        (build / name).write_text(text)
    shutil.copy(sketch, build / "sketch.inc")
    exe = build / "v1.exe"
    base = [CXX, "-std=c++17", "-O1", "-g", "-w", *flags, "-I", str(build),
            str(build / "main.cpp"), "-o", str(exe)]
    # The sanitizer turns an out-of-bounds read into a failure. MinGW has none.
    sanitized = base + ["-fsanitize=address,undefined", "-fno-sanitize-recover"]
    if subprocess.run(sanitized, capture_output=True).returncode:
        built = subprocess.run(base, capture_output=True, text=True)
        assert built.returncode == 0, built.stderr

    def run(scenario):
        done = subprocess.run([str(exe), scenario], capture_output=True,
                              text=True, timeout=60)
        assert done.returncode == 0, done.stderr[-3000:]
        return done.stdout

    return run


@pytest.fixture(scope="module")
def firmware(tmp_path_factory):
    return compile_sketch(tmp_path_factory.mktemp("v1"), SKETCH, "-DSKETCH_V1")


@pytest.fixture(scope="module", params=["V1Rocket/V1Rocket.ino", "FC/FC.ino",
                                        "FC/FC_basic.ino"])
def any_firmware(request, tmp_path_factory):
    return compile_sketch(tmp_path_factory.mktemp("any"),
                          os.path.join(os.environ.get("SKETCH_ROOT", ROOT), request.param))


def values(text):
    return {k: int(v) for k, v in
            (line.split("=") for line in text.splitlines() if "=" in line)}


def test_eject_on_the_pad_is_a_one_second_test_pulse(firmware):
    got = values(firmware("pad_eject"))
    assert (got["pad_state"], got["pad_hold"]) == (2, 1)
    assert (got["during"], got["after"]) == (0, 1)


def test_a_pad_eject_test_does_not_spoil_the_flight(any_firmware):
    got = values(any_firmware("eject_then_fly"))
    assert (got["during"], got["after"], got["after_state"]) == (0, 1, 2)
    assert (got["ascent_state"], got["ascent_hold"]) == (3, 1)
    assert got["apogee_state"] > 3 and got["apogee_pin"] == 0
    assert (got["landed_state"], got["landed_pin"]) == (7, 0)


def test_a_launch_during_the_pad_test_gets_its_hold_back(any_firmware):
    got = values(any_firmware("launch_during_test"))
    assert (got["ascent_state"], got["ascent_hold"]) == (3, 1)


def test_eject_in_flight_works_on_every_firmware(any_firmware):
    got = values(any_firmware("flight_eject"))
    assert (got["state"], got["pin"], got["after"]) == (4, 0, 0)


def test_eject_after_landing_leaves_the_solenoid_off(firmware):
    got = values(firmware("flight"))
    assert (got["ascent_state"], got["ascent_hold"]) == (3, 1)
    assert (got["landed_state"], got["landed_pin"]) == (7, 0)
    assert (got["during"], got["after"]) == (0, 0)


def test_eject_in_flight_releases_and_stays_released(firmware):
    got = values(firmware("flight_eject"))
    assert (got["state"], got["pin"], got["after"]) == (4, 0, 0)


def test_every_sensor_row_reaches_the_sd_card(firmware):
    rows = [line.split(",") for line in firmware("sd").splitlines()
            if "=" not in line]
    # The last half second is still queued when the run ends.
    assert len(rows) >= 1940
    assert all(len(row) == 18 for row in rows)
    times = [int(row[0]) for row in rows]
    assert all(b - a == 10 for a, b in zip(times, times[1:]))


def test_a_frame_with_a_gnss_fix_fits_the_radio_and_reaches_the_ground(firmware):
    from serial_worker import FrameSplitter
    from telemetry_packet import parse_frame
    wire = bytes.fromhex(firmware("gnss_fix").splitlines()[-1])
    streams = {}                    # destination -> payload bytes, in order
    while wire:
        assert wire[0] == 0x7E
        length = int.from_bytes(wire[1:3], "big")
        data, wire = wire[3:3 + length], wire[length + 4:]
        payload = data[14:]
        assert data[0] == 0x10 and len(payload) <= 116
        streams[data[2:10]] = streams.get(data[2:10], b"") + payload
    assert len(streams) == 2                              # RX1 and RX2
    packets = [parse_frame(frame) for stream in streams.values()
               for frame in FrameSplitter().feed(stream)]
    assert max(len(p.raw_frame) for p in packets) > 116   # needed splitting
    counts = sorted(p.packet_count for p in packets)
    assert len(counts) == 20 and counts[-1] - counts[0] == 19
    assert all(p.lat == pytest.approx(26.721863) for p in packets)


def test_frames_longer_than_the_buffer_are_skipped(firmware):
    got = values(firmware("long_frame"))
    assert got["bad"] == 0 and got["frames"] == 172
    assert got["ignored"] == 0
    assert got["tx"] == 0                   # the next command still works
