#include <Arduino.h>
#include <I2S.h>
#include "Adafruit_TinyUSB.h"

// ---------- MAX98357A wiring ----------
static const int PIN_BCLK = 18;  // GP18 -> BCLK
static const int PIN_DATA = 20;  // GP20 -> DIN
// WS/LRC is implicitly BCLK+1 in this I2S lib => GP19

// ---------- USB Audio format ----------
static const uint32_t USB_RATE = 48000;
static const int CHANNELS = 2;
static const int BITS = 16;

// ---------- USB Audio device ----------
Adafruit_USBD_Audio usb;

// ---------- I2S ----------
I2S i2s(OUTPUT);

// ---------- Ring buffer ----------
static const uint32_t RB_SIZE = 65536; // power of 2
static uint8_t rb[RB_SIZE];

// monotonic counters
static volatile uint32_t rb_w = 0;
static volatile uint32_t rb_r = 0;

// Debug counters
static volatile uint32_t underrunCount = 0;
static volatile uint32_t overflowCount = 0;

static inline uint32_t rb_used_unsafe() { return (uint32_t)(rb_w - rb_r); }
static inline uint32_t rb_free_unsafe() { return (RB_SIZE - rb_used_unsafe()); }

static size_t rb_write_bytes(const uint8_t* data, size_t len) {
  uint32_t w, freeBytes;

  noInterrupts();
  w = rb_w;
  freeBytes = rb_free_unsafe();
  interrupts();

  size_t canWrite = (len <= freeBytes) ? len : freeBytes;
  if (canWrite < len) overflowCount++;

  uint32_t widx = w & (RB_SIZE - 1);
  uint32_t first = min<uint32_t>((uint32_t)canWrite, (uint32_t)(RB_SIZE - widx));
  memcpy(&rb[widx], data, first);
  if (canWrite > first) memcpy(&rb[0], data + first, canWrite - first);

  noInterrupts();
  rb_w = w + (uint32_t)canWrite;
  interrupts();

  return canWrite;
}

static size_t rb_read_bytes(uint8_t* out, size_t len) {
  uint32_t r, usedBytes;

  noInterrupts();
  r = rb_r;
  usedBytes = rb_used_unsafe();
  interrupts();

  size_t canRead = (len <= usedBytes) ? len : usedBytes;

  uint32_t ridx = r & (RB_SIZE - 1);
  uint32_t first = min<uint32_t>((uint32_t)canRead, (uint32_t)(RB_SIZE - ridx));
  memcpy(out, &rb[ridx], first);
  if (canRead > first) memcpy(out + first, &rb[0], canRead - first);

  noInterrupts();
  rb_r = r + (uint32_t)canRead;
  interrupts();

  return canRead;
}

size_t writeCB(const uint8_t* data, size_t len, Adafruit_USBD_Audio&) {
  return rb_write_bytes(data, len);
}

// ---------- 3-level playback rate control ----------
static int currentRate = (int)USB_RATE;

static void updateRateGearbox() {
  uint32_t used;
  noInterrupts();
  used = rb_used_unsafe();
  interrupts();

  // Thresholds: tune-free, simple, stable
  const uint32_t LOW  = RB_SIZE / 4;      // 25%
  const uint32_t HIGH = (RB_SIZE * 3) / 4; // 75%

  int newRate;
  if (used > HIGH)      newRate = 48600;  // buffer too full -> speed up drain
  else if (used < LOW)  newRate = 47850;  // buffer too empty -> slow down drain
  else                  newRate = 48000;  // stay nominal

  if (newRate != currentRate) {
    currentRate = newRate;
    i2s.setFrequency(currentRate); // adjusts PIO divider live
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  // ---- I2S setup ----
  i2s.setSysClk(USB_RATE);
  i2s.setBitsPerSample(16);

  // Give I2S DMA runway
  i2s.setBuffers(24, 1024);

  if (!i2s.setBCLK(PIN_BCLK)) {
    Serial.println("setBCLK failed");
    while (1) delay(1000);
  }
  if (!i2s.setDATA(PIN_DATA)) {
    Serial.println("setDATA failed");
    while (1) delay(1000);
  }
  if (!i2s.begin(USB_RATE)) {
    Serial.println("I2S begin failed");
    while (1) delay(1000);
  }

  // start nominal
  currentRate = USB_RATE;
  i2s.setFrequency(currentRate);

  // ---- USB Audio setup ----
  usb.setWriteCallback(writeCB);
  usb.begin(USB_RATE, CHANNELS, BITS);

  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }

  Serial.println("USB Speaker ready (48k/16-bit/stereo) -> MAX98357A");
}

void loop() {
  usb.updateLED();

  // Rate control every ~10ms (cheap and stable)
  static uint32_t lastCtl = 0;
  if (millis() - lastCtl >= 10) {
    lastCtl = millis();
    updateRateGearbox();
  }

  static int16_t lastL = 0, lastR = 0;

  const size_t FRAMES = 1024;
  static uint8_t  inBytes[FRAMES * 4];
  static uint32_t outWords[FRAMES];

  // Drain a couple of batches per loop
  for (int pass = 0; pass < 4; pass++) {
    if (i2s.availableForWrite() < (int)(FRAMES * 2)) break;

    size_t got = rb_read_bytes(inBytes, sizeof(inBytes));
    if (got < 4) {
      underrunCount++;
      // hold last sample (no discontinuity pop)
      uint32_t w = ((uint16_t)lastL << 16) | ((uint16_t)lastR);
      for (int i = 0; i < 64; i++) i2s.write((const uint8_t*)&w, 4);
      break;
    }

    size_t fullBytes = got & ~((size_t)3);
    size_t framesToPlay = fullBytes / 4;

    for (size_t i = 0; i < framesToPlay; i++) {
      size_t b = i * 4;
      int16_t L = (int16_t)((inBytes[b + 1] << 8) | inBytes[b + 0]);
      int16_t R = (int16_t)((inBytes[b + 3] << 8) | inBytes[b + 2]);
      lastL = L; lastR = R;
      outWords[i] = ((uint16_t)L << 16) | ((uint16_t)R);
    }

    (void)i2s.write((const uint8_t*)outWords, framesToPlay * 4);
  }

  // Debug (comment out while listening for pops)
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    uint32_t used;
    noInterrupts();
    used = rb_used_unsafe();
    interrupts();
    Serial.printf("rb_used=%luB  rate=%d  underrun=%lu  overflow=%lu\n",
                  (unsigned long)used, currentRate,
                  (unsigned long)underrunCount,
                  (unsigned long)overflowCount);
  }
}
