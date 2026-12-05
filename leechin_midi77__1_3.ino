/*
  ============================================================================
   ESP32 MIDI CONTROLLER  -  4 ปุ่ม / เสียง 2 แบบ (Drum, Piano) / จอ TFT
  ============================================================================
   - ส่ง MIDI ผ่าน Bluetooth (BLE MIDI) ไปยังมือถือ / คอม / DAW
   - ปุ่ม 4 ปุ่มใช้เล่นเสียง
   - กดปุ่ม 1 + ปุ่ม 4 พร้อมกัน  = สลับเสียง DRUM <-> PIANO
   - จอ TFT แสดงโหมดปัจจุบัน, ปุ่มที่กำลังกด, สถานะ Bluetooth

   ไลบรารีที่ต้องติดตั้ง (Library Manager):
     - Adafruit GFX Library
     - Adafruit ST7735 and ST7789 Library
     - BLE-MIDI  (by lathoub)   <- จะลง MIDI Library (Francois Best) ให้ด้วย
     - NimBLE-Arduino (ถ้า BLE-MIDI ขอ)

   Board: ESP32 Dev Module

   การต่อสาย
     จอ TFT (ST7735 1.44" 128x128)      ESP32
       VCC                     3V3
       GND                     GND
       SCL / SCK               GPIO 18
       SDA / MOSI              GPIO 23
       RES / RST               GPIO 4
       DC  / A0                GPIO 2
       CS                      GPIO 5
       BL / LED                3V3

     ปุ่ม (ขาหนึ่งต่อ GPIO อีกขาต่อ GND ไม่ต้องใช้ตัวต้านทาน)
       ปุ่ม 1                  GPIO 25
       ปุ่ม 2                  GPIO 26
       ปุ่ม 3                  GPIO 27
       ปุ่ม 4                  GPIO 32
  ============================================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Adafruit_ST7789.h>

// เสียงของคุณเอง: ถ้ามีไฟล์ samples.h อยู่ในโฟลเดอร์สเก็ตช์ จะเล่นไฟล์เสียงนั้นแทนเสียงสังเคราะห์
#if __has_include("samples.h")
#include "samples.h"
#define HAS_SAMPLES 1
#else
#define HAS_SAMPLES 0
#endif

// ชนิดข้อมูลของเสียง ต้องอยู่บนสุด (ก่อนฟังก์ชันทั้งหมด)
enum VoiceKind : uint8_t { V_DRUM, V_PIANO };
#define NPART 6                          // จำนวนฮาร์มอนิก/ออสซิลเลเตอร์ต่อเสียง
struct Voice {
  bool on; VoiceKind kind; uint8_t note; uint32_t age;
  float ph[NPART], inc[NPART], amp[NPART], dec[NPART];
  float sweep, sweepDec;                 // เสียงกลอง: pitch ตกเร็วตอนเริ่มตี
  float noiseAmp, noiseDec, lp, lp2;
  float metalAmp, metalDec;              // เสียงโลหะของฉาบ
  float attack, attackInc;
  float gain;
  const int16_t* data; uint32_t len, pos; // เล่นไฟล์เสียง
  float rel, relDec;
};


// 1 = ส่ง MIDI ผ่าน Bluetooth (ปกติ)
// 0 = ปิด Bluetooth ไว้ทดสอบจอ+ปุ่มเฉย ๆ (ไม่ต้องใช้ไลบรารี BLE-MIDI/NimBLE)
#define ENABLE_BLE 0

#if ENABLE_BLE
#include <BLEMIDI_Transport.h>
#include <hardware/BLEMIDI_ESP32_NimBLE.h>
BLEMIDI_CREATE_INSTANCE("ESP32 MIDI Pad", MIDI)
#endif

// 1 = มีเสียงออกลำโพง (MAX98357 + ลำโพง)   0 = ไม่ใช้ลำโพง
#define ENABLE_SPEAKER 1
#if ENABLE_SPEAKER
#include <ESP_I2S.h>
#endif

// ---------------------------------------------------------------------------
//  PINS
// ---------------------------------------------------------------------------
#define TFT_CS   5
#define TFT_DC   2
#define TFT_RST  4
const uint8_t BTN_PINS[4] = {25, 26, 27, 32};

// เลือกรุ่นจอ:  1 = ST7789 240x240 (1.3" / 1.54")   <- ลองอันนี้ก่อน
//               2 = ST7735 128x128 (1.44")
//               3 = ST7735 160x128 (1.8")
#define DISPLAY_TYPE 1

#if DISPLAY_TYPE == 1
Adafruit_ST7789 tft(TFT_CS, TFT_DC, TFT_RST);     // SCK=18, MOSI=23 (hardware SPI)
#else
Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
#endif

// ---------------------------------------------------------------------------
//  SOUNDS
// ---------------------------------------------------------------------------
enum Sound { S_DRUM, S_PIANO };

const char*   SOUND_NAMES[2] = {"DRUM", "PIANO"};
const uint16_t SOUND_COLOR[2] = {ST77XX_ORANGE, 0x04DF};   // ส้ม / ฟ้า

// กลอง: General MIDI drum map (channel 10)
const uint8_t DRUM_NOTES[4]  = {36, 38, 42, 46};
const char*   DRUM_LABELS[4] = {"KICK", "SNR", "HAT", "OPEN"};

// เปียโน: โน้ตคอร์ด C เมเจอร์ (channel 1)
const uint8_t PIANO_NOTES[4]  = {60, 64, 67, 72};
const char*   PIANO_LABELS[4] = {"C", "E", "G", "C2"};

const uint8_t DRUM_CH  = 10;
const uint8_t PIANO_CH = 1;
const uint8_t VELOCITY = 110;

// ---------------------------------------------------------------------------
//  STATE
// ---------------------------------------------------------------------------
Sound   sound = S_DRUM;
volatile bool btConnected = false;
volatile bool headerDirty = false;   // callback ของ Bluetooth ตั้งค่านี้ แล้ววาดใน loop()

bool     pressed[4]   = {false, false, false, false};  // สถานะหลัง debounce
bool     rawLast[4]   = {false, false, false, false};
uint32_t rawChangedAt[4] = {0, 0, 0, 0};
bool     noteActive[4] = {false, false, false, false};
uint8_t  activeNote[4], activeCh[4];
bool     comboLatch = false;
const uint32_t DEBOUNCE_MS = 15;

// ---------------------------------------------------------------------------
//  DISPLAY  (จอสี่เหลี่ยม 128 x 128)
// ---------------------------------------------------------------------------
// ขนาดทุกอย่างคำนวณจากขนาดจอ (ปรับตามจอ 128 / 160 / 240 อัตโนมัติ)
int W, H, SC;                       // SC = ตัวคูณขนาดตัวอักษร
int boxW, boxH, boxY, boxGap, boxX0, headH;

const char* labelOf(int i) { return sound == S_DRUM ? DRUM_LABELS[i] : PIANO_LABELS[i]; }

void calcLayout() {
  W = tft.width(); H = tft.height();
  SC    = (W >= 200) ? 2 : 1;
  headH = H * 30 / 128;
  boxW  = W * 26 / 128;
  boxGap = W * 4 / 128;
  boxX0 = (W - (4 * boxW + 3 * boxGap)) / 2;
  boxY  = H * 38 / 128;
  boxH  = H * 46 / 128;
}

void drawHeader() {
  tft.fillRect(0, 0, W, headH, SOUND_COLOR[sound]);
  tft.setTextColor(ST77XX_BLACK);
  tft.setTextSize(2 * SC);
  tft.setCursor(8 * SC, (headH - 14 * SC) / 2);
  tft.print(SOUND_NAMES[sound]);

  // จุดสถานะ Bluetooth (เขียว = เชื่อมต่อแล้ว, แดง = ยังไม่เชื่อมต่อ)
  int cx = W - 16 * SC, cy = headH / 2;
  tft.fillCircle(cx, cy, 6 * SC, btConnected ? ST77XX_GREEN : ST77XX_RED);
  tft.drawCircle(cx, cy, 7 * SC, ST77XX_BLACK);
}

void drawPad(int i) {
  int x = boxX0 + i * (boxW + boxGap);
  uint16_t col = SOUND_COLOR[sound];
  if (pressed[i]) tft.fillRoundRect(x, boxY, boxW, boxH, 6, col);
  else {
    tft.fillRoundRect(x, boxY, boxW, boxH, 6, ST77XX_BLACK);
    tft.drawRoundRect(x, boxY, boxW, boxH, 6, col);
  }
  tft.setTextSize(SC);
  tft.setTextColor(pressed[i] ? ST77XX_BLACK : ST77XX_WHITE);
  const char* l = labelOf(i);
  int w = strlen(l) * 6 * SC;
  tft.setCursor(x + (boxW - w) / 2, boxY + boxH / 2 - 4 * SC);
  tft.print(l);
  // เลขปุ่มด้านล่าง
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(x + boxW / 2 - 3 * SC, boxY + boxH + 6 * SC);
  tft.print(i + 1);
}

void drawAll() {
  Serial.println("drawAll()");
  tft.fillScreen(ST77XX_BLACK);
  drawHeader();
  for (int i = 0; i < 4; i++) drawPad(i);
  tft.setTextSize(SC);
  tft.setTextColor(0x7BEF);
  const char* hint = "Hold 1+4 = switch";
  tft.setCursor((W - (int)strlen(hint) * 6 * SC) / 2, H - 16 * SC);
  tft.print(hint);
}

// ---------------------------------------------------------------------------
//  AUDIO  (สร้างเสียงกลอง/เปียโนเองบน ESP32 -> MAX98357 -> ลำโพง)
//    MAX98357:  VIN->3V3  GND->GND  DIN->GPIO19  BCLK->GPIO21  LRC->GPIO22
// ---------------------------------------------------------------------------
#if ENABLE_SPEAKER
const uint8_t I2S_DIN  = 19;
const uint8_t I2S_BCLK = 21;
const uint8_t I2S_LRC  = 22;
#define SAMPLE_RATE 22050
#define BLOCK       128
#define NUM_VOICES  6
const float MASTER_VOLUME = 0.12f;       // 0.0 - 1.0 (ถ้าเสียงแตก/เบี้ยว ลดลง)

enum AudioKind : uint8_t { A_DRUM_ON, A_PIANO_ON, A_PIANO_OFF };
struct AudioEvt { AudioKind kind; uint8_t note, vel; };
I2SClass i2s;
QueueHandle_t audioQ;
Voice voices[NUM_VOICES];
uint32_t rng = 22222;

inline float noise() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (int32_t)rng * (1.0f / 2147483648.0f); }
inline float decayFor(float sec) { return expf(-1.0f / (sec * SAMPLE_RATE)); }

float sineTab[1024];                     // ตาราง sine ช่วยให้คำนวณเร็ว
inline float fastSin(float ph) { return sineTab[(int)(ph * 1024) & 1023]; }

int allocVoice() {
  int best = 0; uint32_t oldest = 0;
  for (int i = 0; i < NUM_VOICES; i++) {
    if (!voices[i].on) return i;
    if (voices[i].age >= oldest) { oldest = voices[i].age; best = i; }
  }
  return best;
}

void setPart(Voice& v, int p, float freq, float amp, float sec) {
  v.inc[p] = freq / SAMPLE_RATE; v.amp[p] = amp; v.dec[p] = decayFor(sec);
}

bool useSample(Voice& v, uint8_t note) {
#if HAS_SAMPLES
  const uint8_t N[8] = {36, 38, 42, 46, 60, 64, 67, 72};
  for (int i = 0; i < 8; i++)
    if (N[i] == note && SMP_LEN[i] > 0) {
      v.data = SMP_DATA[i]; v.len = SMP_LEN[i]; v.rel = 1.0f; v.relDec = 1.0f;
      return true;
    }
#endif
  return false;
}

void startDrum(uint8_t note, float vel) {
  if (note == 42)                        // ปิดฉาบ -> ตัดเสียงฉาบเปิด
    for (auto& o : voices) if (o.on && o.note == 46 && o.kind == V_DRUM) { o.metalDec = o.noiseDec = o.relDec = decayFor(0.01f); }
  Voice& v = voices[allocVoice()];
  v = Voice();
  v.on = true; v.kind = V_DRUM; v.note = note; v.gain = vel; v.attack = 1.0f;
  if (useSample(v, note)) return;
  switch (note) {
    case 36:  // kick: "ตุ้บ"
      setPart(v, 0, 60, 1.0f, 0.13f);
      setPart(v, 1, 120, 0.25f, 0.05f);  // ช่วยให้ลำโพงเล็กได้ยิน
      v.sweep = 2.5f; v.sweepDec = decayFor(0.025f);
      v.noiseAmp = 0.35f; v.noiseDec = decayFor(0.004f); break;
    case 38:  // snare: "แต๊ก"
      setPart(v, 0, 185, 0.55f, 0.05f);
      setPart(v, 1, 330, 0.35f, 0.035f);
      v.sweep = 0.4f; v.sweepDec = decayFor(0.01f);
      v.noiseAmp = 0.8f; v.noiseDec = decayFor(0.07f); break;
    case 42:  // closed hi-hat: "ชิก"
      v.metalAmp = 0.55f; v.metalDec = decayFor(0.025f);
      v.noiseAmp = 0.25f; v.noiseDec = decayFor(0.02f); break;
    default:  // 46 open hi-hat: "ฉ่าาา"
      v.metalAmp = 0.45f; v.metalDec = decayFor(0.22f);
      v.noiseAmp = 0.25f; v.noiseDec = decayFor(0.18f); break;
  }
  if (v.metalAmp > 0) {                  // คลื่นสี่เหลี่ยม 6 ความถี่ แบบดรัมแมชชีน
    const float F[NPART] = {2050, 3040, 3690, 5220, 5400, 8000};
    for (int p = 0; p < NPART; p++) v.inc[p] = F[p] / SAMPLE_RATE;
  }
}

void startPiano(uint8_t note, float vel) {
  Voice& v = voices[allocVoice()];
  v = Voice();
  v.on = true; v.kind = V_PIANO; v.note = note; v.gain = vel;
  if (useSample(v, note)) return;
  float f = 440.0f * powf(2.0f, (note - 69) / 12.0f);
  float len = 1.1f * powf(2.0f, (60 - note) / 24.0f);     // โน้ตสูงดับเร็วกว่า
  // สายคู่เพี้ยนกันนิดเดียว + ฮาร์มอนิกสูงดับเร็วกว่า
  setPart(v, 0, f,          0.36f, len);
  setPart(v, 1, f * 1.0025f, 0.24f, len * 0.7f);
  setPart(v, 2, f * 2.002f, 0.26f, len * 0.45f);
  setPart(v, 3, f * 3.008f, 0.15f, len * 0.28f);
  setPart(v, 4, f * 4.018f, 0.10f, len * 0.18f);
  setPart(v, 5, f * 5.035f, 0.07f, len * 0.12f);
  v.attack = 0; v.attackInc = 1.0f / (0.003f * SAMPLE_RATE);
  v.noiseAmp = 0.18f; v.noiseDec = decayFor(0.006f);      // เสียงค้อนเคาะสาย
}

void releasePiano(uint8_t note) {
  float r = decayFor(0.09f);                              // ปล่อยปุ่ม = แดมเปอร์หยุดสาย
  for (auto& v : voices)
    if (v.on && v.kind == V_PIANO && v.note == note) {
      v.relDec = r;
      for (int p = 0; p < NPART; p++) if (v.dec[p] > r) v.dec[p] = r;
    }
}

float renderVoice(Voice& v) {
  float out = 0, level = 0;
  if (v.data) {                                           // ---- ไฟล์เสียง ----
    out = v.data[v.pos++] * (1.3f / 32768.0f) * v.rel;
    v.rel *= v.relDec; v.age++;
    if (v.pos >= v.len || v.rel < 0.001f) v.on = false;
    return out * v.gain;
  }
  if (v.metalAmp > 0.0005f) {                             // ---- hi-hat ----
    float m = 0;
    for (int p = 0; p < NPART; p++) {
      v.ph[p] += v.inc[p]; if (v.ph[p] >= 1) v.ph[p] -= 1;
      m += v.ph[p] < 0.5f ? 1.0f : -1.0f;
    }
    m /= NPART;
    v.lp2 += 0.7f * (m - v.lp2); m -= v.lp2;              // ตัดเสียงต่ำออก
    out += m * 2.0f * v.metalAmp;
    v.metalAmp *= v.metalDec; level += v.metalAmp;
  } else {                                                // ---- kick / snare / piano ----
    float bend = 1.0f + v.sweep;
    v.sweep *= v.sweepDec;
    for (int p = 0; p < NPART; p++) {
      if (v.amp[p] <= 0.0005f) continue;
      v.ph[p] += v.inc[p] * bend; if (v.ph[p] >= 1) v.ph[p] -= 1;
      out += fastSin(v.ph[p]) * v.amp[p];
      v.amp[p] *= v.dec[p]; level += v.amp[p];
    }
  }
  if (v.noiseAmp > 0.0005f) {
    float nz = noise();
    v.lp += 0.25f * (nz - v.lp);
    nz = (v.kind == V_PIANO) ? v.lp : nz - v.lp;          // เปียโน=ทุ้ม, กลอง=แหลม
    out += nz * v.noiseAmp;
    v.noiseAmp *= v.noiseDec; level += v.noiseAmp;
  }
  if (v.attack < 1.0f) { out *= v.attack; v.attack += v.attackInc; }
  v.age++;
  if (level <= 0.001f) v.on = false;
  return out * v.gain;
}

void audioTask(void*) {
  static int16_t buf[BLOCK * 2];     // สเตอริโอ: ซ้าย/ขวาเหมือนกัน
  AudioEvt e;
  for (;;) {
    while (xQueueReceive(audioQ, &e, 0) == pdTRUE) {
      float vel = e.vel / 127.0f;
      if (e.kind == A_DRUM_ON)       startDrum(e.note, vel);
      else if (e.kind == A_PIANO_ON) startPiano(e.note, vel);
      else                           releasePiano(e.note);
    }
    for (int n = 0; n < BLOCK; n++) {
      float mix = 0;
      for (auto& v : voices) if (v.on) mix += renderVoice(v);
            static float low = 0;
      low += 0.12f * (mix - low);          // จับเสียงต่ำกว่าประมาณ 250 Hz
      float x = (mix - low) * MASTER_VOLUME;
      if (fabsf(x) > 0.7f)                                // จำกัดเฉพาะช่วงที่ดังเกิน กันเสียงแตก
        x = copysignf(0.7f + 0.3f * tanhf((fabsf(x) - 0.7f) / 0.3f), x);
      int16_t smp = (int16_t)(x * 30000);
      buf[n * 2] = smp; buf[n * 2 + 1] = smp;
    }
    if (i2s.write((uint8_t*)buf, sizeof(buf)) == 0)      // ถ้าไม่มีแอมป์/เริ่มไม่สำเร็จ ไม่ให้กิน CPU
      vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void audioBegin() {
  for (int i = 0; i < 1024; i++) sineTab[i] = sinf(6.2831853f * i / 1024);
  i2s.setPins(I2S_BCLK, I2S_LRC, I2S_DIN);
  if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO))
    Serial.println("I2S start failed");
  audioQ = xQueueCreate(16, sizeof(AudioEvt));
  xTaskCreatePinnedToCore(audioTask, "audio", 8192, nullptr, 5, nullptr, 1);
}
void audioOn(uint8_t note, uint8_t vel, bool drum) {
  AudioEvt e = {drum ? A_DRUM_ON : A_PIANO_ON, note, vel};
  xQueueSend(audioQ, &e, 0);
}
void audioOff(uint8_t note, bool piano) {
  if (!piano) return;                 // กลองไม่ต้อง note-off
  AudioEvt e = {A_PIANO_OFF, note, 0};
  xQueueSend(audioQ, &e, 0);
}
#else
void audioBegin() {}
void audioOn(uint8_t, uint8_t, bool) {}
void audioOff(uint8_t, bool) {}
#endif

// ---------------------------------------------------------------------------
//  MIDI
// ---------------------------------------------------------------------------
void midiOn(uint8_t note, uint8_t vel, uint8_t ch) {
#if ENABLE_BLE
  MIDI.sendNoteOn(note, vel, ch);
#endif
}
void midiOff(uint8_t note, uint8_t ch) {
#if ENABLE_BLE
  MIDI.sendNoteOff(note, 0, ch);
#endif
}
void midiProgram(uint8_t prog, uint8_t ch) {
#if ENABLE_BLE
  MIDI.sendProgramChange(prog, ch);
#endif
}

void noteOnFor(int i) {
  uint8_t note = (sound == S_DRUM) ? DRUM_NOTES[i]  : PIANO_NOTES[i];
  uint8_t ch   = (sound == S_DRUM) ? DRUM_CH        : PIANO_CH;
  midiOn(note, VELOCITY, ch);
  audioOn(note, VELOCITY, sound == S_DRUM);
  noteActive[i] = true; activeNote[i] = note; activeCh[i] = ch;
}

void noteOffFor(int i) {
  if (!noteActive[i]) return;
  midiOff(activeNote[i], activeCh[i]);
  audioOff(activeNote[i], activeCh[i] != DRUM_CH);
  noteActive[i] = false;
}

void switchSound() {
  for (int i = 0; i < 4; i++) noteOffFor(i);        // ปิดโน้ตค้างก่อนเปลี่ยน
  sound = (sound == S_DRUM) ? S_PIANO : S_DRUM;
  if (sound == S_PIANO) midiProgram(0, PIANO_CH);   // Acoustic Grand Piano
  drawAll();
}

// ---------------------------------------------------------------------------
//  BUTTONS
// ---------------------------------------------------------------------------
void onButtonChange(int i, bool down) {
  Serial.printf("button %d %s\n", i + 1, down ? "DOWN" : "up");
  pressed[i] = down;

  // ขณะสลับเสียง ไม่ส่งโน้ตของปุ่ม 1 และ 4
  bool comboKey = (i == 0 || i == 3);
  if (down) {
    if (!(comboLatch && comboKey)) noteOnFor(i);
  } else {
    noteOffFor(i);
  }
  drawPad(i);
}

void scanButtons() {
  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    bool raw = (digitalRead(BTN_PINS[i]) == LOW);
    if (raw != rawLast[i]) { rawLast[i] = raw; rawChangedAt[i] = now; }
    if (raw != pressed[i] && now - rawChangedAt[i] >= DEBOUNCE_MS) onButtonChange(i, raw);
  }

  // กดปุ่ม 1 + 4 พร้อมกัน -> สลับเสียง (ครั้งเดียวต่อการกด)
  if (pressed[0] && pressed[3] && !comboLatch) {
    comboLatch = true;
    switchSound();
  }
  if (!pressed[0] && !pressed[3]) comboLatch = false;
}

// ---------------------------------------------------------------------------
//  SETUP / LOOP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial.printf("Boot, reset reason = %d  (1=เปิดเครื่อง, 3=software, 4=crash, 5/6/7=watchdog, 9=ไฟไม่พอ)\n", (int)esp_reset_reason());

  for (auto p : BTN_PINS) pinMode(p, INPUT_PULLUP);

#if DISPLAY_TYPE == 1
  tft.init(240, 240);            // ST7789
  tft.setRotation(2);            // ถ้าภาพกลับหัว/กลับด้าน ลองเปลี่ยนเป็น 0, 1 หรือ 3
#elif DISPLAY_TYPE == 2
  tft.initR(INITR_144GREENTAB);  // ST7735 1.44" (ถ้าภาพเลื่อน ลอง INITR_BLACKTAB)
  tft.setRotation(0);
#else
  tft.initR(INITR_BLACKTAB);     // ST7735 1.8"
  tft.setRotation(1);
#endif
  calcLayout();
  audioBegin();
  drawAll();

#if ENABLE_BLE
  BLEMIDI.setHandleConnected([]()    { btConnected = true;  headerDirty = true; });
  BLEMIDI.setHandleDisconnected([]() { btConnected = false; headerDirty = true; });
  MIDI.begin();
#endif

  Serial.println("MIDI controller ready - connect via Bluetooth: ESP32 MIDI Pad");
}

void loop() {
  scanButtons();
  if (headerDirty) { headerDirty = false; drawHeader(); }
}
