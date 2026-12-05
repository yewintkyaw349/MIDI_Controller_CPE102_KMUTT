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
const float MASTER_VOLUME = 0.7f;      // 0.0 - 1.0 (ถ้าเสียงแตก/เบี้ยว ลดลง)

enum VoiceKind : uint8_t { V_DRUM, V_PIANO };
enum AudioKind : uint8_t { A_DRUM_ON, A_PIANO_ON, A_PIANO_OFF };
struct AudioEvt { AudioKind kind; uint8_t note, vel; };
struct Voice {
  bool on; VoiceKind kind; uint8_t note; uint32_t age;
  float ph, f, fEnd, fDrop;
  float toneAmp, toneDec;
  float noiseAmp, noiseDec, lp;
  float bright, brightDec;
  float gain;
};

I2SClass i2s;
QueueHandle_t audioQ;
Voice voices[NUM_VOICES];
uint32_t rng = 22222;

inline float noise() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (int32_t)rng * (1.0f / 2147483648.0f); }
inline float decayFor(float sec) { return expf(-1.0f / (sec * SAMPLE_RATE)); }

int allocVoice() {
  int best = 0; uint32_t oldest = 0;
  for (int i = 0; i < NUM_VOICES; i++) {
    if (!voices[i].on) return i;
    if (voices[i].age >= oldest) { oldest = voices[i].age; best = i; }
  }
  return best;
}

void startDrum(uint8_t note, float vel) {
  Voice& v = voices[allocVoice()];
  v = Voice();
  v.on = true; v.kind = V_DRUM; v.note = note; v.gain = vel;
  switch (note) {
    case 36:  // kick
      v.f = 150; v.fEnd = 48; v.fDrop = decayFor(0.035f); v.toneAmp = 1.0f; v.toneDec = decayFor(0.35f); break;
    case 38:  // snare
      v.f = 200; v.fEnd = 180; v.fDrop = decayFor(0.02f); v.toneAmp = 0.5f; v.toneDec = decayFor(0.08f);
      v.noiseAmp = 0.7f; v.noiseDec = decayFor(0.15f); break;
    case 42:  // closed hi-hat
      v.noiseAmp = 0.5f; v.noiseDec = decayFor(0.045f); break;
    default:  // 46 open hi-hat
      v.noiseAmp = 0.5f; v.noiseDec = decayFor(0.35f); break;
  }
}

void startPiano(uint8_t note, float vel) {
  Voice& v = voices[allocVoice()];
  v = Voice();
  v.on = true; v.kind = V_PIANO; v.note = note; v.gain = vel;
  v.f = 440.0f * powf(2.0f, (note - 69) / 12.0f);
  float len = 2.2f - (note - 48) * 0.02f;           // โน้ตสูงดับเร็วกว่า
  if (len < 0.6f) len = 0.6f;
  v.toneAmp = 0.5f; v.toneDec = decayFor(len);
  v.bright = 1.0f;  v.brightDec = decayFor(0.35f);  // ช่วงต้นเสียงสดใส แล้วนุ่มลง
}

void releasePiano(uint8_t note) {
  for (auto& v : voices)
    if (v.on && v.kind == V_PIANO && v.note == note) v.toneDec = decayFor(0.15f);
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
      for (auto& v : voices) {
        if (!v.on) continue;
        float out = 0;
        if (v.toneAmp > 0.0001f) {
          if (v.kind == V_DRUM) {
            if (v.fDrop > 0) v.f = v.fEnd + (v.f - v.fEnd) * v.fDrop;
            v.ph += v.f / SAMPLE_RATE; if (v.ph >= 1) v.ph -= 1;
            out += sinf(6.2831853f * v.ph) * v.toneAmp;
          } else {
            v.ph += v.f / SAMPLE_RATE; if (v.ph >= 1) v.ph -= 1;
            float a = 6.2831853f * v.ph;
            float s = sinf(a) + v.bright * (0.45f * sinf(2 * a) + 0.25f * sinf(3 * a));
            out += s * v.toneAmp * 0.7f;
            v.bright *= v.brightDec;
          }
          v.toneAmp *= v.toneDec;
        }
        if (v.noiseAmp > 0.0001f) {
          float nz = noise();
          v.lp += 0.25f * (nz - v.lp); nz -= v.lp;       // high-pass: เสียงฉาบแหลม
          out += nz * v.noiseAmp; v.noiseAmp *= v.noiseDec;
        }
        mix += out * v.gain;
        v.age++;
        if (v.toneAmp <= 0.0001f && v.noiseAmp <= 0.0001f) v.on = false;
      }
      float x = mix * MASTER_VOLUME * 1.4f;
      x = x / (1.0f + fabsf(x));                         // soft clip กันเสียงแตก
      int16_t smp = (int16_t)(x * 30000);
      buf[n * 2] = smp; buf[n * 2 + 1] = smp;
    }
    if (i2s.write((uint8_t*)buf, sizeof(buf)) == 0)      // ถ้าไม่มีแอมป์/เริ่มไม่สำเร็จ ไม่ให้กิน CPU
      vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void audioBegin() {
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
