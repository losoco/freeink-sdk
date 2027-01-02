#include "AudioManager.h"

#include <BoardConfig.h>

// Capability-gated like FrontlightManager: devices without FREEINK_CAP_AUDIO
// compile the stub bodies at the bottom and link no I2S/codec code.
#if FREEINK_CAP_AUDIO

#include <Wire.h>
#include <driver/i2s_std.h>

#include <memory>

namespace freeink {

namespace {

constexpr uint32_t CODEC_I2C_HZ = 100000;  // OEM bus speed (shared with touch)
constexpr size_t READ_CHUNK = 1024;        // mono source bytes per loop pass
// 8K covered only the built-in WAV cues. The music player decodes minimp3 on
// this task, whose frame needs ~13 KB, so keep headroom for both.
constexpr uint32_t AUDIO_TASK_STACK = 24576;

// Playback task stack, reserved in .bss because only one playback task exists
// at a time. Using this static stack directly avoids allocating a second 24 KB
// stack from the internal heap while playing, keeping heap and contiguous
// blocks available for the decoder, display and UI.
StaticTask_t audioStaticTask;
StackType_t audioStaticStack[AUDIO_TASK_STACK / sizeof(StackType_t)];

// ES8388 playback init recovered from the Murphy OEM firmware — exact register
// order matters (staged mute -> clocks/format -> mixers -> power -> unmute).
struct RegVal {
  uint8_t reg, val;
};
constexpr RegVal ES8388_INIT[] = {
    {0x19, 0x04}, {0x01, 0x50}, {0x02, 0x00}, {0x08, 0x00}, {0x04, 0x3e}, {0x00, 0x12},
    {0x17, 0x18}, {0x18, 0x02}, {0x26, 0x1b}, {0x27, 0x90}, {0x2a, 0x90}, {0x2b, 0x80},
    {0x2d, 0x00}, {0x1b, 0x00}, {0x1a, 0x00}, {0x03, 0xff}, {0x09, 0x88}, {0x0a, 0xf0},
    {0x0b, 0x80}, {0x0c, 0x0e}, {0x0d, 0x02}, {0x10, 0x20}, {0x11, 0x20}, {0x2e, 0x1e},
    {0x2f, 0x1e}, {0x30, 0x1e}, {0x31, 0x1e}, {0x04, 0x3c}, {0x19, 0x00},
};

constexpr uint8_t ES8388_VOL_MAX_REG = 0x21;  // register full-scale for OUT volumes

// ES8311 playback init, mirroring M5Unified's PaperColor speaker bring-up
// (_speaker_enabled_cb_papercolor). The codec derives its internal MCLK from
// BCLK (reg 0x01 bit7 + reg 0x02 MULT_PRE=3, i.e. 32*fs * 8 = 256*fs), so no
// MCLK line is needed and the same init covers every sample rate. The 16-bit
// I2S SDP format (0x09) is set explicitly — M5Unified relies on the default.
constexpr RegVal ES8311_INIT[] = {
    {0x00, 0x80},  // RESET: CSM power on, slave mode
    {0x01, 0xB5},  // CLK_MANAGER: internal MCLK from BCLK pin, clocks on
    {0x02, 0x18},  // CLK_MANAGER: MULT_PRE x8 -> internal MCLK = 256*fs
    {0x09, 0x0C},  // SDP-in: I2S format, 16-bit
    {0x0D, 0x01},  // SYSTEM: power up analog circuitry
    {0x12, 0x00},  // SYSTEM: power up DAC
    {0x13, 0x10},  // SYSTEM: enable output to HP drive
    {0x32, 0xBF},  // DAC volume 0 dB; setVolume() applies the user level before playback
    {0x37, 0x08},  // DAC: bypass equalizer
};

constexpr RegVal ES8311_MCLK_16K_INIT[] = {
    {0x00, 0x80}, {0x01, 0x3F}, {0x02, 0x00}, {0x03, 0x10}, {0x04, 0x20},
    {0x05, 0x00}, {0x06, 0x03}, {0x07, 0x00}, {0x08, 0xFF}, {0x09, 0x0C},
    {0x0D, 0x01}, {0x12, 0x00}, {0x13, 0x10}, {0x32, 0xBF}, {0x37, 0x08},
};

// ES8311 DAC volume (register 0x32) is 0.5 dB/step: 0x00 = -95.5 dB,
// 0xBF = 0 dB, 0xFF = +32 dB. The Waveshare demo uses esp_codec_dev's default
// curve (-50..0 dB over 0..100 %) plus a +3.6 dB hardware-gain compensation
// (20*log10(3.3/5.0)). That curve leaves 35 % at about -32 dB, which is
// inaudible on this small speaker, so this port keeps the same register scale
// but compresses the span to -35..0 dB: reg = 0x80 + 0.7 * percent.
constexpr uint8_t ES8311_VOL_ZERO_PERCENT_REG = 0x80;

uint32_t readLE32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
uint16_t readLE16(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

bool isEs8311(BoardConfig::AudioOutput output) {
  return output == BoardConfig::AudioOutput::I2sEs8311 ||
         output == BoardConfig::AudioOutput::I2sEs8311Mclk16k;
}

bool isWm8978(BoardConfig::AudioOutput output) {
  return output == BoardConfig::AudioOutput::I2sWm8978;
}

bool configPresent(const BoardConfig::AudioConfig& cfg) {
  return cfg.output == BoardConfig::AudioOutput::I2sEs8388 || isEs8311(cfg.output) ||
         cfg.output == BoardConfig::AudioOutput::I2sDac || isWm8978(cfg.output);
}

// Slot 0 is BoardConfig::ACTIVE.audio, slot 1 is the board's optional second
// path (e.g. external WM8978). Returned by reference to the constexpr profile.
const BoardConfig::AudioConfig& slotCfg(int slot) {
  return slot == 0 ? BoardConfig::ACTIVE.audio : BoardConfig::activeSecondaryAudio();
}

// WM8978 uses 9-bit registers on 2-wire: the first control byte is
// (register << 1) | data[8], followed by data[7:0]. ES8311/ES8388 are 8-bit.
bool wm8978Write(int slot, uint8_t reg, uint16_t value) {
  const auto& cfg = slotCfg(slot);
  Wire.beginTransmission(cfg.codecAddr);
  Wire.write(static_cast<uint8_t>((reg << 1) | ((value >> 8) & 0x01)));
  Wire.write(static_cast<uint8_t>(value & 0xFF));
  return Wire.endTransmission() == 0;
}

// External WM8978 tone profile. The headphone analog PGA (R52/R53) has 1 dB
// steps; the DAC digital volume (R11/R12) adds 0.5 dB steps and per-channel
// balance, so the combined volume uses 0.5 dB resolution with a perceptual
// (linear-dB) taper spanning -56 dB to +6 dB. EQ presets are 5-band gain sets
// (dB) on the DAC path; 3D depth adds digital headroom so it does not clip.
constexpr int kWmEqBandCount = 5;
struct WmEqPreset {
  int8_t gainDb[kWmEqBandCount];
};
constexpr WmEqPreset kWmEqPresets[] = {
    {{0, 0, 0, 0, 0}},      // Off / flat
    {{3, -2, 1, 2, 3}},     // Pop
    {{2, 1, 0, 1, 2}},      // Classical
    {{6, 4, 0, 0, 0}},      // Bass boost
    {{-1, 0, 3, 3, 1}},     // Vocal
};
constexpr int kWmEqPresetCount = static_cast<int>(sizeof(kWmEqPresets) / sizeof(kWmEqPresets[0]));
// Centre/cutoff code for R18..R22: 01 for each band (105, 300, 850 Hz, 2.4k,
// 6.9k); bands 2-4 use the wide bandwidth bit.
constexpr uint16_t kWmEqCenterCode = 1u << 5;
constexpr uint16_t kWmEqBandCode(const int gainDb) {
  const int code = 12 - gainDb;  // 00000=+12dB, 01100=0dB, 11000=-12dB
  return static_cast<uint16_t>(code < 0 ? 0 : (code > 24 ? 24 : code));
}
constexpr uint16_t kWm3dDepth[] = {0, 4, 8, 12};
constexpr uint8_t kWm3dHeadroomHalfDb[] = {0, 4, 8, 12};  // -0, -2, -4, -6 dB

// Playback bring-up for the external WM8978, power-sequenced as recommended by
// the datasheet (minimise output pop/click): mute outputs, enable DAC/mixers,
// enable BUFIO + VMID, wait for VMID to settle, enable BIAS, then enable the
// output stages and remaining registers. The output volume registers stay
// muted (and the DAC soft-muted) until startPlayback() un-mutes.
struct WmRegVal {
  uint8_t reg;
  uint16_t val;
};

}  // namespace

bool AudioManager::present() const {
  return configPresent(BoardConfig::ACTIVE.audio) || configPresent(BoardConfig::activeSecondaryAudio());
}

bool AudioManager::hasSecondary() const {
  return configPresent(BoardConfig::activeSecondaryAudio());
}

bool AudioManager::routeIncludes(const int slot) const {
  if (slot == 0) return route_ != OutputRoute::Secondary;
  if (slot == 1) return route_ != OutputRoute::Primary && configPresent(slotCfg(1));
  return false;
}

bool AudioManager::slotReady(const int slot) const {
  return slot >= 0 && slot < 2 && slots_[slot].initialized && routeIncludes(slot);
}

bool AudioManager::codecWrite(int slot, uint8_t reg, uint8_t value) {
  const auto& cfg = slotCfg(slot);
  Wire.beginTransmission(cfg.codecAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Read back one register. Only used to diagnose the capture path; returns 0xFF
// when the codec does not ACK.
uint8_t AudioManager::codecRead(int slot, uint8_t reg) {
  const auto& cfg = slotCfg(slot);
  Wire.beginTransmission(cfg.codecAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom((int)cfg.codecAddr, 1) != 1) return 0xFF;
  return (uint8_t)Wire.read();
}

bool AudioManager::codecInit(int slot) {
  const auto& cfg = slotCfg(slot);
  if (cfg.output == BoardConfig::AudioOutput::None) return false;
  if (cfg.codecAddr == 0) return true;  // plain I2S DAC, nothing to configure

  if (isWm8978(cfg.output)) {
    static constexpr WmRegVal kRest[] = {
        {4, 0x010},   // I2S Philips, 16-bit data length
        {6, 0x000},   // MCLK from external pin (256*fs), no PLL, divide 1
        {7, 0x000},   // SR bits (overwritten per rate)
        {10, 0x008},  // DAC 128x oversampling
        {14, 0x008},  // ADC 128x oversampling
        {43, 0x010},  // INVROUT2 for the BTL speaker output (unused, left as init)
        {44, 0x000},  // Input_Cfg(0,0,0): all analogue inputs off
        {47, 0x100},  // PGABOOSTL
        {48, 0x100},  // PGABOOSTR
        {49, 0x002},  // thermal shutdown enable
        {50, 0x001},  // LOUT1 mixer: DAC enabled, 0 dB
        {51, 0x001},  // ROUT1 mixer: DAC enabled, 0 dB
    };
    Wire.begin(cfg.codecSda, cfg.codecScl, CODEC_I2C_HZ);
    for (int attempt = 0; attempt < 3; ++attempt) {
      bool ok = wm8978Write(slot, 0, 0x000);  // software reset
      delay(10);
      // 1) mute both output pairs (volume mute + zero-cross update)
      ok = ok && wm8978Write(slot, 52, 0x0C0) && wm8978Write(slot, 53, 0x1C0) &&
           wm8978Write(slot, 54, 0x0C0) && wm8978Write(slot, 55, 0x1C0);
      // 2) Program EQ/3D/limiter while the DAC is still disabled; EQ3DMODE in
      // R18 must only change with DAC/ADC powered down. Then DAC + mixers;
      // BUFIO + VMID (5k), BIAS still off; let VMID settle. R3 = 0x00F keeps
      // LMIX/RMIX + DACL/DACR on for the LOUT1/ROUT1 headphone path while
      // leaving LOUT2EN/ROUT2EN (BTL speaker) powered down.
      ok = ok && wm8978WriteEffects(slot);
      ok = ok && wm8978Write(slot, 3, 0x00F);
      ok = ok && wm8978Write(slot, 1, 0x017);  // BUFIOEN + VMIDSEL=5k, BIASEN=0
      if (ok) delay(250);
      // 3) bias on, then enable output stages
      ok = ok && wm8978Write(slot, 1, 0x01F);  // + BIASEN
      if (ok) delay(20);
      ok = ok && wm8978Write(slot, 2, 0x1B0);  // LOUT1/ROUT1 + BOOST
      for (size_t i = 0; ok && i < sizeof(kRest) / sizeof(kRest[0]); ++i) {
        ok = wm8978Write(slot, kRest[i].reg, kRest[i].val);
      }
      if (ok) {
        slots_[slot].codecRate = 0;  // slave mode with MCLK = 256*fs: rate-agnostic
        return true;
      }
      delay(100);
    }
    return false;
  }

  const RegVal* seq;
  size_t seqLen;
  if (cfg.output == BoardConfig::AudioOutput::I2sEs8311Mclk16k) {
    seq = ES8311_MCLK_16K_INIT;
    seqLen = sizeof(ES8311_MCLK_16K_INIT) / sizeof(ES8311_MCLK_16K_INIT[0]);
  } else if (cfg.output == BoardConfig::AudioOutput::I2sEs8311) {
    seq = ES8311_INIT;
    seqLen = sizeof(ES8311_INIT) / sizeof(ES8311_INIT[0]);
  } else {
    seq = ES8388_INIT;
    seqLen = sizeof(ES8388_INIT) / sizeof(ES8388_INIT[0]);
  }

  Wire.begin(cfg.codecSda, cfg.codecScl, CODEC_I2C_HZ);

  // The OEM firmware retries until the codec ACKs; three attempts is plenty
  // for a codec already powered.
  for (int attempt = 0; attempt < 3; ++attempt) {
    bool ok = true;
    for (size_t i = 0; i < seqLen; ++i) {
      if (!codecWrite(slot, seq[i].reg, seq[i].val)) {
        ok = false;
        break;
      }
    }
    if (ok) {
      slots_[slot].codecRate = cfg.output == BoardConfig::AudioOutput::I2sEs8311Mclk16k ? 16000 : 0;
      return true;
    }
    delay(100);
  }
  return false;
}

// ES8311 with an external MCLK: the I2S master always runs MCLK = 256*fs, so
// the codec's pre-divider and multiplier stay at 1 (reg 0x02 = 0) and the LRCK
// divider stays at 256 (reg 0x07/0x08 = 0x00/0xFF) for every rate. Only the
// DAC oversampling ratio changes between rate groups, matching the
// esp_codec_dev ES8311 clock table: 0x20 up to 16 kHz, 0x10 above.
// Registers are written while the DAC is muted (stop() muted it), so a rate
// switch on a running stream is silent.
//
// The 16 kHz values are byte-identical to ES8311_MCLK_16K_INIT, so existing
// sound feedback keeps its original clocking; this only adds the other rates.
bool AudioManager::codecConfigureRate(int slot, uint32_t sampleRate) {
  const auto& cfg = slotCfg(slot);
  if (isWm8978(cfg.output)) {
    if (slots_[slot].codecRate == sampleRate) return true;
    // R7 SR[2:0] (bits 3:1) selects the digital filter coefficient set:
    // 000=48k, 001=32k, 010=24k, 011=16k, 100=12k, 101=8k. 44.1k/22.05k/11.025k
    // use the nearest supported set as required by the datasheet.
    uint16_t sr = 0;
    if (sampleRate >= 44100) sr = 0;
    else if (sampleRate >= 32000) sr = 1;
    else if (sampleRate >= 22050) sr = 2;
    else if (sampleRate >= 16000) sr = 3;
    else if (sampleRate >= 11025) sr = 4;
    else sr = 5;
    if (!wm8978Write(slot, 7, static_cast<uint16_t>(sr << 1))) {
      slots_[slot].codecRate = 0;
      return false;
    }
    slots_[slot].codecRate = sampleRate;
    return true;
  }
  if (cfg.output != BoardConfig::AudioOutput::I2sEs8311Mclk16k) return true;
  if (slots_[slot].codecRate == sampleRate) return true;

  // DAC OSR: 0x20 for 8/11.025/12/16 kHz, 0x10 for 22.05/24/32/44.1/48 kHz.
  const uint8_t dacOsr = sampleRate > 16000 ? 0x10 : 0x20;
  const RegVal clocks[] = {
      {0x02, 0x00},  // CLK_MANAGER: pre-divider 1, multiplier 1
      {0x03, 0x10},  // ADC OSR
      {0x04, dacOsr},// DAC OSR
      {0x05, 0x00},  // ADC/DAC divider 1
      {0x06, 0x03},  // BCLK divider 4 -> BCLK = 64*fs
      {0x07, 0x00},  // LRCK divider high
      {0x08, 0xFF},  // LRCK divider low -> 256
  };
  for (const auto& rv : clocks) {
    if (!codecWrite(slot, rv.reg, rv.val)) {
      slots_[slot].codecRate = 0;
      return false;
    }
  }
  slots_[slot].codecRate = sampleRate;
  return true;
}

bool AudioManager::begin() {
  if (begun_) return true;
  if (!present()) return false;

  slots_[0] = {};
  slots_[1] = {};
  slots_[0].routed = routeIncludes(0);
  slots_[1].routed = routeIncludes(1);

  const auto& primary = slotCfg(0);
  if (primary.ampEnable != BoardConfig::PIN_UNASSIGNED) {
    pinMode(primary.ampEnable, OUTPUT);
    digitalWrite(primary.ampEnable, LOW);  // amp comes up only during playback
  }
  if (primary.enable != BoardConfig::PIN_UNASSIGNED) {
    pinMode(primary.enable, OUTPUT);
    digitalWrite(primary.enable, primary.enableActiveHigh ? HIGH : LOW);
    delay(10);  // codec rail ramp before the first I2C access
  }

  bool any = false;
  for (int slot = 0; slot < 2; ++slot) {
    if (!slots_[slot].routed) continue;
    const auto& cfg = slotCfg(slot);
    if (!configPresent(cfg)) continue;
    // ES8311 with external MCLK and WM8978 need a live clock for their
    // bring-up; establish a 16 kHz channel before touching codec registers.
    if ((cfg.output == BoardConfig::AudioOutput::I2sEs8311Mclk16k || isWm8978(cfg.output)) &&
        !ensureI2s(slot, 16000)) {
      log_e("audio mclk setup failed (slot %d)", slot);
      continue;
    }
    if (!codecInit(slot)) {
      log_e("audio codec init failed (slot %d)", slot);
      teardownI2s(slot);
      continue;
    }
    // codecInit() leaves the DAC unmuted; keep the idle line muted like stop() does
    // so the first play() starts from a silent codec state.
    codecMute(slot, true);
    slots_[slot].initialized = true;
    any = true;
  }
  if (!any) {
    rollbackBegin();
    return false;
  }
  begun_ = true;
  return true;
}

void AudioManager::setVolume(uint8_t percent) {
  if (percent > 100) percent = 100;
  volumePercent_ = percent;
  for (int slot = 0; slot < 2; ++slot) {
    if (!routeIncludes(slot)) continue;
    const auto& cfg = slotCfg(slot);
    if (cfg.codecAddr == 0) continue;
    if (isWm8978(cfg.output)) {
      wm8978ApplyVolume(slot, percent);
      continue;
    }
    if (isEs8311(cfg.output)) {
      // Perceived level, not a raw register position: 0 mutes, 1..100 % spans
      // -35..0 dB so the lower half stays usable on the small speaker. The vendor
      // curve and the +3.6 dB hardware compensation are folded into the scale;
      // 100 % lands on 0xC6, the demo's effective full-scale register.
      codecWrite(slot, 0x32,
                 percent == 0 ? 0x00
                              : static_cast<uint8_t>(ES8311_VOL_ZERO_PERCENT_REG + (percent * 7) / 10));
      continue;
    }
    const uint8_t reg = (uint8_t)((uint16_t)percent * ES8388_VOL_MAX_REG / 100);
    // OUT1 (0x2e/0x2f) and OUT2 (0x30/0x31) pairs, like the OEM volume path.
    codecWrite(slot, 0x2e, reg);
    codecWrite(slot, 0x2f, reg);
    codecWrite(slot, 0x30, reg);
    codecWrite(slot, 0x31, reg);
  }
}

void AudioManager::setWmTone(uint8_t eqPreset, uint8_t stereo3d, bool limiter, int8_t balance) {
  wmEqPreset_ = eqPreset < kWmEqPresetCount ? eqPreset : 0;
  wm3dLevel_ = stereo3d < 4 ? stereo3d : 0;
  wmLimiter_ = limiter;
  wmBalance_ = balance < -10 ? -10 : (balance > 10 ? 10 : balance);
  if (!begun_) return;
  for (int slot = 0; slot < 2; ++slot) {
    if (!isWm8978(slotCfg(slot).output) || !slotReady(slot)) continue;
    const bool active = playbackState_.load(std::memory_order_acquire) != PlaybackState::Idle;
    if (active) {
      codecMute(slot, true);
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    wm8978WriteEffects(slot);
    wm8978ApplyVolume(slot, volumePercent_);
    if (active) codecMute(slot, false);
  }
}

bool AudioManager::wm8978WriteEffects(int slot) {
  const int preset = wmEqPreset_ < kWmEqPresetCount ? wmEqPreset_ : 0;
  const auto& g = kWmEqPresets[preset].gainDb;
  bool ok = wm8978Write(slot, 18, static_cast<uint16_t>(0x100u | kWmEqCenterCode | kWmEqBandCode(g[0])));
  ok = ok && wm8978Write(slot, 19, static_cast<uint16_t>(0x100u | kWmEqCenterCode | kWmEqBandCode(g[1])));
  ok = ok && wm8978Write(slot, 20, static_cast<uint16_t>(0x100u | kWmEqCenterCode | kWmEqBandCode(g[2])));
  ok = ok && wm8978Write(slot, 21, static_cast<uint16_t>(0x100u | kWmEqCenterCode | kWmEqBandCode(g[3])));
  ok = ok && wm8978Write(slot, 22, static_cast<uint16_t>(kWmEqCenterCode | kWmEqBandCode(g[4])));
  const uint16_t depth = wm3dLevel_ < 4 ? kWm3dDepth[wm3dLevel_] : 0;
  ok = ok && wm8978Write(slot, 41, depth);
  ok = ok && wm8978Write(slot, 24, wmLimiter_ ? 0x173u : 0x032u);
  ok = ok && wm8978Write(slot, 25, 0x000u);
  return ok;
}

void AudioManager::wm8978ApplyVolume(int slot, uint8_t percent) {
  const bool mute = percent == 0;
  // Perceptual (linear-dB) taper with 0.5 dB resolution: 1..100 % maps from
  // -56 dB to +6 dB, matching the old firmware's +6 dB full-scale level.
  // Analog PGA supplies whole dB (including up to +6 dB gain); DAC digital
  // volume supplies only the remaining 0.5 dB step, 3D headroom and balance.
  int totalHalf = 0;
  if (!mute) {
    totalHalf = ((100 - percent) * 124 + 49) / 99 - 12;
  }
  // Floor division so a sub-zero total splits into whole-dB analog gain plus
  // a non-negative 0.5 dB digital attenuation step.
  const int analogDb = totalHalf >= 0 ? totalHalf / 2 : -((-totalHalf + 1) / 2);
  const int digitalBaseHalf = totalHalf - analogDb * 2;  // 0 or 1 half-dB
  const int headHalf = wm3dLevel_ < 4 ? kWm3dHeadroomHalfDb[wm3dLevel_] : 0;
  int leftHalf = digitalBaseHalf + headHalf + (wmBalance_ > 0 ? wmBalance_ * 2 : 0);
  int rightHalf = digitalBaseHalf + headHalf + (wmBalance_ < 0 ? -wmBalance_ * 2 : 0);
  if (leftHalf > 254) leftHalf = 254;
  if (rightHalf > 254) rightHalf = 254;
  const uint8_t ldig = mute ? 0x00 : static_cast<uint8_t>(255 - leftHalf);
  const uint8_t rdig = mute ? 0x00 : static_cast<uint8_t>(255 - rightHalf);
  wm8978Write(slot, 11, ldig);
  wm8978Write(slot, 12, static_cast<uint16_t>(0x100u | rdig));  // DACVU latch
  const uint8_t avol = static_cast<uint8_t>((mute ? 0x40 : (0x39 - analogDb)) | 0x80);
  wm8978Write(slot, 52, avol);
  wm8978Write(slot, 53, static_cast<uint16_t>(avol | 0x100u));  // HPVU latch
}

// DAC mute between alarms so nothing residual reaches the output.
void AudioManager::codecMute(int slot, bool mute) {
  const auto& cfg = slotCfg(slot);
  if (cfg.codecAddr == 0) return;
  if (isWm8978(cfg.output)) {
    // Use the WM8978 DAC soft mute (R10 bit6): it ramps the digital gain to
    // zero / back up instead of stepping, so clock switches and silence
    // priming cannot pop. R10 keeps DACOSR128 (bit3) set.
    wm8978Write(slot, 10, mute ? 0x048 : 0x008);
    return;
  }
  if (isEs8311(cfg.output)) {
    codecWrite(slot, 0x31, mute ? 0x60 : 0x00);  // DAC_MUTE bits
  } else {
    codecWrite(slot, 0x19, mute ? 0x04 : 0x00);  // ES8388 DACCONTROL3 soft mute
  }
}

void AudioManager::setAmp(bool on) {
  const auto& cfg = slotCfg(0);
  if (cfg.ampEnable == BoardConfig::PIN_UNASSIGNED) return;
  // ampEnable belongs to the primary board output (ES8311 + NS4150B). Keep it
  // LOW whenever the primary path is not routed (e.g. WM8978-only) or silent.
  const bool primaryActive = slots_[0].initialized && slots_[0].routed;
  digitalWrite(cfg.ampEnable, (on && primaryActive) ? HIGH : LOW);
}

void AudioManager::rollbackBegin() {
  setAmp(false);
  for (int slot = 0; slot < 2; ++slot) {
    teardownI2s(slot);
    const auto& cfg = slotCfg(slot);
    if (slot == 0 && cfg.enable != BoardConfig::PIN_UNASSIGNED) {
      digitalWrite(cfg.enable, cfg.enableActiveHigh ? LOW : HIGH);
    }
  }
}

void AudioManager::powerDown() {
  if (!begun_) return;
  stop();
  setAmp(false);
  for (int slot = 0; slot < 2; ++slot) {
    if (!slots_[slot].initialized) continue;
    const auto& cfg = slotCfg(slot);
    if (isWm8978(cfg.output)) {
      // Mute the outputs and soft-mute the DAC while the I2S clocks are still
      // running, then reset the codec. This keeps route switches and deep
      // sleep power-down free of an output pop.
      wm8978Write(slot, 52, 0x0C0);
      wm8978Write(slot, 53, 0x1C0);
      wm8978Write(slot, 54, 0x0C0);
      wm8978Write(slot, 55, 0x1C0);
      wm8978Write(slot, 10, 0x048);
      vTaskDelay(pdMS_TO_TICKS(30));
    }
    teardownI2s(slot);
    if (isEs8311(cfg.output)) {
      // Like M5Unified's disable path: drop the amp and the codec rail.
      setAmp(false);
      if (cfg.enable != BoardConfig::PIN_UNASSIGNED) {
        digitalWrite(cfg.enable, cfg.enableActiveHigh ? LOW : HIGH);
      }
    } else if (isWm8978(cfg.output)) {
      wm8978Write(slot, 0, 0x000);  // software reset powers the external codec down
    } else if (cfg.codecAddr != 0) {
      codecWrite(slot, 0x02, 0xff);  // ES8388 CHIPPOWER: everything off
    }
    slots_[slot].initialized = false;
  }
  begun_ = false;
}

bool AudioManager::parseWavHeader(const WavSource& source, WavInfo& info) {
  uint8_t hdr[12];
  if (!source.seek(0)) return false;
  if (source.read(hdr, 12) != 12) return false;
  if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return false;

  size_t pos = 12;
  bool haveFmt = false;
  for (int guard = 0; guard < 32; ++guard) {
    uint8_t chunk[8];
    if (!source.seek(pos) || source.read(chunk, 8) != 8) return false;
    const uint32_t size = readLE32(chunk + 4);
    pos += 8;

    if (memcmp(chunk, "fmt ", 4) == 0) {
      uint8_t fmt[16];
      if (size < 16 || source.read(fmt, 16) != 16) return false;
      const uint16_t audioFormat = readLE16(fmt);
      info.channels = readLE16(fmt + 2);
      info.sampleRate = readLE32(fmt + 4);
      info.bitsPerSample = readLE16(fmt + 14);
      if (audioFormat != 1) return false;  // PCM only
      haveFmt = true;
    } else if (memcmp(chunk, "data", 4) == 0) {
      info.dataStart = pos;
      info.dataLength = size;
      break;
    }
    pos += size + (size & 1);  // chunks are word-aligned
  }

  return haveFmt && info.dataStart != 0 && info.bitsPerSample == 16 &&
         (info.channels == 1 || info.channels == 2) && info.sampleRate >= 8000 &&
         info.sampleRate <= 48000;
}

bool AudioManager::ensureI2s(int slot, uint32_t sampleRate) {
  const auto& cfg = slotCfg(slot);
  auto& state = slots_[slot];
  i2s_chan_handle_t tx = (i2s_chan_handle_t)state.txChan;

  if (tx && state.currentRate == sampleRate) {
    // Channel exists but was disabled when the last playback drained.
    if (!state.chanEnabled) {
      if (i2s_channel_enable(tx) != ESP_OK) return false;
      state.chanEnabled = true;
    }
    return true;
  }

  if (tx) {
    // WM8978: soft-mute and let the ramp settle before touching the clocks, so
    // a sample-rate switch cannot click; startPlayback() un-mutes after the
    // silence priming.
    if (isWm8978(cfg.output) && begun_) {
      codecMute(slot, true);
      vTaskDelay(pdMS_TO_TICKS(60));
    }
    if (state.chanEnabled) i2s_channel_disable(tx);
    state.chanEnabled = false;
    i2s_std_clk_config_t clk = I2S_STD_CLK_DEFAULT_CONFIG(sampleRate);
    clk.mclk_multiple = I2S_MCLK_MULTIPLE_256;  // codec runs 256x MCLK/LRCK
    if (i2s_channel_reconfig_std_clock(tx, &clk) != ESP_OK) return false;
    if (i2s_channel_enable(tx) != ESP_OK) return false;
    state.chanEnabled = true;
    state.currentRate = sampleRate;
    return true;
  }

  // Primary uses I2S0, the second codec path uses I2S1 so both can stream at
  // once (e.g. on-board ES8311 speaker + external WM8978 headphones). Legacy
  // single-codec boards whose only codec is a WM8978 keep their I2S1 port.
  const i2s_port_t port = (slot == 1 || isWm8978(cfg.output)) ? I2S_NUM_1 : I2S_NUM_0;
  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(port, I2S_ROLE_MASTER);
  // Without auto_clear the DMA replays its last buffers on underrun — heard
  // as a looping stutter after playback stops.
  chanCfg.auto_clear = true;
  if (i2s_new_channel(&chanCfg, &tx, nullptr) != ESP_OK) return false;

  i2s_std_config_t std = {};
  std.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sampleRate);
  std.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  std.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  std.gpio_cfg.mclk = cfg.mclk == BoardConfig::PIN_UNASSIGNED ? I2S_GPIO_UNUSED
                                                              : (gpio_num_t)cfg.mclk;
  std.gpio_cfg.bclk = (gpio_num_t)cfg.bclk;
  std.gpio_cfg.ws = (gpio_num_t)cfg.lrclk;
  std.gpio_cfg.dout = (gpio_num_t)cfg.dout;
  std.gpio_cfg.din = I2S_GPIO_UNUSED;

  if (i2s_channel_init_std_mode(tx, &std) != ESP_OK) {
    i2s_del_channel(tx);
    return false;
  }
  if (i2s_channel_enable(tx) != ESP_OK) {
    i2s_del_channel(tx);
    return false;
  }
  state.txChan = tx;
  state.chanEnabled = true;
  state.currentRate = sampleRate;
  return true;
}

void AudioManager::teardownI2s(int slot) {
  auto& state = slots_[slot];
  if (!state.txChan) return;
  i2s_chan_handle_t tx = (i2s_chan_handle_t)state.txChan;
  if (state.chanEnabled) i2s_channel_disable(tx);
  i2s_del_channel(tx);
  state.txChan = nullptr;
  state.chanEnabled = false;
  state.currentRate = 0;
}

bool AudioManager::play(const WavSource& source, bool loop) {
  if (!begun_ && !begin()) return false;
  stop();

  WavInfo info;
  if (!parseWavHeader(source, info)) {
    log_e("unsupported WAV (need 16-bit PCM, 1-2ch, 8-48 kHz)");
    return false;
  }
  for (int slot = 0; slot < 2; ++slot) {
    if (!slotReady(slot)) continue;
    if (!ensureI2s(slot, info.sampleRate)) {
      log_e("i2s setup failed (slot %d)", slot);
      return false;
    }
    if (!codecConfigureRate(slot, info.sampleRate)) {
      log_e("codec clock setup failed for %u Hz (slot %d)", (unsigned)info.sampleRate, slot);
      return false;
    }
  }
  if (!source.seek(info.dataStart)) return false;

  return startPlayback(source, info, loop);
}

bool AudioManager::playPcm(const PcmSource& source, uint32_t sampleRate, uint8_t channels) {
  if (!source.read || sampleRate < 8000 || sampleRate > 48000 || (channels != 1 && channels != 2)) {
    log_e("unsupported PCM (need 16-bit LE, 1-2ch, 8-48 kHz)");
    return false;
  }
  if (!begun_ && !begin()) return false;
  stop();
  if (source.seek && !source.seek(0)) {
    log_e("PCM source seek failed");
    return false;
  }
  for (int slot = 0; slot < 2; ++slot) {
    if (!slotReady(slot)) continue;
    if (!ensureI2s(slot, sampleRate)) {
      log_e("i2s setup failed (slot %d)", slot);
      return false;
    }
    if (!codecConfigureRate(slot, sampleRate)) {
      log_e("codec clock setup failed for %u Hz (slot %d)", (unsigned)sampleRate, slot);
      return false;
    }
  }

  WavInfo info;
  info.sampleRate = sampleRate;
  info.channels = channels;
  info.bitsPerSample = 16;

  WavSource wavSource;
  wavSource.read = source.read;
  wavSource.seek = source.seek;
  return startPlayback(wavSource, info, false);
}

bool AudioManager::startPlayback(const WavSource& source, const WavInfo& info, bool loop) {
  // Prime each I2S line with ~100 ms of silence before unmuting its DAC: a
  // freshly (re)enabled channel can still carry stale DMA data, and the WM8978
  // output stage needs a few ms of stable zero input after an MCLK rate change
  // before un-muting is click-free.
  if (info.sampleRate > 0) {
    static const uint8_t kSilence[1024] = {0};
    const size_t primeBytes = static_cast<size_t>(info.sampleRate) * 4 * 100 / 1000;  // 100 ms stereo 16-bit
    for (int slot = 0; slot < 2; ++slot) {
      auto& state = slots_[slot];
      if (!state.txChan || !state.chanEnabled) continue;
      for (size_t sent = 0; sent < primeBytes; sent += sizeof(kSilence)) {
        size_t written = 0;
        i2s_channel_write((i2s_chan_handle_t)state.txChan, kSilence, sizeof(kSilence), &written,
                          pdMS_TO_TICKS(100));
      }
    }
  }
  // Unmute the active DACs (stop() mutes them). Codec writes stay on the
  // caller's core so the shared I2C bus is never touched from the audio task.
  // The speaker amp comes up in the playback task once silence is flowing —
  // enabling it against an idle I2S line is an audible pop.
  for (int slot = 0; slot < 2; ++slot) {
    if (slotReady(slot)) codecMute(slot, false);
  }

  source_ = source;
  wav_ = info;
  loop_ = loop;
  playbackState_.store(PlaybackState::Playing, std::memory_order_release);

  // Same shape as the OEM "musicTask" (high priority, core 0 — the Arduino
  // loop owns core 1). The stack covers the on-stack sample buffers plus,
  // for the music player, minimp3's ~13 KB decoder frame.
  //
  // Always use the static stack: its 24 KB is already reserved in .bss, so the
  // heap path would waste another 24 KB and can also fail when TLS fragments
  // internal RAM. Stop() waits for the task to exit before the next start.
  task_ = xTaskCreateStaticPinnedToCore(taskEntry, "audio_play", AUDIO_TASK_STACK / sizeof(StackType_t), this, 10,
                                        audioStaticStack, &audioStaticTask, 0);
  if (task_ == nullptr) {
    log_e("audio task create failed: stack=%u largest=%u", (unsigned)AUDIO_TASK_STACK,
          (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    playbackState_.store(PlaybackState::Idle, std::memory_order_release);
    return false;
  }
  return true;
}

bool AudioManager::playBuffer(const uint8_t* data, size_t len, bool loop) {
  // Shared offset state lives in the lambdas; play() copies them.
  auto offset = std::make_shared<size_t>(0);
  WavSource src;
  src.read = [data, len, offset](uint8_t* dst, size_t want) -> int {
    const size_t left = len - *offset;
    const size_t n = want < left ? want : left;
    memcpy(dst, data + *offset, n);
    *offset += n;
    return (int)n;
  };
  src.seek = [len, offset](size_t pos) {
    if (pos > len) return false;
    *offset = pos;
    return true;
  };
  return play(src, loop);
}

bool AudioManager::requestRestart() {
  if (!source_.seek) return false;
  PlaybackState state = playbackState_.load(std::memory_order_acquire);
  for (;;) {
    if (state == PlaybackState::RestartPending) return true;
    if (state != PlaybackState::Playing) return false;
    if (playbackState_.compare_exchange_weak(state, PlaybackState::RestartPending, std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
      return true;
    }
  }
}

void AudioManager::stop() {
  if (!begun_) return;
  PlaybackState state = playbackState_.load(std::memory_order_acquire);
  while (state == PlaybackState::Playing || state == PlaybackState::RestartPending) {
    if (playbackState_.compare_exchange_weak(state, PlaybackState::Stopping, std::memory_order_acq_rel,
                                             std::memory_order_acquire)) {
      break;
    }
  }
  for (int i = 0; i < 200 && playbackState_.load(std::memory_order_acquire) != PlaybackState::Idle; ++i) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  // Drop the amp and mute the DAC so nothing residual reaches the output
  // between alarms. Keep the I2S clocks running until the codec is muted:
  // stopping BCLK/MCLK while the DAC is still unmuted makes WM8978 pop.
  setAmp(false);
  // WM8978: the task already faded out into zero samples and the I2S channel
  // keeps clocking zeros (auto-clear), so the DAC is silent without touching
  // any register here. Avoid soft-muting on pause/stop: the R10 transition
  // itself produced the faint click. Soft mute is only used around clock-rate
  // switches in ensureI2s() and while idle before the first start. Other
  // codecs (ES8311) keep the pre-existing mute-then-stop-clock sequence.
  for (int slot = 0; slot < 2; ++slot) {
    if (!slots_[slot].initialized) continue;
    const auto& cfg = slotCfg(slot);
    if (isWm8978(cfg.output)) continue;
    codecMute(slot, true);
    if (slots_[slot].txChan && slots_[slot].chanEnabled) {
      vTaskDelay(pdMS_TO_TICKS(5));
      i2s_channel_disable((i2s_chan_handle_t)slots_[slot].txChan);
      slots_[slot].chanEnabled = false;
    }
  }
}

void AudioManager::taskEntry(void* self) { static_cast<AudioManager*>(self)->taskLoop(); }

void AudioManager::taskLoop() {
  i2s_chan_handle_t txP = (i2s_chan_handle_t)slots_[0].txChan;
  i2s_chan_handle_t txS = (i2s_chan_handle_t)slots_[1].txChan;
  // Duplicate every buffer to both active outputs (primary ES8311 and, when
  // routed, the second codec). One shared task/stack, no extra mixing.
  auto writeAll = [txP, txS](const void* data, const size_t len, const TickType_t ticks) -> esp_err_t {
    if (txP) {
      size_t written = 0;
      const esp_err_t err = i2s_channel_write(txP, data, len, &written, ticks);
      if (err != ESP_OK) return err;
    }
    if (txS) {
      size_t written = 0;
      const esp_err_t err = i2s_channel_write(txS, data, len, &written, ticks);
      if (err != ESP_OK) return err;
    }
    return ESP_OK;
  };
  alignas(int16_t) uint8_t inBuf[READ_CHUNK];
  // Mono is duplicated into both slots, so the out buffer is 2x.
  int16_t outBuf[READ_CHUNK];

  // Prime the line with silence, then raise the amp: the AW8737A pops loudly
  // when enabled against an idle or just-started I2S line.
  memset(outBuf, 0, sizeof(outBuf));
  for (int i = 0; i < 2; ++i) {
    if (writeAll(outBuf, sizeof(outBuf), pdMS_TO_TICKS(200)) != ESP_OK) break;
  }
  setAmp(true);
  if (BoardConfig::ACTIVE.audio.ampSettleMs > 0) {
    vTaskDelay(pdMS_TO_TICKS(BoardConfig::ACTIVE.audio.ampSettleMs));
  }

  size_t consumed = 0;
  bool draining = false;
  uint8_t drainBuffers = 0;
  // WM8978 starts from an idle DAC: jumping straight into a non-zero PCM
  // sample pops. Ramp the first ~20 ms so playback always starts from zero.
  const int fadeFrames = static_cast<int>(wav_.sampleRate) / 50;
  int fadePos = 0;
  // Last stereo sample sent, used to ramp down to zero when stopping/EOF so
  // cutting the stream (or muting the DAC right after) cannot pop.
  int16_t lastL = 0;
  int16_t lastR = 0;
  for (;;) {
    PlaybackState state = playbackState_.load(std::memory_order_acquire);
    if (state == PlaybackState::RestartPending) {
      if (!source_.seek || !source_.seek(wav_.dataStart)) {
        log_e("PCM source restart failed");
        playbackState_.store(PlaybackState::Stopping, std::memory_order_release);
      } else {
        consumed = 0;
        draining = false;
        drainBuffers = 0;
        fadePos = 0;
        lastL = 0;
        lastR = 0;
        PlaybackState pending = PlaybackState::RestartPending;
        playbackState_.compare_exchange_strong(pending, PlaybackState::Playing, std::memory_order_acq_rel,
                                               std::memory_order_acquire);
      }
      continue;
    }
    if (state == PlaybackState::Stopping && !draining) {
      draining = true;
      drainBuffers = 0;
    }

    if (draining) {
      if (drainBuffers >= 6) {
        if (state == PlaybackState::Stopping) break;
        PlaybackState playing = PlaybackState::Playing;
        if (playbackState_.compare_exchange_strong(playing, PlaybackState::Stopping, std::memory_order_acq_rel,
                                                   std::memory_order_acquire)) {
          break;
        }
        continue;
      }
      size_t drainBytes = sizeof(outBuf);
      memset(outBuf, 0, sizeof(outBuf));
      if (drainBuffers == 0 && fadeFrames > 0 && (lastL != 0 || lastR != 0)) {
        // Ramp from the last played sample value down to zero; clamp to the
        // stereo frame capacity of outBuf (fadeFrames = sampleRate/50 can
        // exceed it at 44.1 kHz — writing past outBuf sent stale stack bytes
        // to the DAC and popped on pause/stop).
        const int maxFrames = static_cast<int>(sizeof(outBuf) / 4);
        const int ramp = fadeFrames < maxFrames ? fadeFrames : maxFrames;
        for (int i = 0; i < ramp; ++i) {
          outBuf[i * 2] = static_cast<int16_t>((static_cast<int32_t>(lastL) * (ramp - i)) / ramp);
          outBuf[i * 2 + 1] = static_cast<int16_t>((static_cast<int32_t>(lastR) * (ramp - i)) / ramp);
        }
        drainBytes = static_cast<size_t>(ramp) * 4;
        lastL = 0;
        lastR = 0;
      }
      if (writeAll(outBuf, drainBytes, pdMS_TO_TICKS(200)) != ESP_OK) {
        playbackState_.store(PlaybackState::Stopping, std::memory_order_release);
        break;
      }
      ++drainBuffers;
      continue;
    }

    size_t want = READ_CHUNK;
    if (wav_.dataLength > 0) {
      const size_t left = wav_.dataLength - consumed;
      if (left == 0) {
        if (loop_ && source_.seek(wav_.dataStart)) {
          consumed = 0;
          continue;
        }
        draining = true;
        continue;
      }
      if (want > left) want = left;
    }
    const size_t frameBytes = static_cast<size_t>(wav_.channels) * sizeof(int16_t);
    want -= want % frameBytes;
    if (want == 0) {
      draining = true;
      continue;
    }

    const int n = source_.read(inBuf, want);
    if (n <= 0) {
      if (loop_ && source_.seek(wav_.dataStart)) {
        consumed = 0;
        continue;
      }
      draining = true;
      continue;
    }
    if (n > static_cast<int>(want) || static_cast<size_t>(n) % frameBytes != 0) {
      log_e("PCM source returned an invalid byte count");
      playbackState_.store(PlaybackState::Stopping, std::memory_order_release);
      break;
    }
    consumed += n;

    const int16_t* samples = (const int16_t*)inBuf;
    size_t outBytes;
    if (wav_.channels == 1) {
      const int frames = n / 2;
      for (int i = 0; i < frames; ++i) {
        outBuf[i * 2] = samples[i];
        outBuf[i * 2 + 1] = samples[i];
      }
      outBytes = (size_t)frames * 4;
    } else {
      memcpy(outBuf, inBuf, n);
      outBytes = (size_t)n;
    }

    if (fadePos < fadeFrames) {
      const int frames = static_cast<int>(outBytes / 4);
      for (int i = 0; i < frames; ++i) {
        int gain = fadePos + i + 1;
        if (gain > fadeFrames) gain = fadeFrames;
        outBuf[i * 2] = static_cast<int16_t>((static_cast<int32_t>(outBuf[i * 2]) * gain) / fadeFrames);
        outBuf[i * 2 + 1] = static_cast<int16_t>((static_cast<int32_t>(outBuf[i * 2 + 1]) * gain) / fadeFrames);
      }
      fadePos += frames;
    }

    if (writeAll(outBuf, outBytes, pdMS_TO_TICKS(1000)) != ESP_OK) {
      playbackState_.store(PlaybackState::Stopping, std::memory_order_release);
      break;
    }
    const int writtenFrames = static_cast<int>(outBytes / 4);
    if (writtenFrames > 0) {
      lastL = outBuf[(writtenFrames - 1) * 2];
      lastR = outBuf[(writtenFrames - 1) * 2 + 1];
    }
  }

  // Leave the I2S clocks running (the DMA auto-clears to silence): stop() mutes
  // the codec first and only then disables the channel, avoiding the pop of a
  // DAC clock dying while still unmuted.
  setAmp(false);

  task_ = nullptr;
  playbackState_.store(PlaybackState::Idle, std::memory_order_release);
  vTaskDelete(nullptr);
}

bool AudioManager::hasMic() const {
  // The I2S codec ADC is the on-board ES8311 (primary slot). The WM8978-only
  // route powers/leaves the on-board codec idle, so capture is unavailable
  // there; the ES8311-only and Both routes expose it.
  const auto& cfg = slotCfg(0);
  return BoardConfig::ACTIVE.mic.input == BoardConfig::MicInput::I2sCodec && isEs8311(cfg.output) &&
         routeIncludes(0);
}

bool AudioManager::codecStartAdc() {
  const auto& cfg = slotCfg(0);
  if (cfg.codecAddr == 0) return false;
  // Register-for-register port of the vendor's proven recording path: the
  // ESP-IDF 02_Mic_test example drives the codec through esp_codec_dev, whose
  // ES8311 driver runs es8311_open() and then es8311_start(). The playback-only
  // init above never touches the capture-only blocks, and the ADC then streams
  // digital silence.
  //
  // Deliberately no chip reset here: the vendor sequence relies on the reset
  // defaults of the reserved blocks and programs the analog reference (0x44)
  // last, so a reset followed by a partial rewrite reintroduces the silence.
  const RegVal open[] = {
      {0x44, 0x08},  // GPIO: analog reference default; written twice because the
      {0x44, 0x08},  // first I2C write after power-up is occasionally dropped
      {0x01, 0x30},  // CLK_MANAGER: clocks gated while the blocks are set up
      {0x02, 0x00},  // CLK_MANAGER: pre-divider 1, pre-multiplier 1x
      {0x03, 0x10},  // CLK_MANAGER: single speed, ADC OSR 0x10
      {0x16, 0x24},  // ADC gain default (replaced by the +42 dB value below)
      {0x05, 0x00},  // CLK_MANAGER: ADC/DAC dividers 1
      {0x0B, 0x00},  // SYSTEM
      {0x0C, 0x00},  // SYSTEM
      {0x10, 0x1F},  // SYSTEM
      {0x11, 0x7F},  // SYSTEM
      {0x00, 0x80},  // RESET: chip state machine on, slave mode
      {0x01, 0x3F},  // CLK_MANAGER: internal MCLK from the MCLK pin, not inverted
      {0x13, 0x10},  // SYSTEM: enable the HP output driver
      {0x1B, 0x0A},  // ADC: EQ / ALC setup
      {0x1C, 0x6A},  // ADC: EQ bypass + digital DC offset cancel
      {0x44, 0x58},  // GPIO: internal reference ADCL + DACR — the ADC needs it
  };
  const RegVal start[] = {
      {0x17, 0xBF},  // ADC: ALC enable
      {0x0E, 0x02},  // SYSTEM: analog PGA + ADC modulator power
      {0x12, 0x00},  // SYSTEM: DAC power
      {0x14, 0x1A},  // ADC: analog microphone (bit6 = 0), no digital mic
      {0x0D, 0x01},  // SYSTEM: analog circuitry power
      {0x15, 0x40},  // ADC: ramp rate
      {0x37, 0x08},  // DAC: bypass the equalizer
      {0x45, 0x00},  // GP
      {0x09, 0x0C},  // SDP in: I2S, 16-bit, data path enabled (bit6 = 0)
      {0x0A, 0x0C},  // SDP out: I2S, 16-bit, data path enabled (bit6 = 0)
      {0x16, 0x07},  // ADC: microphone PGA +42 dB (0-based code, 8 is out of range)
  };
  bool ok = true;
  // DAC oversampling ratio follows the rate, like the vendor's set_fs: 0x20 up
  // to 16 kHz, 0x10 above. codecConfigureRate() already set it for a rate
  // switch, but it short-circuits when the rate did not change.
  const uint8_t dacOsr = slots_[0].codecRate > 16000 ? 0x10 : 0x20;
  ok = codecWrite(0, 0x04, dacOsr) && ok;
  for (const auto& rv : open) ok = codecWrite(0, rv.reg, rv.val) && ok;
  for (const auto& rv : start) ok = codecWrite(0, rv.reg, rv.val) && ok;
  return ok;
}

void AudioManager::codecStopAdc() {
  const auto& cfg = slotCfg(0);
  if (cfg.codecAddr == 0) return;
  // The capture start resets the codec, so leave a plain playback state behind:
  // re-run the playback init and re-apply the muted DAC that stop() expects.
  codecInit(0);
  codecMute(0, true);
}

bool AudioManager::beginCapture(uint32_t sampleRate, int8_t dinOverride) {
  const auto& cfg = slotCfg(0);
  const auto& mic = BoardConfig::ACTIVE.mic;
  if (mic.input != BoardConfig::MicInput::I2sCodec || !isEs8311(cfg.output) || !routeIncludes(0)) {
    log_e("board has no I2S codec microphone in the current route");
    return false;
  }
  if (sampleRate < 8000 || sampleRate > 48000) return false;
  if (!begun_ && !begin()) return false;
  if (!slots_[0].initialized) {
    log_e("primary codec unavailable for capture");
    return false;
  }

  // The recorder and the player never run together, so the one I2S
  // peripheral is rebuilt in RX mode instead of paying for a duplex channel.
  stop();
  // In the Both route the WM8978 deliberately keeps its clocks running while
  // idle; soft-mute it before tearing its I2S channel down for capture so the
  // dying clock cannot pop through the headphones.
  for (int slot = 0; slot < 2; ++slot) {
    if (slots_[slot].initialized && isWm8978(slotCfg(slot).output)) {
      codecMute(slot, true);
      vTaskDelay(pdMS_TO_TICKS(60));
    }
  }
  teardownI2s(0);
  teardownI2s(1);

  i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  // Duplex like the vendor's echo test: the codec expects SDIN to be driven by
  // a live BCLK/LRCK pair, and auto_clear feeds it silence instead of stale DMA
  // contents while nothing is written to TX.
  chanCfg.auto_clear = true;
  i2s_chan_handle_t tx = nullptr;
  i2s_chan_handle_t rx = nullptr;
  if (i2s_new_channel(&chanCfg, &tx, &rx) != ESP_OK) return false;

  i2s_std_config_t std = {};
  std.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sampleRate);
  std.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
  std.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO);
  std.gpio_cfg.mclk = cfg.mclk == BoardConfig::PIN_UNASSIGNED ? I2S_GPIO_UNUSED
                                                              : (gpio_num_t)cfg.mclk;
  std.gpio_cfg.bclk = (gpio_num_t)cfg.bclk;
  std.gpio_cfg.ws = (gpio_num_t)cfg.lrclk;
  std.gpio_cfg.dout = cfg.dout == BoardConfig::PIN_UNASSIGNED ? I2S_GPIO_UNUSED : (gpio_num_t)cfg.dout;
  std.gpio_cfg.din = (gpio_num_t)(dinOverride >= 0 ? dinOverride : mic.data);

  if (i2s_channel_init_std_mode(tx, &std) != ESP_OK || i2s_channel_init_std_mode(rx, &std) != ESP_OK) {
    i2s_del_channel(tx);
    i2s_del_channel(rx);
    return false;
  }
  if (i2s_channel_enable(tx) != ESP_OK || i2s_channel_enable(rx) != ESP_OK) {
    i2s_del_channel(tx);
    i2s_del_channel(rx);
    return false;
  }
  captureTx_ = tx;
  captureChan_ = rx;

  // The vendor's ES8311 bring-up (es8311_open) raises the PA pin before the ADC
  // comes on, and the shell-free path here mirrors it: on this board the same
  // enable also feeds the microphone bias, so keeping it low leaves the ADC
  // reading a dead input.
  setAmp(true);

  // Rebuilding I2S stops MCLK/BCLK for a moment, and the ES8311 latches its
  // serial-port state against the clocks it saw, so re-run the full bring-up
  // now that the RX clock is live before switching the ADC on.
  if (isEs8311(cfg.output)) codecInit(0);
  if (!codecConfigureRate(0, sampleRate) || !codecStartAdc()) {
    log_e("codec ADC start failed");
    endCapture();
    return false;
  }
  return true;
}

size_t AudioManager::readCapture(uint8_t* dst, size_t len, uint32_t timeoutMs) {
  if (!captureChan_ || !dst || len == 0) return 0;
  size_t got = 0;
  if (i2s_channel_read((i2s_chan_handle_t)captureChan_, dst, len, &got, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) {
    return 0;
  }
  return got;
}

size_t AudioManager::writeCapture(const uint8_t* src, size_t len, uint32_t timeoutMs) {
  if (!captureTx_ || !src || len == 0) return 0;
  size_t written = 0;
  if (i2s_channel_write((i2s_chan_handle_t)captureTx_, src, len, &written, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) {
    return 0;
  }
  return written;
}

void AudioManager::endCapture() {
  if (!captureChan_) return;
  i2s_chan_handle_t rx = (i2s_chan_handle_t)captureChan_;
  i2s_chan_handle_t tx = (i2s_chan_handle_t)captureTx_;
  i2s_channel_disable(rx);
  if (tx) i2s_channel_disable(tx);
  i2s_del_channel(rx);
  if (tx) i2s_del_channel(tx);
  captureChan_ = nullptr;
  captureTx_ = nullptr;
  setAmp(false);  // playback raises it again per stream
  codecStopAdc();
  // beginCapture() tore down both output channels; the next play() recreates
  // them at the stream's rate.
}

}  // namespace freeink

#else  // !FREEINK_CAP_AUDIO — stubs so callers need no #ifdefs

namespace freeink {
bool AudioManager::present() const { return false; }
bool AudioManager::begin() { return false; }
void AudioManager::setVolume(uint8_t) {}
bool AudioManager::play(const WavSource&, bool) { return false; }
bool AudioManager::playPcm(const PcmSource&, uint32_t, uint8_t) { return false; }
bool AudioManager::playBuffer(const uint8_t*, size_t, bool) { return false; }
bool AudioManager::requestRestart() { return false; }
void AudioManager::stop() {}
void AudioManager::powerDown() {}
bool AudioManager::hasMic() const { return false; }
bool AudioManager::beginCapture(uint32_t, int8_t) { return false; }
size_t AudioManager::readCapture(uint8_t*, size_t, uint32_t) { return 0; }
size_t AudioManager::writeCapture(const uint8_t*, size_t, uint32_t) { return 0; }
void AudioManager::endCapture() {}
bool AudioManager::parseWavHeader(const WavSource&, WavInfo&) { return false; }
bool AudioManager::startPlayback(const WavSource&, const WavInfo&, bool) { return false; }
bool AudioManager::ensureI2s(int, uint32_t) { return false; }
void AudioManager::teardownI2s(int) {}
bool AudioManager::codecInit(int) { return false; }
bool AudioManager::codecWrite(int, uint8_t, uint8_t) { return false; }
uint8_t AudioManager::codecRead(int, uint8_t) { return 0xFF; }
void AudioManager::codecMute(int, bool) {}
void AudioManager::setAmp(bool) {}
void AudioManager::rollbackBegin() {}
bool AudioManager::hasSecondary() const { return false; }
bool AudioManager::routeIncludes(int) const { return false; }
bool AudioManager::slotReady(int) const { return false; }
void AudioManager::taskEntry(void*) {}
void AudioManager::taskLoop() {}
}  // namespace freeink

#endif  // FREEINK_CAP_AUDIO
