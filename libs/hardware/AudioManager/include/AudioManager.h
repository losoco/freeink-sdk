#pragma once

// FreeInk audio output.
//
// Drives the audio path described by BoardConfig::ACTIVE.audio: bring up the
// control codec over its (possibly shared) I2C bus, master the I2S bus with
// the new ESP-IDF i2s_std driver, and stream 16-bit PCM data from a
// caller-supplied byte source. Two codecs are supported, selected by
// AudioConfig::output: ES8388 (Murphy M3, OEM-recovered register sequence)
// and ES8311 (M5 PaperColor, mirroring M5Unified's speaker bring-up — the
// codec clocks itself from BCLK, plus the AW8737A amp on its ampEnable pin).
//
// Playback runs in a dedicated FreeRTOS task (priority above typical workers,
// like the OEM "musicTask"), so play() returns immediately; with loop=true the
// source is rewound and replayed until stop() is called — the alarm use case.
//
// The WAV source is a pair of callbacks instead of a FILE/Stream so the SDK
// stays storage-agnostic: firmware can serve bytes from LittleFS, SD, or a
// PROGMEM array with the same API.

#include <Arduino.h>

#include <atomic>
#include <functional>

namespace freeink {

class AudioManager {
  enum class PlaybackState : uint8_t { Idle, Playing, Stopping, RestartPending };

 public:
  // Which BoardConfig audio path(s) to drive. Primary = ACTIVE.audio,
  // Secondary = ACTIVE's optional second codec (e.g. external WM8978 on
  // Waveshare 3.97), Both = same PCM stream duplicated to both outputs.
  enum class OutputRoute : uint8_t { Primary = 0, Secondary = 1, Both = 2 };

  void setRoute(OutputRoute route) { route_ = route; }
  OutputRoute route() const { return route_; }
  // True when the active board profile describes a second codec path.
  bool hasSecondary() const;

  struct WavSource {
    // Copy up to len bytes to dst, returning the count (0 = EOF, <0 = error).
    std::function<int(uint8_t* dst, size_t len)> read;
    // Absolute seek from the start of the WAV; used for chunk walking and loop
    // rewind. Return false if unsupported (loop and header re-parse then fail).
    std::function<bool(size_t pos)> seek;
  };

  struct PcmSource {
    // Copy interleaved signed 16-bit little-endian PCM to dst. The callback
    // may block; 0 ends playback and a negative result reports a source error.
    std::function<int(uint8_t* dst, size_t len)> read;
    // Optional absolute byte seek. playPcm() starts at zero; restart requests
    // require this callback.
    std::function<bool(size_t pos)> seek;
  };

  // Initializes the codec + enable pin. Returns false when the active board
  // has no audio path (callers can treat audio as absent).
  bool begin();
  bool present() const;

  // Analog output volume, 0-100 (maps onto the codec's OUT1/OUT2 registers).
  void setVolume(uint8_t percent);

  // External WM8978 sound controls (no effect on other codecs): 5-band EQ
  // preset, 3D stereo depth level (0=off..3=high), DAC limiter on/off and
  // left/right balance (-10 = left louder .. +10 = right louder). Stored even
  // before begin() and applied during codec bring-up and live changes.
  void setWmTone(uint8_t eqPreset, uint8_t stereo3d, bool limiter, int8_t balance);

  // Starts WAV playback (16-bit PCM, mono or stereo, 8-48 kHz). Stops any
  // current playback first. loop=true replays until stop().
  bool play(const WavSource& source, bool loop);

  // Starts headerless PCM playback. Mono samples are duplicated to both I2S
  // slots. Only 16-bit little-endian, 1-2 channels, and 8-48 kHz are accepted.
  bool playPcm(const PcmSource& source, uint32_t sampleRate, uint8_t channels);

  // Convenience: play from a memory buffer (e.g. an embedded default sound).
  bool playBuffer(const uint8_t* data, size_t len, bool loop);

  // Request a rewind at the next PCM buffer boundary. Returns false when no
  // active seekable source can accept it, so callers may start new playback.
  bool requestRestart();

  void stop();
  bool isPlaying() const { return playbackState_.load(std::memory_order_acquire) != PlaybackState::Idle; }

  // Microphone capture. Only boards whose codec digitizes an analog mic onto
  // the ESP32 I2S DIN line (MicInput::I2sCodec) support it. Playback and
  // capture share one I2S peripheral: beginCapture() stops playback, and
  // endCapture() leaves the codec in its playback state. Frames are always
  // interleaved 16-bit stereo (the codec's ADC drives both slots).
  bool hasMic() const;
  // dinOverride >= 0 replaces the board's microphone data pin (diagnostics).
  bool beginCapture(uint32_t sampleRate, int8_t dinOverride = -1);
  // Blocking read; returns the byte count actually read, 0 on timeout.
  size_t readCapture(uint8_t* dst, size_t len, uint32_t timeoutMs);
  // Diagnostics only: feed the capture-time TX channel (interleaved 16-bit
  // stereo) so the RX path can be looped back from the DOUT pin.
  size_t writeCapture(const uint8_t* src, size_t len, uint32_t timeoutMs);
  void endCapture();
  bool isCapturing() const { return captureChan_ != nullptr; }

  // Diagnostics only: raw codec register access so the serial debug commands
  // can poke a codec without a reflash. peekCodec() returns 0xFF when the
  // codec does not ACK. Targets the primary codec.
  bool pokeCodec(uint8_t reg, uint8_t value) { return codecWrite(0, reg, value); }
  uint8_t peekCodec(uint8_t reg) { return codecRead(0, reg); }

  // Codec power-down (CHIPPOWER off). begin() restores it.
  void powerDown();

 private:
  struct WavInfo {
    uint32_t sampleRate = 0;
    uint16_t channels = 0;
    uint16_t bitsPerSample = 0;
    size_t dataStart = 0;
    size_t dataLength = 0;
  };

  // One output path (primary or secondary codec) with its own I2S TX channel.
  struct CodecSlot {
    bool routed = false;       // selected by the current OutputRoute
    bool initialized = false;  // codec bring-up succeeded
    void* txChan = nullptr;    // i2s_chan_handle_t (kept void* to slim the header)
    bool chanEnabled = false;
    uint32_t currentRate = 0;
    // Codec clock rate currently programmed. 0 = codec clocks are rate-agnostic
    // (ES8311 deriving MCLK from BCLK, ES8388, plain I2S DAC) or not initialized.
    uint32_t codecRate = 0;
  };

  static void taskEntry(void* self);
  void taskLoop();
  bool parseWavHeader(const WavSource& source, WavInfo& info);
  bool startPlayback(const WavSource& source, const WavInfo& info, bool loop);
  bool ensureI2s(int slot, uint32_t sampleRate);
  void teardownI2s(int slot);
  bool routeIncludes(int slot) const;
  bool slotReady(int slot) const;

  bool codecInit(int slot);
  bool codecConfigureRate(int slot, uint32_t sampleRate);
  bool codecStartAdc();
  void codecStopAdc();
  bool codecWrite(int slot, uint8_t reg, uint8_t value);
  uint8_t codecRead(int slot, uint8_t reg);
  void codecMute(int slot, bool mute);
  bool wm8978WriteEffects(int slot);
  void wm8978ApplyVolume(int slot, uint8_t percent);
  void setAmp(bool on);
  void rollbackBegin();

  bool begun_ = false;
  std::atomic<PlaybackState> playbackState_{PlaybackState::Idle};
  TaskHandle_t task_ = nullptr;

  WavSource source_;
  WavInfo wav_;
  bool loop_ = false;

  CodecSlot slots_[2];
  OutputRoute route_ = OutputRoute::Primary;
  void* captureChan_ = nullptr;  // i2s_chan_handle_t in RX mode
  void* captureTx_ = nullptr;    // i2s_chan_handle_t in TX mode while capturing
  uint8_t volumePercent_ = 100;
  // External WM8978 sound profile (defaults reproduce the pre-EQ firmware).
  uint8_t wmEqPreset_ = 0;
  uint8_t wm3dLevel_ = 0;
  bool wmLimiter_ = false;
  int8_t wmBalance_ = 0;
};

}  // namespace freeink

using AudioManager = freeink::AudioManager;
