#include <cmath>
#include <q/fx/biquad.hpp>
#include <q/fx/dynamic.hpp>
#include <q/fx/envelope.hpp>
#include <q/support/frequency.hpp>
#include <q/support/literals.hpp>

#include "ImpulseResponse/ImpulseResponse.h"
#include "ImpulseResponse/ir_data.h"
#include "Dattorro/Dattorro.hpp"
#include "daisysp.h"

#ifndef USE_NOISE_MITIGATIONS
// Set to 1 to enable the noise mitigations for the daisy seed 2, for the daisy
// seed 3 these are not needed
#define USE_NOISE_MITIGATIONS 0
#endif

#define USE_HOTHOUSE_HARDWARE
#ifdef USE_HOTHOUSE_HARDWARE
#include "hothouse_hardware.h"
using HardwareType = clevelandmusicco::Hothouse;
constexpr int SWITCH_1_POS1 = clevelandmusicco::Hothouse::SWITCH_1_UP;
constexpr int SWITCH_1_POS3 = clevelandmusicco::Hothouse::SWITCH_1_DOWN;
constexpr int SWITCH_2_POS1 = clevelandmusicco::Hothouse::SWITCH_2_UP;
constexpr int SWITCH_2_POS3 = clevelandmusicco::Hothouse::SWITCH_2_DOWN;
constexpr int SWITCH_3_POS1 = clevelandmusicco::Hothouse::SWITCH_3_UP;
constexpr int SWITCH_3_POS3 = clevelandmusicco::Hothouse::SWITCH_3_DOWN;
constexpr int KNOB_1 = clevelandmusicco::Hothouse::KNOB_1;
constexpr int KNOB_2 = clevelandmusicco::Hothouse::KNOB_2;
constexpr int KNOB_3 = clevelandmusicco::Hothouse::KNOB_3;
constexpr int KNOB_4 = clevelandmusicco::Hothouse::KNOB_4;
constexpr int KNOB_5 = clevelandmusicco::Hothouse::KNOB_5;
constexpr int KNOB_6 = clevelandmusicco::Hothouse::KNOB_6;
#else
#include "funbox_hardware.h"
using HardwareType = daisy::FunboxHardware;
constexpr int SWITCH_1_POS1 = daisy::FunboxHardware::SW_3;
constexpr int SWITCH_1_POS3 = daisy::FunboxHardware::SW_4;
constexpr int SWITCH_2_POS1 = daisy::FunboxHardware::SW_5;
constexpr int SWITCH_2_POS3 = daisy::FunboxHardware::SW_6;
constexpr int SWITCH_3_POS1 = daisy::FunboxHardware::SW_7;
constexpr int SWITCH_3_POS3 = daisy::FunboxHardware::SW_8;
constexpr int KNOB_1 = daisy::FunboxHardware::KNOB_1;
constexpr int KNOB_2 = daisy::FunboxHardware::KNOB_2;
constexpr int KNOB_3 = daisy::FunboxHardware::KNOB_3;
constexpr int KNOB_4 = daisy::FunboxHardware::KNOB_4;
constexpr int KNOB_5 = daisy::FunboxHardware::KNOB_5;
constexpr int KNOB_6 = daisy::FunboxHardware::KNOB_6;
#endif
#include "util/CpuLoadMeter.h"

using namespace daisy;
using namespace daisysp;
using namespace cycfi::q::literals;

constexpr int AUDIO_BLOCK_SIZE = 48;
constexpr int IR_LENGTH = 1024;

// CPU load meter
static daisy::CpuLoadMeter cpu_load_meter;
volatile float g_cpu_load = 0.0f;

struct DriftMod {
  float cur = 0.0f;
  float target = 0.0f;
  int countdown = 0;
  int period_samps = 1;
  float slew_a = 0.001f;       // per-sample slew coefficient
  uint32_t rng = 0x12345678u;  // xorshift state

  // update_hz: how often to pick a new random target (e.g. 2.0 Hz)
  // slew_ms:   smoothing time constant (e.g. 250 ms)
  void Init(float sr, float update_hz, float slew_ms, uint32_t seed) {
    rng = seed ? seed : 0x12345678u;
    period_samps = (int)(sr / update_hz);
    if (period_samps < 1) period_samps = 1;
    countdown = period_samps;

    float tau = slew_ms * 0.001f;
    // 1st-order smoothing coefficient
    slew_a = 1.0f - expf(-1.0f / (tau * sr));
    cur = 0.0f;
    target = 0.0f;
  }

  inline float RandBipolar() {
    // xorshift32 -> [-1, +1]
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    float u = (float)rng * (1.0f / 4294967296.0f);  // [0,1)
    return 2.0f * u - 1.0f;
  }

  inline float Process() {
    if (--countdown <= 0) {
      countdown = period_samps;
      target = RandBipolar();
    }
    cur += slew_a * (target - cur);
    return cur;  // ~[-1,1]
  }
};

// ============================================================
// Hardware + UI
// ============================================================

HardwareType hw;
Parameter level, bass, mid, treble, reverb_amt, doubler_amt;
// ============================================================
// Model / DSP
// ============================================================

Dattorro reverb(48000.0f, 16.0f, 1.0f);
ImpulseResponse mIR;
int m_currentIRindex = 0;
int m_desiredIRindex = 0;

// ============================================================
// Toggle state
// ============================================================

enum class TogglePos { Uninitialized, Left, Middle, Right };

// 3-way toggle mapping: 0=left, 1=middle, 2=right
inline TogglePos map_three_way(bool left_pressed, bool right_pressed) {
  if (left_pressed) return TogglePos::Left;
  if (right_pressed) return TogglePos::Right;
  return TogglePos::Middle;
}

TogglePos t_toggle1 = TogglePos::Uninitialized;
TogglePos t_toggle2 = TogglePos::Uninitialized;
TogglePos t_toggle3 = TogglePos::Uninitialized;

// ============================================================
// Control targets (written by UI thread)
// ============================================================

volatile float t_level = 1.0f;
volatile float t_bass_db = 0.0f;
volatile float t_mid_db = 0.0f;
volatile float t_treble_db = 0.0f;
volatile float t_reverb_amt = 0.0f;

// ============================================================
// Smoothed values (audio thread only)
// ============================================================

float s_level = 1.0f;
float s_bass_db = 0.0f;
float s_mid_db = 0.0f;
float s_treble_db = 0.0f;
float s_reverb_amt = 0.0f;


// ============================================================
// Headphone Bass Boost (pre-EQ low shelf, set by toggle 2)
// ============================================================
// Gain is in dB. Target is written by the UI thread; the audio thread
// smooths it and recomputes coefficients so switching doesn't thump.
volatile float t_bass_boost_db = 0.0f;
float s_bass_boost_db = 0.0f;
static const float BASS_FREQ = 150.0f;  // shelf corner
static const float BASS_Q = 0.6f;       // gentle, no resonant bump
cycfi::q::lowshelf bass_boost(0.0f, BASS_FREQ, 48000, BASS_Q);

// ============================================================
// EQ
// ============================================================

constexpr uint8_t NUM_FILTERS = 3;
constexpr float EQ_DB_RANGE = 20.0f;
constexpr float EQ_DB_OFFSET = -10.0f;

inline float mapEqDb(float v) { return v * EQ_DB_RANGE + EQ_DB_OFFSET; }

const float eq_freqs[NUM_FILTERS] = {110.f, 900.f, 4000.f};
const float eq_q[NUM_FILTERS] = {0.7f, 0.7f, 0.7f};

cycfi::q::peaking eq[NUM_FILTERS] = {{0, eq_freqs[0], 48000, eq_q[0]},
                                     {0, eq_freqs[1], 48000, eq_q[1]},
                                     {0, eq_freqs[2], 48000, eq_q[2]}};

// ============================================================
// Noise mitigation
// ============================================================

#if USE_NOISE_MITIGATIONS
static void NoiseMitigatingDelay(uint32_t ms) {
  static volatile float dummy = 0.123f;
  const uint32_t start = System::GetNow();

  while (System::GetNow() - start < ms) {
    dummy = sinf(dummy + 0.01f);
  }
}

struct BlockSyncCanceller {
  float avg[AUDIO_BLOCK_SIZE] = {};
  float envelope = 0.0f;

  static constexpr float mu = 0.002f;
  static constexpr float mix = 1.0f;
  static constexpr float threshold = 0.005f;
  static constexpr float release = 0.99995f;

  inline float Process(float x, size_t n) {
    const float residual = x - avg[n];

    envelope = fmaxf(fabsf(residual),
                     envelope * release);

    // Only learn when the guitar is quiet.
    if (envelope < threshold) {
      avg[n] += mu * residual;
    }

    return x - mix * avg[n];
  }
};

static BlockSyncCanceller block_cancel;
#endif

DcBlock dc_in, dc_out_L, dc_out_R;

// Headphone output conditioning
cycfi::q::highpass headphone_hpf{80.0f, 48000.0f, 0.707f};
cycfi::q::lowpass headphone_lpf{7000.0f, 48000.0f, 0.707f};
constexpr float crossfeed_amt = 0.08f;

// ============================================================
// Audio Callback
// ============================================================

float sigBlock[128];
float irBlock[128];

constexpr size_t kDoublerMaxDelay = 4800;  // 0.1s at 48kHz
DelayLine<float, kDoublerMaxDelay> stereoDoubler;
DriftMod driftL, driftR;

// Doubler mix (knob 3) and tap spacing (toggle 3)
constexpr float DOUBLER_MIX_MAX = 0.3f;
constexpr float DOUBLER_MIX_DEADZONE = 0.01f;  // knob fully CCW = off
volatile float t_doubler_mix = 0.0f;   // written by UI thread
volatile float t_dbl_baseL_ms = 8.0f;  // written by UI thread
volatile float t_dbl_baseR_ms = 13.0f;
float s_doubler_mix = 0.0f;  // smoothed, audio thread only
float s_dbl_baseL_ms = 8.0f;
float s_dbl_baseR_ms = 13.0f;

// Band-limit the doubled voice: lows stay mono/tight (no low-end comb mud),
// highs are softened so the double sits behind the main voice.
cycfi::q::highpass doubler_hpf{200.0f, 48000.0f, 0.707f};
cycfi::q::lowpass doubler_lpf{4500.0f, 48000.0f, 0.707f};

inline float softlimit(float x) {
  const float limit = 0.9f;
  if (x > limit) return limit + (x - limit) * 0.1f;
  if (x < -limit) return -limit + (x + limit) * 0.1f;
  return x;
}

static void AudioCallback(AudioHandle::InputBuffer in,
                          AudioHandle::OutputBuffer out, size_t size) {
  cpu_load_meter.OnBlockStart();
  // Update the selected IR if it has changed
  if (m_desiredIRindex != m_currentIRindex) {
    mIR.setImpulseResponse(ir_collection[m_desiredIRindex].data(), IR_LENGTH, true);
    m_currentIRindex = m_desiredIRindex;
  }

  const float lv = t_level;
  const float b = t_bass_db;
  const float m = t_mid_db;
  const float tr = t_treble_db;
  const float rv = t_reverb_amt;

  // block-invariant smoothing coefficient (pick tau you like)
  const float sr = hw.AudioSampleRate();
  const float tau = 0.02f;  // 20 ms
  const float a = 1.0f - expf(-(float)size / (tau * sr));

  s_level += a * (lv - s_level);
  s_bass_db += a * (b - s_bass_db);
  s_mid_db += a * (m - s_mid_db);
  s_treble_db += a * (tr - s_treble_db);
  s_reverb_amt += a * (rv - s_reverb_amt);
  s_doubler_mix += a * (t_doubler_mix - s_doubler_mix);
  s_dbl_baseL_ms += a * (t_dbl_baseL_ms - s_dbl_baseL_ms);
  s_dbl_baseR_ms += a * (t_dbl_baseR_ms - s_dbl_baseR_ms);

  // Bass boost shelf: smooth toward target and reconfigure on change
  {
    static float last_boost = 0.0f;
    s_bass_boost_db += a * (t_bass_boost_db - s_bass_boost_db);
    if (fabsf(s_bass_boost_db - last_boost) > 0.01f) {
      bass_boost.config(s_bass_boost_db, BASS_FREQ, sr, BASS_Q);
      last_boost = s_bass_boost_db;
    }
  }

  // update EQ coeffs ONCE per block
  static float last[NUM_FILTERS] = {0, 0, 0};
  float cur[NUM_FILTERS] = {s_bass_db, s_mid_db, s_treble_db};
  for (int f = 0; f < NUM_FILTERS; ++f) {
    if (fabsf(cur[f] - last[f]) > 0.01f) {
      eq[f].config(cur[f], eq_freqs[f], sr, eq_q[f]);
      last[f] = cur[f];
    }
  }

  for (size_t i = 0; i < size; ++i) {
    float x = dc_in.Process(in[0][i]);
#if USE_NOISE_MITIGATIONS
    x = block_cancel.Process(x, i);
#endif

    // Apply tiny bass boost before EQ
    sigBlock[i] = bass_boost(x);
  }

  // IR is ON if toggle 1 is not in the middle position
  const bool ir_on = (t_toggle1 != TogglePos::Middle);

  const float fade_inc = 1.0f / (hw.AudioSampleRate() * 0.05f);

  if (ir_on) {
    mIR.processBlock(sigBlock, irBlock, size);
  } else {
    std::copy(sigBlock, sigBlock + size, irBlock);
  }

  const float wetAmountReverb = s_reverb_amt;
  const float dryAmountReverb = 1.0f - wetAmountReverb;

  // Doubler: the doubled voice is scaled like the dry signal, and the sum is
  // gently level-compensated so switching it on doesn't jump in volume.
  const float dbl_mix = s_doubler_mix * dryAmountReverb;
  const float dbl_norm = 1.0f / (1.0f + 0.5f * s_doubler_mix);
  const float dbl_baseL_ms = s_dbl_baseL_ms;
  const float dbl_baseR_ms = s_dbl_baseR_ms;
  constexpr float dbl_depth_ms = 0.10f;  // keep SMALL (0.05..0.25 ms)

  // Now do additional processing per-sample
  for (size_t i = 0; i < size; ++i) {
    // Start by using the (possibly IR'd) signal for this sample
    float cab = irBlock[i];

    // EQ
    cab = eq[0](cab);
    cab = eq[1](cab);
    cab = eq[2](cab);

    // headphone conditioning AFTER tone stack
    cab = headphone_hpf(cab);
    cab = headphone_lpf(cab);

    // Dattorro plate reverb (mono in, stereo out)
    reverb.process(cab, cab);
    float outL = dryAmountReverb * cab + wetAmountReverb * reverb.getLeftOutput();
    float outR = dryAmountReverb * cab + wetAmountReverb * reverb.getRightOutput();

    // Stereo doubler, fed from the pre-reverb signal so the reverb tail
    // isn't doubled/smeared. The delay line is always written so it holds
    // fresh audio when switched on (no stale burst), and the mix is smoothed
    // so toggling doesn't click.
    {
      float modL = driftL.Process();  // -1..1
      float modR = driftR.Process();  // -1..1

      float dL = (dbl_baseL_ms + dbl_depth_ms * modL) * sr * 0.001f;
      float dR = (dbl_baseR_ms + dbl_depth_ms * modR) * sr * 0.001f;

      float tapL = stereoDoubler.Read(dL);
      float tapR = stereoDoubler.Read(dR);
      stereoDoubler.Write(doubler_lpf(doubler_hpf(cab)));

      if (s_doubler_mix > 1e-4f) {
        outL = (outL + dbl_mix * tapL) * dbl_norm;
        outR = (outR + dbl_mix * tapR) * dbl_norm;
      }
    }

    // Crossfeed
    constexpr float cross_mix = crossfeed_amt * 0.7f;
    float crossL = outL + cross_mix * outR;
    float crossR = outR + cross_mix * outL;
    float norm = 1.0f / (1.0f + cross_mix);
    outL = crossL * norm;
    outR = crossR * norm;

    // Basic power on fade to avoid any pop when starting the pedal
    static float fade = 0.0f;
    fade += fade_inc;
    if (fade > 1.0f) fade = 1.0f;

    outL = softlimit(outL * s_level * fade);
    outR = softlimit(outR * s_level * fade);

    // DC block at output (separate for L/R)
    out[0][i] = dc_out_L.Process(outL);
    out[1][i] = dc_out_R.Process(outR);
  }
  cpu_load_meter.OnBlockEnd();
  g_cpu_load = cpu_load_meter.GetAvgCpuLoad();
}

// ============================================================
// Main
// ============================================================

int main(void) {
  hw.Init(true);
  hw.SetAudioBlockSize(AUDIO_BLOCK_SIZE);
  cpu_load_meter.Init(hw.AudioSampleRate(), AUDIO_BLOCK_SIZE);

  level.Init(hw.knobs[KNOB_1], 0.0f, 1.0f, Parameter::LINEAR);
  reverb_amt.Init(hw.knobs[KNOB_2], 0.0f, 0.2f, Parameter::LINEAR);
  doubler_amt.Init(hw.knobs[KNOB_3], 0.0f, DOUBLER_MIX_MAX, Parameter::LINEAR);
  bass.Init(hw.knobs[KNOB_4], 0.0f, 1.0f, Parameter::LINEAR);
  mid.Init(hw.knobs[KNOB_5], 0.0f, 1.0f, Parameter::LINEAR);
  treble.Init(hw.knobs[KNOB_6], 0.0f, 1.0f, Parameter::LINEAR);

  reverb.setSampleRate(hw.AudioSampleRate());
  reverb.setTimeScale(0.65f);
  reverb.enableInputDiffusion(true);
  reverb.setInputFilterLowCutoffPitch(2.87f);
  reverb.setTankFilterLowCutFrequency(2.87f);
  reverb.setInputFilterHighCutoffPitch(7.25f);
  reverb.setTankModShape(0.25f);
  reverb.setDecay(0.45f);
  reverb.setTankDiffusion(0.85f);
  reverb.setPreDelay(0.0f);
  reverb.setTankFilterHighCutFrequency(7.25f);
  reverb.setTankModSpeed(0.8f);
  reverb.setTankModDepth(1.5f);
  reverb.clear();

  // Initialize with first IR
  mIR.init(ir_collection[m_currentIRindex].data(), IR_LENGTH, true);
  dc_in.Init(hw.AudioSampleRate());
  dc_out_L.Init(hw.AudioSampleRate());
  dc_out_R.Init(hw.AudioSampleRate());
  stereoDoubler.Init();
  doubler_hpf.config(200.0f, hw.AudioSampleRate(), 0.707f);
  doubler_lpf.config(4500.0f, hw.AudioSampleRate(), 0.707f);
  driftL.Init(hw.AudioSampleRate(), 2.0f, 250.0f,
              0xA341316Cu);  // update 2 Hz, slew 250 ms
  driftR.Init(hw.AudioSampleRate(), 2.3f, 280.0f,
              0xC8013EA4u);  // slightly different
  // Headphone output conditioning filters
  headphone_hpf.config(80.0f, hw.AudioSampleRate(), 0.707f);
  headphone_lpf.config(7000.0f, hw.AudioSampleRate(), 0.707f);

  hw.StartAdc();
  hw.StartAudio(AudioCallback);

  while (1) {
    hw.ProcessAnalogControls();
    hw.ProcessDigitalControls();

    // Toggle 1: IR selection
    TogglePos new_t1 =
      map_three_way(hw.switches[SWITCH_1_POS1].Pressed(),
              hw.switches[SWITCH_1_POS3].Pressed());
    if (new_t1 != t_toggle1) {
      t_toggle1 = new_t1;
      int ir_idx = 0;
      switch (t_toggle1) {
        case TogglePos::Left:
          ir_idx = 0;
          break;
        case TogglePos::Middle:
          ir_idx = 1;
          break;
        case TogglePos::Right:
          ir_idx = 2;
          break;
        default:
          ir_idx = 0;
          break;
      }
      if (ir_idx != m_desiredIRindex) {
        m_desiredIRindex = ir_idx;
      }
    }

    // Toggle 2: Adjust bass boost dB
    TogglePos new_t2 =
      map_three_way(hw.switches[SWITCH_2_POS1].Pressed(),
              hw.switches[SWITCH_2_POS3].Pressed());
    if (new_t2 != t_toggle2) {
      t_toggle2 = new_t2;
      switch (t_toggle2) {
        case TogglePos::Left:
          t_bass_boost_db = 0.0f;  // No boost
          break;
        case TogglePos::Middle:
          t_bass_boost_db = 2.5f;  // Small boost
          break;
        case TogglePos::Right:
          t_bass_boost_db = 5.0f;  // Large boost
          break;
        default:
          t_bass_boost_db = 2.5f;
          break;
      }
    }

    // Toggle 3: Doubler spacing (Left = tight, Middle = normal, Right = wide)
    TogglePos new_t3 =
      map_three_way(hw.switches[SWITCH_3_POS1].Pressed(),
              hw.switches[SWITCH_3_POS3].Pressed());
    if (new_t3 != t_toggle3) {
      t_toggle3 = new_t3;
      switch (t_toggle3) {
        case TogglePos::Left:
          t_dbl_baseL_ms = 6.0f;
          t_dbl_baseR_ms = 9.5f;
          break;
        case TogglePos::Right:
          t_dbl_baseL_ms = 12.0f;
          t_dbl_baseR_ms = 19.0f;
          break;
        default:
          t_dbl_baseL_ms = 8.0f;
          t_dbl_baseR_ms = 13.0f;
          break;
      }
    }

    // Write targets ONLY
    t_level = level.Process();
    t_bass_db = mapEqDb(bass.Process());
    t_mid_db = mapEqDb(mid.Process());
    t_treble_db = mapEqDb(treble.Process());
    t_reverb_amt = reverb_amt.Process();
    {
      const float dm = doubler_amt.Process();
      t_doubler_mix = (dm < DOUBLER_MIX_DEADZONE) ? 0.0f : dm;
    }

#if USE_NOISE_MITIGATIONS
    NoiseMitigatingDelay(1);
#else
    System::Delay(1);
#endif
  }
}
