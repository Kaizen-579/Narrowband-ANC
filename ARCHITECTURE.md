# Architecture & Design History

## Version history

**v1 — Initial attempt (failed)**
- Separate `InputStream` (mic) + blocking `sd.play()` (speaker) — two
  unsynchronized audio clocks.
- Frequency detection: single FFT peak, re-estimated from scratch each
  block, no continuity.
- Output: 1-second static chunks looped, not continuous synthesis.
- Result: could not meaningfully cancel even a single steady tone. Root
  causes: unsynced streams, non-continuous playback, single-tone-only
  assumption, and a guessed (not measured) latency constant.

**v2 — Single full-duplex stream**
- Replaced separate streams with one `sd.Stream` (shared clock for in+out).
- Phase-continuous synthesis via a running phase accumulator.
- Manual latency slider instead of a hardcoded guess.
- Result: brief cancellation achievable, but faded in and out — classic
  beat-frequency drift from a small, uncorrected frequency error.

**v3 — Closed-loop PLL tracking**
- Replaced "re-estimate from FFT every block" with a bank of Phase-Locked
  Loops — one NCO per tracked tone, phase error computed via I/Q
  demodulation, frequency continuously corrected via a PI controller.
- FFT now only used for periodic *acquisition* of new tones, not continuous
  tracking.
- Added auto latency calibration via chirp cross-correlation.
- Result: better, but lock status flickered between LOCKED/acquiring.

**v4 — Lock stability fixes**
- Periodic re-acquisition no longer resets trackers that are already
  LOCKED (previously a noisy FFT snapshot could spuriously reset a
  perfectly good lock).
- Bandwidth switching: fast/wide I/Q filter while acquiring, slow/narrow
  filter once locked (suppresses 2·f0 ripple that was causing flicker).
- Lock hysteresis: requires a sustained streak of clean blocks to declare
  LOCKED, and a much larger error spike to drop it.
- Result: meaningfully more stable lock; mild but real cancellation
  observed. Known open issue: occasional input/output underflow, traced to
  a per-sample Python loop in the I/Q low-pass filter that isn't fast
  enough for the real-time callback deadline — scoped fix is to vectorize
  it (e.g. `scipy.signal.lfilter`), not yet merged.

## Why a PLL instead of repeated FFT?

An FFT gives you a snapshot estimate of frequency and phase at one instant.
It has no memory and no correction mechanism — if the estimate is off by
even a fraction of a Hz, the generated anti-tone slowly drifts out of phase
with the real noise (a beat pattern), and there's nothing in an open-loop
FFT-based design to catch or fix that.

A Phase-Locked Loop is a **closed feedback loop**: it constantly measures
its own error (via I/Q demodulation against a local oscillator) and uses
that error to correct itself, sample after sample. This is standard
practice in real narrowband/tonal noise cancellation and in adaptive line
enhancers — not a novel technique, but the correct standard one for this
problem class.

## Known limitation ceiling

This architecture is fundamentally narrowband and single-mic. It cannot be
extended to cancel broadband noise no matter how well tuned — that requires
a different architecture entirely (adaptive FIR filtering via FxLMS, with a
separate reference mic near the noise source and an error mic near the
listener's ear). That is the natural "next project," not an extension of
this one.
