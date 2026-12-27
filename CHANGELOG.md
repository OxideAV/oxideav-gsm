# Changelog

All notable changes to this project will be documented in this file.

## [Unreleased]

## [0.0.13](https://github.com/OxideAV/oxideav-gsm/compare/v0.0.12...v0.0.13) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.12](https://github.com/OxideAV/oxideav-gsm/compare/v0.0.11...v0.0.12) - 2026-12-13

### Other

- Use slice iteration and fill in GSM and robustness tests
- Repair rustdoc links and mark literal notation as code
- HR encoder/decoder totality over hostile input
- half-rate decoder bit-exact, fixed-point encoder stages; drop a debug print
- GSM 06.20 encoder — fixed-point lag, code and GSP0 searches
- GSM 06.20 encoder front end — fixed-point HP/FLAT/R0/AFLAT, bit-exact R0+LPC
- GSM 06.20 decoder — fixed-point arithmetic, bit-exact on SEQ01–04
- API hygiene: non_exhaustive errors/options, hide internal modules

### Changed

- GSM 06.20 half-rate decoder rebuilt on the clause 5.1 fixed-point
  arithmetic (the staged `halfrate-traces/hr-fixed-point-schedules.md`
  Part A operator rules): 32-bit step-up with the frame fallback, the
  AFLAT-smoothed postfilter numerator of the widened denominator,
  RS_est / ρ normalisation, GSP0 scaling, 10-tap adaptive codebook,
  pitch prefilter + AGC, synthesis, postfilter + Q13 running gain.
  **Bit-exact on every frame of the GSM 06.07 `SEQ01`–`SEQ04.OUT`
  references (3 629/3 629 frames; was 0 bit-exact, 0.99 mean
  correlation)**; the conformance test now asserts word equality.
- GSM 06.20 encoder front end rebuilt on the fixed-point arithmetic
  (schedules Part B): double-precision-memory high-pass, the
  pre-scaled 160-term covariance with end-point correction, the
  windowed FLAT lattice with lazy renormalisation, the R0 amplitude
  decision against the odd R0 table entries, and the 16-bit AFLAT
  prequantiser / quantiser search with the renormalised 32-bit
  between-segment update. **R0 and LPC1–LPC3 now match every
  non-homing frame of `SEQ01..03.COD` (3 547/3 547; end to end was
  R0 95,6%, LPC 76–81%)**; downstream end-to-end agreement rises with
  it (INT_LPC 91,5 → 97,9%, MODE 91,3 → 92,4%, CODE1 80,8 → 91,0%,
  CODE2 77,0 → 88,7%, voiced CODE 20,3 → 27,3%).
- GSM 06.20 encoder lag / code / gain searches rebuilt on the
  fixed-point rules of the staged schedules (§C.1, §C.2): the
  open-loop search with the linear Pv test, the log2/exp2 threshold,
  the ±4 peak windows, the narrowed −6..+5 / −5..+6 trajectory
  windows, the two-anchor rule and the clamped Σ C²/G merit; the
  closed-loop search with its common shifts; C(z) / H(z) responses;
  the 16-bit-ratio decorrelation; the Gray-order code search with
  the complement rule; the χ-biased GSP0 maximisation; the
  encoder-side local excitation history. INT_LPC interpolation and
  stability now run on the fixed-point words. End to end vs
  `SEQ01..03.COD`: MODE 92,4 → 98,9%, lag levels 49,0 → 74,3%
  (±1 70,1 → 89,9%), voiced CODE 27,3 → 43,6%, unvoiced GSP0
  79,6 → 91,9%, voiced GSP0 40,2 → 60,0%; GSP0 on the reference
  codes 96,6% / 90,5%. The floating-point `lag` / `search` modules
  are retired.

## [0.0.11](https://github.com/OxideAV/oxideav-gsm/compare/v0.0.10...v0.0.11) - 2026-10-23

### Other

- drop duplicated CHANGELOG bullet
- edition 2024, MSRV 1.95
- README examples use the current registry API
- GSM 06.20 decoder — clause 4.2.4 SST-smoothed postfilter numerator (eqs. (158)–(164)): mean per-frame correlation 0.76 → 0.99
- README + CHANGELOG + hr module docs — half-rate codec complete in both directions (functional), encoder conformance numbers
- register the GSM 06.20 half-rate encoder under "gsm-hr" + hr_encode_frame fuzz target
- GSM 06.20 half-rate encoder — full clause 4.1 excitation analysis (`HrEncoder`) + per-parameter corpus conformance
- GSM 06.20 encoder — VSELP code search and multimode {P0,GS} gain quantization (clauses 4.1.10 / 4.1.11)
- GSM 06.20 encoder — open-loop lag search, frame lag trajectory and voicing mode (clauses 4.1.8.1–4.1.8.4)
- GSM 06.20 decoder — lattice sign convention, eq. (100) periodic extension, 6th-order prefilter interpolator, eq. (151), Q14 gain components

### Changed
- API hygiene: `Error`, `FramePacking` and `VadMode` are now `#[non_exhaustive]`; the `arith` (§5.1 fixed-point operators) and `tables` (§5.4 quantiser tables) modules are now `#[doc(hidden)]`. Spec-fixed enums (`SidFlag`, `TxFrame`, `RxFrame`, `RxClassification`, `DtxState`, `VoicingMode`, `SubframeParams`) and the bitstream parameter records stay exhaustive.

- edition 2024, MSRV 1.95

### Added

- GSM 06.20 half-rate **encoder**: the complete clause 4.1 excitation
  analysis on top of the frame-parameter chain — spectral noise
  weighting (4.1.7), open-loop lag search / frame lag trajectory /
  voicing mode (4.1.8.1–4.1.8.4), closed-loop lag search (4.1.8.5),
  harmonic noise weighting (4.1.9), the VSELP code searches (4.1.10),
  the multimode `{P0,GS}` gain quantisation (4.1.11) and clause 5.3
  encoder homing (`hr::HrEncoder`), registered as the `gsm-hr`
  encoder (`make_hr_encoder`). Per-parameter agreement against the
  staged GSM 06.07 `.COD` references pinned in CI, end to end and
  stage-isolated; homing sample-exact both ways.
- `hr_encode_frame` fuzz target.

### Fixed

- GSM 06.20 decoder: the codebook reflection coefficients follow the
  lattice (Levinson) convention — the previous pairing mirrored the
  spectrum and collapsed every voiced frame; eq. (100) periodic
  extension for lags shorter than the subframe; the clause 4.2.2
  prefilter interpolates with the 6th-order filter; eq. (151)
  `ξ = 0,3·min(β, √P0)`; `{P0,GS}` components read as Q14 with
  `Rmax = 4096²`; the clause 4.2.4 postfilter numerator is the
  eqs. (158)–(164) SST-smoothed polynomial. Mean per-frame
  correlation vs `SEQ01..04.OUT` 0.42 → 0.99.
- GSM 06.20 encoder frame analysis: the coded frame is the oldest 160
  samples of the clause 4.1.2 buffer (35-sample look-ahead), so the
  INT_LPC decision runs over the right frame (55% → 91.5% agreement);
  the printed high-pass coefficients are read as Q14 (the coded
  signal at unity passband gain replaces the former ×64 R0 fudge).

## [0.0.10](https://github.com/OxideAV/oxideav-gsm/compare/v0.0.9...v0.0.10) - 2026-08-31

### Other

- fuzz standup — five libFuzzer targets + bounded Fuzz CI
- register the GSM 06.20 half-rate decoder under "gsm-hr"
- README + hr module docs — half-rate rows reflect the r454 arcs
- GSM 06.20 encoder frame-parameter chain + AFLAT init fix
- GSM 06.11 lost-frame substitution and muting — RX legs wired
- GSM 06.20 half-rate decoder — full clause 4.2 decode chain
- doc-hygiene sweep — retire stale 'unstaged / not implemented' claims
- fix clippy unnecessary-cast in the annex-B bit-position test
- GSM 06.20 half-rate foundation — frame layer + complete ROM data
- GSM 06.31 §6.1.2 RX DTX handler — classification-driven receive bridge
- GSM 06.31 TX DTX handler + 06.12 SID encoding — 20/20 corpus .COD streams bit-exact
- GSM 06.32 Voice Activity Detector — all 20 ETSI test cases bit-exact
- run the official ETSI §6 conformance corpus bit-exactly in CI
- gsm README: black-box conformance status + carriage formats + §5.2.4 rescale notes
- robustness sweeps over the .gsm byte-frame and MS-GSM packet surfaces
- extradata-selected frame packing on the codec adapters
- MS-GSM 65-byte block pack/unpack + black-box fixture coverage
- black-box conformance fixture corpus — encoder byte-exact, decoder sample-exact
- de-facto .gsm 33-byte byte-frame pack/unpack (empirical, black-box derived)
- §5.2.4 rescaling conformance fix — feed the round-tripped s[] to §5.2.10
- gsm README: document the robustness + round-trip quality-gate suites
- encoder input-surface robustness sweeps (§5.2 / adapter)
- DTX receiver + comfort-noise robustness sweeps (GSM 06.12 §6)
- whole-codec round-trip quality gates on synthetic signals
- decode robustness sweep over §1.7 + §6.1 byte surfaces

### Added

- **GSM 06.20 half-rate encoder groundwork — the clause 4.1.1-4.1.6
  frame-parameter analysis chain (2026-09-01).** New `hr::encode`
  module (`HrAnalyzer`): the 120 Hz input high-pass (clause 4.1.1,
  staged Q15 biquads), segmentation buffer (4.1.2), the FLAT
  covariance-lattice reflection derivation (4.1.3, eqs. (5)-(13),
  table-1 window from the staged Q31 words), the three-segment
  reflection-coefficient VQ search via the AFLAT recursion with
  prequantizer + four-subset evaluation (4.1.4/4.1.4.1,
  eqs. (14)-(26)), R0 frame-energy coding (4.1.5), and the INT_LPC
  soft-interpolation decision (4.1.6). Measured agreement against
  the staged SEQ01..03 encoder references, pinned as floors in
  `tests/conformance_hr_encode_params.rs`: R0 95.6% exact and
  100.0% within one 2 dB code, LPC1 76.4% / LPC2 80.8% /
  LPC3 80.5% exact, INT_LPC 55.0% (a boundary-heavy binary
  decision). Empirically pinned readings: the staged Q15 high-pass
  recursion coefficients are stored halved (the doubled values give
  the printed 120 Hz double real poles), and R(0) is referred to
  Rmax = 4096^2 while samples are carried left-justified in words
  (the +18,06 dB the corpus pins).

### Fixed

- **AFLAT initial condition (2026-09-01).** The eq. (16)/(160)
  initial condition is `V0(i) = R(i+1)`, not `R(|i|)`; the decoder's
  postfilter-numerator AFLAT shared the wrong init. With the
  recursion corrected (verified analytically: the residual reaches
  its Π(1-r²) minimum exactly at the source coefficients), the
  postfilter-numerator readings were re-measured and the decoder's
  clause 4.2.4 postfilter re-pinned as A(z)/A(z·0,75) + brightness
  + AGC (mean per-frame correlation 0.42, vs 0.30-0.32 for the
  SST-smoothed numerator derivations under the only staged SST
  window).

- **Fuzz standup (2026-09-01).** New `fuzz/` sub-crate with five
  libFuzzer targets mirroring the fleet convention, plus the bounded
  Fuzz CI workflow: `fr_decode_stream` (all three FR packings with
  the homing protocol live), `hr_decode_frame` (GSM 06.20 decoder
  totality over the whole annex-A parameter space + annex-B round
  trip + 13-bit output convention), `packing_walkers` (lossless
  repack on the accepted domain of every packing), `rx_dtx_stream`
  (RX DTX + GSM 06.11 loss bursts with classification/flag
  consistency), and `encode_decode_roundtrip` (packer/parser closure
  on genuine encoder output).

- **GSM 06.11 lost-frame substitution and muting (2026-09-01).** The
  RX DTX handler now implements EN 300 962 (staged) clauses 5-6 for
  the full-rate speech path: the first lost speech frame is
  substituted by a repetition of the previous good speech frame at
  the decoder input (Sec. 5.1); subsequent lost speech frames apply
  the clause 6 muting - every subframe block amplitude `Xmaxcr`
  decreased by 4 per frame down to 0 (output silenced within
  320 ms) with the grid positions drawn randomly from [0, 3], then
  the clause 6 table-1 silence frame (`silence_frame()`, pinned by
  test) once the lowest value is reached (Sec. 5.2); a single lost
  SID frame is substituted by the last valid SID frame with the
  valid-SID procedure applied (Sec. 5.3); and from the second lost
  SID frame the comfort noise is muted the same way and the muting
  maintained (Sec. 5.4). This retires the previous "GSM 06.11 is a
  separate, unstaged specification" hand-off note - the spec is
  staged and the legs are implemented in `RxDtxHandler` itself
  (`tests/lost_frame_06_11.rs`: repetition equivalence, 320 ms
  muting bounds on both paths, burst-reset semantics, table-1
  shape).

- **GSM 06.20 half-rate decoder — the clause 4.2 decode chain
  (2026-09-01).** New `hr::decode` module: `HrDecoder` runs the
  full figure-5 pipeline from an annex-A parameter frame — LPC
  dequantisation (clause 4.1.4 three-segment VQ through the
  256-entry scalar dequantiser), R0 frame-energy decode (eq. (30)),
  soft interpolation with the stability fallback (clause 4.1.6),
  combined excitation generation (clause 4.2.1: VSELP codevectors
  per eq. (108) for both the voiced M=9 codebook and the two
  unvoiced M=7 codebooks; the adaptive codebook with 1/6-sample
  fractional lags via the 10th-order 6-phase interpolating FIR of
  eq. (100); gains via eqs. (131)/(132)/(145)/(146) over the GSP0
  {P0,GS} codebooks), the adaptive pitch prefilter with energy
  renormalisation (clause 4.2.2), the direct-form synthesis filter
  (clause 4.2.3), the adaptive spectral postfilter (realised as
  A(z)/A(z*0,75) with brightness and AGC - see the module notes on
  the numerator reading; clause 4.2.4), the clause 4.2.5 long-term state update, and the
  clause 5 decoder-homing protocol (`SEQ05.DEC` homing frame,
  home-state substitution, full reset). Validation
  (`tests/conformance_hr_decode.rs`, staged GSM 06.07 corpus):
  the homing legs are sample-exact (leading homing frames + the
  SEQ05 sequence + mid-stream reset), and the waveform agreement
  against `SEQ01..04.OUT` is pinned as a regression floor (mean
  per-frame correlation 0.42, per-sequence energy ratios
  0.66-1.0). Byte-exactness is *not* claimed: EN 300 969 is a
  functional description whose bit-exact arithmetic lives in the
  GSM 06.06 ANSI-C deliverable (not staged, clean-room), and the
  clause 4.2.5 excitation feedback compounds any sub-LSB
  difference; the empirically-resolved coding ambiguities (VQ byte
  order, codeword bit order, delta-lag excess-8, postfilter
  numerator source) are documented in the module.

- **GSM 06.20 half-rate foundation (2026-08-01).** New `hr` module
  family beginning the half-rate (VSELP) arc: the annex A table A.1
  parameter set (`HrParameters` with the MODE-dependent subframe
  split), annex B `b1..b112` bit packing for both the unvoiced
  (table B.1) and voiced (table B.2) layouts, the GSM 06.07
  conformance word layouts, and `hr::tables` — the codec's complete
  ROM data (reflection-coefficient VQ + prequantizer + scalar
  dequantizer, R0 decode table, table-3 allowable lags, 10th/6th
  order interpolating filters, GSP0 gain-VQ codebooks, sqrt(P0),
  VSELP basis vectors for all modes, high-pass/SST/noise-weighting/
  soft-interpolation coefficients) transcribed from the staged data
  extracts with spec-fact shape/content tests (printed table 3 lag
  values, equations (3)/(4) high-pass coefficients, table 2
  interpolation weights). The GSM 06.07 corpus disks 1-2 are staged
  under `tests/fixtures/etsi-hr/` and structurally validated:
  every real coded frame parses, all fields fit their annex-A
  widths, and the annex-B packing round-trips the whole corpus.
  The clause 4.2 decode chain is the next arc.

- **GSM 06.31 §6.1.2 RX DTX handler (2026-08-01).** `RxDtxHandler`
  bridges raw traffic frames + radio-subsystem flags (BFI, TAF) to
  the GSM 06.12 receive side: table-1 classification, valid-SID
  start/update, the §6.1.2 invalid-SID substitution (last valid SID,
  with the §6.1.2-NOTE fallback to the last good speech frame's
  parameters when the first SID after a burst is already invalid),
  unusable-frame handling per state, and a documented hook for the
  GSM 06.11 substitution-and-muting procedure (a separate, unstaged
  specification).

- **GSM 06.31 DTX transmit side + GSM 06.12 SID-frame encoding,
  conformance-exact (2026-08-01).** New `dtx` module: the §5.2 SID
  frame (mean LARs + the mean block amplitude repeated four times +
  the 95-bit all-zero SID code word in the class-I `Xmc` positions
  per GSM 05.03 table 2, every remaining parameter zero), the
  GSM 06.31 §5.1.1 `TxDtxHandler` (after-reset and normal hangover,
  the <24-frames-elapsed short-burst rule that repeats the last SID,
  continuous per-frame SID updating during pauses), the §6.1.1
  ternary SID frame detector (`sid_flag` / `sid_field_deviation`,
  thresholds n<2 / n<16), and the §6.1 table-1 receive-side
  classification (`classify_rx_frame`). `EncoderState::
  encode_frame_with_dtx_taps` additionally surfaces the frame's
  unquantised §5.1 noise parameters. The complete transmit chain —
  encoder + VAD + DTX + SID — reproduces all 20 EN 300 965 corpus
  `*.COD` streams bit-exactly (SP flags, SID frames and their
  scheduling included) in `tests/conformance_vad.rs`.

### Changed

- **GSM 06.12 §5.1 SID averaging semantics corrected against the
  conformance corpus (2026-08-01).** Two previously
  spec-underdetermined choices in `NoiseEvaluator` are now pinned by
  the EN 300 965 reference `*.COD` streams: (1) the SID passed
  instead of frame `j` averages the four VAD=0 frames *preceding*
  `j` (the replaced frame joins the window only for the next
  update), which is also why §5.1.1 needs N+1 frames to make a SID
  available; (2) the §5.1 means round as `floor(x + 1/2)` — the
  fixed-point `(sum + N/2) >> log2(N)` — not round-half-away (a
  negative-tie LAR mean in PRED1 and positive .75/.8 means in
  BAD_SP/ADAPT_* discriminate all candidate roundings).

- **GSM 06.32 Voice Activity Detector, conformance-exact
  (2026-08-01).** New `vad` module implementing the complete EN 300
  965 clause 3 fixed-point algorithm: adaptive filtering + energy
  computation (pseudo-float `pvad`/`acf0`), 4-frame ACF averaging,
  predictor values (Schur -> step-up -> autocorrelated predictors),
  spectral comparison (`stat`), periodicity detection/updating
  (`ptch`), threshold adaptation with the Table 3.2 pseudo-float
  constants, VAD decision, hangover addition, and the clause 3.10
  information-tone detector (Hanning window + 4th-order Schur + pole
  frequency + prediction-gain tests; downlink mode). The encoder
  gained `EncoderState::encode_frame_with_vad_tap`, surfacing the
  clause-3 tap (`L_ACF[0..8]`, `scalauto`, the four LTP lags, and
  the offset-compensated `sof[]` frame) as `VadTap`. Validated
  bit-exactly against the official EN 300 965 corpus: all 20 test
  cases (`tests/fixtures/etsi-vad/` + `tests/conformance_vad.rs`)
  reproduce every `*.VAD` reference flag, agree with the `*.COD`
  LAR(1) bit-15 flag, and the encoder reproduces every speech
  (SP=1) `*.COD` frame bit-exactly.


- **Official ETSI §6 conformance corpus, run bit-exactly in CI
  (2026-08-01).** The EN 300 961 digital test sequences are now staged
  under `tests/fixtures/etsi-fr/` (from the deliverable's electronic
  attachment via the workspace docs staging; SHA-256 manifest
  included) and driven by `tests/conformance_etsi_fr.rs`: `Seq01..04`
  encoder legs byte-exact, `Seq01..05` (+ all `*h` homing variants)
  decoder legs sample-exact, `Seq06h` equal to the crate's
  spec-reconstructed homing frames, `Homing01` frame-by-frame, the
  §6.3.3.3 `Seqsync`/`Sync000..149` frame-synchronization sweep
  bit-exact (the staged `Sync150..159` files duplicate `Sync050..059`
  — a staged-corpus defect pinned as a tripwire), and the
  `Bitsync.inp` 13-trial bit-synchronization sweep.

### Fixed

- **§4.4 decoder-homing output semantics (2026-08-01), found by the
  `Homing01` reference vectors.** A complete decoder-homing-frame
  arriving at a **non-homed** decoder is decoded *normally* — its own
  output is the regular §5.3 decode with the carried state — and the
  reset to the §4.6 home state happens *after* it (`HOMING01.OUT`
  frames 50/60/70/80/90 hold rich decoded samples there). Previously
  the crate substituted the 160 × `0x0008` encoder-homing-frame for
  every detected homing frame; that substitution is correct only for
  homing events entered **from** the home state (the §4.4 NOTE 2
  delay-optimised path, `HOMING01.OUT` frames 0/1/71/81/91). The
  decode-then-reset order is also what makes §4.4 NOTE 1's *"N homing
  frames in ⇒ at least N-1 encoder-homing-frames out"* arithmetic
  come out. State-machine *reset timing* is unchanged — only the
  homing frame's own output on a non-homed decoder differs.

- **§5.2.4 "Rescaling of the array s[0..159]" conformance fix
  (2026-07-11).** The clause's closing step — `s[k] = s[k] <<
  scalauto` applied to the `mult_r`-downscaled array — is a *lossy*
  round-trip (the low `scalauto` bits of every sample are rounded
  away), and the spec's pipeline hands exactly this round-tripped
  `s[]` to the §5.2.10 short-term analysis filter. The encoder was
  running §5.2.10 on the pristine §5.2.3 output instead, so encoded
  parameters deviated from the bit-exact contract whenever the
  §5.2.4 dynamic scaling engaged (`smax >= 2048`, i.e. any input
  louder than ~1/16 of full scale). Quiet material was unaffected —
  which is why every existing test kept passing. Found by black-box
  byte-exact comparison against an independent encoder binary; after
  the fix the encoder is parameter-for-parameter identical to it on
  every stream tried (5 460 frames: quiet/mid/loud sweeps, hostile
  full-scale/max-slew/impulse extremes, and clipped random noise).
  `analysis::autocorrelation` now takes `&mut s` and applies the
  clause's full scale → L_ACF → rescale sequence in place (the
  rescale saturates per the §5.1 left shift at the `32767 →
  mult_r → 2048 << 4` edge); `Analyzer::analyse_frame` feeds the
  rescaled array to the lattice. 3 new regression tests pin the
  round-trip arithmetic, the saturation edge, and the
  rescaled-s-into-§5.2.10 pipeline wiring.

### Added

- **README refresh (2026-07-11).** Status rows carry the black-box
  validation headline (encoder byte-exact / decoder sample-exact);
  the carriage-format section documents all three packagings + the
  adapter `extradata` selector and drops the former "wrappers pending
  trace docs" gap (closed empirically); new black-box conformance
  validation section.

- **Robustness sweeps over the two new packet surfaces
  (2026-07-11).** `tests/robustness_decode.rs` gains three sweeps:
  LCG fuzz over `from_gsm_byte_frame` (marker-carrying frames must
  parse and decode §5.3.7-shaped; marker-less buffers must be
  rejected, never mis-decoded), LCG fuzz over `pair_from_msgsm_block`
  (every 65-byte pattern is syntactically valid — both frames must
  decode shaped without panicking), and hostile packet streams
  through the registry adapter under the `b"gsm"` / `b"msgsm"`
  packings.

- **Extradata-selected frame packing on the codec adapters
  (2026-07-11).** `make_decoder` / `make_encoder` (and the registry
  path) now honour `CodecParameters::extradata` as a packing
  selector — empty or `b"inband"` keeps the historical §1.7
  `b1..b260` MSB-first packets; `b"gsm"` speaks the de-facto 33-byte
  `.gsm` byte-frame (0xD marker enforced on decode); `b"msgsm"`
  speaks 65-byte MS-GSM blocks (one packet per two frames, 320-sample
  pts/duration, trailing lone frame completed with an encoded silence
  frame on flush; multi-unit packets still supported). The encoder
  advertises the selected packing on its `output_params.extradata`.
  Unknown tokens are rejected. New public `FramePacking` enum; 5 new
  adapter tests including a three-way transparency proof (identical
  decoded PCM under all packings).

- **MS-GSM 65-byte block support (2026-07-11).**
  `UnpackedFrame::pair_to_msgsm_block` / `pair_from_msgsm_block`
  implement the two-frame packaging the WAVE format tag `0x0031`
  carries (`wBlockAlign` = 65, 320 samples per block): the 76
  Table 1.1 parameters of frame A then frame B, no marker nibble,
  every field LSB-first, bits filling each byte from its least-
  significant bit (little-endian bit order), frame B starting
  mid-byte at bit 260. Derived empirically the same way as the
  `.gsm` byte-frame (black-box candidate-layout parsing, 740 frames
  parameter-exact) and pinned by four `.msgsm` fixture streams:
  encoder byte-exact per block, decoder digest-exact against the
  independent reference decode, and cross-packaging equality with
  the `.gsm` fixtures. New `MSGSM_BLOCK_LEN` / `MSGSM_BLOCK_SAMPLES`
  constants; 6 unit tests + 3 fixture tests.

- **De-facto `.gsm` 33-byte byte-frame support (2026-07-11).**
  `UnpackedFrame::to_gsm_byte_frame` / `from_gsm_byte_frame` implement
  the byte layout raw `.gsm` files use in the wild: a constant `0xD`
  marker nibble in the high nibble of byte 0, then the 76 §1.7
  Table 1.1 parameters in order of occurrence, each packed MSB-first
  within its field (4 + 260 bits fill the 33 bytes exactly — no spare
  nibble). The layout is not part of EN 300 961; it was derived
  empirically by black-box comparison against independent codec
  binaries (candidate-layout parsing of their output against this
  crate's §5.2 encoder, parameter-for-parameter over thousands of
  frames) and is pinned by the checked-in fixture corpus. New
  `GSM_BYTE_FRAME_LEN` / `GSM_BYTE_FRAME_MAGIC` constants and an
  `Error::BadByteFrameMagic` variant; 6 new unit tests (layout pins,
  both round-trip directions, marker/length enforcement, in-band
  cross-format equivalence).

- **Black-box conformance fixture corpus (2026-07-11),
  `tests/blackbox_fixtures.rs` + `tests/fixtures/`.** The ETSI §6.3
  binary sequences remain unstaged, so the §5.2/§5.3 bit-exact
  contract is now pinned against independent implementations instead:
  four reference `.gsm` streams (quiet / loud / hostile-extremes /
  clipped-random; 740 frames total) encoded by a black-box encoder
  binary from deterministic integer-only PCM programs regenerated
  in-test. The encoder tests require byte-for-byte equality with the
  black-box bytes (the quiet fixture never engages §5.2.4 dynamic
  scaling; the others engage it every frame, covering the §5.2.4
  rescale fix); the decoder tests pin FNV-1a-64 digests of the
  independent reference decode (sample-exact, §5.3.7-shaped). During
  minting, a *second* black-box decoder agreed on three fixtures and
  diverged from the reference on the saturation-heavy clipped-random
  stream — two independent implementations against one confirm the
  pinned reference. 10 new tests.

- **§5.1 non-valid-bit robustness pins (2026-06-28).** §5.1 requires
  "At the receiving part it shall therefore be ensured that only valid
  bits … are used. In verification tests, the testing system may
  introduce random bit at non valid places inside these samples
  (3 LSBs) or parameters (MSBs) to test this function." Two new tests
  pin both halves: a `*.COD` word whose unused high bits (above its
  Table 6.1b field width) are set to garbage decodes to the identical
  frame (the §6.1 reader masks each word), and an `*.INP` frame with
  garbage in the 3 LSBs of every sample encodes identically to the
  clean one (the §5.2.1 downscale clears those bits). 2 new tests in
  `src/confio.rs`.

- **§6.2 conformance harness over the §6.1 word formats
  (2026-06-28).** A new end-to-end harness (`tests/conformance_confio.rs`)
  driving the §6.2.1/§6.2.2 configurations through the `confio` `*.INP`/
  `*.COD`/`*.OUT` converters: a multi-frame `*.INP` PCM stream encoded
  to a `*.COD` word stream (Config 1, each frame re-readable and matching
  the encoder output), a `*.COD` word stream decoded to a `*.OUT` PCM
  stream (Config 2, every output word's three low bits zero per Table
  6.1c), a homing-frame loop-back through the word formats, and the
  §6.3.2 SEQ05 "scan all possible codes for each parameter" full-range
  sweep (every `Nc ∈ [0,127]` per sub-frame, full `xmaxc`/`bc`/`Mc`/
  `LARc[1]`/`xMc` ranges) read through the `*.COD` reader into the §5.3
  decoder with no panic and §5.3.7 shaping preserved. 4 new tests.

- **§6.1 Table 6.1 word-oriented conformance I/O format (`confio`)
  (2026-06-28).** A new `confio` module implementing the §6.1
  test-sequence on-disk formats, distinct from the §1.7 packed in-band
  stream: `*.COD` stores the 76 coded parameters each in its own 16-bit
  word, **right** justified (Table 6.1b), 152 bytes/frame (§6.3.3.4
  "76 * 2 bytes"); `*.INP` / `*.OUT` store `sop`/`srop` as 13-bit
  **left**-justified words, 320 bytes/frame (Table 6.1a/c, the OUT's
  three low bits zero). Conversions both directions, little- and
  big-endian word order: `unpacked_to_cod_words` / `cod_words_to_unpacked`,
  `*_cod_bytes_le/be`, `pcm_to_inp_bytes_le` / `inp_bytes_le_to_pcm`,
  with `COD_FIELD_WIDTHS` (the per-word Table 6.1b widths, summing to
  the 260 frame bits). A cross-format equivalence test pins that the
  word-oriented `*.COD` and the §1.7 in-band stream carry the same 76
  parameters. Lets a future round read/write the ETSI `*.INP`/`*.COD`/
  `*.OUT` conformance files directly once they are staged. 14 new tests
  (13 in `src/confio.rs` + 1 §6.3.2-SEQ05 decoder test in
  `src/decoder.rs`).

- **§6.3.2 SEQ05 out-of-range-`Nr` decoder robustness pin
  (2026-06-28).** SEQ05 "is an artificial sequence … the delay value
  Nr belonging to [40,120] … takes in this sequence its value in
  [0,127] … the decoder behaviour on non-allowed values of Nr will be
  tested." New decoder test sweeps every `Nc ∈ [0,127]` through the
  §5.3.2 long-term synthesis and verifies the spec's "check the limits
  of Nr" rule: an in-range lag is used verbatim, an out-of-range lag
  reuses the previous valid `nrp`, no out-of-bounds delay-line index
  ever occurs, and §5.3.7 output shaping holds throughout. Also covered
  in `confio` (a 7-bit `Nc` survives the `*.COD` round-trip across the
  full [0,127] range).

- **§6.3.3.2 `HOMING01` decoder-homing state-machine conformance
  (2026-06-28).** A new end-to-end harness (`tests/conformance_homing01.rs`)
  that reconstructs a `HOMING01`-shaped coded stream from the §6.3.3.2
  description ("2 complete decoder-homing-frames at the beginning and
  inside there is a mixture of complete and fractional (incomplete)
  decoder-homing-frames") and drives it through the public `make_decoder`
  registry adapter, pinning the §4.4 / §4.4-NOTE-2 state machine
  frame-by-frame at the byte level: a non-home decoder homes only on a
  *complete* homing frame (a fractional one decodes as speech), a homed
  decoder homes on a *fractional* homing frame (§4.4 NOTE 2), every
  homing event emits the encoder-homing-frame (160 × `0x0008`) and resets
  to §4.6 home, and the post-reset output is history-independent
  (§6.2.2). The full 13-frame mixture trace alternates homed/non-home
  entry states so the "fractional only homes when already homed"
  soundness boundary is exercised in both directions. 4 new tests. The
  reference `HOMING01.COD/OUT` *binary* corpus remains unstaged (the
  behaviour is fully spec-defined; the exact bytes are not).

- **§6.3.3.3 frame-synchronization sweep (`FrameSyncTable`)
  (2026-06-28).** Completes the §6.3.3.3 encoder-framing recovery: the
  bit-synchronization sweep already shipped; this adds the second step,
  frame synchronization. Per §6.3.3.3 the special synchronization frame
  "delivers 160 different output frames, depending on the 160 different
  positions that this frame can possibly have with respect to the
  encoder framing" — it "was found by taking one input frame and
  shifting it through the positions 0 to 159 … it was verified that all
  160 output frames were different", with "the samples at the beginning
  … set to 0x0008 hex". `retard_special_frame` forms the encoder's
  20 ms window for a retardation `r` (leading `r` slots = homing fill
  `0x0008`, remaining `160 − r` = head of the special frame).
  `FrameSyncTable::build` reproduces the `SYNC000.COD..SYNC159.COD`
  reference table by encoding each retarded window from a freshly homed
  encoder; `all_distinct` checks the spec's 160-distinct-outputs
  invariant; `find_frame_sync` / `match_output` recover the retardation
  `r` from an observed `SYNCxxx.COD` (alignment then attained "by a
  corresponding shift in the opposite direction"). The reference *binary*
  corpus (`SEQSYNC.INP` / `SYNCxxx.COD`) is still unstaged, so the sweep
  is parameterised on any caller-supplied special frame; the bundled
  candidate special frame is asserted to satisfy the §6.3.3.3 distinctness
  invariant and to round-trip all 160 retardations. 8 new unit tests in
  `src/sync.rs`. New public surface: `FrameSyncTable`, `find_frame_sync`,
  `retard_special_frame`, `SYNC_LEADING_FILL`.

- **§6.3.1 Table 6.2 encoder-side overflow-saturation pins
  (2026-06-25).** The mirror of the Table 6.7 decoder work, on the
  encoder. Table 6.2 lists the coder operations the SEQ01 sequence (which
  "uses a large number of saturated samples", §6.3.1) drives to overflow
  i16: §5.2.11 `Abs(d[k])` (5×), §5.2.12 `sub` (11×), §5.2.13 ×2/×4
  scaling (302×), §5.2.15 `Abs` (49×), §5.2.18 `add` (126×). Each must use
  the §5.1 saturating arithmetic. New pins drive each path past the i16
  ceiling and assert it clamps: the `abs(i16::MIN) = +32767` saturation in
  the §5.2.11 lag-search dmax and the §5.2.15 block-max search (a
  non-saturating abs would make the maximum *negative* and corrupt the
  exponent/scaling derivation), the §5.2.12 long-term-residual `sub`
  clamp, the §5.2.13 weighting-filter ×2/×4 doubling saturation, and the
  §5.2.18 delay-line `add` clamp. 5 new integration tests in
  `tests/conformance_seq04.rs`.

- **§6.3.2 Table 6.7 decoder-side overflow-saturation pins
  (2026-06-25).** Table 6.7 lists four decoder overflow points that
  overflow i16 on conformance sequence 1 — §5.3.2 long-term synthesis
  `add` (126×), §5.3.4 short-term synthesis 1st/2nd `add` (4499× / 405×),
  §5.3.5 de-emphasis `add` (89×), §5.3.6 output scaling `add` (16691×) —
  each of which must therefore use the §5.1 **saturating** `add`, not a
  wrapping one (a wrap would sign-flip catastrophically, and the
  de-emphasis/lattice recursion would propagate the flip through the rest
  of the frame). §5.3.6 was already pinned; this adds the missing three
  (`lt_synthesis_add_saturates_per_table_6_7`,
  `de_emphasis_add_saturates_per_table_6_7`,
  `st_synthesis_add_saturates_per_table_6_7`) by forcing each filter's
  running `add` past the i16 ceiling and asserting it clamps rather than
  wraps. Completes the Table 6.7 decoder-overflow row coverage. 3 new
  unit tests.

- **§6.3.2 Table 6.5 / Table 6.6 conformance-boundary suite
  (`tests/conformance_seq04.rs`, 2026-06-25).** Pins the
  mutation-detection invariants the **SEQ04/SEQ04H** "critical parts"
  configuration-1 test sequence is *designed to catch* (§6.3.1 / §6.3.2).
  Each Table 6.5 row names an *"incorrect statement / correct statement"*
  pair (an exact §5.4 table cell, comparison direction, or loop range);
  the SEQ04 binary corpus that replays them ships in the unstaged ETSI
  conformance archive (Disk1/2/3.zip, a docs-gap), but the invariants
  themselves are fully specified in the staged PDF. This suite asserts
  each one directly against the public API + §5.4 constants: §5.2.7
  LAR-quantiser coefficients (`A[4]/A[5]/A[6]/A[8]`, `MAC[2]` clamp,
  `MIC[2]` clamp), §5.2.16 APCM-inverse `FAC[2..7]` cells, §5.2.11
  LTP-gain coding (the `mult`-not-`mult_r` decision ladder + `DLB[0]`/
  `DLB[1]` levels + opt-scaling range `k = 0..=39` including sample 39),
  and the Table 6.6 `smax == 0` / `L_ACF[0] == 0` algorithm paths, plus
  the §6.3.2 SEQ05 property that the encoder never emits an out-of-range
  LTP lag `Nc` (the [40,120] guarantee SEQ05 stresses on the decoder
  side). 13 new integration tests; complements the in-crate unit pins
  for the already-covered Table 6.5 rows (§5.2.4 `k=0..=159`, §5.2.5
  strict `P[0] < abs(P[1])`, §5.2.9 rp breakpoints, §5.3.6 saturation).

- **GSM 06.12 §6 receive-side DTX dispatcher `DtxReceiver`
  (2026-06-20).** Implements the receive-side Discontinuous-Transmission
  dispatch the staged EN 300 963 §6 fully defines: comfort-noise
  generation *"is started or updated whenever a valid SID frame is
  received"*, continued across the radio cut *"at a regular low rate
  afterwards"* (§4), and ended when speech resumes. New public types:
  `RxFrame` (a classified receive frame — `Speech` / `Sid` / `NoData`),
  `DtxState` (`Speech` | `ComfortNoise`), and `DtxReceiver`. The
  dispatcher holds **one** shared `DecoderState` across speech decode
  and §6.1 comfort-noise synthesis, so the §5.3 synthesis lattice,
  §5.3.2 long-term delay line, and §5.3.5 de-emphasis memory carry
  continuously across the speech ⇄ noise boundary — the cross-transition
  continuity §4 needs to avoid the *"very annoying"* background-noise
  modulation. `receive(RxFrame)` dispatches one frame; `receive_stream`
  drives a whole sequence; `RxFrame::speech_from_bytes` bridges a 33-byte
  §1.7 frame into the dispatcher. Frame *classification* (valid-SID
  detection, SID/speech/no-data scheduling) is left to the caller, as
  `NoiseEvaluator` leaves the VAD mark to the caller — the underlying
  detectors are the documented spec gaps (GSM 05.03 table 2 + GSM 06.31,
  neither staged). 18 new tests (14 unit + 4 integration in
  `tests/dtx_comfort_noise.rs`) cover the state machine, speech ==
  bare-decoder PCM, SID open/update-with-ramp, no-data continuation,
  shared-decoder filter continuity, byte bridge, stream driver, and the
  full §5.1 → §5.2 → §6.1 → §6 transmit-to-receive loop.

- **GSM 06.12 §5.1 + §5.2 transmit-side comfort-noise evaluation
  (2026-06-20).** New `NoiseEvaluator` implements the §5.1 background-
  acoustic-noise averaging *plus* the §5.2 parameter encoding that
  builds a SID frame's noise parameters over the `N = 4` most recent
  VAD = 0 frames. Per §5.1 the means are taken on the **unquantised**
  parameters — *"the unquantized block amplitude and Log Area Ratio
  (LAR) parameters … defined in 4.2.15 and 4.2.6"*:
  `mean(LAR(i)) = (1/N)·Σ LAR[j−n](i)` for the eight §5.2.6 LARs (each
  averaged independently) and the single
  `mean(xmax) = (1/(4N))·Σ_n Σ_i xmax[j−n](i)` over all `4·N = 16`
  §5.2.15 sub-segment block maxima. §5.2 then encodes those means *"as
  described in GSM 06.10"*: the mean LARs through the §5.2.7
  `quantise_lar` quantiser and the single mean block amplitude through
  the new §5.2.15 `code_xmax` coder (factored out of `apcm_quantise_rpe`
  and now exposed), replicated across the four `SidParameters::xmax_cr`
  slots per §5.2's *"repeated four times"*. Frames feed in via
  `push_frame(NoiseFrameParameters::new(lar, xmax))` — `lar` the
  encoder's §5.2.6 `analyse_frame` output, `xmax` the four sub-segments'
  §5.2.15 `ApcmQuantised::xmax` block maxima (a new field on that
  struct) — into a fixed 4-slot ring that evicts the oldest beyond `N`;
  `evaluate` emits the `SidParameters` the existing §6.1
  `ComfortNoiseGenerator` consumes, closing the §5.1 → §5.2 → §6.1
  transmit-to-receive comfort-noise parameter loop end-to-end. The
  means are exact integer averages; the staged PDF leaves the final-
  division rounding direction unstated, so round-to-nearest (ties away
  from zero, symmetric for the signed LARs) is used — the only quantity
  left to implementation choice, on the same footing as the receive-side
  `NoiseRng`. New public surface: `NoiseEvaluator`,
  `NoiseFrameParameters`, `NOISE_EVAL_FRAMES`, `analysis::code_xmax`,
  `ApcmQuantised::xmax`. 11 new comfort-noise tests cover the rounding
  helper, identity/partial/full windows, per-coefficient unquantised LAR
  averaging, the single-mean xmax semantics, oldest-frame eviction, the
  `ApcmQuantised::xmax` ↔ `code_xmax` consistency, and an end-to-end
  §5.1→§5.2→§6.1 round-trip. Still docs-blocked (unstaged): the VAD flag
  (GSM 06.32), the §5.2 SID-frame *bit* layout incl. the class-I 95-bit
  code word (GSM 05.03 table 2), and DTX scheduling (GSM 06.31).

- **§6.3.2 Table 6.7 decoder-overflow saturation pin (2026-06-19).**
  Table 6.7 ("List of tested overflows points for sequence 1 (decoder
  part)") records that the §5.3.6 output-scaling `add(sro[k], sro[k])`
  overflows **16691 times** in conformance sequence 1 — so the doubling
  must use the §5.1 *saturating* `add`, not a wrapping double. A new
  `upscaling_saturates_per_table_6_7` test drives `post_process` past
  the i16 ceiling in both directions: `sro = 20000` clamps to 32767
  (→ §5.3.7-shaped 32760), `sro = -20000` clamps to -32768, and a
  no-overflow control confirms ordinary samples are unaffected. A
  wrapping double would sign-flip (`40000 as i16 = -25536`) — the exact
  corruption Table 6.7's overflow handling exists to prevent.

- **§6.3.2 Table 6.5 spec-boundary conformance pins (2026-06-19).**
  Table 6.5 ("Errors specially detected by sequence 4/Config 1") states,
  for each critical breakpoint, the *incorrect* statement next to the
  *correct* one the SEQ04 conformance vector flushes out. Five new tests
  pin the correct boundary as an executable assertion so any regression
  at a spec-named pitfall fails loudly even without the (unstaged)
  SEQ04 corpus:
  - §5.2.9.2 / §5.3.3 `larp_to_rp` segment breakpoints — `11059` (not
    `11058`) and `20070` (not `20069`), on both the positive and
    negative sides. These are the decoder-side reflection-coefficient
    reconstruction boundaries.
  - §5.2.5 reflection-coefficient abort test — the **strict** `P[0] <
    abs(P[1])` (not `<=`): the boundary case `P[0] == abs(P[1])` must
    *not* abort, yielding `r[1] = -32767` (Q15 unity) rather than `0`.
  - §5.2.4 autocorrelation loop range — `k = 0..=159` (not `0..=158`):
    `s[159]` must contribute to `L_ACF[0]`.
  Pre-existing tests already covered the encoder-side §5.2.6 segment
  boundaries; these extend the coverage to the decoder-side §5.2.9.2
  inverse and the §5.2.4/§5.2.5 ranges/comparisons Table 6.5 enumerates.

- **End-to-end §6.2/§6.3.3.1 codec-homing conformance harness
  (`tests/conformance_homing.rs`) (2026-06-19).** Reconstructs the two
  digital test vectors the staged EN 300 961 PDF fully defines —
  `SEQ06H.INP` (§6.3.3.1: "one encoder-homing-frame", §4.2 160 × `0x0008`)
  and `SEQ06H.COD` (§6.3.3.1: "one decoder-homing-frame", §4.4 Table
  4.1a/b) — and drives them through the **public registry adapters**
  (`make_encoder` / `make_decoder` + `Packet`/`Frame`), exercising the
  whole §5.2 encode → §1.7 pack → §1.7 unpack → §5.3 decode chain at the
  byte level rather than only at the internal struct boundary the
  in-crate unit tests cover. Nine integration tests pin:
  - **§6.2.1 Configuration 1 (encoder under test)** — from the §4.5 home
    state the encoder maps `SEQ06H.INP` bit-exactly to `SEQ06H.COD`; and
    the "first frame undefined, subsequent frames defined" property holds
    over a five-frame repeated-homing stream.
  - **§6.2.2 Configuration 2 (decoder under test)** — `SEQ06H.COD`
    decodes to the encoder-homing-frame (160 × `0x0008`); the "two
    leading homing frames define subsequent output" property is shown
    history-independent (a clean decoder and a decoder pre-soiled with a
    noisy frame produce identical post-homing speech samples); the
    §6.3.3.2 fractional-homing-frame reset works through the `Packet`
    adapter; and a multi-frame coded stream decodes to §5.3.7-shaped
    output with correct `NeedMore` discipline.
  - **§4.1 loop-back** — `SEQ06H.INP` → encode → `SEQ06H.COD` → decode →
    `SEQ06H.INP` closes the circle through both registry adapters with
    byte-exact endpoints. These are the only §6 conformance vectors that
    are fully specified inside the staged PDF; the bulk SEQ01..SEQ05
    `*.INP`/`*.COD`/`*.OUT` corpus ships in the unstaged ETSI conformance
    archive and remains a docs-staging followup.

- **Analysis-by-synthesis bit-exactness cross-check (§5.2.16..§5.2.18
  vs §5.3.2) (2026-06-18).** Pins the encoder's load-bearing
  correctness invariant: the local-decoder LTP delay line
  `dp[-120..=-1]` the §5.2.16..§5.2.18 feedback loop reconstructs must
  be **bit-identical** to the receiving decoder's §5.3.2 `drp[-120..=-1]`
  after every frame. If they diverged by even one LSB the §5.2.11
  cross-correlation lag search of the next sub-segment would optimise
  against a history the decoder never reconstructs and the coded stream
  would drift. The new
  `local_decoder_dp_history_matches_decoder_drp_history_every_frame`
  test encodes 12 frames each of five signal classes (silence, periodic
  triangle, broadband two-tone-ish ramp mix, alternating loud square,
  pseudo-random), carries each output over the real §1.7 bitstream into
  a decoder, and asserts the two 120-sample histories are equal at every
  frame — exercising non-zero `bc`, all four sub-segments, and many
  frames of state carry-over. (Earlier coverage pinned only the
  `bc = 0`, first-sub-segment, home-state case.)
  - `local_decoder_history_stays_locked_across_homing` extends the
    invariant through a complete §4.3/§4.4 homing event, documenting the
    spec's asymmetric reset timing: a single homing frame homes the
    encoder (§4.3 Step 2) but not the decoder — per the §4.3 NOTE the
    decoder only sees a genuine decoder-homing-frame on the *second*
    consecutive homing frame — so the histories legitimately differ for
    one frame, then re-lock once both reach the all-zero home state.
  - New `pub(crate)` test-only accessors `EncoderState::ltp_dp_hist`
    and `DecoderState::drp_hist` expose the two delay lines (both in the
    `dp_hist[0] = dp[-1]` newest-first layout) for the cross-check; no
    public-API surface added.

- **GSM 06.12 §6.1 comfort-noise update-smoothing interpolation
  (2026-06-17).** Implements the §6.1 sentence *"when updating the
  comfort noise, the parameters above should preferably be interpolated
  over a few frames to obtain smooth transitions."* On `update_sid()`
  the new `SidInterpolator` linearly ramps the SID-carried LAR codewords
  (`LARcr[1..=8]`) and the four block amplitudes (`Xmaxcr[1..=4]`) from
  their in-effect values to the newly-received ones over
  `DEFAULT_INTERPOLATION_FRAMES` (= 4) frames, so the comfort-noise level
  and spectrum transition gradually instead of stepping abruptly (the §4
  "modulation of the background noise" the smoothing exists to avoid).
  - Only the SID-carried parameters are ramped — the §6.1 random RPE
    pulses / grid positions and the fixed `Ncr`/`bcr=0` carry no old→new
    transition.
  - The 4-frame default is the spec's open *"a few frames"* implementation
    choice (matched to the §5.1 `N = 4` transmit-averaging window);
    `ComfortNoiseGenerator::set_interpolation_frames` overrides it, and a
    length of `0` reproduces the previous plain immediate replacement.
  - A mid-ramp `update_sid()` re-bases the ramp from the in-flight
    interpolated value, so chained SID updates stay smooth.
  - `ComfortNoiseGenerator::sid()` now returns the interpolated
    parameters in effect for the next frame (by value); `is_settled()`
    reports whether the ramp has reached the latest SID frame.
  This corrects an earlier note that mislabelled §6.1 update-smoothing as
  a GSM 06.31 concern: 06.31 governs only the *scheduling* of when a
  valid SID frame arrives; the smoothing instruction is in 06.12 §6.1
  itself and is now implemented.

- **GSM 06.12 §6.1 receive-side comfort-noise generation (2026-06-16).**
  New `comfort_noise` module implementing the receive-side comfort-noise
  synthesis of ETSI EN 300 963 (GSM 06.12), the DTX silence-descriptor
  noise generator that masks the abrupt loss of background acoustic
  noise when the radio link is cut. Per §6.1 the standard GSM 06.10
  §5.3 speech decoder is driven with a frame whose parameters are
  substituted: RPE pulses → random integers in [1, 6], grid positions
  → random in [0, 3], LTP gains `bcr` → 0, LTP lags `Ncr` → 40/120/40/
  120, and the LARs + four block amplitudes → the values received in the
  SID frame.
  - `SidParameters` — the SID-frame LAR + block-amplitude codewords in
    `UnpackedFrame` codeword form.
  - `NoiseRng` — deterministic LCG source for the §6.1 "locally
    generated random integer sequence" (the generator is an
    implementation choice; the spec only requires uniform draws).
  - `comfort_noise_frame(sid, rng) -> UnpackedFrame` — builds the §6.1
    substituted frame.
  - `ComfortNoiseGenerator` — wraps a `DecoderState` + SID params + RNG;
    `generate_frame()` synthesises one 20 ms comfort-noise frame,
    `update_sid()` applies a freshly received SID frame, `reset_decoder()`
    homes the wrapped decoder.
  - `COMFORT_NOISE_NCR` = `[40, 120, 40, 120]`.
  The §5 transmit side (background-noise evaluation + SID-frame
  *encoding*) and receive-side "valid SID frame" detection depend on
  GSM 06.32 (VAD), GSM 05.03 (channel-coding class-I bit positions of
  the 95-bit SID code word), and GSM 06.31 (DTX scheduling /
  interpolation), none of which are staged — those remain a docs gap.

- **§6.3.3.3 encoder-framing bit synchronization (2026-06-14).** When
  the encoder is tested as a black box, the 20 ms framing and the
  13-bit-word bit alignment of its input are unknown. The new `sync`
  module implements the spec's bit-synchronization step: sweep the 13
  candidate bit alignments, feeding three §4.2 encoder-homing-frames at
  each, and take the first alignment that produces the §4.4
  decoder-homing-frame at the encoder output as bit sync.
  - `run_bit_sync_trial(shift, &[frame; 3]) -> BitSyncTrial` — one trial.
  - `find_bit_sync(|shift| -> [frame; 3]) -> Option<usize>` — sweep the
    `BIT_SYNC_TRIALS` (= `PCM_WORD_BITS` = 13) shifts.
  - `SyncFormats` — §6.3.3.4 reference-sequence sizes (`BITSYNC.INP`,
    `SEQSYNC.INP`, `SYNCxxx.COD`) as compile-time constants for a future
    round that stages the (currently unstaged) ETSI conformance archive.
  The §6.3.3.3 *frame*-synchronization sweep (the `SYNCxxx.COD` corpus)
  remains deferred until that archive is staged.

- **§4.4 NOTE 2 / §6.3.3.2 delay-optimised partial decoder-homing
  detection (2026-06-14).** Once the decoder is already in its §4.6
  home state, a subsequent frame only needs to carry the
  decoder-homing-frame's LARs and first sub-frame — sub-frames 2..=4
  may hold arbitrary data — to trigger the same encoder-homing-frame
  substitution + state reset. This is the criterion the §6.3.3.2
  `HOMING01` conformance sequence exercises (two complete homing
  frames followed by a mixture of complete and *fractional* homing
  frames, each of which must still home the decoder), and the
  "delay-optimized implementation in the TRAU uplink direction" §4.4
  NOTE 2 calls out.
  - `is_partial_decoder_homing_frame(frame) -> bool` — the §4.4
    NOTE 2 predicate: matches `LARc[1..=8]` + `sub[0]` against the
    decoder-homing-frame, ignoring sub-frames 2..=4.
  - `DecoderState::is_home_state() -> bool` — true when every §4.6
    Table 4.3 state variable (`nrp`, `drp[-120..=-1]`,
    `LARpp(j-1)[1..=8]`, `v[0..=8]`, `msr`) holds its home value.
    This is the soundness precondition the partial check requires.
  - `DecoderState::decode_frame_with_homing` now applies the cheaper
    partial check when `is_home_state()`, and the full-frame
    `is_decoder_homing_frame` check otherwise (a non-homed decoder
    must still receive a *complete* homing frame before it resets, as
    §4.4 NOTE 2's soundness argument only holds from the home state).
  - `is_partial_decoder_homing_frame` is re-exported from the crate
    root.
  Four unit tests pin: `is_home_state` tracking reset/decode; the
  partial predicate ignoring later sub-frames while rejecting LAR /
  first-sub-frame perturbations; a fractional homing frame homing an
  already-homed decoder; and the soundness boundary — a fractional
  homing frame fed to a *dirty* (non-home) decoder is decoded as
  ordinary speech and does NOT home it, while the subsequent complete
  homing frame does.

- **§4.3 encoder homing (2026-06-12).**
  - `is_encoder_homing_frame` — §4.2 predicate for the
    encoder-homing-frame (160 identical samples of `0x0008`, the
    13-bit value with only its least significant bit set, written
    left-justified into a 16-bit word).
  - `EncoderState::encode_frame_with_homing` — §4.3 protocol: the
    frame encodes through the normal §5.2 pipeline (no output
    substitution on the encode side), then, if the input was the
    encoder-homing-frame, every §4.5 Table 4.2 state variable is
    reset to its home value so the next frame starts from the home
    state. Wired into the `oxideav_core::Encoder` adapter behind
    `make_encoder`, mirroring the §4.4 decoder-side homing already
    applied behind `make_decoder`.
  - Tests pin the §4.3 Step 1 construction sentence — from the home
    state the encoder-homing-frame encodes **bit-exactly** to the
    §4.4 Table 4.1a/b decoder-homing-frame, a spec-supplied
    conformance vector covering the whole §5.2 pipeline — plus the
    §4.3 NOTE "N homing frames in → N−1 decoder-homing-frames out"
    property, the home-state reset (post-homing encode equals a
    fresh encoder bit-for-bit), and the §4.1 loop-back interplay
    (encoder homing output → §1.7 bitstream → §4.4 homing decoder →
    encoder-homing-frame again).

### Documentation

- **`docs/audio/gsm/etsi-gsm-06.12-comfort-noise.pdf` staging
  erratum (2026-06-12).** The staged PDF is, per its own title page
  and clause structure, ETSI EN 300 969 V8.0.1 (2000-11) *Half rate
  speech; Half rate speech transcoding (GSM 06.20)* — not the GSM
  06.12 full-rate comfort-noise spec the filename suggests. It
  contains no comfort-noise/SID/DTX material, so comfort-noise
  support remains docs-blocked; the README spec-reference list now
  records this.

- **§1.7 frame packer + frame-level encoder driver + `make_encoder`
  (2026-06-11).** Completes the encode path end-to-end:
  - `UnpackedFrame::to_bit_stream_msb_first() -> [u8; 33]` packs the
    76 codewords into the 260-bit `b1..b260` stream per §1.7
    Table 1.1 — parameters in order of occurrence (eight LARc with
    widths 6/6/5/5/4/4/3/3, then four 56-bit sub-frames of `Nc`/`bc`/
    `Mc`/`xmaxc`/`xMc[0..=12]`), each parameter LSB-first within its
    bit range per the table's "(LSB-MSB)" column, `b1` in the MSB of
    byte 0. The 4 spare bits (b261..b264) of byte 32 stay zero. The
    exact mirror of `from_bit_stream_msb_first`; pack∘unpack and
    unpack∘pack identities are tested at both the struct and byte
    level.
  - `EncoderState` — the frame-level §5.2 driver aggregating
    `PreProcessor` (§5.2.0..§5.2.3), `analysis::Analyzer`
    (§5.2.4..§5.2.10), and `analysis::LtpAnalyzer`
    (§5.2.11..§5.2.18). `encode_frame(&[i16; 160]) -> UnpackedFrame`
    runs pre-processing, LPC analysis + LAR quantisation, then the
    four per-sub-segment LTP → weighting → RPE grid → APCM →
    local-decoder-feedback passes and emits the 76 codewords.
    `new`/`reset` restore the complete §4.5 Table 4.2 encoder home
    state in one call.
  - `make_encoder` — real `oxideav_core::Encoder` factory (mono S16
    8 kHz in, one 33-byte packet per 160-sample frame out, with
    sample-accurate pts/duration in the 1/8000 time base; input
    framing need not align to the 20 ms codec frame; `flush`
    zero-pads a trailing partial frame). The registry entry now
    advertises `encode = true` alongside the decoder. Tested with
    silence/loud-input codeword-range checks, reset-determinism,
    a ≥6 dB encode→decode roundtrip floor on a periodic signal, and
    a bit-level encode → pack → unpack → decode equivalence test.

- **§5.2.16 + §5.2.17 encoder APCM inverse + RPE grid positioning
  (2026-06-10).** Lands the encoder's local-decoder feedback path
  that closes the §5.2.18 LTP delay-line loop. Exposed as the
  stateless free function `analysis::apcm_inverse_and_position` plus
  the `analysis::LtpAnalyzer::reconstruct_and_update` method:
  - `apcm_inverse_and_position(x_mc: &[i16; 13], exp, mant, m_c)
    -> [i16; 40]` runs §5.2.16 (`temp1 = FAC[mant]; temp2 =
    sub(6, exp); temp3 = 1 << sub(temp2, 1)`, then per pulse
    `temp = sub((xMc[i] << 1), 7) << 12; temp = mult_r(temp1, temp);
    temp = add(temp, temp3); xMp[i] = temp >> temp2`) followed by
    §5.2.17 grid positioning (`ep[Mc + 3*i] = xMp[i]` in an
    otherwise-zero 40-sample buffer). Consumes the post-normalisation
    `(exp, mant)` pair §5.2.15 returns directly rather than
    re-deriving them from `xmaxc`, per the §5.2.15 "Keep in memory
    exp and mant for the following inverse APCM quantizer" note. The
    §5.2.16 arithmetic is bit-identical to the decoder's §5.3.1
    `decoder::rpe_decode` path.
  - `LtpAnalyzer::reconstruct_and_update(apcm, m_c, dpp) -> [i16; 40]`
    runs §5.2.16 → §5.2.17 → §5.2.18 in one call: reconstructs
    `ep[0..=39]`, then folds `add(ep[k], dpp[k])` back into the §4.5
    `dp[-120..=-1]` delay line via the existing
    `update_dp_after_subframe`. This is the encoder's local-decoder
    history; a `bc = 0` first-sub-segment test confirms the resulting
    `dp[..]` is bit-exact with the decoder's reconstructed residual.
  - With §5.2.16/§5.2.17 in place the per-sub-segment §5.2.11..§5.2.18
    LTP feedback loop is now closeable end-to-end; only the §1.7 frame
    packer remains before `make_encoder` can land.

- **§5.2.15 encoder APCM forward quantisation (2026-06-08).** Lands
  the §5.2.15 block-maximum + 3-bit pulse coding step that follows
  §5.2.14. Exposed as the stateless free function
  `analysis::apcm_quantise_rpe` and the new `analysis::ApcmQuantised
  { xmaxc, x_mc, exp, mant }` return type:
  - `apcm_quantise_rpe(x_m: &[i16; 13]) -> ApcmQuantised` runs the
    §5.2.15 pseudocode verbatim: find `xmax = max |xM[i]|`; pack
    the 6-bit `xmaxc` codeword via the six-step `temp = xmax >> 9`
    exponent search and the final
    `xmaxc = (xmax >> (exp+5)) + (exp << 3)` step (3-bit exp +
    3-bit mantissa); re-derive the decoded `(exp, mant)` pair
    (with the §5.2.15 `mant == 0 ⇒ exp = -4, mant = 15` short-
    circuit and the iterative normalisation that drops `mant` into
    8..=15 while decrementing `exp` up to three times); then
    direct-code each pulse via
    `temp = xM[i] << (6 - exp); temp = mult(temp, NRFAC[mant]);
    xMc[i] = (temp >> 12) + 4`.
  - Returns the 6-bit `xmaxc ∈ 0..=63` codeword + 13 × 3-bit
    `xMc[i] ∈ 0..=7` codewords the §1.7 frame packer (later round)
    emits as `Xmaxc[1..=4]` + `Xm[1..=4][0..12]` per Table 1.1.
  - Also returns the post-normalisation `(exp, mant)` pair so the
    §5.2.16 inverse APCM quantiser (later round) can consume them
    directly, per the spec's "Keep in memory exp and mant for the
    following inverse APCM quantizer" note. `mant ∈ 0..=7` after
    the closing `sub(mant, 8)` step indexes both `NRFAC[..]`
    (§5.2.15) and `FAC[..]` (§5.2.16).
  - Backed by §5.4 Table 5.5 `NRFAC[0..=7]` (already staged in
    `tables.rs` for the staging audit; the encoder now actually
    consumes it).
  - Re-exported from the crate root as `ApcmQuantised` for
    ergonomic access alongside the existing `LtpParameters` /
    `LtpAnalyzer` / `RpeGrid` re-exports.
  Eight unit tests cover the zero-input ⇒ `xmaxc = 0`, `(exp, mant)
  = (-4, 7)`, and all `xMc[i] = 4` centre-code invariant; the §1.7
  Table 1.1 codeword-range invariants (`xmaxc ∈ 0..=63`,
  `xMc[i] ∈ 0..=7`) across an i16 magnitude sweep; the §5.2.15
  determinism and statelessness contracts; the `(exp, mant)` range
  check across the peak-magnitude sweep (`exp ∈ -4..=6`,
  `mant ∈ 0..=7`); the §5.2.15 / §5.2.16 round-trip bound (the
  reconstructed `xMp[i]` recovered by an independently-written
  §5.2.16 helper lands within the per-exponent quantiser step of
  the input `xM[i]`); the `xmaxc` doubling-step lift (a 2× peak
  shifts `xmaxc` by exactly 8 — one exponent band); the `xmaxc`
  monotonicity across a 14-step peak sweep; and the sign symmetry
  check (negating every `xM[i]` keeps `xmaxc` / `(exp, mant)`
  identical and reflects the `xMc[i]` codes around the centre
  value 4 within ±1 LSB).
  `make_encoder` still returns `Unsupported` — §5.2.16 encoder-side
  APCM inverse, §5.2.17 RPE grid positioning, and §1.7 frame
  packing arrive in later rounds.

- **§5.2.14 encoder RPE grid selection (2026-06-07).** Lands the
  adaptive sample-rate decimation step that follows §5.2.13. Exposed
  as the stateless free function `analysis::select_rpe_grid` and the
  new `analysis::RpeGrid { m_c, x_m }` return type:
  - `select_rpe_grid(x: &[i16; 40]) -> RpeGrid` runs the §5.2.14
    pseudocode verbatim: for each grid offset `m = 0..=3`,
    accumulate `L_result = Σ L_mult(x[m+3i] >> 2, x[m+3i] >> 2)`
    for `i = 0..=12` through the saturating 32-bit `L_add`; the
    strict `L_result > EM` comparison keeps the lower `m` on ties
    (the entry-time `Mc = 0` default propagates when all four
    grids carry equal energy).
  - The chosen grid is then down-sampled by a factor of 3:
    `xM[i] = x[Mc + 3*i]` for `i = 0..=12`. `xM` is the 13-sample
    sequence the §5.2.15 APCM quantiser (a later round) consumes;
    `Mc` is the 2-bit codeword the §1.7 packer emits as one of
    `Mc[1..=4]` per Table 1.1.
  - Re-exported from the crate root as `RpeGrid` for ergonomic
    access alongside the existing `LtpParameters` / `LtpAnalyzer`
    re-exports.
  - The new constant `analysis::RPE_PULSES = 13` formalises the
    spec's 13-pulse RPE sequence length so later stages
    (§5.2.15..§5.2.17) don't have to repeat the literal.
  Seven unit tests cover the zero-input ⇒ `m_c = 0` invariant, the
  determinism of the stateless selector, the four single-impulse
  argmax cases (one impulse per grid-unique index — `x[0]`, `x[1]`,
  `x[2]`, `x[39]` — landing on grids 0, 1, 2, 3 respectively), the
  strict-`>` tie-break (equal-energy impulses on grid 1 and grid 2
  select grid 1), the down-sampling formula `xM[i] = x[Mc + 3*i]`
  on a varied input, an argmax check (place most of the energy on
  grid 2 and confirm it wins) against an independently-written
  reference computation, and statelessness across calls.
  `make_encoder` still returns `Unsupported` — §5.2.15..§5.2.17
  APCM quantisation + RPE grid positioning and §1.7 frame packing
  arrive in later rounds.

- **§5.2.13 encoder weighting filter (2026-06-05).** Lands the §5.2.13
  block-filter clause as the stateless free function
  `analysis::weighting_filter`:
  - `weighting_filter(e: &[i16; 40]) -> [i16; 40]` runs the §5.2.13
    pseudocode verbatim: build the 50-sample working array
    `wt[0..=49]` with 5 leading zeros, `wt[5..=44] = e[0..=39]`, and
    5 trailing zeros; for each `k = 0..=39` accumulate
    `L_result = 8192 + Σ L_mult(wt[k+i], H[i])` for `i = 0..=10`,
    apply two saturating doublings (`L_add(L_result, L_result)`
    twice, the spec's `×2` then `×4` scaling), and emit
    `x[k] = L_result >> 16`.
  - Backed by §5.4 Table 5.4 `H[0..=10]` (already staged in
    `tables.rs` for the staging audit; the encoder now actually
    consumes it).
  - The filter is stateless — no §4.5 Table 4.2 home state is
    added; each sub-segment starts the `wt[]` array fresh from
    `e[..]` with zero padding.
  - The output `x[0..=39]` is the input the §5.2.14 RPE grid
    selection step (a later round) consumes; the spec's diagram
    in §3.1 (figure 3.1) and the §5.2.13 → §5.2.14 chain in §5.2
    both feed `x[..]` directly into the grid-selection
    sub-procedure.
  Six unit tests cover the zero-input ⇒ zero-output invariant, the
  determinism of the stateless filter, the approximate odd-symmetry
  under input negation (±1 LSB tolerance for the `+8192` rounding
  bias), an end-positioned unit impulse at `e[0]` against an
  independently-derived spec-arithmetic expected response, the
  trailing-edge zero-pad correctness via an impulse at `e[39]`, and
  a stateless-across-calls check (the result of two successive calls
  on the same input is invariant to a different input being
  filtered in between). `make_encoder` still returns `Unsupported`
  — §5.2.14..§5.2.17 RPE selection + APCM quantisation + RPE grid
  positioning and §1.7 frame packing arrive in later rounds.

- **§5.2.11 / §5.2.12 / §5.2.18 encoder LTP analysis clause
  (2026-06-04).** Lands the Long-Term Prediction analysis stages
  as the `analysis::LtpAnalyzer` struct + free functions
  `analysis::ltp_parameters` and
  `analysis::long_term_analysis_filter`:
  - `ltp_parameters(d, dp_hist) -> LtpParameters` runs §5.2.11
    end-to-end on a 40-sample short-term residual sub-segment
    and the §4.5 `dp[-120..=-1]` delay line: dynamic input
    scaling (`scal = sub(6, norm(dmax << 16))` clamped to 0
    when `norm > 6` or `dmax == 0`), cross-correlation peak
    search over `lambda = 40..=120` driving `(Nc, L_max)`,
    `L_max` rescaling by `sub(6, scal)` (with §5.1 negative-
    shift fall-through), the `wt[k] = dp[k-Nc] >> 3` power
    accumulator `L_power = Σ L_mult(wt, wt)`, and the §5.2.11
    `bc` decision tree against Table 5.3a `DLB[..]` (`L_max <= 0
    ⇒ bc = 0`; `L_max >= L_power ⇒ bc = 3`; otherwise the first
    `bc ∈ {0, 1, 2}` with `R <= mult(S, DLB[bc])`).
  - `long_term_analysis_filter(d, dp_hist, params) ->
    (dpp, e)` runs §5.2.12: `bp = QLB[bc]`,
    `dpp[k] = mult_r(bp, dp[k-Nc])`, `e[k] = sub(d[k], dpp[k])`.
    Returns `dpp` alongside `e` since §5.2.18 needs both.
  - `LtpAnalyzer::analyse_subframe(d) -> (LtpParameters,
    dpp[0..=39], e[0..=39])` is the per-sub-segment driver
    using the persisted `dp[-120..=-1]` history.
  - `LtpAnalyzer::update_dp_after_subframe(ep, dpp)` lands
    §5.2.18: slide the older 80 dp-history entries leftward by
    40 and write `add(ep[k], dpp[k])` into the `dp[-40..=-1]`
    slot. The §4.5 home value `dp[-120..=-1] = 0` is the default
    state of `LtpAnalyzer::new()`.
  - `LtpAnalyzer::reset` returns to the §4.5 home state.
  - Re-exported as `oxideav_gsm::{LtpAnalyzer, LtpParameters}`.
  Fourteen unit tests cover the §5.2.11 zero-input ⇒ `(Nc=40,
  bc=0)` invariant, the lag-40 (minimum) and lag-80 (mid-range)
  cross-correlation peak detection on seeded delay-line content,
  the `bc=3` saturating-gain branch, the `Nc ∈ [40, 120]` /
  `bc ∈ [0, 3]` codeword-range invariant on pseudorandom inputs,
  the §5.2.12 zero-history pass-through (`e[k] = d[k]` regardless
  of `bc`), the maximum-gain residual-shrinking property, the
  `LtpAnalyzer` home-state equivalence with the free functions,
  reset round-trip, `analyse_subframe` non-mutating contract,
  determinism, and two §5.2.18 dp-update tests covering the
  newest-sample-first ordering (`dp_hist[0] = dp[-1]`) and the
  across-sub-segment slide behaviour. `make_encoder` still
  returns `Unsupported` — §5.2.13..§5.2.17 weighting filter +
  RPE selection + APCM quantisation and §1.7 frame packing
  arrive in later rounds.

- **§5.2.8..§5.2.10 encoder short-term analysis filter (2026-06-04).**
  Lands the §5.2 short-term analysis filtering clause as the
  `analysis::Analyzer` struct + `analysis::short_term_analysis_filter`
  free function:
  - `short_term_analysis_filter(s, rp, u, k_start, k_end)` runs the
    §5.2.10 8-stage lattice over `s[k_start..=k_end]` with the
    block's reflection coefficients `rp[1..=8]`, updating the
    persistent filter memory `u[0..=7]` (§4.5 Table 4.2 / §5.2.10
    "Initial value: u[0..7] = 0") in place. Inner loop is the
    spec's verbatim `temp = add(u[i-1], mult_r(rp[i], di)); di =
    add(di, mult_r(rp[i], u[i-1])); u[i-1] = sav; sav = temp;`
    sequence.
  - `Analyzer::analyse_frame(s) -> (LARc[1..=8], d[0..159])` runs
    §5.2.7 → §5.2.8 → §5.2.9.1 → §5.2.9.2 → §5.2.10 end-to-end on a
    pre-processed frame. It quantises + codes the LARs, decodes
    them back into `LARpp(j)` via the §5.2.8 path (so encoder and
    decoder see bit-identical reflection coefficients), then for
    each of the four §5.2.9.1 blocks (k = 0..=12, 13..=26,
    27..=39, 40..=159) interpolates `LARpp(j-1)` with `LARpp(j)`,
    converts to `rp[1..=8]` via §5.2.9.2, and runs the §5.2.10
    filter to produce that block's short-term residual `d[..]`.
    After the four blocks complete, `LARpp(j-1)` is updated to
    `LARpp(j)` for the next frame.
  - `Analyzer` persists `LARpp(j-1)[1..=8]` (§4.5 / §5.2.9.1
    "Initial value: LARpp(j-1)[1..8] = 0") and `u[0..=7]` (§4.5 /
    §5.2.10) across calls. `Analyzer::new()` / `Analyzer::reset()`
    return the §4.5 home state.
  - The §5.2.8 LAR decode, §5.2.9.1 LAR interpolation, and §5.2.9.2
    LARp → rp helpers — already implemented in `src/decoder.rs` for
    the §5.3 pipeline — are now `pub(crate)` so the encoder reuses
    the same code path. No behaviour change to the decoder.
  Ten unit tests cover the §5.2.10 identity behaviour under zero
  reflection coefficients, single-sample blocks, the DC-step
  high-pass shape with `rp[1] = 0.5`, the `Analyzer` home state
  invariant, the `reset` round trip, the zero-input → zero-residual
  invariant, end-to-end determinism, cross-frame state evolution,
  the §5.2.4..§5.2.7 LARc determinism across frames, and a
  block-0 split-vs-canonical equivalence check.
  `make_encoder` still returns `Unsupported` — §5.2.11..§5.2.18
  LTP / RPE / APCM and §1.7 frame packing arrive in later rounds.

- **§5.2.7 encoder LAR quantisation + coding (2026-06-03).** Adds the
  `analysis::quantise_lar` free function to the existing
  `encoder::analysis` sub-module, plus the end-to-end
  `analysis::analyse_and_quantise_frame` convenience wrapper:
  - `quantise_lar(LAR[1..=8]) -> LARc[1..=8]` runs the four-step
    §5.2.7 pseudocode: `temp = mult(A[i], LAR[i]); temp = add(temp,
    B[i]); temp = add(temp, 256); LARc[i] = temp >> 9;` followed by
    the §5.2.7 `MAC[i]` / `MIC[i]` bounds check and the final
    `sub(LARc[i], MIC[i])` that lifts the signed codeword into the
    unsigned 0..(MAC-MIC) range the §1.7 bit packer emits.
  - Backed by §5.4 Table 5.1 columns A / B / MIC / MAC which were
    already staged in `tables.rs` for the §5.2.8 decoder partner.
  - `analyse_and_quantise_frame(s)` runs §5.2.4 → §5.2.5 → §5.2.6 →
    §5.2.7 end-to-end on a pre-processed frame, giving the §1.7
    frame packer the `LARc[1..=8]` codeword array.
  Ten unit tests cover the per-index "centre" code for LAR=0 (one
  arithmetic value pinned per i), upper / lower saturation (the
  encoder lands on `MAC[i]-MIC[i]` and 0 respectively), Table 1.1
  bit-width compliance (every codeword fits its 3/4/5/6-bit field),
  the §5.2.7 / §5.2.8 round-trip bound (decode of a quantised LAR
  recovers a value within one quantiser step), per-index monotonicity,
  the sentinel-zero invariant at index 0, and the end-to-end
  determinism + range invariants on `analyse_and_quantise_frame`.
  `make_encoder` still returns `Unsupported` — §5.2.10 short-term
  analysis filter + §5.2.11..§5.2.18 LTP / RPE / APCM + §1.7 frame
  packer arrive in later rounds.

- **§5.2.4..§5.2.6 encoder LPC-analysis front-end (2026-06-03).**
  Adds the autocorrelation → Schur → LAR transform stages as the
  public `encoder::analysis` sub-module (re-exported as
  `oxideav_gsm::analysis`):
  - §5.2.4 `autocorrelation` — Dynamic-scaled inner-product
    `L_ACF[0..=8] = Σ s[i] * s[i-k]`. Scaling factor
    `scalauto = sub(4, norm(smax << 16))` whenever `smax > 0`;
    when `scalauto > 0` the input is downscaled by
    `mult_r(s[k], 16384 >> (scalauto-1))` before accumulating.
  - §5.2.5 `reflection_coefficients` — Schur recursion driving
    `r[n] = div(|P[1]|, P[0])` (Q15) with sign restored from
    `P[1] > 0`, the `L_ACF[0] == 0` short-circuit, and the
    early-exit branch when `P[0] < |P[1]|`.
  - §5.2.6 `reflection_to_lar` — Three-segment piecewise map
    of `|r[i]|` into `LAR[i]` (breakpoints 22118 / 31130) with
    the sign of `r[i]` restored. Inverse of the decoder's
    §5.2.9.2 lookup.
  - `analyse_frame` — Convenience wrapper running §5.2.4 →
    §5.2.5 → §5.2.6 end-to-end on a pre-processed frame.
  Twelve unit tests cover the §5.2.4 dynamic scaling, the
  §5.2.5 zero-L_ACF and abort branches, segment 1/2/3 boundaries
  in §5.2.6, end-to-end determinism, and the approximate
  even-symmetry property under input negation. `make_encoder`
  still returns `Unsupported` — §5.2.7 quantisation + §5.2.10
  short-term analysis filter + §5.2.11..§5.2.18 LTP/RPE/APCM +
  §1.7 frame packer arrive in later rounds.

- **§5.2.0..§5.2.3 encoder pre-processing pipeline (2026-06-02).**
  Lands the encoder's input-shaping stage as a public `PreProcessor`
  struct in `encoder::PreProcessor` (re-exported as
  `oxideav_gsm::PreProcessor`):
  - §5.2.1 `downscale_frame` — `>>3` then `<<2` per the §5.2.1
    pseudocode, dropping the three "don't care" LSBs of the §5.2.0
    input format and re-emitting at the bit-2 alignment the §5.2.2
    IIR consumes.
  - §5.2.2 `offset_compensation` — the high-pass IIR with extended
    (32-bit) precision recursive arm. `z1` / `L_z2` state are
    persisted across frames per §5.2.2 + §4.5 Table 4.2 home values.
  - §5.2.3 `pre_emphasis` — first-order FIR with coefficient
    `-28180 * 2^-15`. `mp` state persisted per §5.2.3 + §4.5
    Table 4.2 home values. Pairs symmetrically with the decoder's
    §5.3.5 de-emphasis (`+28180`).
  - `process_frame` — single-call convenience that runs the three
    stages end-to-end on a 160-sample input frame.
  - `reset` returns the pre-processor to §4.5 home values.
  Twelve unit tests cover monotone decay of the §5.2.2 IIR step
  response, cross-frame state persistence, determinism from the
  home state, sign preservation, and the §5.2.3 first-sample
  identity. The §5.2.4..§5.2.18 stages (LPC analysis, LTP, RPE,
  APCM, frame packing) arrive in later rounds; `make_encoder` still
  returns `Unsupported`.

- **§4.4 decoder-homing protocol + §5.1 `norm` / `div` primitives
  (2026-06-01).** Wires the §4.4 in-band homing protocol into the
  decoder: a §4.4 Table 4.1a/b decoder-homing-frame at the input
  produces the §4.2 encoder-homing-frame (160 samples of `0x0008`)
  at the output and resets the decoder's §4.6 state. Exposed as
  `DecoderState::decode_frame_with_homing` (raw `decode_frame`
  remains available for callers that want pre-protocol §5.3
  output) and wired into the `make_decoder` `oxideav_core::Decoder`
  adapter so codec-registry callers also get conformance-correct
  behaviour. Helpers `encoder_homing_frame_pcm()` and
  `is_decoder_homing_frame()` are public.
  Also adds the two remaining §5.1 arithmetic primitives —
  `norm(L_var1) -> i16` (count of left shifts to normalise) and
  `div(var1, var2) -> i16` (Q15 fractional integer division with
  the §5.1 `var2 >= var1 >= 0` contract). Neither is used by the
  §5.3 decoder pipeline yet; they're staged for the §5.2 encoder
  that arrives in a later round.

- **First clean-room decoder slice (2026-05-29).** Implements the GSM
  06.10 RPE-LTP §5.3 fixed-point decoder pipeline against the staged
  ETSI EN 300 961 V8.1.1 spec under `docs/audio/gsm/`. Covers:
  - §5.1 saturating arithmetic primitives (`add`, `sub`, `mult`,
    `mult_r`, `L_add`, `L_mult`, `abs`, signed-`shl`/`shr`).
  - §5.4 quantisation tables (Table 5.1 A/B/MIC/MAC, Table 5.2 INVA,
    Table 5.3a/b DLB/QLB, Table 5.4 H, Table 5.5 NRFAC, Table 5.6 FAC).
  - §1.7 Table 1.1 frame unpack for the 76-parameter 260-bit speech
    frame.
  - §5.2.8 LAR decode, §5.2.9.1 LAR interpolation, §5.2.9.2 LAR →
    reflection coefficient conversion.
  - §5.2.15/§5.2.16 APCM inverse quantisation and §5.2.17 RPE grid
    positioning.
  - §5.3.2 long-term synthesis filter with 120-sample history.
  - §5.3.4 8-stage short-term synthesis lattice.
  - §5.3.5 de-emphasis IIR + §5.3.6/§5.3.7 upscale and output
    truncation to the 13-bit `S.v.v.v.v.v.v.v.v.v.v.v.v.0.0.0`
    format.
  - §4.6 Table 4.3 home-state machinery + `decoder_homing_frame()`
    helper for §4.4 conformance prep.
- `oxideav_core::Decoder` adapter (`make_decoder` factory + workspace
  registry registration under codec id `"gsm"`).

### Changed

- Public API surface lands real `Decoder` paths; `Error::NotImplemented`
  is no longer the universal return.

### Removed

- Scaffold-only `Error::NotImplemented` placeholder code path
  (replaced by a working decoder).

## [0.0.8] - 2026-05-25

### Changed

- **Reset to orphan-rebuild scaffold.** The prior implementation was
  retired under the workspace clean-room policy: its source and
  licensing declared the codec was modelled on an external reference
  implementation, whose provenance the clean-room policy does not
  permit. All public APIs returned `Error::NotImplemented` pending a
  clean-room rebuild against a staged ETSI GSM 06.10 specification.
