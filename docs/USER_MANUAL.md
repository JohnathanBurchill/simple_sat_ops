---
pagetitle: "The Sat Ops Guide"
---

# The CalgaryToSpace Guide to Cubesat Operations

*A field guide to pointing antennas, pulling frames out of the noise,
and talking to a satellite that only answers when you ask politely.*

Version: 3 (working draft)

Applies to `simple_sat_ops` and friends on the `planner` branch, commit
`f4286e7` (2026-12-30). This is a working draft.

Prepared by Johnathan K. Burchill and Claude Opus 4.8 at the University
of Calgary.

A tool-by-tool reference for the CalgaryToSpace FrontierSat ground
station software (`simple_sat_ops` and friends), written for the team
members who run passes and the developers who extend the code.

---

## Foreword

Operating a satellite pass combines three pleasures: aiming a few
kilograms of aluminum at a fast-moving point in the sky, coaxing a
coherent frame out of a hiss of thermal noise, and the small thrill of
sending a command that the spacecraft actually answers.

The most important thing to understand is that *running a pass* is not
hard. A pass lasts a few minutes. The hardware is forgiving. The
software refuses, by default, to do anything that could hurt the radio,
the rotator, or the link: the transmitter starts inhibited, the rotator
moves only when you tell it to, and only one operator can touch the
hardware at a time. A beginner sitting in viewer mode cannot break
anything, no matter which keys they lean on, and an operator flying a
*vetted* telecommand file - one a qualified person has already reviewed -
will have to try hard to do any harm. That is exactly the job
`simple_sat_ops` is built for, and the skill it asks for is almost all
understanding and only a little practice.

There is one real exception, and it belongs up front: the software
protects the *ground station*, not the *spacecraft*. It cannot tell a
sensible command sequence from a structurally valid but operationally
disastrous one. *Composing* a telecommand file - choosing which commands
go out, in what order, with which arguments - is an
intermediate-to-advanced activity, and a poorly chosen sequence can
brick the satellite for good. So the rule that keeps newcomers safe is a
simple one: fly files that other people wrote and vetted, and learn to
write your own only once you understand the whole chain. The manual is
honest about how a brick happens where it belongs (see [Populating a
`--tc-file`](#populating-a---tc-file-for-auto-commanding)).

Every part of the ground station lies to you in its own small,
well-understood way, and the job is mostly knowing how. The SPID rotator will
cheerfully report that it has reached a new position the instant you
ask it to move, long before the motor has turned. The B210 will leak
its local oscillator straight out the antenna if you let the transmit
chain idle hot. The satellite answers only the frames that carry the
right signature and drops the rest without a word, so a wrong key
looks exactly like a dead pass. None of these is a defect you fix;
each is a quirk you learn, plan around, and eventually stop thinking
about.

One more thing before the controls: this is a team activity, and the
software is built around that fact. One person runs the pass while
others watch the same screen in viewer mode, calling out a drifting
azimuth, a missed frame, a Doppler curve that looks wrong. Passes are
short and a lot happens at once; a second pair of eyes catches what
the operator, head down in the panels, will miss. If you ever find
yourself running a pass entirely alone, at night, talking to a
spacecraft that only answers when you ask it politely - pause and
reconsider some of your life choices. Then call a teammate.

And one standing request while you read. This manual was written
alongside the code, and the code keeps moving - a flag gets renamed, a
path moves, a default changes - so some of what follows is already
wrong by the time it reaches you. Treat that as part of the job: as you
read, your one task is to catch the errors and report the corrections
as you find them. When the manual and the code disagree, the code
wins (see [How to read this manual](#how-to-read-this-manual)); when
you win an argument with the manual, fix the manual. A guide is only as
honest as its last careful reader left it.

Read the theory before you touch the keys. Then run a pass as a
viewer, where nothing you do reaches the hardware. Then take the
controls. By the third pass the sequence will feel obvious, and this
manual can go back on the shelf where it belongs.

---

## Table of Contents

- [Foreword](#foreword)
- [How to read this manual](#how-to-read-this-manual)

1. [Overview](#overview)
2. [How the downlink works: from photon to plaintext](#how-the-downlink-works-from-photon-to-plaintext)
   - [From radio wave to numbers](#from-radio-wave-to-numbers)
   - [Chasing the Doppler](#chasing-the-doppler)
   - [What's on the wire: MSK](#whats-on-the-wire-msk)
   - [Turning frequency into bits](#turning-frequency-into-bits)
   - [Finding the frame: the sync marker](#finding-the-frame-the-sync-marker)
   - [The length, well protected: Golay(24,12)](#the-length-well-protected-golay2412)
   - [Undoing the scrambler: CCSDS](#undoing-the-scrambler-ccsds)
   - [Correcting the errors: Reed-Solomon(255,223)](#correcting-the-errors-reed-solomon255223)
   - [Reading the packet: CSP](#reading-the-packet-csp)
   - [Two beacons: the satellite's own, and the blob's](#two-beacons-the-satellites-own-and-the-blobs)
   - [Watching it happen](#watching-it-happen)
   - [The uplink, in reverse](#the-uplink-in-reverse)
   - [When the chain breaks](#when-the-chain-breaks)
3. [Hardware](#hardware)
4. [Build and install](#build-and-install)
5. [First-run setup](#first-run-setup)
6. [Before you operate: licensing and authorization](#before-you-operate-licensing-and-authorization)
7. [A map of the cat: the tools](#a-map-of-the-cat-the-tools)
8. [Operator UI: `simple_sat_ops`](#operator-ui-simple_sat_ops)
   - [Modes: operator vs. viewer](#modes-operator-vs-viewer)
   - [Command-line options](#command-line-options)
   - [SDR backends](#sdr-backends)
   - [Keyboard controls](#keyboard-controls)
   - [Status, RX, and TX panels](#status-rx-and-tx-panels)
   - [Colon-command prompt](#colon-command-prompt)
   - [TX compose modal (`t`)](#tx-compose-modal-t)
   - [Auto-telecommand modal (`A`)](#auto-telecommand-modal-a)
   - [simple_sat_ops-directed commands (`SSO+`)](#simple_sat_ops-directed-commands-sso)
   - [Finding telecommands and their arguments](#finding-telecommands-and-their-arguments)
   - [Rotator calibration (`--calibrate-rotator`)](#rotator-calibration---calibrate-rotator)
   - [Pursuit tracking](#pursuit-tracking)
9. [Pass scheduling: `next_in_queue`](#pass-scheduling-next_in_queue)
    - [Going to the pass folder: `pass_folder`](#going-to-the-pass-folder-pass_folder)
10. [Mission planning: `mission_planner`](#mission-planning-mission_planner)
    - [Tutorial: a pass with a 30 s MPI run](#tutorial-a-pass-with-a-30-s-mpi-run)
    - [The screen](#the-screen)
    - [Activities](#activities)
    - [Aiming an MPI run](#aiming-an-mpi-run)
    - [What the checks catch](#what-the-checks-catch)
    - [The files](#the-files)
    - [SatNOGS listings](#satnogs-listings)
    - [In a browser: the web planner](#in-a-browser-the-web-planner)
11. [Agenda review: `agenda_check`](#agenda-review-agenda_check)
    - [Telecommand linting](#telecommand-linting)
12. [Offline analysis tools](#offline-analysis-tools)
    - [`gen_waterfall`](#gen_waterfall)
    - [`rx_replay`](#rx_replay)
    - [`decode_inspector`](#decode_inspector)
    - [Replaying SatNOGS recordings](#replaying-satnogs-recordings)
    - [`beacon_detect`](#beacon_detect)
    - [`fm_preview`](#fm_preview)
    - [`packet_query` and `packet_browser`](#packet_query-and-packet_browser)
    - [`packet_refile`](#packet_refile)
    - [`telemetry_browser`](#telemetry_browser)
    - [`cam_reconstruct`](#cam_reconstruct)
    - [`frontiersat_camera_viewer`](#frontiersat_camera_viewer)
    - [`mpi_reconstruct`](#mpi_reconstruct)
    - [`mpi_viewer`](#mpi_viewer)
    - [`tcmd_import`](#tcmd_import)
    - [`tcmd_browser`](#tcmd_browser)
    - [`tle_keps`](#tle_keps)
    - [`tle_compare`](#tle_compare)
    - [`conjunction`](#conjunction)
    - [`region_crossings`](#region_crossings)
    - [`gnss_reports`](#gnss_reports)
    - [`gnss_ring`](#gnss_ring)
    - [`tle_from_state`](#tle_from_state)
13. [Uploading the orbit to the space safety database](#uploading-the-orbit-to-the-space-safety-database)
    - [The workflow](#the-workflow)
    - [When a fix is good enough to upload](#when-a-fix-is-good-enough-to-upload)
14. [Bring-up and test tools](#bring-up-and-test-tools)
    - [`tx_frame_sdr`](#tx_frame_sdr)
    - [`beacon_gen`](#beacon_gen)
    - [`b210_rx_capture` and `b210_gain_sweep`](#b210_rx_capture-and-b210_gain_sweep)
    - [`live_waterfall`](#live_waterfall)
    - [`uplink_test`](#uplink_test)
    - [`rx_decode`](#rx_decode)
    - [`lifetime`](#lifetime)
    - [Amateur-band voice: `ham_listen` and `ham_speak`](#amateur-band-voice-ham_listen-and-ham_speak)
15. [Operations scripts](#operations-scripts)
    - [Keeping the orbit and the recordings current](#keeping-the-orbit-and-the-recordings-current)
    - [Scheduling and capture helpers](#scheduling-and-capture-helpers)
    - [Audio and sky plots](#audio-and-sky-plots)
    - [Database and log touch-ups](#database-and-log-touch-ups)
    - [Development and firmware sync](#development-and-firmware-sync)
    - [Provisioning a ground machine](#provisioning-a-ground-machine)
16. [Testing and validation](#testing-and-validation)
    - [How the code is validated: four layers](#how-the-code-is-validated-four-layers)
    - [Running the unit tests](#running-the-unit-tests)
    - [Catching what the compiler hides](#catching-what-the-compiler-hides)
    - [Decode smoketest: known-good recordings](#decode-smoketest-known-good-recordings)
    - [Validation that runs on every pass](#validation-that-runs-on-every-pass)
    - [Every bug leaves a test behind](#every-bug-leaves-a-test-behind)
    - [What isn't covered](#what-isnt-covered)
17. [Architecture notes](#architecture-notes)
    - [IPC: one operator at a time](#ipc-one-operator-at-a-time)
    - [Worker threads](#worker-threads)
    - [TX safety gates](#tx-safety-gates)
    - [Pursuit planner internals](#pursuit-planner-internals)
18. [File layout](#file-layout)
19. [Troubleshooting](#troubleshooting)
20. [A note on feel](#a-note-on-feel)
21. [Glossary](#glossary)

*Appendices:*

- [Appendix A: What didn't stick - the FT-991A and IC-9700 radio path](#appendix-a-what-didnt-stick---the-ft-991a-and-ic-9700-radio-path)
- [Appendix B: Trial and error - the git repository](#appendix-b-trial-and-error---the-git-repository)
- [Appendix C: The test-suite audit and continuous integration](#appendix-c-the-test-suite-audit-and-continuous-integration)

---

## How to read this manual

The chapters run theory first, hardware in the middle, tools last, so
you can read straight through or jump to the tool you need. Each tool
section says what the thing is for before it lists the flags, on the
theory that one flag you understand is worth ten you have memorized.

There is a Feynman story behind that. As a student he was handed a
paper on nerve impulses in cats, thick with the names of muscles - the
extensors, the flexors, the gastrocnemius - and he had no idea where
any of them sat on the animal. So he asked the biology librarian for
"a map of the cat" and got laughed at: the term of art was "zoological
chart," and for a while he was the dumb student who wanted a map of a
cat. But when his turn came to give the talk he drew the outline and
named the muscles off it anyway, and when the other students cut in
with "we know all that," he realized they had spent four years
memorizing what he had just looked up in fifteen minutes.

That is how this manual is meant to be used. You do not need to carry
the flags, the menu numbers, or the frame format around in your head -
you need to know they exist and where to find them when the moment
comes. Read it once for the shape of the thing; after that it is a
reference you look things up in, not a text you memorize.

A few conventions:

| You see | It means |
|---------|----------|
| `monospace` | A literal command, file path, flag, or key to press. |
| `$x^\circ$` | Mathematics, set with LaTeX (degrees, deltas, and the like). This manual uses no special characters outside math, so it survives copy-paste into a wiki, a terminal, or a plain-text email intact. |
| **Drill** | A hands-on exercise. Do each one on real hardware at least once; they build the feel the prose cannot. |
| **Safety** | A point where the software is protecting you from yourself. Read these even if you skip everything else. |

When the manual and the code disagree, the code wins. `--help-full`
and the source files named in each section are authoritative; a manual
is only a snapshot of how things stood when it was written, and
hardware and firmware drift.

---

## Overview

The ground station drives a USRP B210 software-defined radio and a
SPID Rot2ProG antenna rotator to receive telemetry from and command
CalgaryToSpace's CTS-SAT-1 (FrontierSat). Uplink and downlink share
one carrier at **436.150 MHz** (simplex). Downlink is **FSK 9600
baud** with the AX100 frame format: 32-bit ASM, Golay-coded length,
CCSDS scrambling, Reed-Solomon FEC. Every uplink frame carries an
HMAC. The satellite drops unsigned frames silently, so a missing
key is fatal to the link.

A word on why a software-defined radio sits at the centre of this. When
the team came together, few of us held the advanced amateur
qualification needed to put hardware of our own design on the air, and
none of us wanted the project's schedule to depend on earning it. So
the guiding rule was to lean on commercial, off-the-shelf parts
wherever we could: a stock SDR, a stock rotator, stock transceivers
before them. The B210 is COTS in exactly that sense - a finished,
type-approved radio we drive with software rather than a circuit we
built. The advanced work lives in the code, where a mistake costs a
rebuild and not a violation.

There is one **operator UI** binary (`simple_sat_ops`) that owns the
hardware during a pass. Around it sits a set of CLI tools for pass
scheduling, calibration, command-list review, and offline analysis
of recorded captures. The operator UI runs a cooperative
single-threaded ncurses loop but pushes serial I/O, SDR I/O, and
audit-log writes onto background pthreads so device latency never
freezes the screen.

Only **one** operator process can hold the hardware at a time.
Other invocations are *viewers*: they connect to the operator's IPC
socket and render the same state read-only. A viewer can force-claim
the operator role; the running operator yields and the viewer
re-execs itself as the new operator. A third mode, `--viewer-stream`,
is a headless JSON feed for a remote viewer: it streams the same data
to stdout, works even with no operator running (propagating the TLE
itself), and never touches the hardware.

## How the downlink works: from photon to plaintext

This is the "how it works" chapter. You can run a pass without reading
it, the way you can drive a car without knowing what the engine does. But
knowing what each stage does is exactly what lets you tell a weak pass
from a broken one, and read the panels instead of just watching them.
Skip the equations on a first read if you like; the prose carries the
argument and the math is there for when you want it.

Decoding is the satellite's encoding run backwards. To get a few
fragile bytes of telemetry across a few thousand kilometres of noisy
vacuum with a Doppler-smeared carrier, the spacecraft wraps them in
layer after layer of protection. The receiver peels those layers off
in the reverse order. Every arrow below is one small algorithm, and
each was forced on us either by the channel (noise, Doppler, an
unknown symbol clock) or by an upstream encoder that traded raw data
rate for the ability to survive the trip:

```
RF wave at ~436 MHz
  |  antenna, analog frontend, ADC, I/Q mixer
  v
complex baseband samples (96 kHz)
  |  FM discriminator
  v
instantaneous-frequency stream
  |  matched filter
  v
soft symbol estimates
  |  timing recovery + slicer
  v
raw bits
  |  sync-word (ASM) search
  v
framed bits
  |  Golay(24,12) length decode
  v
known-length bytes
  |  CCSDS descrambler
  v
de-whitened bytes
  |  Reed-Solomon(255,223) decode
  v
error-corrected payload
  |  CSP packet parse
  v
header fields + application bytes ("Hello from CalgaryToSpace FrontierSat")
```

![The receive chain, end to end](figures/rx-signal-chain.png)

The rest of this chapter walks down that chain. Everything here runs
live inside `simple_sat_ops` and offline in `rx_replay`; you can watch
it happen stage by stage in `decode_inspector` (see
[Watching it happen](#watching-it-happen)).

### From radio wave to numbers

The satellite transmits a passband signal centred at
$f_c \approx 436.150$ MHz. The B210 tunes to $f_c$ and uses an analog
quadrature mixer to multiply the antenna voltage against both a cosine
and a sine at $f_c$, low-pass filtering each. Pack the two outputs into
one complex number $s(t) = I(t) + i\,Q(t)$, and a sinusoid at
$f_c + \Delta f$ becomes a complex exponential
$e^{\,i\,2\pi\,\Delta f\,t}$ at baseband: a positive $\Delta f$ sits
above the tuner, a negative one below. This is a lock-in amplifier with
two phases.

The B210 hands the host complex IQ at 480 kHz; a software FIR in
`src/dsp/fir_decim.c` decimates by 5 to 96 kHz. At 9600 baud that is
**10 samples per symbol**, comfortable headroom for everything below.

### Chasing the Doppler

The satellite closes on the line of sight at up to
$v_r \approx 7.6$ km/s, shifting the carrier by

$$
\Delta f_{\mathrm{dop}} \approx \pm \frac{v_r}{c}\, f_c
  \approx \pm 10\ \mathrm{kHz}\ \text{at 436 MHz}.
$$

Left alone that would walk the signal clean out of the matched
filter's band by mid-pass. Instead the SDR's hardware tuner is set
once, at session open, to the nominal carrier and never moves again
during the pass; the correction is done in software, on the complex
baseband stream itself. Every tick the receiver recomputes the
expected Doppler $f_d(t)$ from the SGP4 propagator and multiplies each
I/Q sample by a counter-rotating phasor,

$$
y[n] = x[n]\, e^{-\,i\,2\pi f_d\, n / f_s},
$$

which slides the carrier straight back to where the rest of the chain
expects it. It costs one complex multiply per sample
(`src/dsp/sw_nco.c`, driven from `apps/main.c` once per tick) and
resolves to a fraction of a hertz.

Because that runs every tick rather than only when an error threshold
trips, the correction is effectively continuous, and because the
phasor's phase accumulator carries across each frequency update -
`sw_nco_set_freq` deliberately does not reset it - the trajectory
stays phase-coherent even where the Doppler rate peaks, around
50 Hz/s near closest approach. There is no tuner step for the demod to
absorb and no loop to glitch: the carrier holds within a fraction of a
hertz of DC for the whole pass and the displayed RX frequency walks
the curve smoothly.

This replaced an earlier scheme that retuned the hardware LO whenever
the prediction drifted more than 200 Hz from the current tune. Those
retunes fired every few seconds near closest approach and each one
briefly reset the phase of the coherent demod chain; doing the work in
the I/Q data removes them. What is left is only the prediction error
itself - a stale or wrong TLE - and the rest of this chapter assumes
that stays within a couple of hundred hertz of the real carrier.

![A pass on the waterfall, Doppler curving the carrier](figures/pass-waterfall-doppler.png)

### What's on the wire: MSK

FrontierSat uses **binary frequency-shift keying**: a `1` is a tone at
$+2400$ Hz relative to the carrier for one symbol, a `0` is a tone at
$-2400$ Hz, at 9600 baud. The dimensionless modulation index is

$$
h = \frac{2 \cdot \mathrm{deviation}}{\mathrm{baud}}
  = \frac{2 \cdot 2400}{9600} = 0.5 .
$$

An index of $h = 0.5$ is **MSK**, minimum-shift keying: the narrowest
FSK that still keeps the two tones orthogonal over a symbol while
holding the phase continuous across symbol boundaries, so it does not
splatter energy into the neighbours. It is the standard setting for the
GomSpace AX100 modem the satellite carries.

Why frequency keying at all? Because the bit lives in the frequency,
not the amplitude, the link shrugs off fading and lets the spacecraft's
power amplifier run hard into saturation without corrupting data. The
price is bandwidth: MSK is wider than an equivalent phase scheme.

### Turning frequency into bits

Four small steps take the complex baseband stream to a clean run of
bits.

**The FM discriminator** turns frequency into a voltage. A clean sample
is $s[n] = A\,e^{\,i\,\phi[n]}$, and the instantaneous frequency is the
phase step, which we read off as

$$
\Delta\phi[n] = \arg\!\bigl(s[n]\,s^{*}[n-1]\bigr).
$$

The product $s[n]\,s^{*}[n-1]$ cancels the absolute phase, so we never
need to know the carrier phase and slow Doppler becomes a constant DC
offset rather than a moving sinusoid. For FrontierSat the output hops
between about $+0.157$ and $-0.157$ rad/sample. Two wrinkles: when
noise dominates, `atan2` wraps and throws a huge spurious spike (the
classic FM "click"), so we low-pass the IQ at 12 kHz first; and the
residual carrier offset puts a DC pedestal on the output that a
one-pole high-pass filter removes.

**The matched filter** averages out the noise. The transmitter holds
each frequency for a full symbol, so the pulse is a rectangle, and the
filter that maximises signal-to-noise at the decision instant is itself
a rectangle: a running mean over the $\mathrm{sps} = 10$ samples of a
symbol. That cuts the noise by $\sqrt{10} \approx 3.2$ while leaving the
signal intact.

**Timing recovery** finds where each symbol actually falls. We have
ten samples per symbol but do not know the phase offset, and the two
clocks drift, so the right sampling instant moves. A Gardner timing
detector, fed fractional-sample values from a Farrow interpolator,
forms an error term

$$
\operatorname{ted}[k] = y\!\left[k-\tfrac{1}{2}\right]\cdot\bigl(y[k]-y[k-1]\bigr),
$$

which is zero at correct timing and changes sign with the direction of
the error; a small loop gain nudges the sampling instant to drive it to
zero.

**The slicer** makes the call: the bit is $1$ when the matched-filter
output is positive, $0$ otherwise. That throws away the soft magnitude,
which a soft-decision decoder could spend to claw back roughly 2 dB,
but the Reed-Solomon layer downstream is strong enough that we do not
need to.

All four live in `src/dsp/modem_fsk.c`.

### Finding the frame: the sync marker

The bit stream is continuous; we have to find where each frame begins.
The transmitter prepends a fixed 32-bit **Attached Sync Marker** to
every frame:

```
ASM = 0x930B51DE
```

We slide a 32-bit window along the bits and count the Hamming distance
to the ASM, accepting any position within 4 bits as a match. The
marker is the CCSDS standard value, chosen for low autocorrelation so a
partial match never masquerades as a full one. With a 4-bit tolerance
the chance a random 32-bit run matches is

$$
P_{\mathrm{fa}} = \frac{1}{2^{32}} \sum_{k=0}^{4} \binom{32}{k}
  \approx 10^{-5},
$$

about one false alarm per pass, which the length, Golay, and RS layers
below reject cheaply.

### The length, well protected: Golay(24,12)

The 24 bits right after the ASM carry the **frame length** in a
Golay(24,12) block code: 12 data bits plus 12 parity, correcting up to
3 bit errors. The length gets the heaviest per-bit protection in the
whole frame for a simple reason: a wrong length offsets the byte
boundary for the entire rest of the frame, and possibly the next one
too. It is the single most expensive field to lose. Lives in
`src/proto/golay24.c`.

### Undoing the scrambler: CCSDS

The payload bytes were XOR'd at the transmitter against a
pseudo-random sequence from an 8-bit shift register seeded to all-ones,
with polynomial

$$
h(x) = x^{8} + x^{7} + x^{5} + x^{3} + 1 ,
$$

the additive scrambler from CCSDS 131.0-B. Descrambling is the same XOR
again. The point is not secrecy (anyone with the standard can undo it)
but engineering hygiene: it guarantees a healthy density of bit
transitions no matter how repetitive the payload, which keeps the
spectrum flat and the timing loop locked. A long run of identical bytes
would otherwise hold the discriminator flat and let the clock drift.

### Correcting the errors: Reed-Solomon(255,223)

The de-whitened payload is a Reed-Solomon codeword: 223 data bytes plus
32 parity bytes, 255 in all, over the finite field
$\mathrm{GF}(2^{8})$ where each byte is one field element. It corrects

$$
t = \left\lfloor \frac{255 - 223}{2} \right\rfloor = 16
$$

byte errors anywhere in the block, about 6% of the codeword. This is
the workhorse: at our usual link margin the slicer makes a handful of
bit errors per frame and RS quietly fixes them.

The interesting part is the failure: the threshold is a cliff, not a
slope. Assuming independent bit errors at rate $p_b$,

$$
P_{\mathrm{ok}}(p_b)
  = \sum_{k=0}^{16} \binom{255}{k}\, p_B^{\,k}\,(1 - p_B)^{\,255-k},
  \qquad p_B = 1 - (1 - p_b)^{8} .
$$

Below about $p_b = 4\times 10^{-3}$ the decoder is essentially
infallible; by $2\times 10^{-2}$ it is hopeless; the transition sits
where the expected byte-error count crosses 16. A frame that fails RS
is rescued only by the partial-decode path in
`src/pipeline/decode_loop.c`, which prints whatever ASCII survived
uncorrected. Lives in `src/proto/rs.c` and `src/proto/ax100.c`.

### Reading the packet: CSP

What survives RS is a **CSP** packet, the CubeSat Space Protocol, in
spirit a stripped-down IP for small satellites. A v1 header is 4 bytes:
priority, source and destination node addresses, source and
destination ports, and a few flags. After it come the application
bytes, an ASCII string for a beacon or a packed binary struct for
telemetry, in the format the flight software defines. The parse lives
in `src/proto/csp.c`; the result is written to the SQLite packet
database (`src/db/packet_db.c`) and broadcast over the IPC bus to any
attached viewers.

### The last check: CSP CRC-32C

RS corrects the bytes; the CRC tells you whether what came out is
exactly what the satellite sent. The FrontierSat downlink runs CSP in
**CRC mode**: after the CSP header and application bytes it appends a
four-byte **CRC-32C (Castagnoli)** computed over the whole packet
(header included) and written big-endian. This is *not* the zlib /
IEEE 802.3 CRC-32 that the name "CRC32" often implies - the satellite's
libcsp and the ground reference both use the Castagnoli polynomial
(`0x1EDC6F41`), and computing the wrong one makes every clean frame
look corrupt. The check lives next to the parse in `src/proto/csp.c`
(`csp_crc32c`).

The receiver validates the trailer by default (`--no-csp-crc32` on
`rx_replay` / `rx_decode` turns it off). The outcome lands in the
database's `crc_status` column and drives how a packet is shown:

| `crc_status` | Meaning | What happens to the frame |
|----|----|----|
| `1` | CRC matched | the four trailer bytes are stripped; the packet is stored clean |
| `0` | CRC mismatched | the trailer is **kept** in the payload and the frame is still stored, so weak or partly corrupted telemetry stays visible rather than vanishing - but `packet_browser` flags it as an error |
| `-1` | not checked | validation was disabled, or the frame was too short to carry a trailer |

The deliberate choice is never to drop a frame on a bad CRC: a marginal
pass where RS only just held is exactly when you most want to see what
got through, errors and all. The CRC is advisory metadata, not a gate.

### Two beacons: the satellite's own, and the blob's

FrontierSat sends two different beacons, and it is worth knowing which
one you are reading.

The **basic beacon** is built into the flight firmware: 130 bytes, packet
type `0x01`, one every half minute or so, starting `"CTS1"` and ending
`"END"`. It carries the state of the computer and the power system - bus
voltage and charge, the battery and computer temperatures, solar power in
and out, uptime, the telecommand queue, and a configurable friendly
message.

The **extended beacon** is 198 bytes, packet type `0x20` (`0x21` from
version 5 of the blob), and does not
come from the flight firmware at all. It is sent by a small program - a
*blob* - uplinked into the satellite's filesystem and started with
`exec_blob_from_fs`, which reschedules itself and so keeps beaconing at
whatever interval it was given until a reboot or an
`agenda_delete_by_name(exec_blob_from_fs)`. Its first 130 bytes are the
basic beacon field for field, with `"END"` replaced by `" X2"` to `" X7"`
to say which version of the blob sent it; after that come the
fields the built-in beacon leaves out:

* the computer's own reading of the battery voltage, which is the one to
  trust - the EPS fails to answer its housekeeping query on **two beacons
  in three**, and leaves the voltage and charge at zero when it does;
* the **solar array channel by channel** - input voltage and current for
  each of the four conditioning channels - where the basic beacon has
  only the total;
* the battery pack's status bits, including whether the **heater** is on;
* the last MPI temperature, and which oscillator the computer is running
  on (25 MHz external, or 16 MHz internal and imprecise);
* the **ADCS state**: run, control and estimation mode, which units are
  powered, some forty fault flags, and whether the Sun was above the
  local horizon;
* the eight working **coarse sun sensors**, the calibrated **magnetic
  field vector** in the body frame, the body **rotation rate**, and -
  when the ADCS is in an estimation mode that computes one - the
  satellite's **attitude**, as roll, pitch and yaw of the body frame with
  respect to the orbit frame.

**Version 5** (from 2026-11-03), **version 6** (from 2026-11-30) and
**version 7** (from 2026-12-18) send packet type `0x21`. Every field stays
where it was except the friendly message, whose 42 bytes now hold the
reaction wheel speeds, the pointing error, the Kalman filter's innovation
and gyro bias, the ADCS's and the GNSS receiver's power, the fifth
solar-panel channel, the time since the clock was last set, the number of
distinct telecommands pending, and the first three bytes of the SHA-256 of
the path of any file being bulk-downlinked.
The MPI temperature's `-97` now means the last MPI data is over half an hour
old. These versions also keep every beacon in a ring of files on board
(about nine hours of them at a 9 s interval) and, after each live beacon,
send back a few stored ones as **history**, marked `" S5"` to `" S7"`
instead of `" X5"` to `" X7"`. A history beacon is one the satellite made
hours earlier, so its uptime, counts and clock are from then. Version 6
also stores a beacon every 1.5 s while the MPI is sensing and sends those
back first, which gives the attitude through MPI runs that no ground
station hears. Version 7 changes nothing in the packet but the version
digit, and sends back the beacons version 6 stored still marked `" S6"`.
The `get_stored_beacons` blob sends stored beacons back the same way, on
demand.

The three angles are turns taken one after another, and the order
matters once yaw is combined with either of the others. The ADCS uses
**pitch first** (about the orbit frame's Y, the negative orbit normal),
**then roll** (about the X axis that leaves), **then yaw** (about the
body's own Z). Yaw last means it spins the satellite about wherever the
nadir face is looking without moving that look: at pitch -60 a yaw of
30 keeps the camera on the same ground and turns the MPI face 30 degrees
across track. CubeSpace's manuals do not say which order they use. The
satellite's own SD-card logs settle it (GitHub issue #78). The order
above rebuilds the ADCS's estimated quaternion to a tenth of a degree,
and turns its IGRF field onto the magnetometer's to 1-3 degrees, where
yawing first misses by tens of degrees or more. Roll, the middle turn,
stays within ±90 degrees; pitch and yaw go all the way round.

The ground station reads both. An extended beacon is stored as type
`beacon_ext`, shows in `packet_browser` as its own kind with every field
named, feeds `telemetry_browser`'s plots (live and history beacons alike),
and is where the two raylib
viewers get the pointing direction they draw on the globe. Live during a
pass, the receiver's `BEACON` panel fills from whichever beacon arrived
last - its heading reads `BEACON (blob v6)` for an extended one, with two
extra lines for the ADCS modes, the field strength, the body rate and the
attitude - and the footer counts them separately (`beacons=41 (17 ext)`).
History beacons are counted on their own (`history=12`) and never fill the
panel, which shows the satellite as it is now.
The rest of an extended beacon is for looking over afterwards rather than
during a pass, which is what `packet_browser` and `telemetry_browser` are
for.

Two things to keep in mind when reading extended-beacon telemetry. The
ADCS is queried over I2C while the beacon is being filled, and when it
does not answer the blob leaves its whole block zeroed - so all-zero ADCS
bytes mean *no answer*, not a satellite sitting perfectly still in no
magnetic field, and every tool here reports it as unknown rather than as
zero. And the attitude angles are only filled in **estimation modes 3
through 6**; in the other four the ADCS reports zeros, which would
otherwise read as a satellite pointing exactly at nadir. Across the
record so far, about a third of extended beacons carry a real attitude.

Source of truth for the layout is the blob itself, in the flight-firmware
repository at
`misc_tools/exec_blob/extended_beacon_blob/extended_beacon_blob_main.c`;
the ground copy is in `src/beacon/beacon_cts1.h` with a `_Static_assert`
on its size.

### Watching it happen

`decode_inspector` renders this exact chain, stage by stage, on a live
or replayed capture: the ASM correlation dropping to zero at the frame
start, the Golay length decode, the descrambler, the Reed-Solomon
block, and the final CSP parse. It is the best way to build intuition
for the theory above, because you watch a real frame walk through every
step and see which stage a marginal pass dies at.

![decode_inspector walking a frame through the chain](figures/decode-inspector-stages.png)

Where each stage runs in the live receiver:

| Stage | File(s) |
|-------|---------|
| RF capture, downconversion, decimation | `src/hw/b210_rx_tx_core.c`, `src/dsp/fir_decim.c` |
| LPF, FM discriminator, matched filter, timing recovery, slicer, ASM | `src/dsp/modem_fsk.c` |
| MSK Viterbi fallback slicer | `src/dsp/modem_viterbi.c` |
| Length decode, descramble, Reed-Solomon | `src/pipeline/decode_loop.c`, `src/proto/golay24.c`, `src/proto/ax100.c`, `src/proto/rs.c` |
| CSP parse | `src/proto/csp.c` |
| Session glue, WAV capture, dedup, database | `src/pipeline/rx_session.c`, `src/db/packet_db.c` |
| Operator UI and IPC | `apps/main.c` |

For offline work `rx_replay` runs the same chain in two stages: a fast
sync search sweeps the whole capture and collects ASM candidate
timestamps, then the heavier decoder runs on tight windows anchored at
each candidate, which is far quicker than slicing the whole file at
full cost.

Here is that running on a real FrontierSat pass: the waterfall (top
left) with the beacon boxed, the ASM-correlation panel (bottom left)
dropping to a Hamming distance of zero at the frame start, and the
`rx_replay` log (right) recording all twelve detected packets to the
database.

![A real FrontierSat pass through rx_replay: waterfall, ASM correlation, and decode log](figures/fig_12_packets_ASM_FrontierSat.png)

### The uplink, in reverse

Transmitting is the same film run backwards. The operator's payload
goes into a CSP header, gets signed with the HMAC the satellite
demands, then runs through Reed-Solomon, the CCSDS scrambler, the Golay
length header, and the ASM, and is MSK-modulated onto the carrier. The
one asymmetry is Doppler: where the receiver chases the incoming shift,
the transmitter must *pre-compensate* the outgoing one, keying at
$f_{\mathrm{carrier}} / (1 - v_r/c)$ so the signal lands on the
satellite's receiver at the right frequency. The mechanics of composing
and sending a burst are in the
[TX compose modal](#tx-compose-modal-t).

### When the chain breaks

The failure modes map onto the stages above, and the operational
symptoms and fixes are collected in [Troubleshooting](#troubleshooting):

* **Doppler tracking lost** - the SGP4 prediction is more than about
  10 kHz off the real carrier, almost always a stale or wrong TLE. The
  signal slides out of the band and the chain never locks. Refresh the
  TLE.
* **Symbol-clock drift beyond about 100 ppm** - the timing loop cannot
  hold; rare with healthy hardware.
* **Modulation-index mismatch** - if the signal is not quite $h = 0.5$,
  the boxcar matched filter is suboptimal and costs around 1 dB. The
  `src/dsp/modem_viterbi.c` slicer recovers most of it on a true MSK
  signal and is the fallback when the discriminator path cannot close.
* **Passes sync and descramble but fail RS** - the link is a few dB
  below the cliff. Nothing to do in software short of soft-decision
  decoding; this is a signal-margin problem, not a decode bug.

## Hardware

| Component | Notes |
|-----------|-------|
| **USRP B210** | Two-channel SDR; channel 0 receives on `RX2` and transmits on `TX/RX`. UHD must be installed. Receive runs continuously, including during a transmit burst. |
| **SPID Rot2ProG** | Az/El antenna rotator with a built-in controller. USB-serial CAT at any baud (it autodetects). Constant slew rates configured on the controller's front panel. |
| **UHF T/R switch** | Optional CalgaryToSpace RP2040-Zero board on USB-CDC. Which port it is on is worked out at startup, so it needs no flag. Senses RF on the TX line and flips two relays (K1 = antenna path, K2 = dummy). Auto-mode by default; the firmware emits a heartbeat the operator UI parses for a status panel. |

The live RF path is the B210. A conventional transceiver (Yaesu
FT-991A, Icom IC-9700) drove that path in an earlier design and the
code to run one is still in the tree, but it is no longer the way we
operate. That history, and the tools that go with it, lives in
[Appendix A](#appendix-a-what-didnt-stick---the-ft-991a-and-ic-9700-radio-path).

## Build and install

CMake, out-of-tree, installs to `$HOME/bin`:

```sh
mkdir -p build && cd build && cmake .. && make install
```

Which targets actually build depends on what the host has:

| Dependency | Targets it unlocks |
|------------|---------------------|
| always | `radio_ctl`, `rs_selftest`, `fm_preview`, `agenda_check` |
| OpenSSL / libcrypto | `uplink_test`, `rx_decode`, `packet_query`, `packet_browser`, `tcmd_browser`, `satnogs_browser`, `tcmd_import` |
| SGP4SDP4 | `next_in_queue`, `lifetime`, `tle_keps`, `conjunction`, `region_crossings`, `magcoords_selftest`, `prediction_selftest`, `pursuit_selftest` |
| UHD (B210) | `b210_rx_capture`, `b210_gain_sweep`, `tx_frame_sdr`, `sdr_probe` |
| librtlsdr | RTL-SDR RX-only backend in `simple_sat_ops` (on by default; auto-disables if absent) |
| libusb | USB-serial clone detection in the UHD backend (a UHD dependency, so normally already present) |
| libsndfile | `rx_replay` reading SatNOGS `.ogg` audio recordings |
| raylib | `live_waterfall`, `decode_inspector` |
| ncurses + SGP4SDP4 + libcrypto | `simple_sat_ops` (pulls UHD too when present) |

### Dependencies

The build auto-detects each library via pkg-config; install the **`-dev`**
packages so the headers and `.pc` files are found.

Ubuntu/Debian (the ground machine):

```sh
sudo apt install build-essential cmake pkg-config \
    libncurses-dev libssl-dev libsqlite3-dev libasound2-dev \
    libuhd-dev librtlsdr-dev libusb-1.0-0-dev libsndfile1-dev
```

macOS (Homebrew, dev host):

```sh
brew install cmake pkg-config ncurses openssl sqlite uhd librtlsdr libusb libsndfile
```

Mind the Debian names: it is **`librtlsdr-dev`** and **`libusb-1.0-0-dev`**
- the bare `librtlsdr` / `libusb` / `libusb-1.0` packages do not exist
(`apt` says "Unable to locate package"). UHD is `libuhd-dev`; libsndfile
(lets `rx_replay` read SatNOGS `.ogg`) is `libsndfile1-dev`; `raylib`
(optional `live_waterfall`) is `libraylib-dev`.

The bundled `sgp4sdp4/` directory is a separate CMake project; build
and install it first (see `sgp4sdp4/README.md`). `CMakeLists.txt`
hard-codes the install location, so a non-default prefix needs a
small edit.

There is no project-wide test suite, linter, or formatter.
`scripts/lint_warnings.sh` runs a parallel gcc-15 build of the whole
tree under `-Wformat-truncation=2 -Werror=format-truncation` to catch
warnings Apple clang misses. Output lives in `build-lint/`.

## First-run setup

1. **Confirm hardware.** Run `sdr_probe` (see
   [SDR backends](#sdr-backends)): it shows the SDR, the FPGA image it
   will load, and the RX/TX antenna ports - and, for a clone, surfaces
   the USB serial even when a wrong-FPGA open would fail. SPID powered
   and in `A` mode on the front panel (the firmware path that responds
   to the W-frame STATUS query). T/R switch USB-CDC visible if
   installed. Antenna connected to the right port.

2. **TLE file.** By convention the team keeps dated TLEs under the
   FrontierSat TLE directory (referred to below as `$TLES`, i.e.
   `$FRONTIERSAT_ROOT/TLEs`), one per day in a date-stamped subfolder:
   `$TLES/20260529/tle-20260529.tle`. `simple_sat_ops --control` with
   no `<satellite_id>` loads the newest `*.tle` it finds there
   (searched recursively) and pins it into the pass folder. Otherwise
   pass `--tle <path>` explicitly, or stage one at the default
   `$HOME/.local/state/simple_sat_ops/active.tle`, which `next_in_queue`
   shares.

   On the ground machine these dated files are produced automatically.
   `scripts/fetch_tle.sh` runs once a day from cron (`/etc/cron.d/sso-tle`,
   09:00), pulls the latest TLE for FrontierSat (NORAD **69015**) from
   CelesTrak, and writes `$TLES/<date>/tle-<date>.tle` - exactly the layout
   the newest-dated auto-load expects, so each morning's fresh elements are
   picked up with no manual step. It rewrites the name line to
   `FrontierSat` (CelesTrak returns upper-case `FRONTIERSAT`, which the
   case-sensitive name match would miss) and, via the setgid
   `root:sso-ops` TLE directory plus `umask 0002`, leaves the file group
   `sso-ops` and readable by every controller account. A failed or
   malformed download never overwrites a good file. Run it by hand any
   time to refresh the current day (`fetch_tle.sh`), and see the script
   header for the cron line and the `CATNR` / `SAT_NAME` / `USE_UTC`
   knobs. It installs to `/usr/local/bin` with the other tools via
   `sudo make install`.

3. **HMAC key.** Required for any on-air uplink (it signs every
   transmitted frame; the downlink is checked separately by its CSP
   CRC32, so a key problem never affects receiving). The operator UI
   loads the shared keyfile (`/FrontierSat/HMAC/frontiersat_hmac`),
   failing that `$HOME/.local/state/simple_sat_ops/frontiersat_hmac`,
   failing that `--hmac-keyfile <path>` on the command line. The file
   must be plain **uppercase** hex, no spaces or separators, one
   optional trailing newline, and `chmod 0600` (personal) or `0640`
   (the shared, group-`sso-ops`-readable copy) - any world bit or a
   stray ACL is rejected. The operator banner shows `(N bytes ok)`,
   `(MISSING)`, or `(BAD - see --self-test)` so you can confirm it loaded; the
   bytes never reach the UI. If it shows `(BAD)` or `(MISSING)`, see
   [the HMAC banner entry under Troubleshooting](#troubleshooting) -
   `uplink_test --fix-permissions` repairs a permissions/ACL problem in
   place.

4. **Rotator calibration.** One-time per controller:

   ```sh
   simple_sat_ops --control --calibrate-rotator --confirm-rotator-calibrate
   ```

   The antenna moves through three legs (park, az $90^\circ$, el
   $45^\circ$, park).
   Results write to
   `~/.local/share/simple_sat_ops/rotator_{az,el}_rate_dps`. The
   pursuit planner reads them at the next normal startup. See
   [Rotator calibration](#rotator-calibration---calibrate-rotator).

5. **T/R switch (optional).** Plug it in and start the operator UI:
   which serial port it landed on is worked out at startup, so no flags
   are needed.

   The first run has to find it the hard way. It lists the machine's USB
   serial ports - `ttyACM*` on Linux, `cu.usbmodem*` on macOS, and
   nothing else, so the rotator's `ttyUSB0` is out of reach - opens each
   in turn, and keeps whichever one produces a heartbeat within four
   seconds. A heartbeat is the switch's own signature; a port that stays
   quiet is handed back untouched.

   What answered is then written to
   `~/.local/state/simple_sat_ops/tr_switch.state`, and later runs look
   for that board first. Nothing about the board is baked into the
   program: the firmware leaves the Pico's stock USB descriptors in
   place, so its vendor and product would fit any RP2040 on the machine
   and only the **serial number** identifies it - which is why the answer
   is learned and stored rather than hardcoded. A remembered serial that
   turns up in the scan is opened straight away, so a normal startup
   costs nothing. macOS publishes no serial beside the device node, so
   there the remembered port is only tried first and still has to produce
   a heartbeat.

   Swap the board, move it to another port, or delete the state file and
   the next run simply searches again and remembers the new answer. The
   line it prints on startup names the port, the board, and whether that
   was where the last run left it. `--tr-switch-device=<path>` skips the
   search when you would rather say, and `--without-tr-switch` skips the
   switch entirely.

## Before you operate: licensing and authorization

Setting up the station is the easy part. Operating it carries legal
and institutional obligations, and they are not optional. Before you
run a pass - even as the person at the keyboard of a *remote* session -
every item below must apply to you. If any is missing, you are a
viewer, not an operator.

> **Safety.** This is the one chapter where "the software won't let me"
> is not the safeguard. The transmitter inhibit protects the hardware;
> nothing in the code checks your licence. That check is on you.

**Amateur-radio qualification (ISED Canada).** Under the University of
Calgary's rules - which follow from the authorization Global Affairs
Canada has granted - you personally need:

- a **Basic** ISED amateur-radio qualification to operate the antenna
  in *receive* mode, and
- an **Advanced** qualification to *transmit*, whether you are sitting
  at the RAO station or driving it remotely.

These qualifications are yours, not the station's. Hold the right one
before you take the corresponding role.

**Approval to operate the satellite.** Hearing the spacecraft is one
thing; commanding it is another. You must be approved by Dr. Burchill
before you operate FrontierSat itself.

**The rules of the road.** Be fluent in amateur-radio operating
practice and etiquette: band plans, station identification, listening
before you transmit, yielding to other users. The bands are shared and
the hobby runs on courtesy; operate accordingly.

**The RSSSA constraints.** FrontierSat is a remote-sensing space
system, so its operation is governed by Canada's **Remote Sensing
Space Systems Act (RSSSA)**, administered by Global Affairs Canada. The
Act, and the licence issued under it, constrain what the system may do
and how we may operate it. You are expected to know what the RSSSA is
and how it limits us, and to have read both our RSSSA application and
the GAC-issued licence before you operate.

**Your own account.** Operate from a *personal* account on the RAO
ground-station computer - never a shared or generic login. The
same-operator enforcement and the audit log both assume one human per
account, and the licensing obligations above are individual, so the
record has to be too.

Until the whole list is true for you, sit in viewer mode (no
`--control`), watch, and learn. That is exactly what it is for.

## A map of the cat: the tools

Everything from here to the appendices is the tool reference. It is
meant to be consulted, not held in your head: learn that these tools
exist and roughly what each is for, then look up the details when you
need them. This table is the outline you name the parts off.

One binary touches the hardware during a pass; the rest plan it,
review it, or take apart what it recorded.

| When you want to | Reach for |
|------------------|-----------|
| Run a live pass (the only tool that drives the radio and rotator) | [`simple_sat_ops`](#operator-ui-simple_sat_ops) |
| Find the next pass and plan a schedule | [`next_in_queue`](#pass-scheduling-next_in_queue) |
| Go to the next pass's folder, making it if needed | [`pass_folder`](#going-to-the-pass-folder-pass_folder) |
| Summarize a TLE's orbital elements (keps) | [`tle_keps`](#tle_keps) |
| Tell apart two close catalog objects, or build a TLE from a downlinked fix | [`tle_compare`](#tle_compare) / [`tle_from_state`](#tle_from_state) |
| Screen two satellites for a close approach (conjunction) | [`conjunction`](#conjunction) |
| See when FrontierSat crosses the cusp, the nightside aurora or the STEVE zone | [`region_crossings`](#region_crossings) |
| Plan a pass's agenda -- preamble, MPI over the aurora, GNSS, pictures, downlinks -- check it and save it, with the spacecraft's last 24 hours beside it | [`mission_planner`](#mission-planning-mission_planner) |
| Plan a pass in a web browser, on any computer, with the same checks and the same agenda | [The web planner](#in-a-browser-the-web-planner) |
| Sanity-check a command list before you send it | [`agenda_check`](#agenda-review-agenda_check) |
| Plot a telemetry field over days or months | [`telemetry_browser`](#telemetry_browser) |
| Pull frames out of a recorded capture offline | [Offline analysis tools](#offline-analysis-tools) |
| Bench bring-up, one-shot test transmits, IQ recording | [Bring-up and test tools](#bring-up-and-test-tools) |
| Confirm the math still holds after a change | [Testing and validation](#testing-and-validation) |

Every tool accepts **`-V` / `--version`**, which prints its name and the
git commit the build was made from (with a `-dirty` suffix if the working
tree had uncommitted changes), e.g. `packet_query a1b2c3d4e5f6
(2026-06-01)`. The commit is baked in at build time, so it reflects the
exact build, not a runtime `git` call. This is the value to record on a
pass sheet when you note which build flew the pass; `simple_sat_ops
--self-test` also prints it on a `version:` line alongside the rest of the
configuration snapshot.

## Operator UI: `simple_sat_ops`

The operator UI is an ncurses program that:

* propagates the satellite from a TLE (SGP4/SDP4) and shows live
  Doppler-corrected uplink and downlink frequencies,
* drives the SPID rotator on a worker thread,
* owns the B210 in RX continuously and switches to TX briefly during
  each uplink burst,
* broadcasts state to read-only viewers over a Unix-domain IPC
  socket,
* writes a continuous IQ and WAV capture into a per-pass folder
  under `/FrontierSat/Operations/<yyyymmdd>/<HHMMLT>/`,
* decodes AX100 frames on the fly and inserts each one into a shared
  SQLite packet database.

It also lets the operator compose and send individual uplink
telecommands interactively, or pull a list of timed telecommands
from disk and stream them across the pass at their scheduled
execution times.

### Modes: operator vs. viewer

```text
simple_sat_ops --control [<satellite>] [options]        # operator mode
simple_sat_ops [options]                                 # viewer mode (an operator must be running)
simple_sat_ops --viewer-stream [<satellite>] [options]   # headless JSON stream (no operator required)
```

**Operator (`--control`).** Opens the IPC socket
(`/run/sso/simple_sat_ops.sock`), takes ownership of the B210,
rotator, and pass folder. Refuses to start if another operator is
already running. The refusal message names the running operator and
points at the force-claim path (see
[Troubleshooting](#troubleshooting)).

**Viewer (no flag).** Connects to the running operator's socket and
renders the same state read-only. There is no longer a "track on my
own" standalone mode: without `--control`, if no operator is running,
the program exits with `operator not found: try simple_sat_ops
--control ...` rather than starting. A satellite name given without
`--control` is ignored - a viewer mirrors whatever the operator is
tracking. Press `c` then `y` inside the confirmation window to
force-claim. The running operator yields, the socket disappears, and
the viewer re-execs into `--control` with the same TLE and pass folder.

**Stream (`--viewer-stream`).** A headless feed for a remote,
machine-readable viewer (the iOS/iPadOS app over SSH). It writes
newline-JSON to stdout, draws no terminal UI, opens no hardware, loads
no signing key, and can neither transmit nor take control. With no
operator running it grabs the latest TLE the same way `--control` does,
propagates the satellite itself, and streams the prediction tagged
`source:"tle-only"`. It watches the runtime directory for an operator's
socket, so the moment a `--control` operator starts it relays that
broadcast tagged `source:"operator"`, falling back to TLE-only when the
operator drops.
It runs whether or not an operator is up, and any number of streams can
attach to one operator (each is just another read-only client).
`--control` and `--viewer-stream` together are refused. The wire format
is specified in [the viewer-stream JSON contract](VIEWER_STREAM_JSON.md).

> **Drill (your first pass).** Find an operator already running, or
> start one yourself, then open a second `simple_sat_ops` with no
> flags. You are now a viewer: every panel updates and nothing you
> type reaches the hardware. Watch a full pass go by. Notice how the
> Doppler figures walk through the carrier as the satellite rises and
> sets, how the rotator panel trails the satellite az/el by a degree
> or two, and how the frame counter ticks when the link is good. When
> the pass ends you will have seen everything an operator does, at zero
> risk to anything.

### Command-line options

`--help` and `--help-full` are authoritative. Most-used flags:

| Flag | Purpose |
|------|---------|
| `--control` | Operator mode (one allowed at a time). |
| `--viewer-stream` | Headless newline-JSON stream to stdout for a remote viewer; no terminal UI, no hardware, no TX. TLE-only until an operator appears, then relays it. Refused together with `--control`. See [the JSON contract](VIEWER_STREAM_JSON.md). |
| `--tle <path>` | Path to a 3-line TLE file. Default: `$HOME/.local/state/simple_sat_ops/active.tle`. Space form is tab-completable; `--tle=<path>` also works. |
| `<satellite_id>` | Name prefix to match in the TLE. Optional with `--control` or `--viewer-stream` (auto-discovered from the TLE name). Ignored by a plain viewer - it mirrors the operator's target. |
| `--lat=<deg>` `--lon=<deg>` `--alt=<m>` | Observer override. Defaults to the Rothney Astrophysical Observatory (Priddis, SW of Calgary). |
| `--rotator-device <path>` | Override the SPID tty. |
| `--without-rotator` (alias `--without-hardware`) | Skip the SPID entirely. |
| `--without-tr-switch` | Skip the T/R switch probe. |
| `--tr-switch-device=<path>` | Name the T/R switch tty yourself instead of letting startup find it. |
| `--without-b210` | Run UI plus rotator only (skip the SDR). |
| `--sdr-type=uhd\|rtlsdr\|auto` | SDR backend (default `auto`: probe UHD, then RTL-SDR). See [SDR backends](#sdr-backends). |
| `--uhd-args=<args>` | UHD device args verbatim (e.g. `type=b200,serial=...`); overrides detection. |
| `--sdr-fpga=<path>` | Force a UHD FPGA image (a B2xx clone whose bitstream differs from stock). |
| `--sdr-device=<sel>` | RTL-SDR dongle index (for UHD prefer `--uhd-args`). |
| `--no-tx` | Open the SDR but block PA keying. The TX compose modal still shows preview and dry-run. |
| `--hmac-keyfile <path>` | Override the HMAC keyfile. |
| `--tc-file <path>` | Telecommand list for the `A` auto-tcmd modal. Linted against the firmware at startup; lint errors refuse startup (see [Telecommand linting](#telecommand-linting)). |
| `--ignore-at-your-peril-all-tc-errors` | Start even when the `--tc-file` agenda has telecommand lint errors. Warnings never block. |
| `--ignore-at-your-peril-dangerous-tcmds` | Start even when the `--tc-file` has a brick-risk command (a `danger:` finding, e.g. one that arms the boot-time agenda). A separate gate from the errors one, so accepting parse errors never also waves a brick command through (see [Telecommand linting](#telecommand-linting)). |
| `--calibrate-rotator` `--confirm-rotator-calibrate` | One-shot calibration mode (see below). |
| `--without-rotator-pursuit` | Disable the pursuit / lead-aim planner; the track loop falls back to today's aim-where-sat-is-now logic. Useful for A/B on the bench. |
| `--scan-sky` `--scan-step=<deg>` | Drive the rotator through a sky grid, dwelling at each target. Bypasses the satellite-tracking gate. |
| `--always-record` | Start WAV and IQ capture immediately at open; don't gate on elevation. |
| `--live-waterfall` | Auto-launch the raylib `live_waterfall` viewer alongside the terminal UI. |
| `--self-test` | Print the resolved configuration and exit (includes a `version:` line with the build commit). Useful in scripts. |
| `-V` / `--version` | Print the build commit and exit (see [the tool map](#a-map-of-the-cat-the-tools)). |

`--help-full` also lists the TX safety gates and viewer options.

### SDR backends

`simple_sat_ops` talks to the radio hardware through a pluggable SDR
backend. By default (`--sdr-type=auto`) it probes the compiled-in
backends in order - UHD first, then RTL-SDR - and uses the first that
opens. Pick one explicitly with `--sdr-type=uhd` or `--sdr-type=rtlsdr`.
The active SDR and its transmit capability are shown on the RX panel
(`SDR <name>` or `SDR <name> (RX-only)`) and on the startup line.

**Confirm the hardware first with `sdr_probe`.** Before a pass, run
`sdr_probe` to see what's attached without starting `simple_sat_ops`. It
opens the UHD device the same way the operator UI would, prints its name
and the RX/TX channel counts and antennas, names the ports
`simple_sat_ops` uses (receive on `RX2`, transmit on `TX/RX`), and then
lists any RTL-SDR dongles. Use `sdr_probe --uhd-args=serial=...` to point
at a specific device when more than one is present.

**USRP (UHD) - the operational path.** The UHD backend transmits and
receives, so all operator functions are available.

If you run a **B210-ish clone whose FPGA differs from the stock image**,
that bitstream has to be loaded for the board to come up. A clone is
indistinguishable from a genuine board on the USB bus *except by its
serial number*, so the image is selected per-serial.

The bitstream is **not** in the repository (a large binary derived from
vendor IP, so it is git-ignored and never published). It lives on the
RAO ground-station computer under `/FrontierSat/sdr/`. One-time setup on
your machine:

1. Copy the image into your FrontierSat tree, at the same path used on
   RAO:

   ```
   mkdir -p /FrontierSat/sdr
   scp <user>@va6raogndstn:/FrontierSat/sdr/usrp_b210_fpga.bin /FrontierSat/sdr/
   ```

   If your FrontierSat root is elsewhere, use it - the tools resolve
   `$FRONTIERSAT_ROOT` if set, otherwise `/FrontierSat`.

2. Find the device serial: run `sdr_probe`. It prints e.g.
   `USB serial: 30AA038`.

3. Map the serial to the image in the shared, admin-managed map file
   `/usr/local/share/sso/sdr_fpga_map`. Each line is
   `<serial> <absolute-image-path>`:

   ```
   30AA038 /FrontierSat/sdr/usrp_b210_fpga.bin
   ```

   One file serves every operator, so a shared ground station picks it up
   without any per-home setup. The image lives in the shared tree
   (`/FrontierSat/sdr/`) where all operators can read it - the bitstream
   isn't a secret, so it just needs to be group-readable. Neither the image
   nor the map is shipped or installed by the build; the admin supplies
   both out of band.

4. Confirm: re-run `sdr_probe`. It should report the clone image and the
   board should open (RX2 / TX-RX).

From then on the clone's image loads automatically whenever that serial
is seen; a genuine board with a different serial still gets the stock
image. To override the map for a one-off, pass `--sdr-fpga=<path>`, or
fold it into `--uhd-args="type=b200,serial=...,fpga=<path>"` (which wins
over everything). The serial is read via libusb; UHD's own
device-enumeration call segfaults on macOS, so it is not used.

**RTL-SDR - receive only.** An RTL-SDR dongle (`--sdr-type=rtlsdr`, or
auto with no USRP present) runs the full receive chain: tracking,
Doppler, recording, waterfall, and decode all work. It **cannot
transmit**: the TX compose (`t`) and auto-telecommand (`A`) modals open
for composing and preview but the allow-tx gate is forced off, and a
commit is refused with "TX not supported by this SDR (RX-only backend)".
Pick the dongle with `--sdr-device=<index>` if you have more than one.
The RTL backend is compiled in by default when `librtlsdr` is present
(it auto-disables if the library is missing; `-DWITH_RTL_SDR=OFF` forces
it off).

### Keyboard controls

Keyboard starts **unlocked**. Press `K` to toggle the lock; the status
line reads `unlocked` or `LOCKED`. Lock it when you want to lean on the
keyboard, or hand the screen to someone, without nudging the antenna.

| Key | Action |
|-----|--------|
| `K` | Toggle keyboard lock. |
| `T` | Start tracking the current satellite. |
| `s` | Stop tracking (and stop the rotator). |
| `r` | Stop tracking and return to (az=0, el=0). |
| `[` / `]` | Nudge antenna azimuth -5 / +5 deg. |
| `{` / `}` | Nudge antenna azimuth -1 / +1 deg (fine). |
| `,` / `.` | Nudge antenna elevation -5 / +5 deg. |
| `<` / `>` | Nudge antenna elevation -1 / +1 deg (fine). |
| `t` | Open the TX compose modal. |
| `A` | Open the auto-telecommand modal (requires `--tc-file`). |
| `:` | Enter the colon-command prompt. |
| `q` | Quit. |

The nudge keys stop satellite tracking before moving. They route
through the same worker thread as the main track loop, so they
don't block the UI.

Inside a modal (`t`, `A`, or the `:` prompt) every keystroke is
consumed by the modal until you commit or cancel. The jog
characters above are typed as plain text in that context.

### Status, RX, and TX panels

Screen layout (ncurses, redrawn at ~10 Hz):

* **Top status block.** Operator user, IPC role, mode banner,
  carrier frequencies (nominal and Doppler), TLE pinned for the
  pass, rotator panel (target az/el, current az/el, in-flight or
  stale flag), T/R switch panel, telemetry overlay.
* **Main pass region.** Satellite az/el, range, range-rate,
  sub-point lat/lon, altitude. Per-pass progress bar. Predicted
  pass parameters: AOS and LOS (acquisition and loss of signal, when
  the pass starts and ends; see the [Glossary](#glossary)), max
  elevation and duration. Pass folder path.
* **RX panel** (when the B210 is open). Live IQ peak and RMS dBFS,
  frame counter from the live AX100 decode loop, shadow decoder
  frame counts, signal-quality estimate.
* **TX log panel** (bottom). Rolling N-line history of TX events:
  `draft>` as you compose, `sent>` once a command goes on the air,
  and a `notsent>` line *only* when a command did **not** reach the air,
  carrying the reason. A clean send leaves just the `sent>`
  record - the ground station does not acknowledge its own transmit,
  and the satellite's reply, if any, arrives on the downlink (the RX
  panel and packet database), not here. Viewers see the same lines
  via IPC.

Elapsed-time readouts (T/R switch last-TX, RX last-frame age) are shown
in a compact form that lists only the parts that matter: `2s ago`,
`1h 12s ago`, `3d 4h ago` - not a long fractional second count.

**Errors don't scramble the screen.** While the live screen is up, any
stderr from the radio/SDR code or a system library is redirected to
`sso_stderr.log` in the pass folder instead of landing on the panels
(the worst offender was a B210 USB-overflow message that could repeat
many times a second). Nothing is lost - it's captured for later - and
normal stderr is restored when the screen is torn down. On a clean quit
the program prints one final line: `No errors reported` if nothing was
written this run, or `Errors logged in <file>` pointing straight at it
(the check compares the log's size against its size at startup, so a
reused pass folder won't give a false positive from an earlier run).

**Every action is logged in the pass folder.** `actions.log` in the pass
folder is a plain-text record of the pass, one dated line per event:

```
2026-10-27T14:03:22.123Z [ui]    key 'T': Track satellite
2026-10-27T14:03:22.124Z [track] tracking on: FRONTIERSAT
2026-10-27T14:07:51.502Z [track] rotator tracking engaged: max_el=62.4 flip=no
2026-10-27T14:07:51.610Z [rot]   SET az=212.0 el=3.1
2026-10-27T14:09:02.330Z [cmd]   :freq 437.5
2026-10-27T14:09:02.331Z [cmd]   -> freq -> 437.500000 MHz
```

Times are UTC. It covers operator keys and `:` commands (with their
result), the TX compose and auto-TCMD modals, every rotator SET/STOP sent
to the controller (and when its status replies stop or come back),
tracking on/off, the pass window opening and closing, homing, sky scans,
recording start/stop, TX results, viewers connecting, and startup (with
the build version and command line) and shutdown. Lines from startup,
before the pass folder exists, are written out first once it does.
Restarting into the same pass folder appends to the same file.

### Colon-command prompt

Press `:` to open a one-line command bar at the bottom. The prompt
echoes keystrokes to viewers (debounced) so observers see what the
operator is about to commit. Enter fires, Esc cancels.

Line editing:

* **Up / Down** cycle a history of the commands you have run this
  session. The line you were typing is preserved and comes back when
  you press Down past the newest entry.
* **Tab** completes: the first word against the command names; any
  later word as a filesystem path.
* **`$VAR`, `${VAR}`, and a leading `~`** are expanded when a command
  reads a path. Tab completion keeps the `$VAR` / `~` prefix literal in
  the buffer and only completes the trailing component, so
  `:retarget $TLES/20260529/<Tab>` keeps `$TLES` and fills in the file.

Commands:

| Command | Effect |
|---------|--------|
| `:track` / `:stop` | Start / stop tracking the current satellite. |
| `:home` | Stop tracking and return to (az=0, el=0). |
| `:retarget <tle-file>` | Switch the tracked satellite mid-pass to the first one in the file (see below). |
| `:tx` / `:auto` | Open the TX compose / auto-telecommand modal. |
| `:freq <MHz>` | Override the nominal downlink frequency for the current pass (a value below 1e6 is read as MHz, otherwise Hz). |
| `:gain <dB>` | Set the AD9361 RX gain. |
| `:lo_offset <signed-kHz>` | Move the B210's LO offset to dodge a baseband artifact. |
| `:lo_bandwidth <kHz>` | Set the live waterfall's visible bandwidth (needs `--live-waterfall`). |
| `:spectrum <N>` | Render a spectrogram of the last `N` seconds of WAV/IQ via `gen_waterfall` (forked, non-blocking). |
| `:rs on\|off` | Reed-Solomon toggle (not yet runtime-wired; reports as much). |
| `:help` | List the commands. |
| `:quit` | Quit (`:q` and `:exit` too). |

The definitive set is whatever's wired up in `apps/main.c`'s
`cmd_dispatch`; the line-editing keys live in `cmd_handle_key`. Check
those if you need to be sure.

#### `:retarget <tle-file>`

Switch the satellite being tracked partway through a pass - for
example when a second satellite you also want is above the horizon at
the same time. The **first** satellite in the named file is used; its
name need not match anything already loaded. If you are tracking, the
antenna slews straight to the new target on the short path - it does
**not** unwind through (0, 0) first. A repeat `:retarget` on the same
file is a no-op; a different file swaps even when it names the same
satellite. The satellite display row and the viewer broadcast both
follow the new target. The path argument is expanded and
Tab-completable, so `:retarget $TLES/20260529/tle-20260529.tle` works.

### TX compose modal (`t`)

Multi-field modal for composing a single uplink burst. Fields:
payload (hex or ASCII), CSP v1 header (`prio`, `src`, `dst`,
`dport`, `sport`, `flags`), frequency override, gain, repeat count,
gap between repeats, preroll, and three safety-gate checkboxes
(`--allow-tx`, `--allow-high-power`, `--allow-hf-tx`).

Each field edit is debounced (~200 ms) and broadcast to viewers as
a `tx-preview` event, so observers see the draft before commit.
Enter sends a `tx-request`. The burst runs on its own thread, which
brings the transmit chain up (on the B210's `TX/RX` port), sends, and
powers the transmit chain back down; **receive keeps running
continuously the whole time** (on `RX2`), so the satellite's reply in
the seconds right after a command isn't missed. A `tx-command-sent`
event is recorded in the TX log. If the burst never reaches the air -
no SDR, frame-build failure, UHD error, or `--tx-dry-run` - a
`tx-not-sent` event carries the reason instead. Esc cancels.

On an [RX-only SDR](#sdr-backends) (RTL-SDR), the modal still opens for
composing and preview, but the allow-tx gate is forced off and a commit
is refused with "TX not supported by this SDR (RX-only backend)".

### Auto-telecommand modal (`A`)

Requires `--tc-file <path>` on the command line. The file format
matches what the wider CalgaryToSpace tooling uses: one telecommand
per line. Blank lines and whole-line `#` comments are ignored, and an
inline trailing comment is stripped from a command:

```
CTS1+function_name(arg1,arg2)@tssent=<unix_ms>@tsexec=<unix_ms>@resp_fname=<f>!
# a whole-line comment
CTS1+adcs_identification()@tsexec=<unix_ms>!   # an inline comment, ignored
```

A telecommand always ends with `!`, so a `#` is treated as a comment
only when whitespace precedes it; a `#` inside the command text (no
space before it) is left intact, so a command is never silently
truncated on its way to the air.

Before the UI starts, the `--tc-file` is linted against the firmware's
telecommand set - the same check `agenda_check` runs (see [Telecommand
linting](#telecommand-linting)). If any line has a lint *error* (unknown
command name, wrong argument count, broken `CTS1+...!` framing),
`simple_sat_ops` prints the offending lines and refuses to start, so a
malformed agenda is caught before the pass instead of on the air. Pass
`--ignore-at-your-peril-all-tc-errors` to start anyway. A *danger*
finding - a well-formed but brick-risk command, such as one that arms
the boot-time agenda - also refuses startup, behind its own separate
gate `--ignore-at-your-peril-dangerous-tcmds`. *Warnings* (such as a
command not meant for routine flight operation) are printed but do not
block startup. The same re-lint runs each time the `A` modal (re)loads
the file, so an edit made after launch is caught too: a danger blocks
the run with a `can BRICK the satellite` status until you fix the file
or, having started with the gate, override it.

The `A` modal lists the commands, lets the operator set per-pass
parameters (power, repeats, delay), and ticks the same three TX
safety gates. Below allow-tx, a **loop** checkbox makes the run wrap
back to the first command once the whole file has been sent, and send
it again. It keeps looping until you stop it or the pass ends (LOS).
Each wrap is logged as `auto-tcmd-loop`. Once running, the run sends
the file's lines in order, each the set number of repeats, at most one
send per interval and never while the previous burst is still in
flight; a line's `@tsexec=` does not hold it back. The timing is the
satellite's: it queues each command and runs it when its `@tsexec`
comes round on the on-board clock (a command whose time has already
passed runs as soon as it arrives). Each send is staged into the same
`tx-request` slot the compose modal uses. The TX dispatch is async
(submit + poll), so the rotator, redraw, IPC, and the next auto-tcmd
tick keep running while each burst is in flight.

The auto-tcmd loop respects the safety gates and the LOS guard.
Once the pass ends, it stops sending commands. On an
[RX-only SDR](#sdr-backends) the loop refuses to send (the same RX-only
gate as the compose modal).

Viewers follow the run too: once a run starts, the state broadcast
carries its progress, and every viewer's status panel gains an
`auto-tcmd   <sent>/<total> sent (<state>)` line - red while running,
then `stopped`, `done`, or `pass-over` with the final tally. The line
disappears when the operator closes the modal. (The per-send detail -
each command as it goes out - already appears in everyone's TX log
panel; this line is the at-a-glance summary.)

### simple_sat_ops-directed commands (`SSO+`)

Some operations need a value only the ground knows at the moment of
transmission - the current time, say. For those, an agenda line (or a line
typed into the `t` compose modal) may use a `SSO+` directive in place of a
literal `CTS1+...!` telecommand. `simple_sat_ops` expands it into a real
telecommand *at transmit time*, then sends and logs that.

The first such directive is the clock sync:

```
SSO+sync_sat_time_to_ground()!
```

which expands, each time it is queued, to:

```
CTS1+set_system_time(<current_utc_ms + 500>)@tssent=<pass-start ms>!
```

The argument is the ground's current UTC in milliseconds plus 500 ms - a budget
for ~250 ms of transmit lag and ~250 ms of average on-board execution lag - so
the satellite's clock lands close to true UTC when the command runs. The
timestamp is recomputed every time the line is queued, so if the agenda is
retransmitted, or the command is sent more than once, each copy carries a fresh
time rather than a stale copy of the first.

The `@tssent` value is the pass-start time: the UTC at which `simple_sat_ops`
started, truncated to the minute, held constant for the whole session. The
flight firmware can be configured to ignore a telecommand whose `@tssent` it has
already seen, so a value constant across the session means a re-sync runs once
per pass and retransmissions are dropped - while the next pass (a new
`simple_sat_ops` run, a new minute) syncs again. Relaunch `simple_sat_ops` for
each pass.

What goes on the air is the expanded `CTS1+...!` command, and that is what the
TX log records - annotated with the directive it came from:

```
ascii:CTS1+set_system_time(1749752645623)@tssent=1749752580000! (replaced 'SSO+sync_sat_time_to_ground()!')
```

`SSO+` lines are checked at startup with everything else in the `--tc-file` (an
unknown directive or a wrong argument count refuses startup the same way a
malformed `CTS1+` line does, see [Telecommand
linting](#telecommand-linting)), and they behave identically from the `A`
auto-telecommand modal and the `t` compose modal.

One more directive sends raw CSP instead of a `CTS1+` telecommand:

```
SSO+ping_ax100()!
```

It sends a CSP ping (port 1, payload ASCII `PING`, hex `50494e47`) to the
AX100 radio at CSP node 5, from source port 9 so its reply is easy to tell
apart from telecommand traffic (normal telecommands use 16). It goes out from
node 10 at normal priority, HMAC-signed like every uplink, and the TX log
records it as `hex:...`.

### Finding telecommands and their arguments

`simple_sat_ops` only carries telecommands to the satellite - it does
not define them. The authoritative documentation lives with the flight
firmware in the CalgaryToSpace repository:

- Mission operations ICD (start here - the directory of operations
  documents):
  <https://github.com/CalgaryToSpace/CTS-SAT-1-OBC-Firmware/tree/main/docs/Mission_Operations>
- The command list itself - commands, their arguments, and the
  responses to expect:
  <https://github.com/CalgaryToSpace/CTS-SAT-1-OBC-Firmware/blob/main/docs/Mission_Operations/Telecommands_and_Config_Variables.md>

Use the command list to look up the exact function name, its argument
order and types, and the form of the reply on the downlink. The command
you type into the `t` compose modal (or list in a `--tc-file`) is the
same `CTS1+function_name(...)!` string documented there.

The ground tools also lint commands against a copy of this command set
generated from the firmware: `agenda_check` and `simple_sat_ops` startup
both check every command's name, argument count, and `CTS1+...!` framing
(see [Telecommand linting](#telecommand-linting)), so a typo or a wrong
argument count is caught before the pass. That copy is pinned to a
firmware tag and regenerated when the command set changes; it validates
the *structure* of a command, not its intent, so the firmware command
list above remains the source of truth for what each command does.

> Note: the manual link points at `main`. The image you are actually
> flying may be a tagged release rather than `main`; when in doubt,
> read the docs at the firmware tag that is on the spacecraft.

#### Populating a `--tc-file` for auto-commanding

This is the authoring side of telecommanding, and it is a different
skill from operating. Operating a pass means flying a file someone has
already vetted; *writing* that file means deciding what the spacecraft
will be told to do, and the ground software does not - cannot - check
your intent. Treat it as an intermediate-to-advanced activity: do it
alongside someone who knows the spacecraft until you know it too.

**The line format.** One telecommand per line, the same string the `t`
compose modal would send, with optional `@`-prefixed metadata before the
closing `!`:

```
CTS1+function_name(arg1,arg2)@tssent=<unix_ms>@tsexec=<unix_ms>@resp_fname=<file>!
```

| Field | Meaning |
|-------|---------|
| `function_name(...)` | The command and its arguments, exactly as the firmware command list documents them - name (case-sensitive), argument order, and types. See [Finding telecommands and their arguments](#finding-telecommands-and-their-arguments). |
| `@tsexec=<unix_ms>` | When the satellite should *execute* the command (on-board clock). The `A` loop sends every line as soon as it can; the satellite holds each command in its agenda until this time arrives, so this is how you schedule a sequence across and after a pass. Omit it (or give 0) to run on receipt. |
| `@tssent=<unix_ms>` | The send-time / dedup key. The firmware can drop a command whose `@tssent` it has already seen, so a stable value makes a command run once even if the burst is retransmitted (see the [`SSO+`](#simple_sat_ops-directed-commands-sso) clock-sync note). |
| `@resp_fname=<file>` | Optional name for the on-board response file the command writes, when it produces one. |

Blank lines and comments are stripped per the rules in the [`A` modal
section](#auto-telecommand-modal-a).

**Schedule, then check.** Set `@tsexec=` values for when each command
should run -- after the uplink pass's LOS for anything the satellite
does on its own, since a time that has passed when the command arrives
runs it on arrival (use [`next_in_queue`](#pass-scheduling-next_in_queue)
for the AOS/LOS times) -- then run the file through
[`agenda_check`](#agenda-review-agenda_check) *before* the pass, or
build it in [`mission_planner`](#mission-planning-mission_planner),
which writes these files in the team's layout and checks a good deal
more. `agenda_check`
converts every `@tssent`/`@tsexec` to readable time so you can eyeball
the order, flags duplicate lines, and lints every command against the
firmware command set; with `--tle` it even prepends the sub-satellite
point at each execution time. Fix every `ERROR>` and read every
`warning:` before you fly the file. `simple_sat_ops` runs the same lint
at startup and refuses to start on an error.

> **Safety - it is possible to brick the satellite.** The linter checks
> *structure*, not *intent*. A command can be perfectly well-formed -
> right name, right arguments, passes the lint, starts the UI without a
> murmur - and still be the wrong thing to send. To help you tell them
> apart, every command carries a *readiness level* taken from the
> firmware, and the linter prints a `warning:` for anything that is not
> routine flight operation:
>
> | Readiness | Meaning |
> |-----------|---------|
> | `operation` | Normal flight operation. The only level meant for routine use. |
> | `recovery/expert` | Flight-safe but expert-only. |
> | `flight-testing` | Flight-safe but disruptive (e.g. a flash test). |
> | `ground-only` | Umbilical / ground use only - not for a flying spacecraft. |
> | `high-risk/unsafe` | High risk; can do permanent harm. |
>
> Here is how a *valid* file bricks the spacecraft. Suppose a file,
> meaning to test booting from the satellite's second firmware bank,
> schedules:
>
> ```
> CTS1+stm32_internal_flash_set_active_flash_bank(2)@tsexec=...!
> CTS1+eps_system_reset()@tsexec=...!
> ```
>
> Both lines lint clean - the names and argument counts are right - so
> all the ground tells you is two `warning:` lines (`high-risk/unsafe`
> and `recovery/expert`), and nothing refuses to run. But if bank 2 was
> never programmed with a valid image, the reset hands control to an
> empty bank: the processor boots nothing, the command receiver never
> comes up, and no telecommand can fix it because nothing on the
> spacecraft is left listening for one. The satellite is bricked. The
> same shape of mistake hides behind the other flash and filesystem
> commands - `stm32_internal_flash_bank_erase`,
> `flash_force_corrupt_filesystem`, `fs_format_storage` - and behind any
> destructive command scheduled ahead of the one that would have undone
> it.
>
> That example *warns* but does not block - readiness is advisory. There
> is one brick path the ground stops outright. The firmware keeps a
> boot-time agenda file, `default_tcmd_agenda.txt`: whatever it contains
> is loaded into the agenda queue on *every* boot (a last-resort way to
> resume an agenda after repeated crashes). Write that file with a
> command that crashes the satellite -
>
> ```
> CTS1+fs_write_file_str(default_tcmd_agenda.txt,<a command that crashes on boot>)!
> ```
>
> - and you have armed a trap that springs on the next reset and every
> reset after it: boot, load the bad agenda, crash, repeat. Nothing is
> left listening long enough to fix it. Because this command is routine
> in shape (it is just a file write, `operation` readiness), the linter
> would not even warn - so it is on a small ground-side *brick-risk
> blacklist* and flagged as a `danger:`, which **refuses startup** unless
> you pass `--ignore-at-your-peril-dangerous-tcmds`. That gate is
> deliberately separate from the errors gate: waving through a typo must
> never also wave through a boot-loop.
>
> The protections are real but bounded: the readiness warnings, the
> brick-risk `danger:` blacklist, the `agenda_check` dry run, and a
> second qualified reader. None of them *understands* your agenda;
> `simple_sat_ops` carries bytes, it does not vet missions, and it is not
> designed to keep you from bricking the satellite. (It cannot: there are
> days a satellite needs to be bricked on purpose - a deliberate reflash,
> an end-of-life passivation - which is why the blacklist is a gate you
> can open, not a wall. We are mostly joking. Mostly.) The rule is the
> dull one - never fly a file you do not fully understand, and have
> someone who knows the spacecraft vet anything that carries a warning.

### Rotator calibration (`--calibrate-rotator`)

The pursuit planner needs the SPID's deg/s slew rates on each axis.
They're set on the SPID controller's front panel and aren't reported
via the W-frame STATUS reply, so we measure them by moving the
antenna across a known arc and watching the encoder.

This is the SPID quirk promised in the foreword. The controller
updates its reported position the instant it receives a SET, so the
first STATUS after a move is a confident lie: the target dressed up as
the truth. The calibrator works around it by discarding the first
couple of samples and waiting until the encoder is genuinely crawling
toward the target before it trusts a number.

```sh
simple_sat_ops --control --calibrate-rotator --confirm-rotator-calibrate
```

Three legs:

1. Park to (az=0, el=10). The starting move is not timed; it just
   establishes a known reference.
2. Sweep az 0 to 90 deg, streaming STATUS samples.
3. Sweep el 10 to 55 deg, streaming STATUS samples.

For each timed leg the calibrator:

* drops the first two samples after the SET (the SPID firmware's
  position counter updates atomically on receipt, so the first
  STATUS reflects the **target**, not the encoder),
* drops the last two samples (deceleration and settle),
* finds the first and last interior samples that show motion
  ($>0.1^\circ$ from their neighbor),
* computes the rate as $|\Delta v| / \Delta t$ across that span.

If the firmware actually target-latches and never reports encoder
progression, the interior shows no motion and the calibrator bails
with `bad_rate` instead of producing a misleading number.

On success it writes
`~/.local/share/simple_sat_ops/rotator_{az,el}_rate_dps` (plain
text, one float each). Re-run any time the controller's rate
settings change.

**Safety.** `--confirm-rotator-calibrate` is required because the
antenna physically moves through all three legs without further
prompting. Clear the mast area before you run it. A stray
`--calibrate-rotator` left in a script can't move anything without the
confirm flag.

### Pursuit tracking

The rotator slews at a fixed, modest rate. The satellite, near the
apex of a high pass, does not: it can cross the sky faster than any
reasonable antenna can follow. Aiming at where the satellite is *right
now* means arriving late on every tick, worst at the top of the pass
where the signal is best. Pursuit aims instead at where the satellite
is about to be, planning the whole arc in advance so the rotator's
steady slew coasts through the curve rather than chasing it.

When rotator calibration is on disk and `--without-rotator-pursuit`
is **not** passed, then at pass start (`T`, or auto AOS) the
operator UI:

1. Pre-samples the satellite's mech-frame az/el every 1 s across
   the pass on a working copy of the prediction (so the live
   displayed az/el is not disturbed), applies the flip mech-coord
   mapping for high-elevation passes, and unwraps azimuth across
   0/360 in time order.
2. Asks the pursuit planner (`src/orbit/pursuit.c`) for a
   rate-feasible whole-pass antenna trajectory.
3. On each track-loop tick reads the next waypoint via
   `pursuit_aim_at(jul_utc)` and submits it through the same path
   today's aim-where-sat-is-now logic uses. The constant-rate slew
   between waypoints interpolates the segment.

stderr at pass start looks like:

```
pursuit: plan built 64 waypoints, max_err=1.42 mean_err=0.61 deg, 3 iter
```

If the planner produces a plan with max error > 30 deg the plan is
discarded with `pursuit: plan max_err=N.N deg > 30; disabled` and
the track loop falls back to the old aim-now behavior. Same
fallback fires when calibration is absent, the planner fails to
build, or `--without-rotator-pursuit` is set.

The plan is freed at LOS, on any mid-pass abort (out-of-bounds az,
operator presses `s`), and at process exit. See
[Pursuit planner internals](#pursuit-planner-internals).

## Pass scheduling: `next_in_queue`

A read-only CLI that reports upcoming passes over the observer
location.

```text
next_in_queue <satellite_name> [options]
next_in_queue <min_alt_km> <max_alt_km> [<satellite_name>] [options]
next_in_queue --tle <path> [<satellite_name>] [options]
next_in_queue --trajectory-id=<id> [options]
```

**Named form (the common case).** Give just a satellite name and
`next_in_queue` finds its TLE for you and reports the next week of
passes - no altitude limits needed, because you already know the
object. It looks, in order:

1. the newest dated TLE under `/<satellite_name>/TLEs` (the
   `<date>/tle-<date>.tle` convention - e.g. `FrontierSat` resolves
   to `/FrontierSat/TLEs/20260529/tle-20260529.tle`, picking the
   latest date);
2. failing that, the default `$HOME/.local/state/simple_sat_ops/active.tle`,
   filtered to the named object;
3. failing both, it errors. Override the whole search with `--tle=<path>`.

**Catalog-scan form.** Give an altitude band (`<min_alt_km>
<max_alt_km>`) to scan every object in the default TLE, optionally
narrowed by a trailing name prefix.

Common options (see `--help-full` for the full list):

| Flag | Purpose |
|------|---------|
| `--tle <path>` (also `--tle=<path>`) | TLE file. Default: `$HOME/.local/state/simple_sat_ops/active.tle`. |
| `<satellite_name>` | Literal case-sensitive name prefix. Bypasses the constellation filter, extends the window to a week. |
| `--regex=<pattern>` `--ignore-case` | Regex match on the satellite name. |
| `--list` | Print every matching pass (default is just the next one). |
| `--reverse` | Sort latest-first. |
| `--max-passes=<n>` | Limit the output. |
| `--max-minutes=<n>` | Window. Default 1440 (one day); satellites named via positional get a week. |
| `--min-elevation=<deg>` `--max-elevation=<deg>` | Peak-elevation filter. |
| `--min-altitude-km=<km>` `--max-altitude-km=<km>` | Orbital-altitude filter. |
| `--minutes-offset=<n>` `--t0=<yyyy-mm-ddThh:mm:ss>` | Advance `now` by `n` minutes, or pin an absolute UTC start. |
| `--all-satellites` | Include Starlink, OneWeb, and other commercial constellations (default off). |
| `--show-radio-info` | Annotate matches with amateur-radio info from `active_radios.txt` (looked up alongside the TLE). |
| `--lat= --lon= --alt=` | Observer override. |
| `--trajectory-id=<id>` | Use a propagated SSM trajectory instead of a TLE. |

Examples:

```sh
# Next week of FrontierSat passes - finds /FrontierSat/TLEs/<date>/tle-<date>.tle
next_in_queue FrontierSat --list

# Same, but force a specific TLE file instead of auto-discovery
next_in_queue FrontierSat --list --tle $TLES/20260529/tle-20260529.tle

# Soonest visible pass above 10 deg, in the next 2 hours (catalog scan)
next_in_queue 0 2000 --min-elevation=10 --max-minutes=120

# All passes for the next 3 hours above 30 deg (catalog scan)
next_in_queue 0 2000 --list --max-minutes=180 --min-elevation=30

# ISS-class passes with amateur info annotation.
# With --tle the altitude positionals are not allowed; use the
# --min/--max-altitude-km flags instead.
next_in_queue --tle $TLES/amateur.tle --list \
              --min-altitude-km=300 --max-altitude-km=500 \
              --regex='ISS|ZARYA' --ignore-case --show-radio-info
```

`--tle` accepts the space form (TAB-completable) and the legacy
`=`-form interchangeably. The help text shows the space form.

### Going to the pass folder: `pass_folder`

`pass_folder` prints the folder for the next pass,
`$FRONTIERSAT_ROOT/Operations/<yyyymmdd>/<HHMM>LT/` (local time of
AOS), and makes it first if it isn't there. A pass already in progress
counts as the next pass. A program can't change your shell's directory,
so put this one line in `~/.bashrc` and use `cdpass`:

```sh
cdpass() { local d; d=$(pass_folder "$@") && [ -n "$d" ] && cd "$d"; }
```

```text
pass_folder [N]
```

With no argument, if the next pass's folder exists, `cdpass` goes
straight there. If it doesn't, `pass_folder` lists the next ten passes
(local and UTC time of AOS, time until AOS, peak elevation, minutes
above the horizon, and which already have folders) and asks which one
to make a folder for; Enter takes the next pass. Give `N` to take the
Nth upcoming pass without being asked (`cdpass 2` for the one after
next). A new folder gets a copy of the TLE, just as `simple_sat_ops`
pins one.

Passes are predicted for the RAO with the newest `*.tle` under
`$TLES` (by modification time), the same TLE `simple_sat_ops --control`
loads, and the folder is named and matched by the same rule:
an existing `HHMMLT` folder within 10 minutes of the predicted AOS
belongs to that pass. So `simple_sat_ops`, started later for that pass,
records into the folder `pass_folder` made rather than starting a second
one. `pass_folder` leaves the `Operations/current` symlink alone;
`simple_sat_ops` repoints it when it starts.

Only the path goes to standard output; the list, the prompt and the
messages go to standard error, so they show while `cdpass` captures the
path. Run without a terminal (from a script), it takes the next pass
without asking.

## Mission planning: `mission_planner`

`mission_planner` is where an agenda is written. It holds a plan of
*activities* -- the pass preamble, the beacon, ADCS modes and pointing,
an MPI run aimed at an auroral, cusp or STEVE crossing or at the
Earth's shadow, a GNSS session, a picture, a file downlink, any single
telecommand -- and turns them into the `--tc-file` `simple_sat_ops`
uplinks, in the same layout the team's spreadsheet tool
(`cts1_spreadsheet_to_agenda.py`) writes: the plan's rows as a `#`
table at the top, then each command with its Repeat copies in schedule
order and its Random copies scattered through the file. The agenda is
also where the plan is kept: its first lines are the plan as `#:`
comments, which `simple_sat_ops` skips, and opening the agenda in the
planner reads the plan back from them. Beside the plan it shows the orbit (passes over the station, sunlight and shadow,
the magnetic regions) and the spacecraft as last heard, and before it
writes anything it checks the agenda well beyond the structural lint.

```text
mission_planner [agenda] [--tle=<file>] [--db=<path>] [--archive=<dir>] [--offline]
mission_planner <agenda> --check | --print | --export [--out=<dir>] [--force]
mission_planner <agenda> --summary=<file.png> [--font=<file.ttf>]
mission_planner --import=<agenda.txt|sheet.csv> [--out=<agenda.txt>]
mission_planner --status [--offline]
```

| Flag | Effect |
|------|--------|
| `[agenda]` | The agenda to open: the plan is read from its `#:` lines (a file that does not exist yet starts a new plan with a preamble). An older `.plan` file opens too. |
| `--check` | List what the checks find; exit 4 on an error or danger. |
| `--print` | Print the agenda to standard output, as `--export` would write it. |
| `--export` | Write the agenda again from its plan, back to its own file, with the team CSV beside it; `--out=<dir>` writes it into that folder under its usual name instead (an existing one is kept unless `--force`), and an older `.plan` file gets its agenda beside it. On an error the commands are held (written behind `#! `, so none is sent), no CSV is written and the exit status is 4; `--ignore-at-your-peril-all-tc-errors` leaves them ready to send. A brick-risk command is held the same way unless `--ignore-at-your-peril-dangerous-tcmds`. These are the same two gates as `simple_sat_ops`. |
| `--import=<file>` | Read an agenda's `#` table, or a team spreadsheet CSV, into a plan and write it as an agenda (`--out=<agenda.txt>`, default standard output), held if the checks find an error. Each row becomes a Telecommand activity. |
| `--status` | Print when the spacecraft was last heard, its latest beacon and its last 24 hours. |
| `--tle=<file>` | The TLE to plan with (default: the packet database's FrontierSat TLE nearest the plan's window). |
| `--db=`, `--archive=` | The packet database and SatNOGS archive (defaults: `$SSO_PACKET_DB`, then the data root's). |
| `--offline` | Never ask SatNOGS for listings; read the caches only. |
| `--summary=<file.png>` | Draw the plan as the team's sheet, with what the checks found under it, into a PNG to post for approval, and put it on the clipboard where there is one (`p` in the planner). |
| `--font=<file.ttf>` | The monospace TrueType font for that picture (default: the first found of Menlo, Monaco, DejaVu Sans Mono, Liberation Mono and FreeMono). |

### Tutorial: a pass with a 30 s MPI run

This tutorial plans a usual pass: the team's standard preamble plus one
30-second MPI recording after the pass. It ends with an agenda that
`simple_sat_ops` uplinks. The example times come from a plan made on
2026-11-27 for the 05:25 UTC pass the next morning.

Times in a plan can be written relative to the uplink pass. `los+40m`
is 40 minutes after its LOS (loss of signal, when the satellite sets),
and `aos-30s` is 30 s before its AOS (acquisition of signal, when it
rises). Durations can be combined, as in `40m30s`. A plan written this
way moves with the pass if you choose another. The full set of forms
is under [Activities](#activities).

1. **Open a new plan.**
   - Run `mission_planner` with no file name. A new plan starts with
     one activity, the Pass preamble.
   - Wait a few seconds while the planner works out the orbit. It then
     takes the next pass above 10 degrees as the uplink pass, and the
     top bar shows it, for example `uplink 11-28 05:25–05:33Z 23:25L`.
   - To use a different pass, press `u` and pick one.
2. **Look at the spacecraft.** Press `1` for the Status tab and check:
   - when the spacecraft was last heard, and how old the latest beacon
     is;
   - its state, battery and last reboot in that beacon;
   - how many telecommands are already queued on board, out of 750;
   - that the MPI is inactive.

   If anything looks wrong, sort that out before you plan a run. Press
   `2` to go back to the Plan tab.
3. **Leave the preamble as it is.**
   - It is the team's start of a pass. It sets unique tssent as soon as
     it arrives, so the satellite runs each command once.
   - It sends the ADCS orbit from the planner's TLE when that is a day
     or more newer than the last orbit uploaded. Its other steps are
     switches, off, for the setup after a reboot. Its timed steps start
     at `los+60s`, one minute after the uplink pass ends, and run 10 s
     apart.
   - Press `e` to see its fields, and Esc to leave them.
4. **Add the MPI run.**
   - Press `a`, move down to **MPI run** with `j`, and press Enter.
   - The new activity goes in after the selected one and opens for
     editing on its Target field.
5. **Set when the run starts.** Leave Target at `time`. A run records
   for 30 s by default, so only its start needs a time, given relative
   to the uplink pass so that it moves with the pass:
   - Press `j` five times to reach Start, then press Enter. Clear the
     box with Ctrl-U, type `los+40m` and press Enter.
   - Leave the other fields at their defaults:
     - Length `30s`: it records for 30 s from Start. Stop shows
       `Start + 30s` and follows from it.
     - On `0`: one continuous recording.
     - Power-on lead `0`: no separate power lines.
       `mpi_enable_active_mode` switches the MPI on and waits the 5 s it
       takes to boot, and `mpi_disable_active_mode` switches it off.
     - Pointing `hold`: no ADCS commands.
   - Press Esc to finish editing.
6. **Or aim the run at an auroral crossing.** Do this in place of step 5:
   - Set Target to `aurora`, Hemisphere to `N` and Darkness to `umbra`.
     Enter on a field with set choices opens a list. Press Esc when you
     are done.
   - Press `t`, pick a crossing and press Enter. Start becomes the
     crossing's entry, and the run records 30 s from there.
7. **Read what the run will send.** With the MPI run selected, the
   right-hand pane lists its rows. For the example in step 5:

   ```text
   06:13:51Z  mpi_enable_active_mode(mpi_data/2026-11-28_061351Z.mpi)
   06:14:21Z  mpi_disable_active_mode()
   ```

   On the timeline, the MPI lane shows the run as `█`.
8. **Check the plan.**
   - Press `4` for the Findings tab. It should say "Nothing found." An
     error blocks the export: select it and press Enter to go to the
     activity it is about. Read every warning.
   - Press `3` for the Agenda tab to read the lines in the order they
     will be sent. Each line also has 3 Random copies, shown dimmed and
     scattered through the file in case a burst is lost. With unique
     tssent on, the satellite runs only one copy.
   - In the top bar, check that the queue count leaves room in the 750
     slots, and that the time to send is shorter than the pass.
9. **Save the agenda.** Press `w`, on any tab.
   - It writes the agenda, the file `simple_sat_ops` sends:
     `Operations/Agendas/2026-11-27-T2325L_agenda.txt` under the data
     root, named by the uplink AOS in local time. The first save asks
     for the name and offers that one; press Enter to accept it. Later
     saves go to the same file, unless you have chosen another uplink
     pass, when it asks again with the new name.
   - The plan is kept in the same file, as `#:` comment lines at the
     top. To change the plan later, open the agenda in the planner.
   - The team CSV goes beside it, to import into the team's sheet (see
     [The files](#the-files)).
   - It then runs the lint that `simple_sat_ops` runs at startup, and
     reports the result on the bottom line.
   - While the checks report an error, the agenda is still saved, but
     its commands are held: each is written behind `#! `, so
     `simple_sat_ops` sends none of them, and no CSV is written. A
     brick-risk command asks you to type `DANGER` to leave it ready to
     send; anything else holds the commands.
   - For a second look, `agenda_check <agenda.txt>` prints every line
     with readable times. Its `DUP>` lines are the Random copies, and
     are expected.
10. **Post the plan for approval.** Press `p`.
    - The planner draws the plan as the team's sheet, with what the
      checks found under it, and saves it as
      `Operations/Agendas/2026-11-27-T2325L_agenda_summary.png`. A row
      with a finding is tinted.
    - Where there is a clipboard (on a Mac, or on Linux with a display),
      the picture is on it too, ready to paste into the team's Discord.
      Over SSH there is no clipboard, so copy the file instead.
    - Wait for another operator to approve the plan before you fly it.
      If you change the plan after that, save it and post it again.
11. **Fly the pass.** This is the operator's part; see
    [the `A` modal](#auto-telecommand-modal-a).
    - Before the pass, start `simple_sat_ops --control --tc-file
      <agenda.txt>`. Start it fresh for each pass, because the clock-sync
      line depends on that.
    - When the satellite is up, press `A`, set the power and repeats,
      tick the TX gates, and start the run.
    - The run sends the lines in order. The satellite queues each one
      and runs it at its own time.
12. **Bring the recording down on a later pass.**
    - The file is the one named in the enable row, here
      `mpi_data/2026-11-28_061351Z.mpi`.
    - Add a **File downlink** activity with that file to a later pass's
      plan. Length `0` sends the whole file.
    - Size estimate is optional. If you give it, the requests are spaced
      by the time the file takes at 750 B/s, rounded up to whole minutes
      and at least 2. If you don't, there is one request every 2 minutes.

### The screen

![The Plan tab, with the demonstration plan's MPI run selected](figures/mission_planner/overview.png)

The planner has four tabs, `1` to `4`, under a top bar that is always
there. The pictures in this section show `demo_agenda.txt` from
`docs/figures/mission_planner/`: an MPI run snapped to an aurora-N
crossing, with one telecommand broken on purpose.
`make_figures.sh` in the same folder redraws them from the current
orbit and telemetry.

![The top bar and the tabs](figures/mission_planner/topbar.png)

The top bar shows:

- the plan;
- the uplink pass;
- the error and warning counts;
- how long ago the spacecraft was last heard, from any packet, here or
  on SatNOGS;
- how many entries the on-board queue will hold once the agenda is in.
  This counts what the latest beacon reports queued, when that beacon
  is under 6 hours old;
- how long the uplink will take.

**Plan.** A timeline sits above the list of activities and a pane for
the selected activity: the commands it sends, in the order they run,
then its fields.

![The timeline](figures/mission_planner/timeline.png)

The timeline's lanes, top to bottom:

- `pass`: passes over the station. The uplink pass is orange.
- `sun`: `─` sunlit, `▒` penumbra, `█` umbra.
- `aurora`, `cusp` and `STEVE`: `▀` a crossing in the north, `▄` one in
  the south.
- One lane per subsystem, for what the agenda has it doing:
  - `█` recording or a mode;
  - `░` power, the GNSS ring, logging or the beacon blob;
  - `▼` a one-off event, such as a picture or a downlink request.

Each lane has a colour of its own, and its name is drawn in that
colour, so the names are the legend. An activity in the list carries
its lane's colour too, and the selected activity's marks turn white.

![The activity list](figures/mission_planner/activities.png)

![The selected activity](figures/mission_planner/detail.png)

Values changed from an activity's defaults are shown bright. When the
pane holds more than fits, its last line says how much is below, and
PgDn and PgUp scroll it. `e` or Enter edits the selected activity's
fields:

![Editing an activity's fields](figures/mission_planner/editing.png)

The colours are made for a dark terminal with 256 colours. With only
eight colours, the scheme falls back to the nearest ones.

**Status.** It shows when FrontierSat was last heard, in three places,
each coloured by age (green under 3 h, yellow under 12 h, red beyond):

- the SatNOGS network's own listings, from the newest observation with
  demodulated frames;
- SatNOGS audio decoded into the packet database;
- this station.

It also shows the latest beacon:

- operation state and EPS mode;
- battery and solar power;
- uptime and last reboot;
- how many telecommands are queued on board;
- hours since the last uplink;
- the clock against the ground;
- from the extended beacon, the ADCS modes and attitude.

Last, it shows the last 24 hours:

- packets by type and source;
- passes;
- telecommands sent;
- reboots;
- the housekeeping that matters for planning, each with an hourly
  sparkline.

![The Status tab](figures/mission_planner/status.png)

**Agenda.** The lines that will be written, with their UTC and local
times. A line is coloured by the worst finding against it, and Random
copies are dimmed.

![The Agenda tab, paged down to the broken telecommand](figures/mission_planner/agenda.png)

**Findings.** Everything the checks found, worst first. The selected
finding is written out in full under the list, and Enter goes to the
activity it is about.

![The Findings tab](figures/mission_planner/findings.png)

The bottom line shows the current tab's keys at the left and, at the
right, the keys that work on every tab: `w`, `p`, `?` and `q`. A
narrow terminal drops the tab's keys first; `?` lists them all.

| Key | Action |
|-----|--------|
| `j` / `k` | Select an activity |
| `e` or Enter | Edit its fields (`j`/`k` choose, Enter change, Space toggles or steps a choice, Esc done) |
| `a` / `d` / `y` | Add / delete / duplicate an activity |
| `J` / `K` | Move it down / up |
| `t` | Snap an MPI run to a crossing or umbra |
| `u` | Choose the uplink pass |
| `c` | Pick a telecommand from the firmware's list (filtered as you type, linted as you edit) |
| `h` / `l`, `H` / `L` | Pan the timeline an eighth / a half of its width |
| `+` / `-` | Zoom (1 h to 48 h) |
| `n` / `g` | Centre on now / on the selected activity |
| PgUp / PgDn | Scroll the selected activity's pane: its commands, then its fields |
| `w` / `i` | Save the agenda that `simple_sat_ops` sends, with the plan in its `#:` lines and the team CSV beside it (its commands held while the checks report an error) / import an agenda or CSV. Both work on every tab. |
| `p` | Draw the plan as the team's sheet with the findings, to post for approval: a PNG beside the agendas, also put on the clipboard where there is one |
| `r` | Re-read the packet database and list SatNOGS again |
| `?` / `q` | Help / quit (asks if the plan is unsaved) |

When the orbit has been worked out (a few seconds, in the background)
and the plan has no uplink pass, the next pass above 10 degrees is
chosen; `u` picks another.

`c` opens the firmware's list of telecommands:

![The telecommand picker, filtered to the commands with `_set_` in their names](figures/mission_planner/command.png)

### Activities

Times are UTC (`2026-11-28T06:51:23Z`), `0` (run on arrival), or
relative to the uplink pass: `aos+90s`, `los+2m`, `los-30s`. A plan
written relative to the pass moves with it when another pass is chosen.
Durations are `30s`, `2m`, `1h30m`. In file names `{DATE}` and `{TIME}`
become the UTC date and `HHMMSS` of the step they belong to.

| Activity | What it sends |
|----------|---------------|
| Pass preamble | What the team sends at the start of a pass. By default `TCMD_require_unique_tssent=1` on arrival, the one step sent every pass since December, and the ADCS orbit (`adcs_set_sgp4_orbit_params`) from the planner's TLE when that TLE's epoch is at least a day after that of the last orbit uploaded before this pass, or when the last one is not known (ADCS orbit `new_tle`; `always` sends it whatever the last one was, `off` never). The web planner finds the last upload in the operations record, `mission_planner` in the packet database's sent telecommands. When the orbit is left out, a note in Findings says which upload it is waiting on. The other steps are switches, off, for when they are needed, and their timed steps run 10 s apart. After a reboot, as on 18 and 19 December 2026, they are the extended-beacon blob (v7, `9000;8`), the GNSS ring blob (v2, `8000;8;TRACK_MPI`), the 15-day maximum uptime, the MPI's 60 C cut-out off, the HSE clock, the AX100 UART FIFO blob, the ADCS time, and the ADCS orbit set to `always`. The GNSS ring blob sets the OBC, EPS and ADCS clocks from GNSS time by itself, at most every 10 minutes while the receiver is on. The ADCS on steps (run mode 1, then CubeControl and the three wheels) have not been sent since 3 December, as the ADCS stays on. The `SSO+` clock sync, EPS time and UHF logging of earlier agendas are older still. Plans saved with the ADCS orbit as an on/off switch open with it `always` or `off`. |
| Beacon | The extended-beacon blob, the firmware beacon's period or message (41 characters at most), or `agenda_delete_by_name(exec_blob_from_fs)` -- which stops *every* self-rescheduling blob, the GNSS ring as well as the beacon. |
| ADCS | Run mode, the wheel and CubeControl power preset, estimation parameters, estimation and control modes by name, commanded angles, and SD logging on (the team's `adcs_generic_command(104,...)` preset) or off, in the order the team sets them up. |
| MPI run | Pointing, the recording (for its Length, 30 s by default; until Stop with a Length of 0) in segments (`on_s`/`off_s`, each segment its own `mpi_data/` file), then the angles back to zero and the SD log stopped. Pointing is `hold`, `fixed` angles (`0,-60,0` by default), a `pitch_scan` of `pitch:seconds` steps, or a `yaw_sweep` (see [Aiming an MPI run](#aiming-an-mpi-run)). `mpi_enable_active_mode` switches the MPI on and waits the 5 s it takes to boot, and each `mpi_disable_active_mode` switches it off, so a run has no power lines. The exception is an MPI command (a configuration): `mpi_5v` and `mpi_12v` come on just before the start, and the command goes once the MPI has booted. A run split into segments has the MPI switched off after each one, so the command reaches only the first; the checks warn of that. |
| GNSS | Start or stop the BESTXYZB ring blob, one receiver command, or a firehose recording: stop the ring, power the receiver, wait for it to boot (60 s by default; OEM7 log requests do not survive a power cycle), the log commands, record for the set time, then stop, `unlogall`, power off and restart the ring. The ring can be stopped by its own STOP flag (which did not hold on 2026-10-10) or by deleting the blobs' reruns, which re-arms the beacon after. |
| Picture | `camera_setup()` 30 s before `camera_capture(<file>,<light>)`, the name made to fit 31 characters. |
| File downlink | The bulk-downlink blob for a file at a steady interval over a window: the file's size at 750 B/s rounded up to whole minutes, at least 2 minutes, unless set. |
| Telecommand | One line, once with copies or at an interval: anything else, and what an imported agenda's rows become. |

### Aiming an MPI run

Set an MPI run's `target` to `aurora`, `cusp`, `steve` or `umbra`, its
hemisphere, and whether it must be in the Earth's shadow (`dark`),
then press `t`: the crossings after the uplink pass are listed with
their times, length, seconds in umbra, mean MLT and quasi-dipole
latitude in and out. The chosen one starts the run at the crossing's
entry, and the run records for its `length`: 30 s by default, which the
team uses to keep downlinks short. With a `length` of 0 the run covers
the whole crossing instead, widened by its `margin`. The bands are the ones
[`region_crossings`](#region_crossings) uses -- aurora 62-72 degrees at
18-06 MLT, cusp 70-80 at 09-15, STEVE 55-62 at 18-24 -- typical of quiet
to moderate activity; in a storm the oval moves equatorward, so set the
times by hand. What a run was snapped to is kept in the plan, and the
checks flag it when a newer TLE moves that crossing by more than 30 s.

Any pointing other than `hold` switches the ADCS to XYZ wheel control
(`adcs_attitude_control_mode(5,0)`) first, because sun tracking does
not follow commanded angles, and sends it with the first angles a
`point_lead` (3 min by default) before the start, so the spacecraft has
turned and settled when the recording begins. After the run the angles
go back to zero and the control mode back to `control_after`, sun
tracking by default. Set `control` to `keep` to send no mode changes, or
`point_lead` to 0 to send the angles with the set-up steps just before
the start.

A `yaw_sweep` points the spacecraft at the first yaw of `yaw_sweep`
(`-30:30` by default), at the roll and pitch of `angles` (`0,-60,-30`),
with the pointing lead; holds it for the run's Length; then sends the
last yaw (`0,-60,30`) in one command, so the ADCS makes the turn at its
own pace, and the recording goes on for `yaw_time` (60 s) after it. A
30 s run so records for 90 s, about 410 kB. The turn cannot be hurried
by smaller steps: in the ADCS logs, turns peak at about 4 degrees a
second and close in slowly, the remaining error halving about every
10 s, so a 60 degree turn (the pitch scan of 28 October) came within
2 degrees in about 50 s and within 1 degree in about 60 s.

![The crossings `t` offers for an aurora-N run in the dark](figures/mission_planner/snap.png)

### What the checks catch

The structural lint `simple_sat_ops` runs at startup runs on every
line. On top of it, as errors (which hold the agenda's commands back) unless noted:

- a line over the 215 characters the radio frame carries -- the `A`
  modal skips such a line;
- a preamble whose ADCS orbit is `always` while no TLE is loaded (the
  orbit step is left out until one is);
- an `@resp_fname` the firmware refuses, arguments holding `(`, `)`,
  `@`, `!` or ` #` (the firmware ends the arguments at the first `)`,
  and the ground strips ` #...` as a comment), a camera name over 31
  characters, a beacon message over 41, a `{DATE}` left in a file name;
- blob arguments that do not fit the blob (from the firmware repo's
  `Blobs_List.md`), a load buffer other than 0, 1 or 2; an unknown blob
  is a warning;
- a non-zero `@tssent` shared by two different commands: with unique
  tssent on, the satellite drops whichever arrives second;
- more than the on-board agenda's 750 slots, counting the commands the
  latest beacon says are queued (a warning above 600);
- `@tssent=0` copies of a command that is not safe to repeat, since
  the satellite never remembers 0 and runs every copy (warning);
- a command whose time comes before it is sent, or has passed, so it
  runs on arrival out of order, and an uplink longer than the pass
  (warnings);
- walking the agenda in the order the satellite runs it: the GNSS
  recording with its power off or with the ring blob running (which
  switches the receiver off in eclipse), a command to the MPI while it
  is switched off, a file downlinked while or before it is written, two
  writers on one file, and `agenda_delete_all` ahead of later commands;
- and as warnings, from the same walk: a command to the MPI less than
  5 s after its power comes on (it is not ready before), an MPI channel
  switched off in the middle of a recording, an MPI command that later
  segments of a run go without, a picture without its set-up, and
  power, recording, SD logging or angles left on at the end. A picture
  with `camera_capture_v3.blob` needs no set-up, since that blob switches
  the camera on itself when it is off; it is warned about only when a
  `camera_setup()` comes less than 8 s before it, because the blob then
  finds the camera on and does not wait for it to be ready.


A note, which holds nothing back, says when the preamble leaves the ADCS
orbit out because the TLE is less than a day newer than the last orbit
uploaded, giving both epochs and when that one went up.

The walk starts from the latest beacon when it is under 6 hours old:
the MPI's power from its EPS channels, the ADCS control mode, whether
the extended beacon is running. It checks what the agenda says, not
what the spacecraft will do; read every warning before you fly it.

### The files

The plan is kept in its agenda, `YYYY-MM-DD-THHMML_agenda.txt` (the
uplink AOS in Edmonton time, as the team names them -- the host's
time-zone database decides the offset, and recent releases keep Alberta
on UTC-6 all year from 1 November 2026). Its first lines are the plan
as `#:` comments, one `key value` per line with `[kind]` opening each
activity, so it can be read and diffed; `simple_sat_ops` skips them
like any other comment. The team's table and the commands follow,
written from those lines:

```text
# mission_planner plan: the '#:' lines. Open this agenda in mission_planner
# to change the plan; it writes the table and the commands from them.
#: format 1
#: title Aurora N MPI
#: uplink_aos 2026-11-28T05:24:30Z
#: uplink_los 2026-11-28T05:33:13Z
#: tssent_policy team
#: seed 7
#:
#: [mpi_run]
#: target aurora
#: hemi N
#: start 2026-11-28T06:59:30Z
#: length 30s
#: snapped aurora N 2026-11-28T06:59:30Z 2026-11-28T07:02:08Z
#: pointing pitch_scan
#: pitch_scan -30:15,30:15
...
```

The plan need only give the keys it changes. An `[mpi_run]` that gives
a `stop` but no `length` records until its stop, so plans saved before
runs had a length still mean what they did. Plans saved before they
moved into the agenda, `.plan` files of the same lines without the
`#:`, still open; saving one writes its agenda.

The commands are written from the plan each time it is saved, so edit
the plan, not the commands: opening an agenda whose commands are not
the ones its plan writes says so, and the next save replaces them.
The preamble's ADCS orbit comes from the planner's TLE: the packet
database's FrontierSat set nearest the plan (or `--tle`) in
`mission_planner`, the latest one in the web planner. An opened agenda
keeps the orbit it was saved with until that TLE is loaded, and a save
after that writes the newer orbit.
While the checks report an error the commands are held, each behind
`#! ` under a note at the top saying why, so `simple_sat_ops` sends
none of them.

Saving also writes the team CSV beside the agenda (`..._agenda.csv`),
in the layout of the team's template: the Start UTC, End UTC and Notes
rows, then a row per command with the sheet's nine columns. To put it
in the team's Google Sheet as a new tab, use File, Import, Upload,
choose the CSV and set Import location to "Insert new sheet(s)". Untick
"Convert text to numbers, dates, and formulas" so the times stay as
written. No CSV is written while the commands are held, and an older
one beside the agenda is removed.

Saving then runs `simple_sat_ops`' startup lint on what it wrote.
`@tssent` counts up from the uplink AOS, a second per Single row and
per Interval entry, as the team's tool does (`tssent_policy exec` makes
it equal each `@tsexec` instead); the Random copies are placed by the
plan's `seed`, so the same plan always writes the same file. Importing
an agenda without a plan in it reads its table, so an agenda written by
the team's tool or by hand becomes a plan; the three flown agendas in
`unit_tests/fixtures/agendas` print back byte for byte.

### SatNOGS listings

The planner never talks to the network itself: the listings come from
the hour caches `satnogs_passes` and `satnogs_list_hour.sh` keep, and
the day caches `satnogs_browser` keeps. When the current or previous
hour's cache is stale it lists them in the background through
`satnogs_list_hour.sh`, under half of the shared request ceiling;
while nothing heard turns up, the screen steps back an hour at a time,
six at most. `--status` lists only the two recent hours. Observations
still in progress have no frames yet, so the packet database's SatNOGS
decodes are the other half of "last heard".

### In a browser: the web planner

![The web planner, with the menu that adds an activity open on an aurora crossing](figures/web_planner/planner.jpg)

The web planner is `mission_planner` in a web browser, for planning on
any computer without building `simple_sat_ops`. It lives in
`web/planner`. It is the same plan, check, agenda and orbit code,
compiled to WebAssembly and drawn with raylib and Clay, so its agendas
are the ones the terminal planner writes. Everything runs in the page;
all it fetches is the latest TLE, and from the local server the
operations record (see Departures below).

The page has two views, switched by **Simple | Advanced** beside its
name. A browser that has not used the planner starts in Simple, and it
remembers the view you last chose. Both work on the same plan, so you can
switch at any time without losing anything.

**Simple** has what an ordinary plan needs. Click a pass on the left to
make it the uplink pass. Under a short timeline, with one lane for the
whole plan, the **ADD** buttons add an MPI run, a picture, a file downlink
or a telecommand after the pass (and the pass preamble, if the plan has
none). The plan is listed below them in the order it runs, each activity
with its time, what it does and any errors; click one to set it up on the
right. Only its main settings show there. The **more settings** button
shows the others, and says how many of them are not at their defaults.
**Checks** lists what the checks found. Beacon, ADCS and GNSS activities in
a plan you open are listed and can be edited, but adding one takes
Advanced.

**Advanced** is the whole planner, and the rest of this section describes
it. The timeline, the right-click menu (with fewer kinds), **Copy table**,
**Preview** and **Save agenda** work the same way in Simple.

On the left are this week's passes over the station: double-click one
to make it the uplink pass. In the middle is the timeline (the passes,
sunlight, the magnetic regions, and a row for each subsystem), with the
agenda, the findings and the agenda file under it. On the right are the
selected activity's fields. A red line with a NOW tag marks the
present on the timeline. When the present is outside the stretch shown,
the tag sits at that edge with an arrow pointing toward it and says how
far past the edge it is.

The browser's zoom (⌘+ and ⌘−, or Ctrl+ and Ctrl− elsewhere) makes
everything bigger or smaller, and the planner stays sharp at any zoom.
It needs a page of at least 1200 × 640 CSS pixels. Zooming in further
than that, or shrinking the window below it, draws the planner smaller
to fit instead of crowding its panels, so past that point ⌘+ changes
nothing. On a 1512 × 807 window that point is about 125%.

- **Adding an activity.** Right-click the timeline where it should go
  (on a Mac, control-click or click with two fingers) and choose it from
  the menu. It is added at that time. An MPI run added on an auroral
  crossing or the umbra snaps to it, and the menu says so.
- **Changing one.** Click its block to edit its fields, or drag the
  block to move it. Rest the pointer on a field's name for 2 s to
  see what the field means. To aim an MPI run, select it and click a
  crossing. Scrolling zooms about the pointer; a sideways swipe, or
  dragging the background, pans. `?` lists every key.
- **3D orbit** (or `O`) puts a globe in the timeline's place, with the
  satellite's track at its height over the Earth for the timeline's
  window (at least one orbit of it). The track is pale yellow in
  sunlight and violet in the umbra, with the auroral regions and the
  passes over the station in their timeline colours, each activity as
  a band from its first command to its last with its marker at its
  start, and the local time along it, the labels finer (down to every
  minute) as you zoom in. Labels that would overlap give way, the
  selected or hovered activity's last. Right-click the track and
  choose from the same menu; the activity goes at the time there
  rounded to the snap chosen above the globe: 30 s, 1, 2, 5, 10 or 30
  minutes on the clock, or half orbits, orbits or days counted from
  the uplink pass's LOS (the menu shows the time as `los+…`).
  Shift-drag an activity's marker to move it along the track, snapped
  the same way, with the globe held still; a pill by the pointer shows
  where it goes and by how much. Right-clicking a pass also offers
  to make it the uplink pass, as double-clicking it does, and the
  `‹ ›` beside **UPLINK** step to the pass before or after, moving the
  view with it. Dragging turns the globe; scrolling zooms in on what
  is under the pointer, the point of the track when it is on the
  track, else the ground. Scrolling sideways or with shift moves
  along the orbit. Beside **ORBITS**, `‹ ›` step the stretch shown an
  orbit earlier or later, and the slider sets how many orbits it shows
  (1 to 15), on from the first shown. The globe is lit for the time
  under the pointer.
  Each command is a dot on the track where it runs, once by its
  `@tssent` as on the departures board below, labelled with its time
  and name where there is room (zoom in for more) and dimmed once it
  has run. Hover a label or dot for the same tooltip as the board's
  rows; click it to select its activity. **Commands**, at the globe's
  top right, hides them.
  **Sun at left** puts the Sun straight to the left, as it stands now
  (or, when now is off the track shown, at the track's middle), with
  the line between day and night down the middle of the globe. It looks
  from over the equator, and the Earth's axis leans as it does towards
  or away from the Sun, by the Sun's declination (up to 23.4° at the
  solstices); with north straight up the Sun would sit that far off
  the left. **North up** stands the axis up again. **Axis vertical**
  keeps the Earth's axis upright in the plane of the screen: the view
  stays over the equator with north up, so a drag only spins the globe
  about its axis (and Sun at left keeps the axis upright too). **Now**
  (or `N`) turns the globe to put the satellite, where it is now, in
  the middle.
  With the pointer on a pass, a line runs from the station to the
  satellite, with the elevation drawn as an arc up from the ground
  beneath it and the azimuth as an arc round from north, both labelled
  at the station; the tooltip gives them too, with the range.
- **Departures** (or `B`) puts what was sent and what is to come in the
  timeline's place, as an airport departures board: one row per
  command, in the order they run, with the local time in split-flap
  tiles, then UTC, the command and its arguments, where it came from
  (the pass it went up in, or the activity that built it), what the
  satellite is over then (the pass over the station, a region it
  crosses, sunlight or umbra), its `@tssent`, and how long until it
  runs or since it was due. Copies of a command share its `@tssent`,
  and the firmware runs each `@tssent` once, so a command sent four
  times is one row, marked `×4`. A command with no `@tsexec` runs on
  arrival, at the uplink pass.

  Served by `web/planner/serve.sh`, the board reads the operations
  record: every agenda in rao's pass folders,
  `~/FrontierSat/Operations/yyyymmdd/hhmmLT/*agenda*.txt` (or under
  `$FRONTIERSAT_ROOT`), synced from rao, which `record.sh` gathers
  every minute. The same line sent again, as a copy or in a later
  agenda, is one row. This plan's own commands are mixed in and marked
  **DRAFT** until an agenda that carries them is in the record. **NEXT**
  marks the next command sent, and **HELD** this plan's when the checks
  hold them back. What is due sits dimmed above a red line for now:
  the record says what rao sent, not what the satellite received. An
  agenda named `*NOT_SENT*` is left out; folders that keep several
  versions of their agenda have them all read. Without the record (on
  GitHub Pages) the board shows this plan alone. The rows of one
  agenda share a faint tint, and the next agenda's rows take the other,
  so where one agenda's commands end and the next begin shows at a
  glance.

  The board keeps now in sight until you scroll, drag or pull its
  scrollbar; **Now** (or `N`) brings it back. The **PASS** arrows in
  the header step the board an uplink pass at a time. ▼ brings the
  next pass's first command to the top. ▲ goes back to the start of the
  pass in view, or to the pass before when the board is already there.
  A command from an earlier pass that runs among a later one's does not
  count as a stop. Hover a row for the
  whole command, its copies, the agenda that sent it and that
  agenda's summary. Click it to show its time on the timeline and the
  globe, and to select its activity if it has one. For a time outside
  this week the planner loads that week's orbit from the FrontierSat
  element set nearest it, from `~/FrontierSat/TLEs/` and the packet
  database's `tle` table; the header says so, and **Now** brings back
  this week. The plan's own orbit command keeps the newest set
  throughout.
- **Save agenda** downloads `YYYY-MM-DD-THHMML_agenda.txt`, the same
  file `w` saves in the terminal planner, with the plan in its `#:`
  lines. While the checks report an error its commands are held.
  **Open**, or dropping a file on the page, reads an agenda back; either
  planner opens what the other saved.
- **Copy table** puts the plan on the clipboard as a section of the
  team's Google Sheet ("Mission Operations Telecommand Scheduling
  Plan", a tab per UTC date), formatted as the team's sections are: the
  "Overpass - Noon" or "Overpass - Midnight" box, Start UTC, End UTC
  and Notes (the plan's title) on blue, the heading row, the commands,
  and the frame closed along the bottom. In the day's tab, click the
  cell in column B where the section starts and paste. There is none
  while the commands are held. In the copied section the notes wrap
  inside their cells, so none runs past the frame on the right.
- **Sheet** shows that section live, the full width of the window under
  the panels (in place of the agenda tabs), as it will look in the
  team's tab: it follows every change to the plan. The notes wrap inside
  the last column. Its own **Copy table** copies it; **Hide sheet** or
  **Hide** puts the agenda tabs back.
- **Team CSV** downloads the same sheet as a file, to import as a new
  tab (see [The files](#the-files)).
- **Preview** draws the picture to post for approval, the same one `p`
  draws; **Copy picture** puts it on the clipboard to paste into the
  Discord post, and **Download** saves it.

It knows less than the terminal planner. It has nothing from the
spacecraft itself, neither the latest beacon nor how full the queue is,
so its checks run without them. It also always holds a brick-risk
command back, which only `mission_planner`'s `DANGER` prompt can let
through.

To run it on your own computer you need Emscripten (`emcc`) and
raylib's source (`RAYLIB_SRC`, default `~/src/raylib/src`):

```bash
web/planner/build.sh    # takes the newest FrontierSat TLE from ~/FrontierSat/TLEs
web/planner/serve.sh    # then open http://localhost:8080
```

`TLE_FILE=<file>` gives `build.sh` another TLE. To publish it,
`web/planner/pages.yml` is a draft GitHub Actions workflow for GitHub
Pages: it builds the page, fetches the day's TLE from CelesTrak once a
day and deploys both, so CelesTrak sees one request a day however many
people use the page. It has not been run yet.

## Agenda review: `agenda_check`

Telecommand-list reviewer and linter. Reads a TC file (same format the
operator UI consumes via `--tc-file`) and prints it back with the
embedded `@tssent=` and `@tsexec=` unix-millisecond timestamps
converted to ISO 8601, so the operator can confirm the schedule
before keying anything on air. It also lints each telecommand against
the flight firmware's command set (see [Telecommand
linting](#telecommand-linting) below).

```text
agenda_check [--local-time] [--no-dup-check] [--no-tc-lint] [--errors-only] [--prune-dups] [--tle <file>] [<file>]
```

| Flag | Effect |
|------|--------|
| `--local-time` | Render times in the host's local timezone (default UTC). |
| `--no-dup-check` | Skip the duplicate-line audit (substitute the timestamps only). |
| `--no-tc-lint` | Skip the telecommand lint (see [Telecommand linting](#telecommand-linting)). |
| `--errors-only` | Print only the lines with lint errors (line number, command, and reason) to stdout and suppress the rest, so errors don't scroll away in a long agenda. |
| `--prune-dups` | Drop verbatim-duplicate command lines (keep the first occurrence). Prints a count of how many were pruned. |
| `--tle <file>` | (sgp4sdp4 builds only) Propagate the first satellite in `<file>` and prepend the execution date-time plus sub-satellite lat/lon/alt to each command. Leaves the command intact (raw unix-ms preserved). |

Verbatim duplicates are flagged inline with a red `DUP(line N)>`
prefix pointing at the line number of the first occurrence. Pipe
to `grep` and the plain prefix survives.

A line the linter rejects is tagged `ERROR>` and, on a terminal, the
whole line is shown in bold bright red so it can't scroll past
unnoticed; piped, the `ERROR>` tag stays as plain text. The
highlighting applies only to the normal listing — `--errors-only`
already isolates the bad lines, so it adds none there.

With `--tle`, each command line is prepended with `<iso-time>
lat=<deg> lon=<deg> alt=<km>` (in mech coords, lat one decimal,
fixed-width). Without `--tle`, the inline `@tssent=` and `@tsexec=`
timestamps are humanized in place.

Comments follow the same rule the operator UI uses (the rule lives in
one shared place, so the audit and the transmit path can't disagree).
Whole-line `#` comments are passed through verbatim. An inline trailing
comment (whitespace + `#...`) is split off the command: it is preserved
in the output, but excluded from the command count and the
duplicate/timed keys - so the same command carrying two different
comments is still flagged as a duplicate, and a `#` inside a command is
left intact.

After processing, a stderr summary lists:

```text
agenda_check: 918 commands total, 780 non-duplicate, 6 distinct timed telecommands
```

Where:

* *total* = every command line (non-comment, non-blank).
* *non-duplicate* = distinct verbatim lines. Same command at
  different times stays distinct.
* *distinct timed telecommands* = command identities (with `@tssent=`
  and `@tsexec=` values masked out) among lines that carry a timestamp.
  A `fs_list_directory_json(/,0,20)` scheduled 30 times across the
  day counts once.

`--prune-dups` returns 0 with `agenda_check: pruned N duplicate
line(s)` on stderr. The default flag mode returns 3 when duplicates
were present (so CI can gate on it). Telecommand lint errors take
precedence: the exit code is 4 when any were found.

### Telecommand linting

Every command line is checked against the flight firmware's telecommand
set before it could ever be transmitted. The command names, argument
counts, and risk levels come from a table generated from the firmware
(`scripts/gen_tcmd_spec.py`, currently tag `sat-1-rc3`), and the checks
mirror the firmware's own parser, so the verdict matches what the
satellite would do with the same bytes:

* the `CTS1+` prefix and the single terminating `!`,
* a known command name (case-sensitive),
* the parenthesised argument list with the exact argument count the
  command expects,
* the firmware length limits, and
* well-formed `@tssent=` / `@tsexec=` timestamps.

Findings come in three severities, printed to stderr as `line N:
warning|error|danger: ...`:

* **warning** - the satellite would run it, but it is worth a second
  look: a command not meant for routine flight operation (ground-only,
  high-risk, recovery/expert, or flight-testing), or a line too long for
  one radio frame. Warnings never block.
* **error** - the satellite's own parser would reject or mis-parse it:
  bad framing, an unknown name, the wrong argument count, an over-length
  line, a malformed timestamp. The line is tagged `ERROR>` (bold bright
  red on a terminal, plain text when piped) in the listing.
* **danger** - a perfectly well-formed command, one the satellite would
  accept without complaint, that is on a ground-side *brick-risk
  blacklist*. It is tagged `DANGER>` and ranks above an error, because
  the problem isn't the bytes - it's what running them does.

The blacklist is short and is the one check that does not mirror the
firmware parser; it is ground policy. Its first (and at the time of
writing only) entry is any command that names the boot-time agenda file
`default_tcmd_agenda.txt` - the file the satellite loads into its agenda
queue on every boot. Arm it with crashing commands and the spacecraft
can boot-loop forever (see the worked example under [Populating a
`--tc-file`](#populating-a---tc-file-for-auto-commanding)). The match is
on the filename substring alone, so it catches the command whichever way
it is written - `fs_write_file_str`, `fs_write_file_hex`,
`agenda_enqueue_from_file`, even `fs_delete_file` - none of which would
otherwise raise so much as a warning.

`--no-tc-lint` disables the check entirely. `--errors-only` flips the
output around: it prints just the error/danger lines (number, command,
and reason) to stdout and suppresses the echoed agenda, so the serious
findings in a long agenda don't scroll away.

The same lint gates `simple_sat_ops` startup, and the two blocking
severities have *separate* override gates so that accepting one never
silently accepts the other:

* lint **errors** refuse startup unless you pass
  `--ignore-at-your-peril-all-tc-errors`, and
* a **danger** finding refuses startup unless you pass
  `--ignore-at-your-peril-dangerous-tcmds`.

A word on what this is and isn't: the linter is a tripwire, not a
safety harness. `simple_sat_ops` is not designed to prevent you from
bricking the satellite, and it could not if it tried - it carries bytes;
it does not second-guess the mission. The blacklist catches the one
foot-gun we know the name of and makes you say "yes, really" before it
goes up. And sometimes "yes, really" is the right answer: there are
days when a satellite genuinely needs to be bricked on purpose - a
deliberate reflash, an end-of-life passivation, a recovery move that
looks destructive because it is - which is exactly why the gate is a
gate and not a wall. (We are, of course, mostly joking. Mostly.)

**Testing it - on the ground, never on the satellite.** The whole gate
is a static text check, so it is exercised entirely on the dev host with
temp files standing in for an agenda - no radio, no spacecraft. CI does
this on every push: `unit_tests/tcmd_lint_selftest.c` writes throwaway
agendas (a clean one, one that arms `default_tcmd_agenda.txt`, one with a
parse error, one with both) through the *real* linter and the *real*
gate decision (`tcmd_lint_gate_decision`, the same function
`simple_sat_ops` startup and the `A` modal call), and asserts every
override combination - including the one that matters most: passing
`--ignore-at-your-peril-all-tc-errors` alone does **not** let a brick
command through. The override only opens its own gate.

You can also rehearse the real binary end to end, safely, **when the
satellite is well outside any pass window**. Point `simple_sat_ops` at a
test `--tc-file` and launch: a `danger:` line refuses startup before the
UI even opens, and adding `--ignore-at-your-peril-dangerous-tcmds` lets
it proceed into the run so you can watch the auto-telecommand flow. With
no spacecraft in view, the LOS guard and the [TX safety
gates](#tx-safety-gates) mean nothing is keyed regardless - so it is a
free dress rehearsal of the exact path you would fly, with zero risk to
the bird. (Do it during a pass and you would be transmitting for real;
don't.)

To regenerate the command table after a firmware change, see the header
of `scripts/gen_tcmd_spec.py`; to add an entry to the brick-risk
blacklist, see `tcmd_dangerous_substrings[]` in `src/proto/tcmd_lint.c`.

## Offline analysis tools

### `gen_waterfall`

Renders a SatNOGS-style waterfall PNG from a raw int16 IQ file. No
libpng or libz dependency: DEFLATE is stored-only and the FFT is
inlined. The operator UI invokes it via `:spectrum N` and at end of
pass when an IQ sidecar exists. You can also run it directly:

```sh
gen_waterfall <iq-path> <sample-rate-hz> [<out-png>] [options]
gen_waterfall <audio.ogg> [<out-png>] [options]
```

The PNG path is an optional positional (not a flag). Useful options:
`--fft=<n>`, `--db-min=<dB>`, `--db-max=<dB>`, `--zoom-khz=<kHz>`,
`--dc-notch`, `--detrend=<mode>`, `--pdf=<path>`. It renders the **full
capture width by default**; `--zoom-khz=<kHz>` narrows the view. The
output uses a median-subtracted noise floor and a viridis palette.

A **SatNOGS `.ogg`** is accepted directly. It is FM-demodulated audio,
not IQ, and carries its own sample rate, so there is **no rate
positional** - the PNG is positional arg 2. It's rendered as an audio
spectrogram (the real signal is fed as IQ with Q=0, so the spectrum
mirrors about DC and the FSK tones appear at +/-f). Needs libsndfile.

### `rx_replay`

Plays a previously-captured `.iq` (or `.wav` FM-demoded) sidecar
through the same RX session and decode pipeline `simple_sat_ops`
uses live. Lets you re-run the decoder with different settings
(FIR, squelch, NCO) without taking a fresh capture.

```sh
rx_replay <iq-or-wav-path> [--rate=<Hz>] [--lo-shift-khz=<N>] [--viterbi] [--tle=<path>] [...]
```

(All options are `=`-form. There is no `--gain`; shift the loaded IQ
with `--lo-shift-khz=` and set the sample rate with `--rate=`.)

The input format is picked from the extension: `.iq` is headerless
int16 I/Q (the two-stage IQ decoder, `--two-pass`); `.raw` is headerless S16_LE PCM;
`.ogg` is a SatNOGS audio recording (see below); anything else is read
as a `.wav`.

A **SatNOGS `.ogg`** recording is accepted directly - no conversion
step. It is the SatNOGS ground station's FM-demodulated *audio* (the
discriminated voltages, just Vorbis-compressed), so `rx_replay` decodes
it to PCM in memory via libsndfile and runs the **FM-audio chain** -
the same code path as a `.wav`, not the IQ path. Requires the build to
have libsndfile; otherwise an `.ogg` errors with a hint.

Mind the **format difference**. The `.iq` and `.wav` sidecars that
`simple_sat_ops` writes are at this station's post-decimation rate of
**96 kHz** (the IQ is complex baseband; the WAV is mono FM-demod
audio). A SatNOGS `.ogg` is *not* in that format: it is somebody
else's recording, Vorbis-compressed, mono, at whatever rate that
ground station used - **commonly 48 kHz, but not guaranteed**, and
never 96 kHz. So `rx_replay` reads the sample rate out of the `.ogg`
header and uses that; you do **not** pass `--rate=` for an `.ogg` (and
the IQ-only `--lo-shift-khz=` does not apply). For our own `.iq`
captures `rx_replay` instead auto-detects the rate from the companion
`.wav` header, falling back to `--rate=48000` if there isn't one - so
a bare `.iq` from this station still wants `--rate=96000` if its `.wav`
is missing.

```sh
rx_replay /FrontierSat/SatNOGS/.../satnogs_<id>_<utc>.ogg
```

See [Replaying SatNOGS recordings](#replaying-satnogs-recordings).

With `WITH_SGP4SDP4` and a TLE, `rx_replay` can also re-derive
Doppler from the recorded sidecar timestamps. The TLE-based
predictions in some older `rx_replay` versions show inflated range
numbers; for new TLE / SGP4 code, model on `apps/next_in_queue.c`
and `src/orbit/prediction.c` (the known-good path).

#### Forensics report (`--forensics-report`)

For research, and for scoring decode backends across a corpus,
`rx_replay --forensics-report` writes **nothing but JSON** to stdout and
**never touches the packet database** - it is a read-only mode, so
`--update` and the curses `--ui` are refused, and any `--db=` is ignored.
The output is JSONL (one JSON object per line), so it pipes straight to
`jq` and is the natural feed for a future live/streaming consumer; pack
it into a single JSON array after the fact with `jq -s .` when you want a
list-of-dicts instead:

```sh
rx_replay capture.iq --rate=96000 --forensics-report
rx_replay satnogs_<id>_<utc>.ogg --forensics-report | jq .
rx_replay capture.iq --rate=96000 --forensics-report | jq -s .   # as an array
```

Every input produces at least one line, so nothing is silently dropped:

- A **decoded frame** is one object with the four fields requested in
  issue #39 plus the source filename:
  - `filename` - the capture path (or the `--report-filename=` value).
  - `time_in_file_ms` - when the frame's sync word starts, in
    milliseconds from the head of the file (decimal, sub-millisecond
    precision).
  - `rssi` - a **relative** signal level, not a calibrated RSSI in dBm:
    the RMS amplitude over the frame's sample span, in dBFS relative to
    int16 full scale (the same scale the live RX panel's level meter
    uses; floor `-90.0`). IQ files use the magnitude `sqrt(I^2+Q^2)`;
    audio / `.wav` / `.ogg` uses the sample value. It is meaningful for
    comparing frames from the **same IQ capture chain** (its intended use
    - decoder scoring), where amplitude tracks received power modulo
    gain/AGC. It is **not** a received-power figure for demodulated audio:
    a SatNOGS `.ogg` is FM-discriminated audio normalised close to full
    scale, so frames read near `0` dBFS regardless of how strong the pass
    was (e.g. one capture whose whole-file mean is `-2.1` dBFS reports
    `rssi` near `-2.0` on every frame). The window is also approximate -
    it spans `(payload + 36) * 8 * samples-per-bit` samples from the sync
    word, which estimates the frame's footprint rather than bounding it
    exactly. The conversion is unit-tested in
    `unit_tests/frame_rssi_selftest.c`.
  - `rs` - Reed-Solomon(255,223) result: the number of corrected bytes
    (`>= 0`), `-2` when the block was uncorrectable (the bytes are still
    recovered and reported, errors and all), or `-1` when RS was not
    applied (e.g. `--no-reed-solomon`).
  - `data_base64` - the decoded frame, base64-encoded. This is the CSP
    frame as handed to the rest of the pipeline, with the trailing CSP
    CRC-32C stripped when it validated.
- A file that **decoded nothing** still emits one `{"filename": ...}`
  object (no decode fields), so a batch consumer sees every input.
- A **failure** (unreadable file, a refused option, ...) is reported as
  `{"filename": ..., "error": "<reason>"}` rather than a stderr message,
  and the process exits non-zero. Filter with `jq 'select(.error)'` to
  find every input that didn't process.

stderr is routed to `/dev/null` in this mode, so no helper or library
text can leak onto the terminal - the JSON on stdout is the whole story.
Frames are still de-duplicated by sample position exactly as in a normal
decode, so a frame seen across overlapping windows is reported once.

`--report-filename=<name>` overrides the value of the `filename` field
(default: the input path), so a batch caller can report the original
recording's name even when `rx_replay` is decoding a temporary copy.

To run the report over every recording in a tree, `decode_passes.sh
--forensics-report` walks the root, hands each file to `rx_replay
--forensics-report`, and concatenates the JSON into one clean JSONL
stream across the whole corpus - each line's `filename` is the original
source even for an `.ogg` decoded through a temporary WAV, and the banner
and end-of-run summary go to stderr to keep stdout pure. It never reads or
writes the `.decoded` markers or the packet DB, so every file is
re-processed on each run:

```sh
decode_passes.sh --root /FrontierSat/SatNOGS --forensics-report > corpus.jsonl
```

### `decode_inspector`

Interactive raylib-backed viewer for offline IQ. Scrub through a
capture, draw boxes around bursts, watch the
decoder run stage by stage - ASM, Golay(24,12), descrambler,
Reed-Solomon, CSP - and tune the front end with the same flags
`gen_waterfall` accepts (`--zoom-khz=`, `--detrend=`, `--dc-notch`,
`--db-min=`/`--db-max=`, `--lo-shift-khz=`, ...). A `--live` mode tails
an in-flight capture. Optional; built only when raylib is installed.

Boxes you draw are written to `<iq>.boxes.csv` and, in an
`rx_replay`-compatible form, `<iq>.box_anchors.csv` - feed the latter
back with `rx_replay --anchor-csv=<iq>.box_anchors.csv` to re-decode
exactly the slice you marked.

### Replaying SatNOGS recordings

SatNOGS publishes a pass as an `.ogg` audio file - the ground station's
FM-demodulated baseband, i.e. the discriminated voltages, Vorbis-
compressed. Because it is already demodulated audio (not IQ), you run
it through the **FM-audio** path, the same one a `.wav` uses:

```sh
rx_replay /FrontierSat/SatNOGS/<date>/satnogs_<id>_<utc>.ogg
```

`rx_replay` detects the `.ogg`, decodes it to PCM in memory via
libsndfile, reads the sample rate **out of the file header**, and runs
the decoder. Add the usual flags as needed (`--bit-rate=`,
`--window-s=`, `--tle=`, `--satellite=`, ...). Three notes:

- It is a **different format** from the `.iq` / `.wav` files
  `simple_sat_ops` records here. Ours are 96 kHz (complex baseband IQ,
  or mono FM-demod audio). A SatNOGS `.ogg` is Vorbis-compressed mono
  audio at that station's rate - **commonly 48 kHz, sometimes other
  rates, never 96 kHz**. You do **not** pass `--rate=`; `rx_replay`
  takes the rate from the `.ogg` itself.
- It is **audio, not IQ** - do not pass `--iq`, and the IQ-only knobs
  (`--lo-shift-khz=`) don't apply. The discriminated audio is what the
  decoder's FM-audio chain expects.
- A clean decode still depends on the recording: a weak or off-tune
  SatNOGS pass may yield few or no frames even though the file replays
  fine.

For a visual, render the `.ogg` as an audio spectrogram (no rate arg):

```sh
gen_waterfall /FrontierSat/SatNOGS/<date>/satnogs_<id>_<utc>.ogg wf.png
```

(`decode_inspector` is IQ-native and does not yet take `.ogg` audio.)

### `beacon_detect`

Cadence-matched beacon detector for the FM-demod baseband WAV that
every pass produces. Prints candidate timestamps. Useful for
triaging "did we hear anything?" on a noisy pass without spinning
up the full decoder.

```sh
beacon_detect <wav-path> [--threshold-sigma=<k>] [--lattice-period-s=<s>] [--min-spacing-s=<s>] [--csv=<path>]
```

### `fm_preview`

Builds an audible FM-modulated WAV from a baseband WAV. Useful for
producing a "what you'd hear on a handheld" preview from a recorded
pass. Drop the output into VLC or any media player.

```sh
fm_preview --in=<baseband.wav> --out=<output.wav> [--deviation=<Hz>] [--carrier=<Hz>] [--time-stretch=<x>]
```

The input and output are `--in=`/`--out=` flags, not positional
arguments.

### `packet_query` and `packet_browser`

`packet_query` is a CLI grep over the shared SQLite packet database
(`<root>/packet_db.sqlite`, where `<root>` is `$FRONTIERSAT_ROOT` if set
and otherwise `/FrontierSat`; override the whole path with
`$SSO_PACKET_DB` or `--db=<path>`). Filter by satellite, frame type,
time range, source tool, or capture origin. `--like` matches the decoded
text and also the capture's SatNOGS observation id, so
`--like=14391496` lists every packet decoded from that observation.

For a quick lookup you can skip the options entirely and just type the
thing you're after - a bare token is a free-text search matched as a
substring across each row's text columns, its timestamp, and its ids. So
`packet_query 14391496` lists the packets from that SatNOGS observation
plus any row that mentions that number anywhere, `packet_query 2026-05-08`
lists everything received that day (and any row whose decoded text
mentions that date), and `packet_query SAFETY` finds rows whose decoded
text mentions `SAFETY`. Give several tokens and they're ANDed, so
`packet_query 2026-05-08 SAFETY` narrows to that day's `SAFETY` hits.
Bare tokens combine with the `--` filters too. Output as a table
(default), JSON, CSV, or raw bytes via `--format=table|json|csv|raw`.
The `json`, `csv`, and `raw` forms emit the **whole** payload and
decoded summary - there is no length cap, so a large packet comes out in
full. `table` is the one-line-per-frame summary view; use the other
three when you want every byte. Add `--full` to the table view to expand
each match into a complete, human-readable dump - every field (CSP
header, integrity counts, pointing geometry, capture provenance), the
decoded summary, and an offset/hex/ASCII dump of the whole payload - so
you can read a packet end to end on the terminal without switching to
`json`/`csv`/`raw`.

`packet_browser` is an ncurses TUI over the same database. Scroll
through frames, expand to inspect the raw bytes and decoded fields,
re-run the framer with different options. The detail pane shows the
full payload as a multi-line hex dump (with a `... N more bytes` note,
pointing at `packet_query --format=raw`, if it overflows the visible
rows) and wraps each decoded-body line across as many rows as it needs,
so a long `tcmd_response` is readable rather than clipped at the right
edge.

The list runs newest first and reaches every packet in the store. It
holds a thousand at a time and loads more as you scroll near either end,
so the number at the left of each row counts from the newest packet of
all, and the top bar says which rows are loaded (`rows 501-1500, more
below`, with the total once you reach the oldest). `G` goes to the oldest
packet that passes the filters and `g` back to the newest; with a type
filter or a search, `G` takes a second or so on the full store while it
counts the matches. While you are scrolled back, packets arriving from a
pass wait above the list and appear when you return to the top. Changing
a filter or the search starts again from the newest.

A telecommand response is text ended by a zero byte; the decoded display
stops at that end marker, so trailing framing/parity bytes don't show up
as a garbage tail after the message. The raw byte dump still shows
everything.

**Extended beacons** (see [Two beacons](#two-beacons-the-satellites-own-and-the-blobs))
show as their own type, `beacon_ext`, in their own colour, with all
sixty-odd of their fields named in the detail pane - the ADCS modes, the
fault flags by name, the sun sensors, the field vector and its magnitude,
the rates, and the attitude. `t` cycles to them like any other type.

Two details are worth knowing about that. The extended beacons received
before the ground station knew the packet type - which is most of them,
seventeen thousand and counting - are in the database as type `unknown`
with no decoded text, because nothing recognised a `0x20` (or, from
November 2026, a `0x21`) at the time.
This tool never writes to the database, so rather than rewrite those rows
it **decodes them as it loads them**, off their stored bytes: they are
relabelled `beacon_ext` in the list and read the same as a freshly
received one. The type filter finds them the same way, by shape rather
than by stored name, so `t` to `beacon_ext` lists every extended beacon
in the store whatever its row says.

Rows whose decode had trouble - Reed-Solomon uncorrectable, an HMAC
mismatch, or a CRC failure - are flagged with a `!` and shown in red.
Press `e` to toggle hiding those erroneous decodes from the list; the
top bar reads `errors=shown` or `errors=hidden`, and like the type and
origin filters it applies to the main list only (the command group and
file-reconstruction sub-views always show every packet). Cycle the type
filter with `t`, the capture-origin filter with `o`, and start a
search with `/`. The search substring-matches the decoded text and also
matches the capture's SatNOGS observation id, so typing an observation
number lists every packet from that observation alongside any text hits.
(In the file-reconstruction
view `e` means something different - it exports the reconstructed bytes,
described below.)

**Press `Enter` on a `tcmd_response` to see more** - it opens a
command-group sub-view, the rest of that command's lifecycle. Each
`tcmd_response` carries the originating command's `@tssent` value
(`ts_sent`, a unix-ms integer) - the satellite echoes back exactly the
`@tssent` it received - and the sub-view is built around that `ts_sent`:

* First, every `tcmd_response` packet sharing that `ts_sent`, in
  response-sequence order - the command's acknowledgement, execution
  status, and any multi-packet text result, grouped together.
* Then, the `log` and `bulk_file` packets from the *same capture run*
  received in the window just after the command (10 minutes). This second
  section is a **time heuristic, not a firmware guarantee**: the flight
  firmware (rc3) does not stamp `bulk_file`/`log` packets with the
  command's `ts_sent`, so a download's file chunks are matched by run and
  timing, not by a confirmed link. The header labels the two counts
  ("N responses, M related (...unconfirmed)").

The main-list type/origin/search filters are ignored inside the group, so
you always see the whole lifecycle regardless of the filter you were
browsing under. `Esc` / `Left` / `Backspace` step back to the list; `r`
rebuilds the group.

The header also resolves the command **text and arguments** for that
`ts_sent`. It prefers the `sent_tcmd` table - `simple_sat_ops` records
every telecommand it transmits that carries an `@tssent` (auto-telecommand
agenda runs) into that table at transmit time. If there is no row (e.g. a
command sent before the table existed), it falls back to scanning the
agenda files under the data root for `@tssent=<value>`, and otherwise
shows `(command unknown)`. Manually-composed commands carry no `@tssent`
and so are not recorded or resolved.

**Press `Enter` on a `bulk_file` packet to reconstruct the downloaded
file.** The satellite splits a file into 195-byte chunks, each tagged with
its `file_offset`, and downlinks them at 9600 baud; `packet_browser`
reassembles them in offset order into one buffer and shows any bytes it never
received as `?`. `v` cycles the view (hex / ASCII / base64) and `e` exports
the reconstructed bytes to a file. When the reassembled file is a boom-camera
image - it starts with `START_CAM:` - `c` decodes the JPEG it carries and saves
it (offered in the footer only for those files), filling any still-missing
packets with zero bytes so a viewer can show what did come down. To fold
re-downloaded packets back in first, see [`cam_reconstruct`](#cam_reconstruct)
below.

Because a single capture run can hold more than one download (a second file,
or the same file fetched again), the reconstruction is scoped to the **one
download "burst"** the selected chunk belongs to, not every `bulk_file` chunk
in the run. Starting from the chosen chunk it walks outward in time and keeps
a neighbouring chunk only while the gap between the two is consistent with the
firmware streaming the chunks between their `file_offset`s at about 4 packets
per second (the radio transmits each ~244-byte framed packet during the
firmware's ~208 ms inter-packet pacing, so the two overlap to ~250 ms/packet) -
with a generous margin for
missed packets and link fades, and capped at 30 s so a clearly separate
download isn't pulled in. The header reports the offset range, the bytes
recovered out of the file's reconstructed span (an exact per-file figure, not
a chunk ratio), the number of packets used, the burst's wall-clock span, how
many other `bulk_file` packets remain in the run (separate downloads), and -
when a matching `sent_tcmd` row exists - how long after the triggering
telecommand (`@tssent`) the download began. A download split
across a long pause, or across separate commands, reconstructs as separate
bursts; open each from one of its own chunks.

### `packet_refile`

Files the packet DB's `unknown` rows under the packet types the decoder knows
now. The decoder names a packet's type when it stores the packet. A frame it
doesn't recognize is stored as type 0, `unknown`, with no decoded text. When
the ground station learns a new type, the rows stored before that stay
`unknown`. Decoding the old recordings again doesn't change them either,
because the DB keeps the first row it stored for each payload. The extended
beacon (`0x20`, from July 2026, and `0x21`, from November) and the GNSS ring
samples (`0x30`, from August) were all stored this way until the decoder
learned them.

`packet_refile` runs the decoder's own classifier over every `unknown` row.
For each row it now recognizes, it sets what a fresh decode would store: the
type, its name, the satellite (when empty), and the decoded summary. Rows it
still can't name stay `unknown`. These include the receiver hearing our own
uplink, and frames whose type byte or anchor bytes took bit errors. Running
it again changes nothing, so run it after any update that teaches the
decoder a new packet type, on every copy of the DB. It writes in short
transactions, so a decoder writing to the same DB only waits a moment.

```sh
cp -p /FrontierSat/packet_db.sqlite /FrontierSat/packet_db.sqlite.bak   # optional backup
packet_refile --dry-run    # how many rows, by type
packet_refile              # file them
```

On 2026-10-13 it filed 58,302 of 100,071 `unknown` rows: 23,297 extended
beacons and 35,005 ring samples, in under two seconds.

### `telemetry_browser`

The beacons as curves. `packet_query` and `packet_browser` show you one
packet at a time; this shows one *quantity* over as much of the mission as
you like. It reads every beacon in the packet database - basic and
extended, live and history - and plots any of their telemetry fields against time in a stack of panels,
so a question like "was the battery colder on the passes where a solar
channel dropped out" is a matter of ticking two boxes.

```sh
telemetry_browser                                    # default database
telemetry_browser --db=/FrontierSat/packet_db.sqlite
telemetry_browser --fields=batt_v,obc_t,solar1_i     # one panel each
telemetry_browser --fields=batt_v+obc_t,pcu_in       # + shares a panel
telemetry_browser --help                             # every field, by name
```

The first time, it opens on the most recent pass with the battery
voltage, solar power in and computer temperature in three panels, which
is the one screen that says whether the satellite is well. After that it
opens on the view you quit from (see **The view is kept** below).

**Panels.** The slider above the panels (or `-` and `=`) sets how many
there are, from one to eight, and their sizes depend on that setting
alone: adding a series never reshuffles the screen. Panels hidden by
sliding the count down keep what they hold and come back when it goes up.
**Click a panel to give it the focus**; the field list then adds to and
takes from that panel. A panel holds up to six series. Those in the same
unit as the first share the **left axis**; the first series in a
different unit takes the **right axis**, with its name at the right of
the panel's heading; a third unit is refused, since it would have no
axis to read off.

**The field list** on the left is grouped by subsystem - power,
temperature, solar array, housekeeping, ADCS, attitude - and each row
shows the field's key, which is also the name `--fields` takes and the
column heading in the CSV. Fields marked **`ext`** come only from the
extended beacon, so those series exist for the stretch of the mission
where the blob has been running and stop where it was not. Fields marked
**`v5`** are the ones blob version 5 put in the old friendly message -
the reaction wheel speeds, the pointing error, the Kalman filter's
innovation and gyro bias, the ADCS's and the GNSS receiver's power, the
fifth solar channel, the time since the clock was set and the number of
distinct telecommands pending - so they start on 2026-11-03. The
innovation and gyro bias are plotted only while the ADCS is estimating in
one of its two Kalman filter modes (5 and 6), where they mean something.
Up and down
move the cursor; `space`, `enter` or a click on a row adds the field to
the focused panel or takes it out. The markers show the focused panel: a
filled square in the series' colour for a field in it, a hollow bright
one for a field in some other panel. `a` adds the cursor's whole group
to the focused panel, as far as its axes and room allow, and `n` empties
it.

**Follow mode** (`f`, marked "follow" at the top of the list) turns the
focused panel into a viewer for the list cursor: it shows just the field
under the cursor and changes the moment the cursor moves, so walking the
list with the arrows looks at every field in turn. Click another panel
to follow in that one instead; `f` again leaves the last field shown in
place.

**Time.** The axis is real time, and the live beacons arrive in clumps:
a few minutes of them per pass, then hours of nothing. So **no line is drawn
across a gap longer than five minutes** - a break in a curve is a gap in
the record, not a value - and `[` and `]` jump from one pass to the next,
which is the navigation that actually matches the data. The mouse works
as it does on `mpi_viewer`'s whereogram: **drag across the plots to zoom**
to the stretch you dragged over, shaded blue while you drag, and a **right
click** backs out of the last drag zoom, then once none are left puts the
whole record in view. A **shift-drag measures** instead: the stretch is
shaded amber and the heading reads out the times of its two ends and the
span between them. Scroll to zoom about the pointer; swipe sideways on a
trackpad, or use left and right, to pan; and **`g` puts the whole record
in view**. The heading above the panels says what
window is on screen and how wide it is; the moment under the pointer is
called out there too, with a vertical line down every panel and each
series' nearest actual reading circled, its value shown in the panel
heading in place of the unit, so values at the same moment line up down
the screen. The numbers shown are ones the
satellite really sent - the nearest sample, not an interpolation between
two.

**History beacons** (from blob version 5) fill in the orbit between
passes: the satellite stores a beacon every few seconds and sends runs of
them back with its live ones. Each is placed at the time the satellite's
own clock gave it, which can be hours before it was heard, so it carries
that clock's error - seconds, growing between time syncs - where a
live beacon is placed at its ground reception time. A history beacon
stored before the clock was ever set has no time and is left out, and so
is the history copy of a beacon that was also heard live. The passes `[`
and `]` step through are found from the live beacons alone: the history
beacons leave hardly a gap, and counted in they would run a week of passes
together into one.

Each axis of each panel scales itself to what is **in the window**, not
to the whole record. That is the point of a plot like this: you are
looking at the shape of a stretch, and a panel scaled to four months of
history would flatten a pass into a line.

**What is deliberately not plotted.** A field whose value in a given
beacon is the subsystem's marker for "no reading" is dropped rather than
drawn. There are several such markers and they are all numbers: the
blob's `-9999` and `-99999`, a dead thermistor's `32767` centidegrees,
the MPI's `-99` for "not active", `0xFFFF` for a battery-pack status it
could not read, and - the one that matters most - a **zero battery
voltage**, which is what both the firmware and the blob leave behind when
the EPS does not answer, on two beacons in three. Plotted as numbers
those would be spikes to 327 C and a battery that spends most of its life
flat. Dropped, a gap in the curve means the satellite had nothing to tell
us, which is the truth.

Frames whose decode went wrong are left out entirely: Reed-Solomon giving
up, a failed CSP CRC, or either magic field damaged. `packet_browser`
makes the opposite trade on purpose - a marginal beacon is worth showing
an operator - but a series is read as numbers, and of the basic beacons
in the current store 130 are the right length and pass their CRC while
holding noise, each of which puts a spike of twenty million degrees
through a temperature curve.

`e` writes the visible window to `telemetry.csv` in the working
directory: one row per beacon, one column per field on screen (once,
however many panels it is in), `basic`, `ext` or `history` in the second column,
and an empty cell where a field had no reading. `F5` re-reads the
database, `q` quits. Read-only on the database and safe to run while a
receiver fills it.

**The view is kept** between sessions. Quitting writes the panels and the
fields in each (hidden ones too), the focused panel, follow mode, the
list cursor, the time window and the window's size to
`~/.local/state/simple_sat_ops/telemetry_browser.state`, and the next
start opens on them. A time window that reached the newest beacon when you
quit is stretched to the newest one there is now, so the whole record
(`g`) or the latest pass takes in what has arrived since. `--fields` still
chooses the panels when you give it, with the rest of the view kept. The
file is plain `key = value` lines; delete it to start again from the
defaults.

### `cam_reconstruct`

Rebuild a boom-camera JPEG from a downloaded camera file. The satellite
sends a picture as a stream of `@IIIITTTT...` sentences, each carrying 28
image bytes at a known offset; `cam_reconstruct` lays them back in order
and writes a viewable JPEG, recovering as much of the picture as possible
when some packets never made it down. It is the standalone, scriptable twin
of `packet_browser`'s `c` key, sharing the same decode core (`cam_jpeg.c`),
and it also reports the file ranges to re-download for whatever is still
missing.

```sh
# Decode a file exported from packet_browser; writes capture.jpg alongside it
cam_reconstruct capture.bin

# Choose the output name and the gap fill byte (0x00 default, or 0xff)
cam_reconstruct capture.bin --jpg=boom_20260627.jpg --fill=ff
```

With no `--jpg`, the output name is the input with `.bin` stripped and
`.jpg` appended. The run prints how many sentences were present (and how
many arrived only partially), the recovered/missing image-byte counts and
percent, and a **re-download list**: each run of still-missing bytes,
snapped out to whole 195-byte download chunks and printed as a ready-to-send
`comms_bulk_file_downlink_start(<path>,<offset>,<len>)` telecommand.
`--chunk=` overrides the chunk size and `--file-path=` sets the on-satellite
path written into those commands. Missing packets are not an error - the
tool always writes the best image it has and exits success.

**A lost JPEG header is put back.** The first 21 sentences of a camera file
hold the JPEG header - the quantization and Huffman tables and the frame and
scan headers - and without it no decoder will open the picture. Every picture
the camera has sent has had the same 589-byte header (all 19 downloaded with
it whole, June 1 to October 22, in all three camera modes), so when a file's
own header is incomplete or damaged but what did arrive agrees with that
standard header, the decoder puts the standard one in. The run says so on a
`jpeg header :` line, and the recovered-byte counts still cover only what
actually came down. A header that mostly disagrees with the standard one is
left as it arrived.

Once those chunks come back down they land as new `bulk_file` packets in the
packet database. **`--patch=<id,id,...>` together with `--db=<packet_db.sqlite>`
folds them in**: each named `bulk_file` packet's data is laid over the
matching `?` gap at its own file offset before the JPEG is decoded and the
still-missing report is run, so a few re-fetched packets can take a partial
image the rest of the way to complete. Ids that are missing, not
`bulk_file` packets, or out of range are warned about and skipped. The
`--patch` path links SQLite and is only built when SQLite is present (like
`packet_browser`'s database views); without it the rest of the tool still
works and `--patch` explains the rebuild.

```sh
# Three re-downloaded chunks fill the last gaps in a 25 KB capture
cam_reconstruct capture.bin --db=/FrontierSat/packet_db.sqlite \
                --patch=84213,84219,84231
```

### `frontiersat_camera_viewer`

A small raylib GUI for looking at the boom-camera pictures in the packet
database. Where `cam_reconstruct` decodes one downloaded file you already have
on disk, the viewer works straight from the database and shows one row per
**picture the camera took**, merging every pass that downloaded that picture
into a single image before decoding it. That merging is the point: on the
current store it takes seven of the nine pictures to every byte recovered,
where the best single pass had left holes.

```sh
frontiersat_camera_viewer                              # default database
frontiersat_camera_viewer --db=/FrontierSat/packet_db.sqlite
frontiersat_camera_viewer --rebuild-cache              # rebuild the cached older pictures too
```

Camera packets are picked out of the `bulk_file` traffic by the camera file's
own layout rather than by timing. A camera file is `START_CAM:\n` followed by
67-byte sentences, so sentence *k* always begins at file offset 11 + 67*k*; a
packet counts as camera data when its `@` characters land on that grid and its
bytes are nearly all hex digits. Science data and JSON logs fail the hex test,
and so do the badly decoded packets whose `START_CAM:` header survived while
the body turned to mush - which the older "does it start with START_CAM"
check would have accepted.

Those packets are then split into download sessions by reception time, and
sessions of the same picture are merged. A session is also cut where the
picture's sentence count, which every sentence declares, changes: two
pictures downloaded back to back arrive with no gap between them, and before
2026-10-22 the second picture's session swallowed the first one's packets.
A single damaged packet's wrong count does not cut a session; the next packet
has to agree with it. Two sessions are the same picture when
the image-data bytes they both carry agree: different pictures disagree on
about four bytes in five, the same picture on at most one in five, its only
disagreements coming from packets Reed-Solomon could not correct. The
comparison starts at sentence 21 (file offset 1418), where the image data
begins. Every picture opens with the same JPEG tables, so two different
pictures agree byte for byte before that point. Until 2026-10-16 the viewer
compared those bytes too, which merged the Sep 1, Oct 11 09:55 and Oct 16
pictures into the Jul 23 row. The ground station's
command log settles the case content cannot - a follow-up pass that re-fetched
only the ranges the first pass missed shares no bytes at all with it, but both
commands name the same file on the satellite.

**Pictures made into JPEGs on board.** From 2026-11-17 the camera is run by a
stored blob, `blobs/camera_capture_v2.blob`, which writes each picture twice:
the `.img` file above, and the same picture as an ordinary JPEG beside it
(`camera/2026-11/2026-11-29_080016Z.jpg` next to `...080016Z.img`), with an
EXIF header naming the blob, the capture time and the attitude. From
2026-11-19 the `.jpg` is what the team downloads. Its bytes are binary, so the
sentence-layout test cannot pick its packets out, and until 2026-12-01 the
viewer showed none of these pictures. Their packets are now given to a file by
when they arrived: each goes to the newest download command in the log, of any
file, that could have sent it by then. A download begins up to a few seconds
before its `@tsexec`, because the satellite's clock runs fast, and the firmware
sends about five packets a second, so a packet further into its file than a
download just begun could have reached is the tail of the download before. The
satellite's reply to each download gives the file's length, which bounds the
offsets a packet may claim. Every download of one file is merged by its name.
Where copies of a byte disagree, the value most of the clean copies carry
wins, and where no clean copy came down, the value most of the damaged copies
carry: a packet Reed-Solomon could not correct usually has 12 to 40 of its 195
bytes wrong, but in different places in each copy. The tables after the EXIF
header are the standard header every camera picture shares, and are put back
the same way when they came down damaged. These rows read `jpeg made on board`
in the list, and the panel's `sentences` line says the same.

Of the nine pictures downloaded this way by 2026-12-01, the six that came
down whole and undamaged match, byte for byte, the SHA-256 checksum the
satellite sent with each - which corroborates the timing rule. Nov 22 07:00:49
is whole but its EXIF text came down damaged. Nov 22 07:00:03 is clean down to
about four fifths of the picture, where a block that never arrived undamaged
(file offset 21450) scrambles the rest, and a re-download of that block would
mend it. Nov 29 08:09:43 is only 58% downloaded and does not decode.

The command log (the `sent_tcmd` table) also supplies the two labels the file
itself does not carry: the satellite path, shown as the title, and **when the
picture was taken**, read off the `camera_capture` command (or
`camera_capture_v2` blob) that made it and shown in green; a `.jpg` takes the
time of the `.img` it was made from. Both are best-effort - a download commanded from another
ground station leaves the row labelled by its download time instead. The
times are when each command was set to run on board (its `@tsexec`), not when
it went up: agendas are uploaded hours ahead, and before 2026-11-01 the
viewer dated every picture from 2026-10-29 on by its upload, which put the
globe on the wrong pass and lit it for the wrong hour.

The panel under the picture reports bytes and sentences recovered, whether the
end marker arrived, the decoded JPEG size and dimensions, and the passes the
download took. A picture too badly holed to decode says so rather than showing
a broken image; `s` still saves the partial file for another decoder to try.

A picture whose first sentences never came down still shows: the decoder puts
in the standard JPEG header every camera picture shares (see `cam_reconstruct`
above), and the `jpeg` line ends `standard header` when it did. The
2026-10-22 15:44 picture over Singapore was the first to need it - no clean
copy of its first 1365 file bytes came down on either download pass. The header only
covers the tables; when image data right after it is lost too, as in the Oct
16 picture, the picture opens but is scrambled from the gap onward.

The picture zooms and moves under the mouse: scroll the wheel or pinch the
trackpad over it to zoom about the pointer, and drag it to move it around.
Zoom starts at - and will not go below - the whole picture fitted to the pane,
so scrolling back out always lands on the whole picture again, and a picture
zoomed past the pane cannot be dragged off its edge. Both go back to the whole
picture when you change picture or reload.

**Where it was taken (the globe).** Under the capture list is the same Earth
panel `mpi_viewer` carries (`utils/sat_globe.c`): NASA's Blue Marble wrapped on
a sphere and lit from where the Sun actually stood at that moment, so a picture
taken over the night side has a dark Earth under it. Five minutes of ground
track either side runs across it - a picture is taken in an instant, so unlike
an MPI recording it has no arc of its own - with a dot on the point the
satellite was over, and the sub-satellite latitude, longitude and altitude under
the disc. Drag the globe to turn it, press with two fingers and slide to turn it
about the satellite, scroll over it to zoom, and **`g` puts the view back** to
the whole Earth framed on the track. The orbit is whichever element set in the
database's own `tle` table has the epoch closest to the moment, propagated by
the same SGP4 the pass predictor uses, and the caption above the disc names it
and says how far from its epoch the picture sat.

When no `camera_capture` command is on record the capture time is not known, and
the globe falls back to **where the satellite was when the picture was first
downloaded** - a different place on a different pass. The panel's heading says
which it is showing: `Ground track at capture` or `Ground track at downlink`.

**Which way it was looking.** When the attitude is known - from the picture's own
header, or failing that from an extended beacon or the ADCS's own SD-card log
near the moment - the globe also draws **where the camera was pointed**: a pale
green ray from the satellite down to the point on the Earth the nadir face was aimed at, a cross on that point,
and two short spokes at the dot for the body's X and Y axes, which say how the
satellite was rolled about that look. The caption under the disc reads it out
on two lines - *"34 deg off nadir, 22 left"* and *"looking at 51.2 N 112.8 W
(beacon)"* - and says `looking past the limb` instead, with the ray dashed, when
the face was aimed above the horizon. The word in brackets says where the
attitude came from: `picture header`, `beacon` or `ADCS log`, the last two with
`interpolated` added when the moment fell between two records no more than two
minutes apart and the attitude was slerped between them. The header comes first
because the satellite read it as the shutter went, and when the satellite is
turning to track a target a beacon half a minute off can be tens of degrees out.
Only the JPEGs made on board since 2026-11-17 have one, and it is used only when
every byte of its text arrived and still reads as it was written. The nadir face
is the one the ADCS's nadir sensor is on, which is the boom camera itself, so at a level
attitude the ray goes straight down and the picture is of the ground below.

No ray is drawn when there is no attitude to draw: it needs a picture header, or
an extended beacon or a log record within two minutes of the moment, **and** the
ADCS to have been in an estimation mode that computes an attitude.
A beacon is only heard while the satellite is over a ground station, except the
history beacons blob version 5 and later send back, which fill in the rest of
the orbit a stretch at a time; a log covers whatever stretch the team asked the
ADCS to log, and only once its file has been downloaded. A history beacon is
placed at the moment the satellite's own clock gave it, which is usually a few
seconds off; every other beacon is placed at the moment it was heard, and a
history copy of a beacon that was also heard live is dropped. The satellite turns at a few tenths of a degree a second in
those modes, so an attitude a minute away is still worth using - the first line
adds the offset, `+45s`, whenever it was more than half a minute off, so you can
judge it. The frames the geometry works in, and the one assumption in it we have
not confirmed against flight data, are spelled out at the top of
`src/orbit/attitude.h`.

**Where the log attitudes come from.** The viewers read every ADCS SD-card log
(`ADCS/log_XXXX.TLM`) in the packet database that records the estimated-angles
frame. A downloaded chunk does not say which file it belongs to, so a log is put
back together by its content. Its first chunk holds the log's mask and its first
record's time, the records are exactly periodic, and a chunk belongs to the log
when every record time inside it falls on the log's schedule. Only chunks whose
packet CRC checked out are used, so a log whose first chunk never came down
cannot be read, and the record that finishes in a file's short last chunk is
lost. When the log also records the ADCS state frame, a record counts only if
the estimator was in a mode that computes the angles, as for a beacon; without
it, a record whose three angles all read exactly zero is taken as not
estimated. A log record's time is the ADCS's own clock, which the team sets from
the OBC's.

**What the picture covered.** With an attitude on hand, **`p` outlines the
picture on the globe**: the camera's 49 x 38 degree field of view (measured
from the Earth's limb in the 6 August picture) traced out from the satellite
along the way it was facing, to where it meets the ground. Straight down from
500 km that is a box about 460 x 350 km centred on the cross; tilted off nadir
it stretches into a keystone, the far edge much longer than the near one, and
any part of the picture that looked past the limb is left open. `p` again
turns it off. A picture with no attitude on record gets no outline, and the
status line says so - an outline projected from an assumed attitude would be a
confident box in the wrong place.

The camera frame lies on the body frame: picture right along body +X (the ram
face), picture down along body +Y, so not mirrored. This was checked against
the pictures themselves in October 2026: an antenna on the satellite's -X face
shows at the lower left of every picture, and the ground in them matches the
map turned, not flipped. That rules out a half turn or a mirror image, though
not an error of a few degrees. The **top edge is drawn heavier** and **a dot
marks the top-left corner**, so the outline shows which way the picture is
turned; the caption adds `heavy edge: picture top` while the outline is up.

**Zoom in and the dot becomes the satellite.** Past about 3x the dot fades out
and a model of FrontierSat fades in, turned the way the satellite was turned:
the 3U body with solar cells down its long faces, the MPI's entrance slit across
the ram face, the colour camera and one of the two ADCS cameras as barrels on
the nadir face, the other ADCS camera opposite them, and the composite lattice
boom stowed as a roll beside the camera - it has not been deployed, so that is
how it is drawn. The nadir face is in its own colour, so which way the satellite
is looking reads at a glance, and the faces are lit from where the Sun stood,
the same as the Earth below.

It is **not to scale** - a 34 cm satellite at the globe's own scale is a
ten-thousandth of a pixel - so it is drawn at a fixed size on screen whatever
the zoom. It is a symbol of where the satellite is and how it is turned, and it
is built in code (`utils/sat_model.c`) from the dimensions and the layout of the
team's own interactive model at <https://www.calgarytospace.ca/cts-sat-1>,
rather than imported from the CAD: that way the body axes are exact by
construction, which is the whole point of drawing it.

**Solid means measured; an outline means assumed.** With an attitude from any of
those sources the model is drawn filled. Without one, the orbit still says where the
satellite is and which way it is going, so the model is drawn in the orbit frame
- nadir down, ram forward - as a **wireframe**, with the caption `no attitude on
record here -- shown nadir-pointing, ram forward`. The two can never be mistaken
for one another, which is the point: an outline is not a claim.

The capture list takes the mouse as well as the keyboard: **scroll over it to
run through the list, and click a row to open that picture**. Scrolling is
yours, not the selection's - the list is pulled back only far enough to keep the
selected picture in view, so scrolling away to look at the rest of it stays
where you put it, and a thumb down the right edge shows where you are whenever
there is more list than room. That is the same handling `mpi_viewer`'s
experiment list has, so the two read alike.

**The list runs newest first**, the most recent picture at the top and the
oldest at the bottom, ordered by when each was taken (or, with no
`camera_capture` command on record, when it was first downloaded).

**Favourites.** `f` tags the picture on show as a favourite, and `f` again
untags it; a favourite carries a gold star in the list and after its title.
`shift-F` switches the list between every picture and **the favourites only** - the
heading then reads `Favourites`, with `3 of 14` beside it, and `Up`/`Down` step
from favourite to favourite. Untagging a picture while only the favourites are
showing drops it from the list and moves on to the next one; untagging the last
goes back to the whole list rather than leaving it empty.

**It remembers where you were.** The favourites, whether the list is showing
only them, the brightness ranges set by hand (below), and the picture last
looked at are kept in
`~/.local/state/simple_sat_ops/frontiersat_camera_viewer.state`, written each
time one of them changes, so the next run opens on the same picture with the
same list. A picture is remembered by the moment it belongs to - the same stamp
its exported JPEG is named with - not by its place in the list, so a new
picture arriving at the top moves nothing, and a favourite the open database
does not hold is kept in the file rather than forgotten.

**Two display filters: `e` equalizes the picture, `t` stretches its
colours.** One is on at a time, and the same key again goes back to the
picture as received. While one is on, its name (`histogram equalized` or
`colours stretched to full scale`) shows in gold above the picture's top right
corner. The setting stays as you move from picture to picture, and every run
opens on the pictures as received. Both change only the screen: `s` and `o`
still hand over the JPEG as received.

- **`e`, histogram equalization.** The brightness is spread so that the
  darkest level present becomes black, the brightest white, and the levels
  between take room in proportion to how many pixels hold them. The colour is
  left alone, because all three channels of a pixel move by the same amount.
  On the Aug 6 limb it brings out the cloud structure.
- **`t`, colours stretched to full scale.** Red, green and blue are each
  stretched on their own, linearly, from their darkest value to 0 and their
  brightest to 255. Because each colour gets its own stretch, a colour cast
  goes too: the pink Oct 6 picture (red 67 to 171, green 42 to 117, blue 62
  to 129) comes out with more natural colour and more contrast. Since it is
  set by the single darkest and brightest values, a few bright pixels hold
  it back. On the Sep 4 town-lights picture the lights brighten two and a half
  to four times and the dark ground stays black. `e` does worse there: 15 % of
  that picture's pixels sit at level 1, one above black, and equalizing turns
  them near white, so the compression blocks swamp the lights.

Neither shows much in a dark night-mode frame. The pictures of Sep 5, Jul 23
and Oct 11 use only 5 to 9 brightness levels between 12 and 20. Either filter
spreads those few levels across the whole range, so the JPEG's compression
blocks, a level or two apart, become large squares: grey and white with `e`,
false colours with `t`. What shows then is the compression, not the scene.

**The brightness range: `a` cycles it, `z` `x` `c` `v` set it by hand.** The
picture is drawn over a range of brightness levels: the darkest level in the
range shows as black, the brightest as white, and the levels between are spread
evenly, with anything outside the range clipped. `a` cycles through three
ranges, the same way `a` cycles the scale in `mpi_viewer`:

- **full range**, 0 to 255, the picture as received. Every run opens here.
- **autoscaled**: from the picture's 1st to its 99th percentile of brightness
  (the BT.601 luma the JPEG codes), so the darkest and brightest hundredth of
  the pixels, such as a few town lights, do not set the range.
- **set by hand**: the picture's own range, which `z` `x` `c` `v` set.

`z` and `x` lower and raise the darkest level shown, and `c` and `v` lower and
raise the brightest: one level a press, eight with shift, repeating while
held. They start from the range on show and switch to the range set by hand,
so the first press moves the picture as you see it. **Each picture keeps its
own range**, in the state file with the favourites, so it comes back when you
return to that picture, in this run or the next. A picture with no range of its
own shows its autoscale range while set by hand is selected. The range applies
on top of `e` or `t`, all three colours alike. The info panel shows the range
on show (`brightness   : 12 to 31, set by hand`), and while it is anything but
the full range it is also named in gold above the picture's top right corner.
Like the filters, it changes only the screen.

Keys: `Up`/`Down` (or `k`/`j`) change picture, `e` equalizes, `t` stretches colours, `a`
cycles the brightness range, `z`/`x` and `c`/`v` move its darkest and brightest
levels, `f` tags a favourite, `shift-F` shows the favourites only, **`o` opens the picture in the desktop's
image viewer** (Preview on macOS, the `xdg-open` default on Linux) via a copy
in the temporary directory - for a look in whatever viewer you already keep
your pictures in. `s` saves the JPEG to
the working directory as `fs_boomcam_<capture time>.jpg`, `g` resets the globe,
`p` outlines the picture on it, **`Enter` goes full screen** (below),
**`F5` re-reads the database** and rebuilds
the list, **`shift-F5` rebuilds the cached pictures too** (below), and `q`
quits. Read-only on the database and safe to run while a receiver is filling
it.

**Full screen: `Enter`.** The picture takes the whole screen by itself, with
no list, globe or info panel, on black. On macOS the menu bar and Dock are
hidden and the display stays at its own resolution. `Up`/`Down` still change
picture, and zooming, dragging,
`e`, `t`, `a`, `z` `x` `c` `v` and `f` work as in the window. Which picture it is
(its capture time and file on the satellite) shows along the bottom for a few
seconds after it comes up, and so does any key's message. While a filter or a
brightness range is on, its name stays in the top right corner. `Enter` or
`Esc` goes back to the window, at the place and size it had. Outside full
screen, `Esc` quits as before.

**Older pictures come out of a cache.** A picture taken more than a week ago
(or, with no `camera_capture` command on record, first downloaded more than a
week ago) is not put together again at every start. It is kept as built in
`~/.cache/simple_sat_ops/frontiersat_camera_viewer.cache` (under
`$XDG_CACHE_HOME` when that is set), and each start or `F5` rebuilds only the
rest. A JPEG made on board goes into the cache sooner, at the first start after
it has come down complete. Complete means it is the length the satellite
reported, and every byte came in a packet that arrived clean, except the
standard header's tables, which the viewer puts in whole anyway. No later
download can change such a picture, so its packets are not read again. A
picture whose bytes are all present, but some only from damaged packets, waits
out the week: another download could still put those bytes right. Of the 45
pictures taken in the week to 2026-12-18, 5 were complete. 38 of the other 40
lacked a clean copy of the file's first packet, which holds the EXIF block, and
for 36 that was all they lacked: from 2026-12-11 that packet came down clean in
35% of tries, against about 50% for most of the others. The rebuild reads the
packets received from a day before the cache's cutoff onwards, plus any packet
added to the database since the cache was written, whatever its time. A later
download of an old picture is not folded in by itself. The info panel says in
gold how many such downloads it has left out, for example `1 newer download of
pictures from before 2026-10-20 not shown: shift-F5 rebuilds them`. `shift-F5`,
or starting with `--rebuild-cache`, rebuilds every picture from the whole
database and writes the cache afresh. Once the cutoff is a day behind "a week
ago", a start moves it forward and rewrites the cache, so the rebuilt stretch
stays about a week long. The attitudes the globe draws keep their own cache
beside it, by the same rules. Those are single moments rather than pictures, so
a late download of old attitudes is simply added. A newly built or installed
viewer ignores the old cache and starts with a full rebuild, and deleting the
cache files is always safe. On the 2026-10-26 store a start reads 19 of the 25
pictures from the cache.

### `mpi_reconstruct`

Rebuild an MPI science-data file straight from the packet database - the MPI
counterpart to `cam_reconstruct` (boom-camera JPEGs) and `gnss_reports` (the
GNSS firehose). The MPI records science to a file on the satellite's flash;
that file is pulled to the ground with `comms_bulk_file_downlink`, and every
received chunk lands in the DB as a `bulk_file` packet tagged with its byte
offset. `mpi_reconstruct` scans those packets, reassembles each MPI download
by offset, and writes `MPI_yyyymmddThhmmss.bin` (the timestamp is the UTC
reception time of the download's first chunk) to the working directory.

```sh
# Reconstruct every MPI download in the default database into the CWD
mpi_reconstruct

# Narrow to one pass and set the on-satellite path for the re-download list
mpi_reconstruct --since=2026-07-21 --until=2026-07-22 \
                --file-path=/mpi/20260721.bin
```

It tells MPI downloads apart from camera or other bulk files by content: an
MPI file is at least 20000 bytes and carries the `0C FF FF 0C` frame sync word
repeatedly (the same heuristic the firmware's own validator uses). The chunks
that actually carry the sync word positively identify the file, so the tool
**clusters those chunks into download sessions by time** - sync-bearing chunks
more than 15 minutes apart belong to different downloads - and reconstructs one
MPI file per session. Because bulk offsets are absolute file positions, a
session that spans several passes (the usual case when early attempts drop
chunks and the operator re-commands on a later pass) is **merged into one
file** by offset, while another file pulled at a different time - a camera
capture, an ASCII log - carries no sync word, falls outside every session
window, and is never mixed in. The run prints, per file: the reception window
and packet count, the file size and where that number came from, the
recovered/missing byte counts and percent, and the offset range the received
data actually spans.

**How long the file is** decides what counts as missing, and a `bulk_file`
packet carries a byte offset but never a length. Taking the length to be the
largest offset received therefore hands the answer to whichever offset field
was worst corrupted -- one chunk of the 2026-07-21 MPI download claimed offset
2051784, which sized a 556728-byte file at 2051979 bytes and reported a
complete file as 14% recovered, with a re-download list demanding 1.5 MB that
does not exist. So the length is read out of the satellite's own log instead:

```
[A:LFS:INFO]: Bulk downlink complete. 556728 bytes (2856 packets) downlinked. File: mpi_data/2026-07-21.mpi
```

That line counts the bytes *that download* sent, so it is the file's length
only when the download started at offset 0 and was not cut short. Pairing it
with the `bulk_downlink_start_blob` line (or, when that was never decoded, with
the command in `sent_tcmd`) covers the other cases: the 2026-08-28 pull of the
same file started at 307125 and reported 249603 bytes, and the two sum to
556728 exactly. A download that sent exactly its allowance -- the ground's byte
cap, or the firmware's own 1,000,000-byte clamp, which binds even when the
whole file was asked for -- only puts a **floor** under the length, and is
reported as a minimum and never used to truncate. Whichever way the number was
arrived at, the printed line says so.

Several blobs also state the length outright in the JSON they reply with - the
download-start blob itself, the on-board MPI analysis and the file map:

```
{"action":"bulk_downlink_start_blob","file":"mpi_data/2026-07-21.mpi","file_size":556728,...
{"action":"analyze_mpi_data_v1","file":"2026-10-05_102334Z.mpi","sha256":"...","size":783449,...
```

That is the file's exact length when the blob ran, whether or not any download
ever reached the end, and it is read from every such reply whose CRC checked
out (a flipped digit in a failed one reads exactly like a real length). It is
the only statement of the length for a file none of whose downloads' "complete"
lines came down: the 2026-10-05 recording was otherwise known only as the
243165 bytes that had arrived, against a real 783449.

**Only CRC-verified packets are trusted with an offset.** A packet's offset
field is covered by the same CSP CRC32 as its data, so a packet that passed its
CRC says where it belongs and one that failed does not. The split is stark: of
the chunks belonging to the 2026-07-21 experiment, the 3522 CRC-verified ones
use exactly two offset residues mod 195 - 0 and 45, the two offsets the
downloads were commanded from - and not one lands anywhere else, while the 1796
that failed their CRC are scattered over 113 residues. So verified chunks alone
set the file's extent, are laid down first, and are the only ones that teach the
download's 195-byte offset grid.

A failed-CRC chunk is still used - it is often the only copy of those bytes -
but only to fill bytes no verified chunk claimed, and only if its offset at
least lands on the learned grid; otherwise it is **dropped and counted**, rather
than written into the middle of the file where it would read back as received
and hide the gap it displaced. Every byte a failed-CRC chunk contributes is
tracked, and both tools report the total. (A packet that failed its CRC also
still carries its 4-byte CRC32 trailer, which is not file data; that is trimmed
too.)

The **re-download list** is the fewest `comms_bulk_file_downlink_start(<path>,
<offset>,<len>)` telecommands that recover the missing data, **aligned to the
file's 195-byte packet grid**. The file is a run of 195-byte packets from offset
0, and a packet either arrived or failed its CRC, so a request always covers
whole grid packets: a missing byte pulls the one packet that contains it
(`offset = floor(byte / 195) * 195`, `len = 195`), and every request offset and
length is a multiple of 195. Consecutive needed packets are coalesced into one
command; a stretch of fully-received packets between two gaps is left alone. A
request wider than the firmware's 1,000,000-byte per-command cap
(`COMMS_bulk_file_downlink_max_allowable_total_bytes`) is tiled into
back-to-back commands. (The only non-multiple-of-195 length is the command that
reaches the file's genuinely partial last packet.) The download's own chunks may
have come from passes on several offset grids -- which is why the received data
sits off the packet grid -- but the re-download always uses the canonical grid,
so re-fetched packets line up cleanly. Feed them back into the database and
re-run to close the gaps. `--max-download=<n>` lowers the per-command cap.

`--file-path=` sets the on-satellite path written into those commands (the
ground file is offset-addressed, so it defaults to a `<file_path>`
placeholder). `--since=`/`--until=` scope which packets are considered (handy
when two different MPI files were downloaded close together - a "clean chunks
disagree" warning flags that case). `--dir=` chooses the output directory,
`--fill=` the byte left where data is still missing (`00` default, or `ff`),
and `--min-sync=` how many sync words a session needs before it counts as MPI.
Read-only on the database and safe to run while a receiver is filling it; like
`cam_reconstruct`, missing packets are reported, not an error.

### `mpi_viewer`

A small raylib GUI for looking at the MPI imagery in the packet database. Where
`mpi_reconstruct` writes one `.bin` per download burst, `mpi_viewer` shows one
row per **experiment** - one time the MPI was actually run and recorded - and
merges every download pass of that recording back into a single stream. The MPI
has been run only a handful of times this mission, so the list is short; under
it is a globe showing where the satellite was while the selected recording was
being taken.

```sh
mpi_viewer                              # default database
mpi_viewer --db=/FrontierSat/packet_db.sqlite
mpi_viewer --list                       # print what each experiment reconstructed to
mpi_viewer --rebuild-cache              # rebuild the cached older recordings too
mpi_viewer --file MPI_20260721T203957.bin   # one file from disk instead of the database
```

`--list` prints one block per experiment - the on-satellite file, how long the
recording ran, its length and where that number came from, the recovered and
missing byte counts, how much rests on packets whose CRC failed, the frame
count and how many frames were dropped for failing their own CRC, and how many
packets were set aside for a corrupted offset - then exits
without opening a window. It answers "how much of this do we actually have?"
from a terminal or over ssh, and is the same reconstruction the GUI shows.

**One file instead of the database.** `--file <path>` shows a single MPI
science-data file from disk - a `.bin` that `mpi_reconstruct` wrote, or a file
copied off the satellite - as the only experiment in the list. It is built the
same way as a recording from the database, with the same frame finding, marker
timing and frame checksums; the aux panel names the local file where it would
name the one on the satellite. The path goes after a space so the shell can
expand `~` and complete it; `--file=<path>` is refused with a hint. `F5`
re-reads the file, and the cache below is neither read nor written. The
database (the default, or `--db=`) is still read, if there is one, for the
globe's ground track and attitudes. A file does not say which bytes never
arrived - `mpi_reconstruct` fills them with zeros - so every byte counts as
received, the frames resting on the fill fail their own checksum and are
dropped, and `d` has nothing to export. Mind that `mpi_reconstruct` writes one
file per download pass, so a file of its holds only that pass's share of a
recording: the 07-21 recording's first-pass file shows 906 frames, where the
database view, which merges every pass, has 3638. For a whole recording, use
the database.

**Bench recordings.** `--file` also reads what the MPI's ground-support
equipment recorded on the bench, the `FrontierSat_<time>Z.bin` files. Each
frame there sits behind a 12-byte header of the bench's own (sync
`0A 0B 0C 0D`, a record counter, and the time it was logged in milliseconds),
and the viewer recognises a file by the header it opens on. A frame takes its
capture time from that header, so a bench recording needs none of the JSON
markers, and is not held to the satellite's download limit. The globe draws no
orbit for it, the recording having been made on the ground.

**The pixel range is commanded,** 48..112 (65 pixels) by default, and a frame
is 20 aux bytes, its pixels and a checksum, so its length goes with the range.
Every frame names its first and last pixel in aux bytes 16 and 17, and the
viewer takes a recording's frame length from what most of its frames say (a
bench file's from the spacing of its records), then draws the image and the
whereogram that many pixels high. `--list` prints the range on a `pixels`
line. Among the 2025 bench files are 65-, 133- (0..132) and 16-pixel (70..85)
recordings; every recording from the satellite so far is 65. The bench files
from instrument firmware 13, March to mid-May 2025, use an older frame layout
whose frames fail their own checksum, and are refused with a message saying so.
With 133 pixels an image is 133 rows high, so `s` (zoom) is how to fit it on
screen.

**The list runs newest first**, the most recent recording at the top. Each row
carries the recording's **duration in minutes**, right-justified on the date
line - the span from the `mpi_start` marker to the last marker inside the
recording window, which is how long the MPI actually ran rather than how long it
was commanded for.

**Favourites.** `t` tags the experiment on show as a favourite, and `t` again
untags it; a favourite carries a gold star in the list and beside its name in
the aux panel. `shift-T` switches the list between every experiment and **the
favourites only** - the heading then reads `Favourites`, with `2 of 5` beside
it, and `Up`/`Down` step from favourite to favourite. Untagging one while only
the favourites are showing drops it from the list and moves on to the next;
untagging the last goes back to the whole list rather than leaving it empty.
These are `t` and `shift-T` rather than the `f` and `shift-F` that
`frontiersat_camera_viewer` uses, since here `f` already sets the frames per sweep.

The grouping and the timing both come from JSON markers the flight firmware
writes into each science file: a `{"mpi_start":...,"timestamp_ms":N}` header at
the start of the recording and a `{"uptime_ms":...,"timestamp_ms":N}` footer
after every 20 KB buffer it flushes. Those markers survive into the `bulk_file`
packets. The viewer clusters download bursts into experiments by the embedded
`timestamp_ms` (all markers of one recording fall within its <=15-minute run),
then reassembles every contributing burst by absolute file offset - which also
deletes duplicates, since a byte range re-downloaded on a later pass just
overwrites the same offsets. Recordings made within an hour of each other are
told apart by the command log: each marker belongs to the last
`mpi_enable_active_mode` to have run before it. The three runs of 2026-09-17,
65 s apart, are the case so far; they used to be pieced together as one. Markers are
downlinked bytes like any other, so a bit-flipped timestamp is rejected (it must
fall in a sane range and cannot post-date the newest packet), and the true start
is voted from the many clean markers rather than trusted from one.

Each frame's **capture time** (not its download time) is read off an
offset-to-time curve built from the markers: a footer's `timestamp_ms` is when
that 20 KB block finished filling on the satellite, so a frame's time is
interpolated by its byte position between the surrounding footers. A footer whose
timestamp was lost but whose `uptime_ms` arrived gets its time back from that,
since the two differ by the same amount throughout a recording. An image's time is
the time of its first frame, shown in green above the picture.

The 20 KB flush is not frame-aligned, so once per ~20 KB (roughly one frame in
134) a footer is written into the middle of a frame. The firmware still writes
the whole frame either side of it, so the viewer cuts the footer out and joins
the two halves, and the frame is kept. The frame's own CRC-16 is the check: a
joined frame that fails it is dropped. That happens when the firmware lost data
at that flush (the frame counter jumps across the footer) and for the last frame
of a recording, which the stop cuts short. `--list` reports how many frames were
rejoined, kept and dropped for each experiment.

Every other frame is held to its CRC-16 too, and **a frame that fails it is not
drawn**, in the image or the whereogram. Most of those sit beside a downlink
packet that never came down, so part of the frame reads as zeros; the rest
carry bytes from a packet whose CSP CRC failed. Drawn, they were one-column
streaks through the whereogram and image columns standing hundreds to tens of
thousands of DN off their neighbours - 55 of the 1266 frames of the 2026-10-20
19:21 recording, which was then 72% downloaded. The ones beside a hole come
back when the hole is filled, which the `d` re-download export already asks
for.

**What the picture's axes are.** Up the image is the 65 CCD pixels, the
direction the ions arrived from. Across it is the inner-dome bias in the order
the sweep was flown: 0 V at the far left, then increasingly negative bias to the
right, most negative (setpoint 4095) next to last. Left to right is therefore
also earliest to latest, the same direction as the whereogram below, so an image
reads as the stretch of whereogram its playback head is sitting on rather than
as a mirror of it. One sweep of that bias is one image: 16 frames in 16 columns,
one for each. The dome sits at 0 V for two frames running, straddling the turn
of the sweep. The second of those two is the instrument's background: it keeps that frame's
counts as its no-ion-signal reference and takes them off every frame that
follows, until it estimates again - **every 256 frames, or 16 images, by
default, and not once per sweep**. So one image in 16 has its first frame come
down raw, being the background itself: around 20700 DN where the rest of the
sweep reads about 2010, and one of the bright vertical stripes running through
the whereogram. In the other 15 images that same first frame is the 0 V dwell
with the last estimate already taken off it, and reads no differently from the
rest of the sweep. The far-right column is the
other frame of the dwell: 0 V read again with the background taken off it, which
is the residue the subtraction leaves. Because every frame of the sweep is
drawn, consecutive images tile the recording with nothing left over.

**Which image a frame goes in** comes from its frame counter (aux bytes 4-5),
which steps by exactly one a frame. A frame's counter less its column is the
counter of its sweep's first frame, the same for every frame of the sweep, so
each frame finds its own image whichever of its neighbours came down, and an
image with a hole in the download beside it just has columns missing. Until
2026-10-21 a new image began only at the frame that starts a sweep, so when
that one frame was missing the next sweep - or ten of them, across a download
hole - ran on into the image before and was drawn over its columns, which read
as large jumps between neighbouring columns. A counter that steps back starts a
new image too: the instrument starts counting again from zero when it
restarts, which eight of the first thirteen recordings do once, near the start,
so no image takes frames from both sides of the restart.

Note that a frame's pixels and its aux fields are one frame apart: the pixels
were integrated during the previous frame's slot, while the aux is stamped when
the frame is packed, by which time the dome has already been commanded to the
next setpoint. The viewer places a frame by the target voltage the frame before
it reported, which is why the raw 0 V frame lands at the left edge even though
its own aux reads 57343. The aux panel shows that frame's aux as it was sent, so
its `dome target V` is one setpoint ahead of the column it is drawn in.

**Dome voltage per frame.** Between the image and the aux panel is a table of
the dome voltage each frame of the image was taken at, one row per column:
frame 1 at the top is the image's left column, frame N at the bottom its right.
`set` is the commanded setpoint (aux bytes 11-12) and `meas` the instrument's
own measurement of the dome voltage (aux bytes 14-15), both in raw counts.
Both come from the frame before the one in the column, by the same one-frame
lag that places the frame, so each row is the voltage that column's pixels were
integrated at; a column with no frame reads `--`. On the July and August
recordings `meas` sits at about 3953 in both 0 V columns and about 3921 at every
negative setpoint from 57343 down to 4095: it tells 0 V from not-0 V but does
not follow the sweep. On the bench in May 2025 it did, about 246 counts a step,
from 435 at setpoint 4095 to 3640 at 57343, and about 3960 at 0 V - so in
flight it reads close to its 0 V level at every setpoint.

**Frame by frame (`shift-Left`/`shift-Right`, `F2`).** `shift-Right` and
`shift-Left` step one frame - one column - at a time instead of one image,
running on into the next image past the last column, and `shift-Space` plays
that way, the `,`/`.` speed then counting frames a second instead of images.
`F2` turns fine stepping on, so the arrows and `Space` go a frame at a time
without `Shift`. The frame you are on stands out: every other column of the
image is dimmed, a caret over the image marks its column, its row in the
dome-voltage table is lit, the title reads `frame n / N`, and the time, the
globe's dot and the aux panel are that frame's own. The steps go through
columns rather than only the frames that came down, so playback keeps the
recording's pace and a missing frame takes its turn as an empty column (the
aux panel says `no frame in this column`). With fine stepping off, a plain
arrow or `Space` goes back to whole images.

**Cleaned imagery (`b`).** The MPI subtracts a background of its own in the
FPGA, and `b` undoes that and puts a better one in its place, for the image and
the whereogram together. `b` turns it on and off; **`shift-B`, while it is on,
moves between the steps** - stopping after step 1 or step 2 rather than running
all three - so you can see what each step did rather than only the end of it.
With cleaning off there is no step to pick and `shift-B` does nothing. Turning
cleaning back on returns to whichever step you left it showing. What arrives
from the instrument is
`raw - background + 2000`: it keeps a 0 V frame as its no-ion-signal background,
takes those counts off every frame that follows, and lands the result on a fixed
~2000 DN offset. The frame it kept is sent as measured.

First, every frame gets its range's background estimate added back on **and the
2000 DN offset taken off**, which leaves the raw counts. The viewer finds those
estimate frames itself - a 0 V frame standing well above the level the frames
after it sit at - and then makes the cadence confirm them, since a frame can
read high for other reasons: it takes the interval to be the median spacing of
the candidates and keeps only the beat most of them share. On the 2026-07-21
recording that finds 14, at counters 73, 329, 585 ... 3401, exactly 256 apart,
and rejects an impostor at counter 2425. With this done the whereogram's bright
stripes go - the frame the instrument kept was raw counts already, and now so is
everything else - and the recording sits at close to one level, stepping between
one 256-frame range and the next where a range's own estimate had drifted by the
end of it.

Second, every frame is detrended across its own strip. A straight line is fitted
by least squares through its **first two and last two pixels (indexes 0, 1, 63
and 64)** and subtracted from the strip pixel by pixel, in floating point, with
the 2000 DN offset put back on. Because a least-squares fit with an intercept
leaves its residuals summing to zero, those four pixels average 2000 again, so
no frame sits at a level of its own: the 256-frame block shifts go with the
levels they were riding on, and a tilt across the strip goes with them.

Third, a local background is taken off again and the 2000 DN put back. The
first frame of an image is the 0 V dwell read back, so by construction it holds
no ion signal. The viewer combines those first frames over the **N images
centred on the current one** (5 by default; `n` cycles 1, 3, 5, 7, 9, and the
window is clipped where it runs off either end of the recording) and subtracts
the result, pixel by pixel, from every frame of the image.

Only frames fit to stand as a sample go into that window: every byte of them
arrived and **the frame's own CCITT CRC-16 checks out** (for a frame with a
JSON footer cut out of it, over the joined bytes). That CRC is the instrument's own word on the frame and covers
exactly the bytes being read, which the CSP CRC32 on a packet does not - a frame
is assembled from whatever packets its bytes happened to land in. Across the
08-09 recording it catches 127 bad frames where the packet CRC flagged only 71.
An image whose first frame fails any of that contributes nothing, and **the
estimate is normalised by however many survive** - four samples divided by four,
not by five. On that recording it rejects 3 of 558 candidate samples (2 for CRC,
1 for a missing byte) and leaves 5 windows one sample short; the 07-21 recording
is fully recovered and loses none.

`e` switches the combination between **median** (the default) and **mean**.
The median measures better on both recordings. Scoring each frame by how far its
own level sits from the 2000 DN it should land on, the median leaves 24 and
21 DN across ordinary images where the mean leaves 59 and 34; and on the one
image per range whose first frame *is* the estimate - whose window therefore
straddles a change of level - the median leaves 55 and 31 DN against the mean's
128 and 96. That is the median returning the level the middle image is on where
the mean returns a blend of the two. The mean is worth having when every value
in the window really is the same quantity, and being able to put the two side by
side is how the above was measured. The estimate and the subtraction are both
done in floating point.

What comes out has the same form the instrument sends, `raw - background + 2000`,
and differs only in the background being one measured a few images away rather
than one up to 255 frames stale. Measured on the two-step pipeline, before the
edge detrending was added, **99.1% and 99.8% of frames** on the two recordings
landed within 200 DN of 2000, with a tail out to a few hundred where ions were
rammed in, and the sunlight depressions and beams survive intact. Because a
cleaned count is on the same scale as a raw one, the same DN window serves both
modes and toggling does not move the scale under you.

The aux panel reports how many estimates were found, how far apart they ran, how
many images yielded a usable sample and how many windows came up short, and how
many frames came before the first estimate. Those frames precede any estimate,
so step 1 has nothing to add back for them and does not show them; from step 2
on they are detrended onto the same footing as the rest and are shown.

**Night reference background (`shift-K`).** The inner dome does not sweep in flight -
its monitor reads the same at every setpoint - so the MPI is a fixed-voltage
analyser, and both the instrument's subtraction and steps 2 and 3 work against
it: the instrument's background is a frame taken every 256, ions and all, so a
steady ion signal subtracts itself away. **`shift-K` puts a background measured in
the dark in place of steps 2 and 3**, one for each integration period the MPI has
flown at, each frame taking the one for its own period. `shift-K` turns cleaning
on if it was off, and `shift-B` then moves between step 1 and the reference.

**At integration period 1000** (since 2026-10-21) the background is measured on
frames on the night side, in the Earth's shadow, with the MPI face at least 80°
off ram by the nearest ADCS attitude (within 10 s). They come from the
2026-11-05 19:57 recording, flown backward (yaw 180), and the 2026-11-06 18:01
one, pitched -90, over through 180 and on to +90; 4337 frames qualify.

Within a recording the dark pattern across the strip holds to 2-11 DN over each
30 s (one pixel of one frame scatters by 40 DN), but it drifts with the aux
temperature reading: 15 DN rms across 2026-11-05 and 72 DN between the two
nights, which sat about 1400 counts apart. So **the reference is the mean pattern
plus a straight line in temperature, pixel by pixel**. Every 30 s of both nights
sits within 13 DN of it, against 16-53 DN off a plain average of the two, and
fitted on the warmer frames alone it predicts the colder third of 2026-11-05 to
8-24 DN. The level of the whole strip behaves differently. It **jumps by up to
600 DN at every background estimate the instrument takes**, the same at every
pixel, while the instrument's own output does not jump - an offset of the
instrument's, not anything on the sky - so each 256-frame range is matched to the
one before it over the 10 frames either side of the estimate between them. And it
drifts down about 0.04 DN a frame from when the instrument last started (the
frame counter), the same on both nights although the temperature reading climbed
three times faster on one of them; that slope is part of the reference. The
recording as a whole is set so that its median frame's ten pixels at each end
sit at 2000 DN, on the same scale as the other modes.

**At integration period 260** (every recording before 2026-10-21, and those of
2026-10-22, -29 and -30) the dark pattern is nearly the same: every night
recording at 260 matches the 1000 background's pattern with a gain of 0.98-1.00,
so it is an offset the CCD carries rather than dark current that grows with the
exposure. What differs is 16-29 DN pixel to pixel and an 8-16 DN ramp across the
strip, the same in every recording, and worth taking out. Only one recording at
260 meets the rule above (2026-10-22, flown with roll 90), and on its own it
predicts the colder nights badly (8-92 DN). So **the 260 background takes every
frame at 260 in the Earth's shadow, whatever the attitude**, from the twelve night
recordings: 21047 frames, temperatures 370-2850. That lets ram-facing frames in;
the case for it is that none of those nights shows ions - each sits off the 1000
pattern by the same small ramp and no more, where the ions of 2026-11-14 stand
135 DN above it - and that, fitted without one night, it predicts that night to
5-16 DN, as well as the 1000 background does its own.

Either background is measured only on frames undone with their own range's
estimate. Two of the 260 nights had lost some estimates (7% of 2026-10-22 and
20% of 2026-10-05 10:23), and those ranges, undone with the estimate before,
carried 30-43 DN of stripes that put the 260 background 67 DN off its own worst
30 s; left out, it is 24.

The reference also **puts back the frames ahead of the first estimate**, which
the local cleaning cannot: the instrument took a background off them that it
never sent, and the frames either side of the first one it did send give it
back. On 2026-11-14 that is the first 23 s, the only stretch of that recording
facing ram. **Ranges whose own estimate was lost** are put back the same way:
the instrument takes one every 256 frames, so the counter says where each lost
one fell, and the frames either side of that spot give it back. Frames from
before an instrument restart (the counter behind the range's estimate), frames
more than one range ahead of the first estimate, and ranges beyond a hole with
nothing on one side to match stay hidden.

Both backgrounds cover pixels 48..112. A frame at a pixel range or integration
period with no background is left uncleaned, and `shift-K` or `b` says which it was -
"this recording's integration period is 260; the night reference has backgrounds
for 1000 only", say. The temperature reading is signed (the coldest recordings
read below zero, which unsigned came back as 65000 and up) and is not a plain
thermometer - it jumps at an instrument restart, by +550 counts on 2026-11-06 and
-1400 on 2026-10-28 - so a frame outside its background's range is cleaned on an
extrapolation: the aux panel names the period, the range and how far the worst
30 s sat off the fit, and turns amber on such a frame. The startup lines print
the same for each background, with its level drift.

**The time ruler (shift-drag the whereogram).** A press on the whereogram jumps
to the image at that moment in the recording. With shift held, dragging then
scrubs, and while the button is down the drag is also a ruler: the stretch between where the press
landed and where the pointer is now is marked on the panel, and the times of its
two ends are read out above it in UTC with the span between them
(`06:33:41.2 to 06:35:07.8 UTC   1 m 26.6 s`). It measures the recording rather
than the screen - the ends are the capture times of the frames nearest those two
bytes - so a stretch that never came down costs no time, just as it takes up no
columns. The readout needs times on both ends; frames whose capture time never
came down are passed over rather than answered with, and if no frame of the
recording carries one the band is drawn without a label.

**Plots under the whereogram (`p`).** Time series on the whereogram's own
horizontal axis - the same stretch of the file, zoomed with it, with the
playback head a faint upright through them. The first strip is each frame's
**first moment** across its strip, in pixels from the middle:
sum C_y (y - 32) / sum C_y, where y is the pixel's row in the whereogram
(0 at the bottom) and C_y = max(counts - threshold, 0). The counts are whatever the
whereogram shows, raw or cleaned; the threshold starts at 2000 DN, the pedestal
both sit on, and `[`/`]` move it. A frame with nothing above the threshold has
no moment and no dot. The strip is drawn the usual way up, larger values higher,
so a spot that moves up the whereogram moves up the strip too: the strip's first
pixel is the bottom row of the whereogram and of the image alike. (Until
2026-12-11 it was the top row, and the strip and the whereogram ran opposite
ways.) The strip spans a fixed ±10 px to start;
**the wheel over the strip zooms that range** in and out about the value under
the pointer, which stays under it, and a right click on it puts ±10 about zero
back. When an extended beacon or an
ADCS SD-card log record falls within the recording (or two minutes either side),
three more strips show the **roll, pitch and yaw**, a dot at each record and a
line between records two minutes apart or less. Those are scaled to what they
show; every strip has its range at the right-hand end, and the UTC times of the
stretch's two ends are under the last one. The whereogram keeps its width and gives up a
third of its height to make room; in a window too short for them a line says so.
**`h` hides the aux panel**, and the whereogram and the plots move up into the
room it leaves.
On the 2026-11-14 08:33 run, whose SD-card log covers it end to end (every
10 s, 08:33:27 to 08:42:17), the moment cleaned with `shift-K` holds near +4.8 px
while the face is pitched down to -86 deg, and falls as it pitches up.

**Where it was (the globe).** Under the experiment list is the Earth: NASA's
Blue Marble wrapped on a sphere and lit from where the Sun actually stood while
the MPI was recording, so the part of a pass flown in darkness is drawn dark,
with a soft terminator a few degrees wide rather than a hard line. Across it
runs the satellite's **ground track from the recording's first marker to its
last**, and a dot marks the point it was over when the image on screen was
taken - so scrubbing the whereogram walks the dot along the track. Stretches of
track round the far side of the globe are drawn faintly rather than dropped, so
a pass that goes over the horizon still reads as one arc. Under the disc is the
sub-satellite latitude, longitude and altitude for the image being shown.

**Which way it was facing.** When an extended beacon or an ADCS SD-card log
record within two minutes of the moment under the playback head carries an
attitude, the globe also draws it: a pale green ray from the satellite to the
point on the Earth the nadir face was aimed at, a cross on that point, and short
spokes for the body's X and Y axes. The caption under the disc reads *"12 deg
off nadir, 4 right"* and *"looking at 50.9 N 114.3 W (ADCS log)"*, or says the
look went past the limb; the word in brackets names the source. Because the head
moves through the recording, the ray moves with it - which is how you see
whether the satellite held its attitude across the sweep or was still turning.

The MPI is run out of sight of the ground stations, so a live beacon almost
never falls within two minutes of a recording. From 2026-11-03 the history
beacons of blob version 5 and later fill that in once they come down, and
version 6 (from 2026-11-30) stores one every 1.5 s while the MPI is sensing and
sends those back first: the runs of Nov 5, 6, 12, 14, 29, Dec 1 and Dec 4 all
have an attitude from them. Before November, **an SD-card log spanning the
recording is the only way to get its attitude**; the 2026-10-05 10:23 run has
one, the team's 08:01-10:30 UTC log, every 10 s. A log still gives a record
every second, and covers a run whose history beacons have not come down. For
runs where that matters, have the agenda start a log a minute before
the run and stop it a minute after, then download it; a mask with the estimated
angles, estimated rates, ADCS state, measured field and model field
(`00 02 00 58 08 00 00 00 00 00`) at one record a second is about 6.5 KB for a
3-minute window. How the viewer reads the logs is described under
[`frontiersat_camera_viewer`](#frontiersat_camera_viewer).

Zoomed past about 3x the dot becomes a model of FrontierSat, turned the way the
satellite was turned; for an MPI recording the face to watch is the **ram face**,
since that is where the instrument's entrance slit is, and the model marks it.
The model, what it is and is not, and the difference between a solid one and a
wireframe, are described under
[`frontiersat_camera_viewer`](#frontiersat_camera_viewer); `src/orbit/attitude.h`
has the frames it all works in.

**Drag the globe to turn it; scroll (or pinch) over it to zoom**, up to 16x. An
ordinary drag turns the globe about its own middle, which is the plain way to
look around.

A drag moves the surface under the cursor about a pixel for a pixel at zoom 1,
and reaches further the further in you are zoomed - four times as far at 16x,
where the panel spans only eight degrees of arc and a one-for-one drag would
take fifteen of them to cross the disc. It also drags the same speed sideways as
up and down, which it did not always: turning a globe about its own axis moves
the surface under the cursor by only the cosine of the latitude, so the view
used to crawl sideways at a third speed at 70 degrees and a sixth at 80. That is
most of where this satellite's ground track goes, so the cosine is divided back
out (floored near the poles, where turning the globe about its axis moves
nothing under the cursor at all and no compensation can help).

**Press with two fingers and slide and it turns about the satellite instead.**
On a Mac trackpad that gesture is the secondary click, so it arrives as a
right-button drag and the globe treats it as the orbit: the dot keeps its exact
place on screen and the Earth swings around it, the disc sliding within the
panel to make room. Because the drag starts with the dot somewhere on the panel,
the satellite cannot be turned out of sight this way. **Zooming holds the dot
the same way**, so scrolling closes in on the satellite rather than on whatever
the middle of the disc happened to be. **`g` puts the view back** to the whole
Earth framed on the whole track, which is the way out of having turned or zoomed
to somewhere unhelpful.

The view opens facing the middle of the track, and is framed there again
whenever you change experiment - though the zoom carries over, since re-framing
should not undo how far in you had gone. **Where you left the globe is
remembered between sessions**: which way it faces, how far in, and where the
disc sits are all written to the state file and come back at startup. That view
belongs to the experiment it was saved for, so opening on a different one
(or on a database that no longer holds it) frames that one's own track instead
of restoring an orientation that means nothing for it.

The orbit comes out of **the packet database's own `tle` table** - whichever
element set for FrontierSat (NORAD 69015) has the epoch closest to the middle of
the recording - and is propagated by the same SGP4 the pass predictor uses. The
caption above the disc names that element set and says how far the recording sat
from its epoch (`TLE 69015  2026-08-09 05:52  +0.7 h`), which is what says how
much to trust the track: an element set hours old is good to well under a pixel
here, one days old less so. If the database holds no TLE for the object the
globe still draws, lit and turnable, with no track on it and the caption saying
so.

The map is `assets/nasa_blue_marble_2048.png`, looked for the same places as the
bundled font; without it the globe falls back to a plain blue sphere and the
track and lighting still work. The disc is ray-cast on the CPU rather than drawn
as a 3D model, coarse while you are turning it and at the screen's own
resolution once it settles.

**Sharper zoomed in.** The 2048-pixel map has just the detail the whole-Earth
view needs; zoomed in, each of its pixels is a blocky 20 km square. Run
`scripts/fetch_globe_tiles.sh` once and the globe switches, as you zoom, to the
same Blue Marble at up to 21600 x 10800 (about 1.9 km to the pixel), so the
colours carry straight on and only the detail changes. The script downloads
NASA's 182 MB TIFF, cuts it into square JPEG tiles at four sizes, and puts them
in `~/.local/share/simple_sat_ops/globe_tiles/` (or under `$XDG_DATA_HOME`),
where both viewers look; it needs `curl` and ImageMagick. Only the tiles the
view needs are read, as it needs them, and at most 110 MB of them are held at
once. Without the tiles the viewer says so on the terminal at startup and the
globe stays at the 2048-pixel map however far in you go.

**What it remembers between sessions.** On exit the viewer writes
`~/.local/state/simple_sat_ops/mpi_viewer.state` - which experiment was open,
where the playhead sat in it (and the frame it was on, stepping a frame at a
time, and whether fine stepping was on), the favourites and whether the list shows only
them, the cleaning stage and its window and estimator, whether the night reference is on, the colour map, the colour scale and its manual DN window, the playback speed,
the frames-per-sweep override, the zoom, the globe's view (where it faces, its
zoom and where the disc sits), and the size and place of the window -
and reads it back at startup, printing a line naming what it resumed. The
favourites are also written the moment they change, so a window that is killed
rather than closed still keeps them. The open experiment and the favourites are
matched by start time, so a new experiment arriving at the top of the list moves
nothing, a favourite this database does not hold stays in the file, and a
database that no longer holds the open experiment opens on the newest one with
the view settings still restored.

**Each recording keeps its own look.** Change the colour map, the colour scale
or its manual DN window, the zoom, the frames-per-sweep override or anything
about the cleaning (on or off, the step, the window, median or mean, the night
reference) while a recording is on show, and that recording keeps all of them:
going back to it, in this session or the next, brings them back. A bench file at
133 pixels and a flight recording cleaned against the night reference want
different DN windows, and each now holds its own. A recording that keeps none
opens with whatever the one you were looking at before it was shown with, so a new colour map or the
night reference still carries on down the list until you change something on a
recording. Only changing a setting gives a recording its own: stepping through
the list with `Up`/`Down` leaves the ones you only passed over as they were. A
recording whose cleaning cannot be applied this session (the night reference
needs the DB, say) opens uncleaned but keeps asking for it. Playback speed, fine
stepping, the globe and the window stay one setting for the whole viewer. The
recordings are kept by start time, one `recording = ` line each at the foot of
the state file.

The state file is plain
`key = value` text: edit it by hand, or delete it to come back up on the
defaults. Every value is range-checked on the way in, and a key the file does
not carry keeps its built-in default, so a file written by another build is
still worth reading.

**`F1` shows every key** in a dialog over the window; `F1` or `Esc` closes it
(`Esc` quits the viewer only while the dialog is closed). The keys keep working
behind it, the mouse does not. The line along the foot of the window names only
the few keys used most.

Keys: `Up`/`Down` (or `k`/`j`) change experiment, `Left`/`Right` scrub images (or click the
whereogram to jump, drag across it to zoom to that stretch, right-click to walk
the zoom back out, shift-drag to scrub and rule off the time it spans, and
scroll over it to zoom about the playback head), `Space` plays/pauses,
`shift-Left`/`shift-Right` step a frame at a time and `shift-Space` plays that
way, `F2` turns fine stepping on for the plain keys, `,`/`.`
set the playback speed, `f` cycles frames-per-image (auto/8/16), `s` zoom, `a` cycles the colour scale (auto-image / auto-experiment
/ manual), `r` resets it to auto-image, `z`/`x` and `c`/`v` move the manual DN
window (hold `Shift` for coarse steps), `m` cycles the colour map, `b` toggles
the cleaned imagery and `shift-B` moves between its steps, `shift-K` switches it to
the night reference background, `n` sets how many
images its background is taken over and `e` switches that between median and
mean, `p` turns the plots under the whereogram on and off and `[`/`]` move the
first moment's threshold (50 DN a press, 500 with `Shift`), the wheel over the
moment strip zooms its range (right click: back to ±10 px), `h` hides the aux
panel,
`t` tags a favourite and `shift-T` shows the favourites only,
`d` writes
the re-download
telecommands (below), **`F5` re-reads the database** (or the file, with
`--file`) and rebuilds the
list (keeping your selection and view settings), **`shift-F5` rebuilds the
cached recordings too** (below), and `q` quits.
The experiment list scrolls with the wheel and a row can be clicked to select
it; dragging the globe below it turns it, `g` puts its view back to the whole
Earth, and scrolling over the globe zooms it rather than scrolling the list.
Read-only on the database and safe to run while a receiver is filling it.

**Older recordings come out of a cache.** A recording that started more than a
week ago is not put together again at every start. It is kept as built in
`~/.cache/simple_sat_ops/mpi_viewer.cache` (under `$XDG_CACHE_HOME` when that
is set), and each start or `F5` rebuilds only the rest. It reads the packets
received from a day before the cache's cutoff onwards, plus any packet added
to the database since the cache was written, whatever its time. A later
download of an old recording, such as a re-download of its holes from a `d`
export, is not folded in by itself. A gold line above the help footer says
how many such downloads it has left out, for example `1 newer download of
recordings from before 2026-10-20 not shown: shift-F5 rebuilds them`.
`shift-F5`, or starting with `--rebuild-cache` (which `--list` honours too),
rebuilds every recording from the whole database and writes the cache
afresh. Once the cutoff is a day behind "a week ago", a start moves it
forward and rewrites the cache, so the rebuilt stretch stays about a week
long. The attitudes keep their own cache beside it, by the same rules. Those
are single moments rather than recordings, so a late download of old
attitudes is simply added. A newly built or installed viewer ignores the old
cache and starts with a full rebuild, and deleting the cache files is always
safe. On the 2026-10-26 store a start reads 11 of the 14 recordings from the
cache, which is about 20 MB.

**Where the pixels sit in a frame.** The 152-byte frame is 20 bytes of aux, then
the 65 pixels as big-endian `uint16` in bytes 20..149, then a CCITT CRC-16 over
everything before it in bytes 150..151. The flight firmware settles this:
`TM_AUXDATA_BUFFER_SIZE` is 20 and `TM_BUFFER_PIXEL_OFFSET` is that same 20,
`TM_FIRST_PIXEL_INDEX` and `TM_LAST_PIXEL_INDEX` are 48 and 112 for 65 pixels,
and `calculateTelemetryCrc` writes the CRC into the last two bytes, most
significant first. Reading the pixels from byte 22 instead - which the First
Light notebook's `[[23;;-1;;2]]` does, and which this tool did until
2026-08-30 - shifts the image by one pixel: it drops the first and shows the
checksum as a 65th row, which was the garbage bottom row on every image. The
frame's own CRC confirms the layout, checking out on 3611 of 3611 whole frames
of the 07-21 recording and 9025 of 9027 of the 08-09 one.

Under the aux panel is the **whereogram**: the whole recording as one spectrum,
every frame a column of its 65 pixel intensities, time running left to right and
arrival direction up the vertical axis - which is what the name is about, since
that axis is the direction the ions came in from. It is drawn five times as wide
as it is high, because the axis worth room is time and the other one only ever
has 65 pixels on it.

The horizontal axis is the file rather than the frames in hand: a column stands
for a fixed run of frame-sized slices, so a stretch that never came down takes up
its own width instead of being closed up. Those columns are painted in the
window's background colour - a colour map has no value meaning "no data", and its
darkest end would read as a real, low measurement - and a **red rule above the
panel** marks them. The rule also marks a column whose frame came down but was
dropped for failing its own CRC, which is blank for the same reason. Several
frames share a column once a recording is longer
than the panel is wide, and they are averaged - so on a whole recording the
whereogram cannot look like the image under its head: at a 780-pixel panel the
2026-10-20 recordings put 2.3 frames in each pixel, 2026-07-21 4.7 and
2026-08-09 12, which blends the image's sixteen bias voltages two to twelve at a
time and folds frames of the images either side into its end columns.
**Scrolling over the whereogram zooms it** in and out about the playback head,
as far as three sweeps - the image on screen and one either side of it - and
while zoomed the stretch on show stays centred on the head as you play or step.
**Dragging across the whereogram zooms to the stretch dragged over** (opened out
to three sweeps if it was narrower), and that stretch stays put rather than
following the head, until playing or stepping carries the head off it. **A right
click walks back out**, one drag zoom at a time and then to the whole recording.
From one pixel a frame the stretch under the head is the image itself, colour
for colour. The panel's top right says how many frames go into each pixel, or
how many pixels each frame gets. Choosing another experiment goes back out to
the whole recording.

The line beneath gives the received percentage, how much is still missing, and
where the file's length came from - the satellite's own byte count for that file,
a satellite-reported minimum, or (when nothing the satellite sent named it) the
largest offset received. That last case is the only one where the percentage is measured against
a guess; see `mpi_reconstruct` above for how the length is established.

A **small white bracket** just under the whereogram - an upright at each end of
the image's bytes and a rule joining them, open at the top - marks the stretch
of recording the image on screen was built from, so you can see where in the
recording you are as you scrub or play. The two uprights stand under the first
and last columns the image's frames were drawn into, placed by the same mapping
that drew them, so the bracket holds the image's columns exactly. (Until
2026-10-22 the two used different roundings, and the left upright sat a pixel
early on up to a third of the images.) Sitting below the panel, the bracket
hides no columns at all - unlike the box this once was, drawn around the same
span, which at that width was nearly all outline and covered the little it
enclosed. The bracket is as wide as the image really is and no wider - a pixel
or three on a long recording - and is only opened out when the span comes to
less than the two uprights need to stand apart at all.
**Clicking jumps to the image at that moment**, and **dragging scrubs** - the
picture follows the pointer for as long as the button is held, so you can run
through an experiment by hand and stop where something looks interesting. Either
pauses playback. Only a press that lands on the panel starts a scrub, and once
one has, the pointer is clamped to it, so drifting off an edge keeps scrubbing
along that edge. An image with any frame built from a failed-CRC packet is
**flagged**: its border turns amber and a line under it says how many of its
frames are affected. The pixels are shown either way - they are the only copy of
that data - but nothing vouches for them.

**`m` cycles the colour map** - grey, ion (the blue-to-orange these spectra are
usually shown in), viridis, inferno - and applies to both the image and the
whereogram. (`c` was already taken by the manual DN maximum.) **The whereogram
uses the image's colour scale**, whatever `a` has it on - the DN window the aux
panel prints - so a frame is the same colour in both. In auto-image mode that
means the whereogram is recoloured with every image; auto-experiment holds it
steady. Both auto modes take the **1st to 99th percentile** of the pixels
rather than the plain extremes, which let one pixel set the window for all the
rest: across the images of the 2026-10-20 19:21 recording the extremes put the
top anywhere from 2124 to 23421 DN. Auto-experiment counts only the frames that
are drawn; a frame that fails its own CRC used to count too, and its zeros and
corrupt words stretched the window to 0 .. 65391 and painted the whole recording
one colour. (Until 2026-10-22 the whereogram scaled on its own terms, the 1st to
95th percentile of its averaged columns, so in neither auto mode did its colours
agree with the image's.)

**Press `d` to write the re-download telecommands** for the selected
experiment. An experiment is only as complete as the passes that carried it, and
the holes are usually scattered across the file; `d` turns them into the
commands that fetch exactly those holes, written to
`mpi_redownload_<experiment time>.txt` in the working directory and ready to
hand to `simple_sat_ops --tc-file=`. The file names the experiment, the file on
the satellite, the file's length and where that number came from, and the
received / missing byte counts in a comment header, then one command per line:

```
CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,mpi_data/2026-08-08.mpi;544440;11310)!
```

Requests are snapped to the file's fixed 195-byte downlink packet grid, the same
arithmetic `mpi_reconstruct` uses: a packet either arrived or failed its CRC and
you can only ask for whole packets, so a single missing byte pulls its one
195-byte packet, consecutive needed packets coalesce into one command, a stretch
of fully-received packets between two gaps is left alone, and a run past the
firmware's 1,000,000-byte per-command limit is split. The commands carry no
`@tssent` or `@tsexec` - they run on receipt - so add scheduling yourself if the
pass plan needs it.

The name of the file on the satellite comes from the `sent_tcmd` command log:
the `mpi_enable_active_mode(...)` that ran when the recording started (by its
`@tsexec`, not when it was uploaded), falling back to whatever download command
ran while the experiment's packets were coming down. The firmware writes a
recording to exactly the path it is given, so the name may sit under `mpi_data/` or at the top of the file system, as the
2026-10 recordings (`2026-10-05_102334Z.mpi`) do. When neither is in the log the commands still carry
the right offsets but the path is written as `<file_path>` for you to fill in,
and the viewer says so. The aux panel shows the resolved name as `satellite
file`.

### `tcmd_import`

Backfill old commands into the `sent_tcmd` table. The table is
only filled for passes flown after it existed. To populate it from
history, `tcmd_import` reads the per-pass `tx.log` files (each transmitted
command is a `tx-command-sent` line whose payload is the command that went
on the air) and inserts the ones carrying an `@tssent`. With no path it
scans the Operations directory under the data root; pass one or more
directories or `tx.log` files to scope it. Re-running is safe - duplicates
are ignored.

```sh
tcmd_import                              # scan <root>/Operations recursively
tcmd_import /FrontierSat/Operations      # an explicit tree
tcmd_import --db=/tmp/test.sqlite path/to/tx.log
```

### `tcmd_browser`

The command explorer - an ncurses TUI over the `sent_tcmd` table, the
mirror of `packet_browser`. It lists the telecommands that were
transmitted, newest first, with the count of responses the satellite
returned for each (a `?` marks commands with no response yet). The detail
pane shows the full command text, `ts_sent`, `tsexec`, frequency, gain,
and source run.

**Press `Enter` on a command to see more** - it opens that command's
responses: the `tcmd_response` packets sharing its `ts_sent`, in sequence
order, with the response code and text. `Esc` / `Left` step back. `f`
cycles a response filter (all -> answered, i.e. got a response ->
unanswered) so you can show just the commands the satellite acknowledged
or just the ones still outstanding; `/` searches the command text, `l`
toggles UTC/local time.

The two browsers are inverses of each other, and in both **`Enter` is the
"show me more" key**: in `packet_browser`, `Enter` on a `tcmd_response`
opens the [command group](#packet_query-and-packet_browser) (the command's
whole lifecycle, and it resolves the command text); in `tcmd_browser`,
`Enter` on a command opens its responses. From a response you find the
command; from a command you find the responses.

```sh
tcmd_browser
```

```sh
packet_query --satellite=FrontierSat --since=1h --format=json
packet_browser
```

### `tle_keps`

A one-glance summary of a TLE's orbital elements -- the "keps" you would
read off a Keplerian element set -- and the geometry they imply. For each
object it prints the mean elements straight from the two-line set
(inclination, RAAN, eccentricity, argument of perigee, mean anomaly, mean
motion, the drag terms), then what they work out to: semi-major axis,
apogee and perigee altitude, orbital period, the J2 nodal precession rate
(flagged when it matches a sun-synchronous orbit), and the local time of
the ascending and descending node (LTAN / LTDN).

It is read-only and static: it reports the elements at their epoch, so it
needs no observer location and runs no SGP4 propagation. For the live sky
position, Doppler, and the next pass, use `simple_sat_ops` or
`next_in_queue`.

```sh
# Newest dated FrontierSat TLE, every object in it
tle_keps

# A specific file and one or more name prefixes (case-sensitive)
tle_keps $TLES/amateur.tle "ISS (ZARYA)" FrontierSat

# One comma-separated row per object, for the passes sheet
tle_keps --csv
```

With no file it reads the newest `<root>/TLEs/YYYYMMDD/tle-YYYYMMDD.tle`
(the one [`fetch_tle.sh`](#first-run-setup) writes); with no names it
summarizes every object in the file. A positional that names an existing
file is taken as the TLE file, the rest as satellite-name prefixes.

The LTAN comes from the right ascension of the ascending node and of the
sun. It uses the apparent sun, so it is local apparent solar time --
within the equation of time (under ~16 minutes) of the mean local time
LTAN usually means. The mean elements are decoded by the same library the
rest of the toolchain uses; the geometry is closed-form from the mean
motion and eccentricity, not an SGP4 fit. Apogee and perigee are heights
above the mean Earth radius (6371 km), matching common online TLE tools;
the J2 precession term keeps the equatorial radius, as that formula
expects.

### `tle_compare`

A live, side-by-side comparison of two or more catalog objects from one
TLE file. It exists to answer the question that comes up right after a
ride-share deployment: when several freshly catalogued objects sit close
together, which one is actually ours?

For each named object it shows the same ephemeris `simple_sat_ops` does --
az, el, range, range-rate, sub-point, Doppler -- plus the next pass to the
nearest second, stacked one object per line so the numbers line up and the
differences jump out. A SEPARATION block then reduces it to the handful of
quantities a real pass can confirm: the angular gap on the sky, the range
and Doppler differences, and how far apart the AOS times fall.

```sh
# Compare three candidate objects from the newest dated TLE
tle_compare "OBJECT A" "OBJECT B" FrontierSat

# A specific file, a different downlink frequency for the Doppler column
tle_compare $TLES/recent.tle --freq=436.150 OBJ-X OBJ-Y
```

Read-only: no hardware, no transmit. Like `tle_keps` it needs only
ncurses and the orbit library, so it runs on any host that builds
`next_in_queue`. Watch the numbers across a pass or two and the decoy
falls away.

### `conjunction`

Finds the closest approach -- the conjunction -- of two satellites from their
TLEs. It propagates both objects forward (one week by default) with the same
SGP4/SDP4 core the rest of the toolchain uses, finds the first time they pass
within a threshold distance, and reports that encounter:

- the **miss distance**, in convenient units (metres under a kilometre, else
  km), broken down into the **radial (height)**, **along-track**, and
  **cross-track** separation in the primary's orbit frame (RTN: radial,
  in-track, cross-track), which sum in quadrature back to the miss;
- the **time of closest approach** in UTC and local time (MDT/MST for an
  operator in Mountain Time), and **how long until** it happens;
- the **relative speed** at closest approach;
- **Foster's (1992) probability of collision** (`Pc`) for an assumed
  covariance and hard-body size.

It also prints each TLE's **epoch and age**, so a stale element set is obvious,
and the NORAD ID of each object. It is read-only and observer-independent -- a
conjunction is a fact about the two orbits, not about any ground station -- so
it takes no location and needs only the orbit library (no ncurses, no SDR).

```sh
# Both objects in one file, FrontierSat as the primary (the reference pair
# in unit_tests/fixtures/conjunction.tle):
conjunction unit_tests/fixtures/conjunction.tle FrontierSat SPACEMOBILE-004

# Search a fortnight at a finer step, with a tighter conjunction gate:
conjunction unit_tests/fixtures/conjunction.tle FrontierSat SPACEMOBILE-004 \
    --days=14 --step=5 --threshold-km=25

# Secondary from a different file, every approach below the gate, and a
# rendered 3-D view of the encounter:
conjunction ours.tle FrontierSat --tle2=other.tle DEBRIS-123 --all --plot
```

By default it reports the **first** approach that breaks the threshold
(`--threshold-km`, default 100 km); `--all` lists every one in the window. If
nothing breaks the threshold it says so and still reports the closest approach
it found, so you always get a number. Each candidate minimum from the coarse
`--step` scan (default 10 s) is refined to the true time of closest approach
with a golden-section search down to ~0.1 ms -- about a metre at a 15 km/s
closing speed, near the limit a double-precision Julian date can resolve. That
matters: at 15 km/s every 0.01 s of TCA error is ~150 m of travel that tilts
the miss vector and skews the radial/along/cross split, so the refinement, not
the step, sets the accuracy of the reported numbers (the displayed TCA carries
milliseconds for the same reason). The `--step` only has to be fine enough not
to step *over* an encounter -- a very fast, very close pass can slip between
coarse samples, so shorten it if you are screening for sub-kilometre misses.

**The probability of collision is only as good as the assumed covariance.** A
TLE carries no uncertainty information, so `conjunction` assumes a placeholder
per-object 1-sigma position error (radial 200 m, in-track 1000 m, cross-track
200 m) and a combined hard-body radius of 20 m, all printed with the result.
Override them with `--sigma1-rtn=R,I,C` / `--sigma2-rtn=R,I,C` (metres),
`--sigma-m=<m>` (isotropic shorthand for both), and `--hbr-m=<m>`. Treat the
`Pc` as a screening aid, not a flight-safety product.

#### How accurate is it? (validated against a real CDM)

The geometry math was checked against a CSpOC Conjunction Data Message for
FrontierSat (a Space-Track CDM; the reference TLEs for the same pair are in
`unit_tests/fixtures/conjunction.tle`). Fed the CDM's own state vectors and
covariances, `conjunction` reproduces its published numbers **exactly**:
radial/along-track/cross-track miss of -152.1 / -81.2 / 289.9 m,
a 337 m total miss, and -- with the combined hard-body radius the message
implies (~11.5 m) -- a Foster `Pc` of 1.4x10^-4 against the CDM's 1.36x10^-4.

Run on the *TLEs* for the same pair, the tool lands the **time** of closest
approach within ~1 second of the CDM and the **relative speed** on the nose
(14.733 km/s), but the **miss distance** comes out at a few kilometres rather
than 337 m. That gap is the well-known limit of TLE accuracy -- general-
perturbation mean elements are good to roughly a kilometre in along-track,
which dominates a close miss -- not an error in the tool. For an actual
conjunction assessment, use a high-precision orbit (a CDM, or an ephemeris fit
to tracking); the TLE answer is a heads-up, not a verdict.

The optional `--plot` writes a gnuplot 3-D perspective view of the encounter:
both trajectories over a short window centred on the closest approach (primary
solid, secondary dashed), a filled arrow along each velocity for the direction
of motion, the two closest-approach points marked, and the miss vector drawn
and labelled. It recentres on the encounter so the kilometre-scale miss is a
visible gap rather than a sub-pixel crossing. The C program writes a
self-contained `conjunction.gp` script plus its `.dat` data and runs `gnuplot`
to render `conjunction.png`; if gnuplot is not installed it leaves the script
and data so you can render them by hand. `--plot-out=<path>` sets the output
base, `--plot-window-sec=<s>` the half-window shown (default 90 s).

### `region_crossings`

Lists the UTC intervals when FrontierSat is predicted to cross three regions
of interest to space physics: the dayside **cusp**, the nightside **auroral**
oval, and the pre-midnight **subauroral** zone where STEVE is seen. Each region
is a band of magnetic latitude, in either hemisphere, inside a window of
magnetic local time (MLT):

| Region | \|Magnetic latitude\| | MLT | Why |
|--------|-----------------------|-----|-----|
| `cusp` | 70-80 deg | 09-15 | the cusp proper peaks at noon; the window takes in the cleft and tilt or IMF-driven shifts |
| `aurora` | 62-72 deg | 18-06 | the quiet-to-moderate nightside oval |
| `STEVE` | 55-62 deg | 18-24 | STEVE sits near 60 deg, pre-midnight, about an hour after substorm onset (Gallardo-Lacourt et al., 2018) |

These are typical edges, not a model of the day's activity: the oval and the
subauroral zone move equatorward as activity rises. Every edge is an option.

```sh
# The next 24 hours
region_crossings

# One UTC day, past or future
region_crossings --day=2026-10-06

# An explicit range, and a wider dayside window for the cusp
region_crossings --start=2026-10-08T06:00 --stop=2026-10-08T18:00 --cusp-mlt=8,16

# A storm-time oval and subauroral zone
region_crossings --aurora-mlat=58,70 --steve-mlat=50,58

# Any satellite in a TLE file
region_crossings $TLES/science.tle --sat="SWARM A"
```

Each row is one crossing:

```
Start (UTC)          Stop        Dur  Region  Hemi  Alt km   LT h  MLT h  Lat start/end  MLat start/end
2026-10-06 06:43:01  06:45:53   2:52  cusp    N        506    8.3    9.6    73.1   81.4    70.0   80.0
2026-10-06 06:53:15  06:55:54   2:39  aurora  N        507   23.8   23.2    65.4   55.7    72.0   62.0
2026-10-06 06:55:54  06:57:43   1:49  STEVE   N        506   23.5   23.0    55.7   48.9    62.0   55.0
```

The altitude, local time and MLT are means over the crossing (the times as
circular means, so a crossing that spans midnight averages correctly). The
latitude and magnetic latitude are the values at the start and the end. A
crossing that starts or stops part-way through a band entered or left it
through the MLT window instead; one already under way at the window's edge is
cut there. Local time is local solar time from the subsolar point.

**Magnetic coordinates.** Magnetic latitude is quasi-dipole (QD) latitude at
the satellite's own altitude, and MLT is computed from the apex longitude --
the coordinates apexpy and the Swarm products use. Both come from tracing the
IGRF-14 field line from the satellite up to its apex (`src/orbit/magcoords.c`),
so the lopsided real field is handled properly. A centred dipole would put the
55-80 deg band edges up to 6 deg off in the north and 7 deg in the south. IGRF-14
is defined for 2025-2030; outside that the tool says so and extrapolates.

**Which TLE.** With no file, it takes the FrontierSat TLE (catalog 69015) from
the packet database whose epoch is nearest the middle of the window, so a past
day uses that day's elements and a forecast uses the newest. The second line
of the output gives the TLE epoch and how far it lies from the window. A
warning follows when any part of the window is more than 7 days from the
epoch, forward or back, since SGP4 accuracy falls off with a TLE's age:

```
FrontierSat region crossings, 2026-10-06 13:13:44 to 2026-10-16 13:13:44 UTC
TLE epoch: 2026-10-05 22:30:27 UTC, 0.6 days before the window starts (packet database tle id 428)
WARNING: the window reaches 10.6 days from the TLE epoch (more than 7); crossing times lose accuracy as a TLE ages.
```

**Scan step.** The orbit is sampled every `--step` seconds (default 10) and
each region edge is refined to half a second. A visit shorter than the step can
be missed, which matters only for brief grazes of an MLT edge. A day takes a
few seconds.

**Validation.** `magcoords_selftest` checks the IGRF field against IRI-2026's
independent Fortran IGRF (within 0.02 nT), the tracer against the closed-form
apex of a pure dipole (within 0.001 deg), and QD latitude, apex longitude and
MLT against apexpy 2.1.1. apexpy's own tracer takes fixed steps of about
1000 km and lands 0.1 percent high on a pure dipole, so the agreement there is
a few hundredths of a degree. Over one day of crossings (6 October 2026, 160
start and stop points) the tool's QD latitude matched apexpy's fitted
coordinates to 0.035 deg on average, at worst 0.11 deg (where apexpy's fit,
not the trace, is off), and MLT to 18 s on average, at worst one minute.

### `gnss_reports`

Reassembles the satellite's GNSS telecommand responses out of the packet
DB and checks each one. FrontierSat's NovAtel receiver answers a
`gnss_send_cmd_ascii` telecommand with an ASCII log -- a `BESTXYZA`
position/velocity solution, an `ITDETECTSTATUSA` interference report, a
configuration dump, and so on -- wrapped by the firmware as `GNSS
Response (N chars): ...`. A long log is split across several
`tcmd_response` packets, so `gnss_reports` groups the fragments by their
send time, stitches them back together in sequence order, drops the
per-packet CRC trailer, and verifies the NovAtel CRC on the recovered
log.

It prints each response with its CRC verdict and a count-by-type tally.
`--type=BESTXYZA` narrows to the position fixes, `--since` / `--until`
restrict the time range (default: all), and `--full` prints the whole
recovered log rather than a snippet.

```sh
gnss_reports --summary
gnss_reports --type=BESTXYZA --full
gnss_reports --since=7d
```

A `BESTXYZA` whose status reads `SOL_COMPUTED` is a real position fix;
`INSUFFICIENT_OBS` means the receiver could not see enough satellites to
solve. Those computed fixes are what feed the orbit upload below.

### `gnss_ring`

Lists the GNSS fixes that the ring blob (`gnss_bestxyzb_ring_v2`) sends
down, and compares each with the TLE. While the blob runs, it samples the
receiver about every 10 s whenever the receiver is on, keeps the latest 500
samples on the satellite, and on every run sends a random run of them down
as packet type `0x30`, one binary `BESTXYZB` log per packet. Since the blob
started, most of FrontierSat's fixes have arrived this way. The packet DB
files them as `gnss_ring`, but `gnss_reports` and `gnss_opm` read only
telecommand responses and firehose files, so they don't see them. Rows
stored before the decoder knew this type are `unknown` until
[`packet_refile`](#packet_refile) has been run, so `gnss_ring` finds the
packets by their first byte, whatever type they were filed under. It checks
each log's NovAtel CRC. It keeps one copy of each fix, because the blob sends the same
sample many times and several stations hear it. It prints one line per fix,
in time order.

Each line gives:

- the fix time (UTC), and the GPS week and seconds;
- the receiver's time status and solution status;
- the Earth-fixed position, its 1-sigma, and the velocity;
- the number of satellites tracked and used;
- a comparison with SGP4, in the last four columns.

The comparison uses the newest TLE in the DB's `tle` table whose epoch is at
or before the fix. The four columns are the TLE's age in hours, then the fix
minus SGP4 in radial, along-track and cross-track metres. A short tally goes
to stderr, including the median distance from SGP4. The columns are
space-separated under a `#` header line, so the output goes straight into
gnuplot or awk.

The options:

- By default only `SOL_COMPUTED` fixes are listed. `--all` adds the samples
  taken just after the receiver was switched on, before it had a solution.
- `--since` and `--until` select by fix time.
- `--catalog=<n>` compares with another object's TLEs, and `--no-tle` skips
  the comparison.

```sh
gnss_ring --since=24h
gnss_ring --since=2026-10-13 --all
gnss_ring --no-tle > fixes.txt
```

The distance from SGP4 is mostly the TLE's own error, which grows with its
age: a few hundred metres for a TLE less than a day old. It does not measure
the receiver.

### `mag_reports`

A magnetometer counterpart to `gnss_reports`: it pulls FrontierSat's
magnetic-field measurements out of the packet DB and ties each one to
where the satellite was when the reading was taken, using the closest
TLE in the DB by epoch (the same SGP4 path `next_in_queue` propagates
with).

The readings arrive in a few shapes, and the tool reads all of them.
Most come down as responses to `adcs_generic_telemetry_request(151, 6)`
-- CubeADCS frame 151, the *measured* field (frame 159 is the IGRF
*model* field). That response is a short hex byte dump: a signed 16-bit
value per axis, little-endian, which -- like the flight software -- the
tool multiplies by 10 to read in nanotesla. The named commands that
answer with JSON are read too: `adcs_magnetic_field_vector` and
`adcs_measurements` (already in nT), and `adcs_get_raw_magnetometer_values`
(bare sensor counts). A reading the satellite both answered directly
*and* logged to an SD file and bulk-downlinked is recognized as the same
reading and reported once.

By default it prints a human report, one block per reading: the field
vector and its magnitude, the sub-satellite latitude/longitude/altitude
at the measurement time, the TLE used (with the gap between its epoch and
the reading), and -- when a model (IGRF) reading sits within the pairing
window -- the measured-minus-model residual. `--json` emits one JSON
object per reading (JSONL) instead, with diagnostics on stderr.

It defaults to NORAD 69015 (FrontierSat). `--catalog=<n>` or
`--satellite=<name>` associates against a different object (`--catalog=0`
for any). `--since` / `--until` restrict the time range (default: all),
`--reverse` prints newest first, `--pair-window=<s>` sets how close a
measured and a model reading must be in time to be paired (default
120 s), and `--no-bulk` skips the bulk-downlinked `adcs_data` logs and
reads only `tcmd_response` packets.

```sh
mag_reports                       # every FrontierSat reading, oldest first
mag_reports --since=7d --reverse  # the last week, newest first
mag_reports --json | jq .         # machine-readable
```

Two caveats on the numbers. The raw sensor counts have no committed
scale on the ground -- the firmware applies a calibration matrix and
offset from `adcs_get_magnetometer_config` that has never been
downlinked -- so `mag_reports` reports raw readings at an approximate
**1 nT per count**, and `--nt-per-count=<f>` overrides that first-order
guess; the already-scaled readings (frame 151, `adcs_magnetic_field_vector`)
are exact. And a position is only as good as the nearest TLE: if no TLE
in the DB is close to a reading's epoch the position is reported as
unavailable, and a large epoch gap is printed so you can judge it. The
parsers, frame-id lookup, magnitude, TLE-epoch-to-unix-time conversion,
and closest-epoch search are covered by `adcs_mag_selftest` (47 checks).

### `tle_from_state`

Builds a NORAD two-line element set from a single position/velocity state
vector -- the kind the satellite's GNSS receiver reports. The intended use
is FrontierSat: downlink a fix (see `gnss_reports` above), drop it in a
small text file, and get a TLE that `next_in_queue` and `simple_sat_ops`
can track with -- useful early in a mission before a good catalog TLE
exists, or as a cross-check against one.

The input is a short text file (path on the command line, or stdin): an
epoch line, then position, position 1-sigma, velocity, and velocity
1-sigma, one vector per line. Vectors are Earth-fixed (ECEF / ITRF, the
GNSS standard) unless `--frame=eci` is given.

```sh
tle_from_state fix.txt > frontiersat.tle
gnss_reports --type=BESTXYZA --full   # where the numbers come from
```

The conversion rotates the state into the inertial frame the propagator
uses, makes a two-body guess at the elements, then differentially corrects
them until this build's own SGP4 reproduces the measured state at the
epoch -- so the TLE is self-consistent with the propagator the rest of the
suite runs. A drag term cannot be observed from one fix, so B\* and the
mean-motion derivatives are written as zero. The 1-sigma values are a
quality gate: if the fitted orbit cannot reproduce the measured state to
within them the tool warns, or with `--strict-sigma` refuses to emit a
TLE. The TLE goes to stdout; the fit log, orbit summary, and gate verdict
go to stderr, so stdout can be redirected straight into a `.tle` file.

## Uploading the orbit to the space safety database

Operators whose objects share an orbit regime with the Starlink
constellation upload their predicted trajectory to SpaceX's
[Space Safety](https://docs.space-safety.starlink.com/) conjunction-
screening service, so SpaceX can flag close approaches and manoeuvre a
Starlink out of the way if one is predicted. FrontierSat does this from
its own onboard GNSS fix.

Two tools cooperate. `gnss_opm` (this project) reads a GNSS fix out of
the packet DB and writes it as an **OPM** -- a single-epoch state vector
with its uncertainty. `ssm`, the separate `space_safety_manager` tool,
propagates that OPM forward, turns the uncertainty into the **OEM**
covariance the API expects, and uploads it over the authenticated link.

### The workflow

```sh
# See which fixes are good enough (newest first)
gnss_opm --list

# Write the best one as an OPM
gnss_opm > frontiersat.opm

# Preview the propagated OEM, then upload
ssm propagate frontiersat.opm | less
ssm --pretty upload-opm frontiersat.opm --type definitive
```

`gnss_opm` picks the newest fix that passes the rules below; `--id=<n>`
forces a particular one, `--since` / `--until` restrict the search, and
`--name` / `--hard-body-radius` set the object metadata. It writes the
state in metres (ECEF) plus the receiver's per-axis 1-sigma; `ssm` then
rotates that uncertainty into the orbit's radial / along-track /
cross-track (RTN) frame and grows it over the propagation window, so the
covariance reflects the real fix instead of a fixed guess.

### When a fix is good enough to upload

A trajectory upload is only as trustworthy as the fix behind it. Before
you upload, the fix should clear every one of these. `gnss_opm` enforces
the hard ones and prints the rest in the OPM header so you can check them
at a glance.

- **It is a computed solution.** The `BESTXYZA` status must be
  `SOL_COMPUTED`. An `INSUFFICIENT_OBS` fix has no usable position --
  never upload it. `gnss_opm` refuses it unless you pass
  `--allow-insufficient`, which exists only for inspection.

- **It is an autonomous fix.** The solution type is `SINGLE` -- a
  standalone GNSS point solution. FrontierSat carries no differential or
  RTK corrections, so `SINGLE` is the only type you should ever see;
  treat anything else as suspect.

- **Enough satellites.** Read the second number of the `N/M SV` field --
  the satellites *used in the solution*. Four is the mathematical floor
  for a 3-D fix and leaves no margin; require **at least 6**, and prefer
  8 or more. (The good fixes on file used 11 and 17.) Below six, wait for
  a better pass.

- **The CRC checks.** The NovAtel CRC on the log must verify -- a
  corrupted log can carry a plausible-looking but wrong state. `gnss_opm`
  checks it and refuses a bad-CRC fix.

- **The uncertainty is sane.** A healthy `SINGLE` fix reports a few
  metres of 1-sigma per axis (the file fixes are about 2.4 m). Treat a
  position sigma above ~25 m on any axis as a red flag even when the
  status says `SOL_COMPUTED`, and do not upload it.

- **The clock keeps fine time.** `time_status` reports how well the
  receiver's clock is locked to GPS time -- which sets how trustworthy the
  fix's *epoch* is, not the geometry. The whole fine-precision family is
  fine for upload: `FINESTEERING` (disciplined and steered), and equally
  `FINE`, `FINEADJUSTING`, and `FINEBACKUPSTEERING` -- anything reported as
  `FINE...`. What you do not want is `FREEWHEELING` (the clock is coasting
  on its own oscillator; NovAtel's wording is "range bias cannot be
  calculated"), `COARSE` / `COARSESTEERING` (only millisecond-level time),
  or `SATTIME` (a startup state). The reason it matters: the satellite
  moves at about 7.5 km/s, so an error in the epoch turns straight into
  along-track position error -- roughly 7.5 m for every millisecond the
  time tag is off. That error is *systematic* and is **not** captured by
  the few-metre `r_ecef_sigma_m` the receiver reports (that sigma is the
  formal solution covariance and assumes the time tag is good), so a
  non-`FINE` fix makes the uploaded covariance optimistic in exactly the
  along-track direction conjunction screening cares about. Prefer a
  `FINE...` clock; upload a `FREEWHEELING` (or coarser) fix only with
  caution -- and never paired with a stale one. `gnss_opm` prints the
  clock status in the OPM header and flags a non-`FINE` clock in `--list`.

  The BESTXYZA log itself carries no receiver clock offset, so to pin the
  epoch exactly `gnss_opm` looks for a **TIMEA** log near the fix in time:
  the TIMEA carries the clock offset (the receiver-clock-minus-GPS bias)
  and the live GPS-UTC leap-second count. When one is found within the
  clock window (default 120 s, set by `--clock-window=<dur>`) it removes
  the offset from the epoch and takes the leap seconds from the log, and
  records both in the OPM header. A `FINESTEERING` clock's offset is only
  a few nanoseconds, so this is a no-op for a healthy fix, but it is what
  makes a `FREEWHEELING` fix's epoch trustworthy. **To get the
  correction, downlink a TIMEA alongside the BESTXYZA** -- e.g. send
  `log timea once` next to `log bestxyza once`, or include both in a
  `ontime` firehose run. With no TIMEA in the window the epoch is
  leap-corrected only (using the built-in 18 s) and `gnss_opm` says so on
  stderr and in the OPM header.

- **The fix is fresh.** The OEM is propagated forward from the fix with
  no atmospheric drag, so error grows with the fix's age: the along-track
  error is roughly the velocity uncertainty times the elapsed time (about
  0.06 m/s, so ~0.6 km after 3 hours and ~5 km after a day) before
  unmodelled drag adds more. **Upload within about 6 hours of the fix
  epoch for definitive quality, and within 24 hours at the outside;**
  past that, fetch a fresh fix rather than upload a stale one. The API
  also requires the epoch to fall inside a 504-hour (21-day) window;
  `ssm --epoch` can shift it for staging tests.

- **One fix, ideally corroborated.** `gnss_opm` uses a single fix -- a
  snapshot of position and Doppler velocity. If several recent fixes
  agree within their sigmas, confidence is higher; if they disagree by
  more than that, investigate before uploading.

Use `--type hypothetical` for a what-if trajectory (a planned deployment
state before launch, say) and `--type definitive` for a real
GNSS-derived state once the satellite is flying.

## Bring-up and test tools

The ALSA-based TX helpers that drove the legacy transceiver
(`tx_tone`, `tx_white_noise`, `tx_frame`) now live in
[Appendix A](#appendix-a-what-didnt-stick---the-ft-991a-and-ic-9700-radio-path)
with the rest of the radio path.

### `tx_frame_sdr`

Offline IQ rendering tool for an uplink burst. Builds the CSP and
AX100 frame from a payload and modulation parameters, then dumps
the resulting IQ via `--dump-iq=<path>` (or prints sizes via
`--dry-run`). The streamer path is gone. Live RF goes through
`simple_sat_ops`'s in-process TX burst; `tx_frame_sdr` is for bench
inspection and offline tooling.

### `beacon_gen`

Synthesises a beacon recording so you can exercise the decode chain
without waiting for a pass. It fills the firmware-canonical beacon packet
with deterministic, plausible values, wraps it in CSP and AX100, and
writes a 48 kHz mono WAV that matches what an FM discriminator would emit
on a perfect-signal downlink. Feed the result to `rx_decode`, `rx_replay`,
or the beacon parser to test the chain end to end.

```sh
# One beacon
beacon_gen --out=beacon.wav

# Ten beacons, 5 s apart, with the per-beacon counters advancing
beacon_gen --out=session.wav --repeats=10 --gap-seconds=5
rx_decode session.wav
```

With `--repeats=N` the per-beacon fields (uptime, EPS uptime, epoch time,
total beacon count) advance from one beacon to the next, so the decoded
"session" is internally coherent rather than ten copies of the same frame.

### `b210_rx_capture` and `b210_gain_sweep`

Standalone RX capture (`b210_rx_capture`) for cases where you want
to record without spinning up the operator UI. Won't share the
B210 with a running `simple_sat_ops`.

`b210_gain_sweep` steps the AD9361 RX gain across the configured
range and logs the resulting peak and RMS levels. Useful for
finding the linear regime and for verifying that the 51 Hz comb
(impulsive spikes at mid gain settings, see
`src/hw/b210_rx_tx_core.h`) is or isn't present given the AD9361
tracking-loop settings.

### `live_waterfall`

A raylib viewer that tails the operator UI's live `.iq` and renders
a scrolling viridis spectrogram in a tall narrow window. Spawn it
automatically with `simple_sat_ops --live-waterfall`, or run it
standalone against any in-flight `.iq` file. Closing its window
leaves the recording running.

### `uplink_test`

End-to-end uplink test: builds a frame with a known HMAC,
modulates it, decodes it, asserts the round-trip is byte-clean.
Catches HMAC, AX100 framing, and modem regressions. Runs in CI on
every push.

### `rx_decode`

Library-style decoder driven from the command line. Reads a binary
frame blob, runs it through ASM, Golay, descrambler, Reed-Solomon,
and HMAC verification, and prints what each stage saw. Useful for
post-hoc inspection of bytes captured outside `simple_sat_ops`'s
live path.

### `lifetime`

Toy orbit-decay estimator. Reads a TLE, extrapolates a B*-derived
decay rate, prints an estimated time on orbit. The repository
README flags this as **inaccurate**. Treat the number as
ballpark-only and don't make scheduling decisions from it.

### Amateur-band voice: `ham_listen` and `ham_speak`

FrontierSat shares 436.15 MHz with the rest of the amateur community,
and `simple_sat_ops` is not the only thing that might be on the air. Two
small tools let you be a courteous neighbour around an ops session:
listen first to make sure the frequency is clear, say out loud that
you're about to start, run the pass, and afterward say you're done. The
modulation is ordinary narrowband FM, the same as a handheld on UHF
simplex, so anyone listening on a normal radio hears you and you hear
them. Both use the system default sound device for the speakers and
microphone.

A typical session, start to finish:

```sh
ham_listen                       # is anyone using 436.15? listen, then Ctrl-C
ham_speak --allow-tx             # "VA6RAO starting satellite ops, please stand by"
simple_sat_ops --control next    # ... fly the pass ...
ham_speak --allow-tx             # "VA6RAO finished, the frequency is yours, enjoy"
```

**`ham_listen`** tunes the SDR, FM-demodulates, and pipes the audio to
your speakers until you press Ctrl-C. It runs on either backend (a
receive-only RTL-SDR is fine for listening). Useful options:
`--freq-mhz=<f>` (default 436.15), `--gain-db=<n>`, `--squelch=<level>`
to mute below a carrier-strength threshold (default off - you hear the
open-channel hiss), and `--deemphasis-hz=<hz>` for the audio
high-frequency rolloff. A periodic `level` readout on the status line
shows the received carrier strength so you can pick a squelch value.

**`ham_speak`** records your voice from the microphone, and when you
press Ctrl-C transmits the whole clip as one continuous FM burst. You
speak first; it goes out a moment later (it is not a live, keyed-up
PTT). Because it transmits, it is **TX-inhibited by default** - pass
`--allow-tx` to actually key the radio. A receive-only SDR (RTL-SDR)
can't transmit and is refused. Useful options: `--freq-mhz=<f>`,
`--tx-level=<dB>` (TX gain, default 50), `--deviation-hz=<hz>` (default
5000, standard NBFM), `--max-talk-s=<s>` (default 60), `--review` to
play the recording back and confirm before transmitting, and
`--dump-iq=<path>` to render the modulated IQ to a file instead of
keying - a no-RF dry run that works without a transmit-capable radio
(handy on a dev host).

Etiquette and the rules:

- **Identify by voice.** `ham_speak` sends no automatic station ID - say
  your callsign as your licence requires, at the start and end.
- **Don't key during a pass.** 436.15 MHz is the satellite's own carrier.
  Use these tools *around* an ops session, not during one; check
  `next_in_queue` if you're unsure when the next pass is. There is no
  software interlock - this is on you.
- **Pick the right frequency for a real chat.** 436.15 is the satellite
  simplex carrier, fine for a brief "starting / finished" courtesy call.
  For an actual conversation, move to an appropriate local simplex
  frequency with `--freq-mhz=<f>`.

## Operations scripts

The compiled tools do the work of a pass; the scripts in `scripts/`
are the glue around them. Some run from cron and keep the orbit and
the recordings current without anyone watching; some wrap a long
`ffmpeg` or `ssh` pipeline you would rather not retype; some touch up
the database or the logs after a change in how a field is read; and two
set up a fresh ground machine from nothing. They are run by hand or
from a crontab, not built and installed, so none of them takes the
`-V` / `--version` flag the binaries do. Each script opens with a
comment header that is its real, authoritative usage — what is below is
a map of which one to reach for.

### Keeping the orbit and the recordings current

These three are the daily pipeline. On the ground machine they run from
cron; on a dev host you run them by hand against `$FRONTIERSAT_ROOT`.

* **`fetch_tle.sh`** — fetch the latest TLE for one catalogued object
  from CelesTrak and write it as
  `<root>/TLEs/YYYYMMDD/tle-YYYYMMDD.tle`, the dated file the tracking
  tools auto-discover (see [First-run setup](#first-run-setup)). It
  rewrites CelesTrak's upper-case name line to `FrontierSat` so the
  case-sensitive name match works. Meant for a once-a-day cron entry.
* **`satnogs_pull.sh`** — pull observation audio for FrontierSat (NORAD
  69015 by default) from the [SatNOGS network](https://network.satnogs.org/)
  and stash each pass in its own folder, laid out so `decode_passes.sh`
  can walk it. Built for unattended cron: idempotent (it tracks fetched
  observation IDs), locked against overlapping runs, atomic writes, and
  politely rate-limited. Every log line is UTC-timestamped, and each run
  ends with a `=== summary` table.

  Only the observation *listing* meets a published ceiling. SatNOGS
  installs its throttle on that endpoint's `list` action alone — 60
  requests an hour anonymous, 240 with a token — so nothing else the
  script does counts against it: not the audio, which comes from object
  storage on another host, and not the observation records, which the
  listing already carries. What a run spends against the ceiling is
  therefore one request per page of 25 observations in the window it
  asks for, which in steady state is a single request per tick. The
  summary's `list reqs (last hr)` row reports that against the ceiling
  over the same rolling hour SatNOGS counts, so a one-off backfill ages
  out instead of inflating the figure.

  Audio sitting outside that ceiling does not make it free. Downloading
  is the other half of what this script does to the network, and pulling
  recordings hard is what got this station's address blocked in August
  2026 — with no ceiling anywhere to say the limit is being approached.
  Each recording fetched is therefore tallied alongside the listings, in
  the same `.api_stats.txt` and the same rolling hour, and reported as
  the summary's `audio got (last hr)` row. Treat it as a figure to watch
  rather than one to spend up to: nothing enforces it, which is exactly
  why it needs an eye on it.

  Watch that row. In steady state it should sit in the low tens, and a
  value climbing toward the ceiling means the download cursor has
  stopped advancing and every run is re-walking the same window — about
  50 listing requests a tick, 15 ticks an hour. Left alone that ends in
  the SatNOGS edge blocking the station's address, which is what
  happened in August 2026. `--pending-max-age` (default 2h) is the
  guard: it stops an observation whose audio never arrives from pinning
  the cursor in place.

  The API token is looked for in `--api-token`, then `$SATNOGS_API_TOKEN`,
  then the first line of `<out>/.api_token`. Prefer the file: it is the
  only place both cron and an operator's shell look, so the token stops
  living in two places that can disagree. Keep it mode 640 — the script
  says so if it is readable by everyone. It must be the **Network**
  token; a SatNOGS DB token is a different credential and comes back 401.

  `--decode` runs the decoder on each new pass as it lands.
  `--cache-day=YYYY-MM-DD` lists one UTC day into
  `<out>/.daycache/<norad>/` and downloads nothing, and
  `--obs-ids=<n,n,...>` downloads exactly the observations named; those
  two are what `satnogs_browser` calls, and neither touches the cursor,
  so browsing history cannot disturb the polling run.
* **`satnogs_browser`** — a curses view of one UTC day of the archive:
  every observation SatNOGS holds for the satellite, what state each one
  is in locally, and a way to mark passes, fetch them and decode them.
  It takes vi motions alongside the arrows: `j`/`k` move, `h`/`l` step
  days, `gg` and `G` go to the first and last row, `zz` centres the
  selection. `t` jumps to today and `/` to a date, `r` lists the day
  from SatNOGS, `space` marks, `a` marks everything in view that has a
  recording, `D` marks just the ones that carried data, `d` downloads
  what is marked, `p` decodes what is marked, and `f` cycles the filter
  (all, with audio, not downloaded, downloaded, decoded).

  `o` cycles the column the rows are sorted by, and `O` cycles it the
  other way: `no` (the day's own order, by start time), `id`, `start`,
  `len`, `el` and `data`. Each column sorts the way it is worth asking
  for — id and start lowest and earliest first, pass length, elevation
  and frame count largest first — so sorting by `el` puts the day's
  highest passes at the top, and by `data` the ones that carried the
  most. A day opens sorted by `data`, most frames first: which passes
  carried anything is the first question asked of a day, and the
  answer should not need a keystroke. The sorted column is the capitalised
  heading; the row numbers keep counting down the screen whatever the
  order is, and the cursor stays on the observation it was on. The
  filter and the sort are independent: filtering to the passes with
  audio and sorting those by `data` is the short way to the day's worth
  having.

  Marks are a selection rather than an instruction, so the same set
  serves both jobs: `d` takes the marked passes SatNOGS can still send,
  `p` takes the marked passes already on the disk and runs
  `decode_passes.sh` over each one, into the packet database the browser
  is reading. That decoder is incremental, so a pass already decoded
  costs nothing to press `p` on again. `d` means get these into the
  database rather than get these off the network: audio nobody has read
  is not the point, so when the fetching is over it decodes the whole
  marked set — including the passes that were already on the disk when
  you pressed it, which a download of its own has nothing to say about.
  `d` therefore carries a whole selection all the way into the database
  in one keystroke, and with nothing left to fetch it goes straight to
  decoding; `p` is there for when that is all you meant to do.

  Each row says whether this station has the audio, and whether that
  audio produced packets — the second read from `session_dir` in the
  packet database, so "decoded" means the pass actually yielded
  something rather than merely landing on disk. Green is the finished
  state, yellow the half-done one: audio here, nothing read from it yet.
  A row marked `no audio` in red is one SatNOGS itself never received a
  recording for, roughly a third of all observations; nobody can fetch
  those, and they are shown so a day's coverage reads honestly.

  The `data` column counts the frames SatNOGS demodulated from the pass
  itself, which the listing carries and the browser also reads back from
  the record stored beside a recording. One or two is a beacon; dozens
  means the pass carried a bulk download, which makes it the quickest
  way to find the passes worth having. A dash means nothing on this disk
  knows the count — list the day with `r`. `D` marks every pass in view
  the count says carried something, which on a listed day is the whole
  of the day's science in one keystroke.

  `Enter` writes a note against the selected observation — your own line
  about what the pass carried, shown at the right of the row (cut with
  an ellipsis when the screen is too narrow) and in full in the pane
  below. Notes live in `.notes.tsv` at the top of the archive, one
  `<id><TAB><text>` line each, so they are readable without the browser;
  emptying a note deletes it.

  Stepping between days keeps your place. Each day remembers both the
  observation the cursor was on and everything marked on it, so `h` to
  look at yesterday and `l` back returns to the row you left with the
  selection you had made still made; a day you have not looked at yet,
  or one whose observation the filter now hides, opens on its first row
  as before. Both are remembered as observation ids rather than row
  numbers, so they survive a change of filter or sort, and they survive
  the day being re-read from the disk after a job. Marks stay with the
  day they were made on rather than following you to the next one, so
  `d` only ever fetches what was chosen on the day in front of you; `n`
  clears them, and so does finishing the work. A mark is a piece of work
  to do, so once the decoder has been over every pass marked on a day
  that day lets its selection go by itself rather than leaving you to
  press `n` on a job you have already watched finish — the bottom bar
  says `marks cleared` when it does. What counts is that the work
  happened rather than that it bore fruit: a recording that decodes to
  nothing is finished too, and waiting for it to turn green would strand
  a selection for ever. A decode that actually failed is the other case,
  and it leaves every mark standing as the list of what to try again.
  Because this goes day by day, a day you marked and then paged away
  from is released on its own terms while its job finishes behind you.

  A running job turns the rows as it goes rather than at the end: a pass
  goes yellow the moment its recording lands on the disk, and green when
  the database has packets decoded from it — the second asked of the
  database one observation at a time, so "decoded" still means the pass
  yielded something rather than that the decoder merely exited cleanly.
  On a mark set of any size that is the difference between watching a
  progress bar and watching the day fill in. The rows themselves stay
  where they are until the job ends, filter and all: a row leaving the
  screen from under the cursor because it no longer matches "not
  downloaded" is not progress worth looking at.

  A day with no SatNOGS listing yet still shows what this station holds
  for it. The archive is filed by observation id rather than by date, so
  the browser walks it once at startup and dates each recording from its
  filename; those observations then merge into every day view, reading
  their station and status from the record stored beside the audio.
  `held` in the status column means exactly that — the recording is
  here, and SatNOGS has not been asked about that day. `?` shows which
  archive is being read and how much was found in it, which is the first
  thing to check if the rows aren't the ones you expected.

  The browser makes no network requests of its own. It reads the day
  caches and spawns `satnogs_pull.sh` for anything else, which keeps the
  archive lock, the polite delay and the request tally in one place.
  Listing a day is the only thing that costs an API request — around 50
  for a busy day, and nothing at all to revisit it, because the listing
  is cached on disk. The top bar reads `API 12/60 and 38 downloads per
  hour`: the first figure is the listing requests in the trailing hour
  against the ceiling (60 without an API token, 240 with one), and the
  second is the recordings fetched in that same hour. Downloads meet no
  ceiling — they come from object storage rather than the API — but that
  is not the same as their being free, and the volume is what blocked
  this station once, so it is shown rather than left out. Both come from
  the same `.api_stats.txt` tally the script keeps, and the script
  records each request as it makes it, so the figures climb while a
  listing or a download is still running and fall again of their own
  accord as records age past the hour, with no run needed to move them.
  Pressing `d` on a large mark set is the one action here that can put
  real volume on the network, so it is worth reading that second figure
  before and after. It sets
  its own `umask` to 0002, since the archive is a shared setgid tree
  that cron writes as another user.
* **`satnogs_passes`** — a quick look at whether the satellite is still
  transmitting and whether the SatNOGS network is still scheduled to
  listen. It shows when the satellite's SatNOGS observations either side
  of now start, five minutes to a cell: each cell is the start of a
  five-minute slot, UTC and local side by side, how many stations, and
  how many observations begin in it. Slots with none are left out. The
  cells read down and then across like a timetable, in only as many
  columns as they need. The window is the last 6 hours and the next 6
  (`--back=` and `--ahead=`, in hours, up to 48 between them). A `now`
  rule cuts in where the past ends; a slot already under way counts as
  past. Behind the rule the `stations` column is how many stations got
  at least one frame out of the slot (SatNOGS's own count of what it
  demodulated), so a past slot booked by twenty stations that none of
  them heard reads `stations 0`, `obs 20`. Ahead of the rule it is how
  many stations have booked the slot; a station books one observation
  per pass, so the observation count is left blank there rather than
  repeat it. A station with two observations in one slot counts once.
  Green is a slot in which some station received a frame, white a past
  slot in which none did, and cyan one still to come. The counts in a
  slot just gone climb for a while as stations upload. It reads nothing
  from this station's
  packet database. It opens scrolled so the `now` rule is in view;
  `h`/`l` scroll a column, `n` comes back to now, and `r` re-lists the
  whole window from SatNOGS.

  It lists an hour at a time through `satnogs_list_hour.sh`, starting
  with the hour holding now and working outward, so the passes
  nearest now are on screen within a few seconds. Hours rather than
  days because FrontierSat draws about 600 observations a day across
  the network: a day is 23 listing requests at nearly three seconds
  each, an hour one to three. The second line of the screen says how
  many hours are listed and how old the oldest listing is. An hour
  listed more than 12 hours after it ended is final and is never asked
  about again. The hour holding now and the one before it are re-listed
  every 15 minutes, because SatNOGS's frame counts climb while stations
  upload; any other hour is re-listed once its listing is older than
  `--ttl` (default 120 minutes).

  `satnogs_list_hour.sh` is a separate script so that `satnogs_pull.sh`,
  which the cron job runs, stays untouched. It still shares that
  script's archive: it takes the same lock, so the two never run at
  once, and writes each request to the same `.api_stats.txt`, so there
  is one count of what this address has spent. Its query reaches 20
  minutes past the hour and keeps only the passes that start inside it,
  because the API's `end` filter keeps only observations that have
  ended by then, and a pass running over the top of the hour would
  otherwise fall out of both hours. A `satnogs_pull.sh --cache-day`
  listing has the same gap at midnight. `--list-script=` points
  `satnogs_passes` at a copy that isn't on the PATH, such as the one in
  the repository's `scripts/`.

  A listing only starts when it fits inside half the hour's request
  ceiling, counting what the cron run and anything else has already
  spent from the archive's tally, and the screen says `waiting for
  request budget` when it doesn't. A re-list you ask for with `r` may go
  up to 90% of the ceiling. A listing that fails, or that the cron run's
  lock turns away, is left for 10 minutes before it is tried again. With
  the archive's API token the ceiling is 240 an hour and the window
  fills in a minute or two; without one it is 60, and the window can
  take more than an hour to fill.
* **`decode_passes.sh`** — walk a directory tree, find every `.wav` and
  `.ogg`, run `rx_replay` on each (resampling `.ogg` first), and
  summarize what decoded. Beacons print as readable telemetry; anything
  that isn't a beacon (telecommand responses, odd frames) is called out
  so it doesn't hide in a long batch. Parallel by default (`--jobs`, one
  worker per CPU) and newest capture first; the shared packet DB is
  WAL-mode and dedups, so the parallel writers are safe.

### Scheduling and capture helpers

* **`nextpass.sh`** — show FrontierSat's next pass using the orbit
  currently in the space-safety database: it asks `ssm` for the newest
  trajectory, exports it as a TLE, and feeds that to `next_in_queue`.
  Use it when you want the next pass against the uploaded ephemeris
  rather than a catalog TLE.
* **`upcoming_amateur_satellite_passes.sh`** — list the coming passes of
  a named amateur satellite (or all of them) from
  `satellites/amateur.tle`, with the radio/beacon annotation. A thin
  wrapper over `next_in_queue --list --reverse --show-radio-info`.
* **`rx_record.sh`** — a quick standalone capture with an RTL-SDR:
  `rtl_fm` FM-demodulates the chosen frequency (default 436.15 MHz) to a
  `.raw`, then it writes a `.wav` and a spectrogram `.png`. Ctrl-C
  stops it. No `simple_sat_ops`, no rotator — just a recording when
  that's all you want.
* **`stream_latest_iq.sh`** — follow the most-recently-modified `.iq` on
  the remote ground station over SSH into a local file, so you can point
  `decode_inspector --live` at a pass that is still being recorded
  across the room. `HOST` and `REMOTE_ROOT` override the target.
* **`antenna_cam.sh`** — a small always-on-top window showing the RAO
  antenna webcam, run from the operator's laptop connected over SSH (the
  remote `ffmpeg` repackages the camera's native MJPEG, no transcode).
  `--with-timelapse=N` branches off a sped-up MP4 written when you close
  the viewer. **Run it on your own laptop, not inside the SSH session on
  the ground machine.** It opens the video window locally and reaches out
  to the ground station itself, so running it on the far side asks that
  host to SSH back to itself and draw a window on a screen it doesn't
  have. It now refuses to start when it detects an SSH session and says
  so, rather than failing obscurely with `Hostname rao not found` (the
  `rao` alias lives in your laptop's `~/.ssh/config` and doesn't exist on
  the ground station). Set `ANTENNA_CAM_ALLOW_REMOTE=1` to override, which
  only makes sense with a forwarded display.
* **`antenna_cam_dual.sh`** — both RAO antenna webcams side by side in
  one window, with the capture time (UTC, from the ground station's
  clock) burnt into the frame. Same laptop-only rule and SSH-session
  refusal as `antenna_cam.sh`. Unlike that script it transcodes on the
  ground station: the two MJPEG streams are decoded, stacked and
  re-encoded as H.264 before crossing the SSH pipe, so keep an eye on
  the ground machine's CPU if you run it during a pass. `DEV1`/`DEV2`
  pick the cameras (default `/dev/video0` and `/dev/video2`; the
  `/dev/v4l/by-id/` names survive a replug), `SIZE`/`FPS`/`BITRATE`
  trade latency against load, and `VERBOSE=1` shows the raw ffmpeg and
  mpv logs. Nothing is killed on the ground station: a busy camera
  means someone else is watching, and ffmpeg says so.

### Audio and sky plots

* **`gate_beacon_audio.sh`** — take a long wideband capture and produce
  a copy that's silent everywhere the satellite wasn't keying, by gating
  the audio on a narrow detector tap around the 4800 Hz symbol tone. The
  offline, one-shot twin of the live `--monitor` squelch — clean up an
  existing recording without re-running the receiver.
* **`pcm2wav.sh`** — split a stereo signed-16-bit `.raw` (48 kHz) into
  two mono `.wav` files, one per channel, via `ffmpeg`.
* **`plot_sky_pass.sh` / `plot_sky_pass.py`** — a polar sky plot of
  where each decoded packet was received from, read from the packet
  DB's az/el columns (north up, horizon on the outer ring). Two siblings
  on the same data: the shell version needs only `gnuplot`; the Python
  version uses matplotlib and adds an interactive `--show`. Packets with
  no az/el (audio-path decodes that ran without SGP4) are dropped —
  backfill them with `rx_replay --update`.
* **`noise_skymap.py`** — build an all-sky noise map from a `--scan-sky`
  run (see the [command-line options](#command-line-options)): for each
  rotator dwell it averages IQ power over a window and plots it on a
  Lambert equal-area polar chart, so you can see where the sky (or the
  local horizon) is noisy.
* **`scan_iq.py`** — a single-file Python prototype of the AX100 sync
  search: it slides the ASM correlation across a raw `.iq` and reports
  the best match per window. A bench aid for iterating on the demod
  without rebuilding the C decoder; not part of the operational path.

### Database and log touch-ups

Both rewrite history in place, so both default to caution.

* **`clean_tx_logs.sh`** — scrub the misleading "ack" lines out of old
  per-pass `tx.log` files. Those acks were synthesised locally the
  instant a burst left the radio — they were never replies from the
  spacecraft — so they read as if the satellite answered when it didn't.
  The current code no longer writes them; this brings old logs into the
  newer shape. Dry-run by default; `-f` / `--force` to actually rewrite.
* **`migrate_gnss_label.sh`** — rename the beacon field `gnss=` to
  `gnss_rx_mode=` in already-decoded packet rows, so passes decoded under
  the old reading match the new one without re-decoding everything. It
  copies the DB to a `.bak-…` file first.

### Development and firmware sync

* **`lint_warnings.sh`** — a separate GCC build that catches the
  `-Wformat-truncation` warnings Apple clang silently skips on the Mac
  dev host, so you can answer "would the ground build complain?" before
  pushing. Covered in full under [Catching what the compiler
  hides](#catching-what-the-compiler-hides).
* **`decode_regression.sh`** — the decode smoketest: re-run the FSK +
  AX100 chain over small known-good fixtures and confirm the
  recognized-frame counts haven't moved. Covered under [Decode
  smoketest: known-good recordings](#decode-smoketest-known-good-recordings).
* **`self_test_smoke.sh`** — run `simple_sat_ops --self-test` across the
  mode matrix (control / viewer / viewer-stream / bad-TLE) and confirm
  each comes up clean without crashing, guarding the argument-parse →
  TLE-load path that a segfault once slipped through. Run it after any
  change to the option parsing or the name resolution.
* **`gen_tcmd_spec.py`** — regenerate the committed telecommand table
  (`src/proto/tcmd_spec.c`) from the flight firmware's definitions when
  the command set changes. Described where the linter is, under
  [Telecommand linting](#telecommand-linting).
* **`verify_uplink_frame.py`** — print the authoritative uplink-frame
  hex by importing `pycsplink` from the CalgaryToSpace communications
  repo, to byte-compare against `uplink_test --print-frame`. The
  ground-truth oracle for the C framer.

### Provisioning a ground machine

Run these once when you stand up or hand over a ground computer; see
also [First-run setup](#first-run-setup).

* **`sso_setup_root.sh`** — the one-time root bootstrap: create the
  `sso-ops` group, the `/FrontierSat/` data tree, the `/run/sso/` socket
  directory, and `/var/log/sso/` for the audit log. Idempotent — safe to
  re-run after an upgrade.
* **`sso_admin.sh`** — guided, idempotent operator provisioning on top
  of that bootstrap: `setup` installs the `/etc/` tmpfiles/udev/logrotate
  snippets, `add-operator` creates a Unix account in `sso-ops` and drops
  in an SSH key, and `verify` smoke-tests an account.
* **`fetch_globe_tiles.sh`** — once on any machine that runs
  `mpi_viewer` or `frontiersat_camera_viewer`: download NASA's Blue
  Marble at 21600 x 10800 and cut it into the tiles the globe draws from
  when it is zoomed in (see [`mpi_viewer`](#mpi_viewer)). Needs `curl`
  and ImageMagick; the tiles go in `~/.local/share/simple_sat_ops/`.

## Testing and validation

There is no QA department behind this code; there is one ground
station, a handful of operators, and a spacecraft that does exactly
what the last frame told it to. A continuous-integration job now
rebuilds the tree and runs the unit tests on every push - it arrived
late, and the story of standing it up, together with an audit of
whether the tests were even worth running, is in
[Appendix C](#appendix-c-the-test-suite-audit-and-continuous-integration).
But the testing approach was never about chasing a coverage percentage.
It is about pinning, permanently, the small set of behaviours that must
never regress - that the bytes which go on the air are the bytes you
typed and *only* those, that an over-long or malformed command is
refused rather than quietly trimmed, that every uplink is signed, that
the Doppler shift is applied. A bug in any of those is not a cosmetic
defect; it is a wrong command to a satellite you cannot reach out and
fix. The tests exist so those specific mistakes can be made exactly
once.

### How the code is validated: four layers

Validation happens at four levels, each catching what the one above it
cannot.

**Unit selftests** cover the pure, deterministic cores - the parts of
the code that take bytes in and produce bytes out with no hardware in
the loop. There are 47 `*_selftest.c` binaries, and between them they
exercise the whole signal chain on the bench: the DSP blocks (`modem`,
`fir_decim`, `sw_nco`, `biquad`, `monitor_squelch`, `iq_burst`); the
framing stack the link depends on (`rs` for Reed-Solomon, `golay24`
for the length-field code, the CCSDS scrambler and `ax100` framing,
`csp`, and the HMAC trailer via `ax100`); the orbit and pass math
(`prediction`, `pursuit`, `shortarc`, `tle_csv`, `pass_schedule`,
`bestxyz`); the command path (`tcmd_lint`, `sso_pseudo`, `agenda_line`,
`tx_burst`); and the plumbing (`packet_db`, `sso_ipc_codec`,
`ipc_fill`, `argparse`). The framing and command tests are the ones
that stand between an operator's keystroke and the antenna, so they
carry the most weight.

One of them reaches further than bytes in and bytes out.
`tr_switch_find_selftest` puts a stand-in for the T/R switch on a
pseudo-terminal - the firmware's serial side reimplemented from its own
`main.c`, silent until it is told to talk and then beating every 2500 ms
in the real line format - points the port search at a fake `/sys` and
`/dev`, and drives the whole thing: the quiet port rejected, the
switch's heartbeat parsed, the board written down, and the next run
opening it straight away. The decoy port on the other pty logs in the
same house style, with the same `state=` and `mode=` fields a heartbeat
carries, so nothing but the word `Heartbeat:` separates them.

**Build-time static analysis** catches the class of bug the everyday
compiler does not. Apple's clang accepts `-Wformat-truncation` and then
silently does nothing with it, so `snprintf`-truncation mistakes - a
buffer one byte too small, a field that quietly loses its tail - sail
through a Mac build and only surface on the Linux ground machine. The
lint script rebuilds the whole tree under real GCC with those analyses
turned into errors.

**Runtime validation gates** run inside the live program, on real
input, every time you operate. The telecommand linter checks the
`--tc-file` agenda at startup and refuses to run on errors (see
[Telecommand linting](#telecommand-linting)); the TX safety gates keep
the transmitter inhibited until you clear them (see
[TX safety gates](#tx-safety-gates)); and the framing layer itself
refuses to build a frame whose pre-Reed-Solomon payload exceeds the
223-byte block, returning an error rather than silently dropping bytes
the way the reference Python implementation does. That last refusal is
the hard backstop under the whole uplink: even if every check above it
were bypassed, an over-long command cannot reach the air malformed - it
is reported as not-sent.

**Memory-safety instrumentation** is available on demand. The selftests
build cleanly under AddressSanitizer and UndefinedBehaviorSanitizer;
compiling one with `-fsanitize=address,undefined` turns a latent
out-of-bounds read or signed overflow into an immediate, located abort.
This is worth doing whenever a test touches buffer arithmetic.

### Running the unit tests

Each `*_selftest.c` binary emits TAP (Test Anything Protocol) - one
`ok`/`not ok` line per assertion, a `1..N` plan at the end, and a
non-zero exit on any failure. Run them straight from `build/`:

```sh
build/rs_selftest
build/antenna_rotator_selftest
build/tle_csv_selftest
build/modem_iq_selftest
build/modem_fsk_selftest
build/sw_nco_selftest
build/beacon_cts1_selftest
build/beacon_series_selftest
build/attitude_selftest         # needs sgp4sdp4
build/csp_selftest
build/biquad_selftest
build/fir_decim_selftest
build/monitor_squelch_selftest
build/iq_burst_selftest
build/ax100_selftest
build/tx_burst_selftest
build/sso_pseudo_selftest
build/tcmd_lint_selftest
build/packet_db_selftest        # needs SQLite
build/prediction_selftest       # needs sgp4sdp4
build/pursuit_selftest          # no extra deps
build/plan_export_selftest      # the planner against three flown agendas
build/plan_check_selftest       # the agenda checks
build/regions_selftest          # needs sgp4sdp4
build/unit_test_runner          # optional ncurses aggregator
```

(That is a representative subset; the build produces all 59.)
`unit_test_runner` discovers every `*_selftest` binary under `build/`
and renders a collapsible group view of the TAP output, so a single
launch runs the whole suite. It is skipped if ncurses is absent, in
which case run the binaries directly - any harness that understands TAP
(for example `prove`) will aggregate them.

The same binaries are wired into CTest, so `ctest --test-dir build`
runs the whole set and fails on the first non-zero exit. That is the
exact command the continuous-integration job runs on every push; the
registration is automatic, so a newly added `*_selftest` is picked up
by both CTest and CI with no extra wiring. The narrative of how that
job came to exist - and the audit that preceded it - is
[Appendix C](#appendix-c-the-test-suite-audit-and-continuous-integration).

### Catching what the compiler hides

The lint script `scripts/lint_warnings.sh` rebuilds the whole tree
under gcc-15 with `-Wformat-truncation=2 -Werror=format-truncation`
(and the matching format-overflow analysis) to catch the truncation
bugs Apple clang misses. Run it on every nontrivial source change:

```sh
bash scripts/lint_warnings.sh           # full reconfigure + build
bash scripts/lint_warnings.sh --quick   # reuse the build-lint cache
```

It uses a separate `build-lint/` directory so it never disturbs your
working build, and exits non-zero (dumping the offending warning) if
anything would complain on the ground machine.

### Decode smoketest: known-good recordings

The unit selftests exercise the framing and DSP blocks in isolation, but
they do not prove that a real recording still decodes once those blocks
are wired together into `rx_replay`. `scripts/decode_regression.sh`
closes that gap. It pushes two committed snippets through the live
decoder - a 48 kHz mono WAV the way SatNOGS dumps it
(`test/decode_regression/audio_snippet.wav`) and a 96 kHz headerless IQ
capture from a local pass (`test/decode_regression/iq_snippet.iq`),
each known to carry one beacon frame - and checks that the
`rx_replay` decode summary still reports the same counts:

```sh
bash scripts/decode_regression.sh            # compare against the baseline
bash scripts/decode_regression.sh --update   # re-pin after a known-good change
```

It pins the integer counts from the summary block - frames detected,
valid CSP headers, Reed-Solomon corrected/uncorrectable, and the
recognized-by-type breakdown - rather than a hash of the demodulated
bytes. At the low SNR of these clips the beacon payloads are
Reed-Solomon-uncorrectable, so the raw bytes wobble with sub-bit
floating-point differences between machines while the counts hold steady;
a count that moves is a real regression in the decode chain. Run it
before and after any change to `modem`, `modem_fsk`, `decode_loop`, or
`ax100`; it exits non-zero with a unified diff if anything drifts. The
baseline lives in `scripts/decode_regression.expected`, and the
fixtures' provenance is in `test/decode_regression/README.md`.

### Validation that runs on every pass

Two of the four layers are not something you invoke - they run whether
you think about them or not, and they are what makes the uplink safe to
operate. The startup telecommand lint reads your `--tc-file`, parses
each line the same way the flight firmware does, and refuses to fully
start if any line is malformed or over the radio length limit, unless
you override with `--ignore-at-your-peril-all-tc-errors` (the name is
the warning). It also refuses on a brick-risk `danger:` finding, behind
a second, deliberately separate override
`--ignore-at-your-peril-dangerous-tcmds`, so accepting a typo never also
accepts a boot-loop. The framing layer's 223-byte refusal then sits underneath
the auto-telecommand and compose paths as a last line of defence. The
practical consequence: a command that is too long, mistyped, or
unsigned does not become a corrupted transmission - it becomes a
visible "not sent" in the TX log, and the satellite hears nothing.

### Every bug leaves a test behind

The standing rule is that a bug worth fixing is worth a test that would
have caught it, written so it fails on the old code and passes on the
fix. The point is not the one bug; it is that the same mistake cannot
return unnoticed.

The TX command-history display is the worked example. It mis-rendered
the transmitted command twice - once truncating it mid-string, once
printing a stray extra character past its end - because the summary
formatter assumed a terminator the payload buffer never carried. Both
were display-only (the framing always used the real byte count, so
nothing extra ever went on the air), but a wrong readout of what was
just sent is its own hazard. The fix was a one-line correction; the
durable part is that the formatter is now exercised directly by
`tx_burst_selftest`, with cases for the truncation, the stray byte
(a sentinel planted just past the command that must never appear in the
output), empty and hex payloads, and the real send path. Those
assertions were confirmed to fail on the pre-fix code before the fix
landed - a test that cannot fail proves nothing.

A second example, and a reminder that a field nobody reads is a bug
waiting for a reader. `update_satellite_position` ended by asking
sgp4sdp4 for the ground station's inertial position and writing it into
`satellite_ephem.position` - the satellite's own position vector, which
it had finished with. Everything the function reports (azimuth,
elevation, range, range-rate, the sub-satellite point) is computed
before that line, so nothing was ever wrong on screen, and the state
vector it left behind - a satellite apparently 6367 km from the centre
of the Earth, which is *inside* it - went unnoticed for months because
nothing looked at it. Then the pointing overlay needed a state vector to
work out which way the satellite was facing, and every look came out
"past the limb, off the Earth" at angles that could not possibly miss.
The fix points the call at the observer's own field and hands it a
Julian date rather than minutes-since-epoch; `prediction_selftest` now
checks that the position vector's magnitude agrees with the altitude the
same call reports, and that converting the observer's vector back to a
place on the Earth lands on the observatory - which pins the time
argument too, since a wrong one rotates the vector without changing its
length.

### What isn't covered

The honest limits are worth stating. There is no automated
hardware-in-the-loop test: the live RF path needs a B210 and a radio,
so it cannot run on a build server, and the end-to-end uplink is
validated by hand against the bench tools instead - `tx_frame_sdr
--dump-iq` to inspect exactly what a frame would modulate to,
`rx_replay` and `decode_inspector` to push recorded passes back through
the decoder with different settings (see
[Offline analysis tools](#offline-analysis-tools)). The downlink half
is better off: the decode smoketest above pins the recorded-recording
path, so a regression there is caught on the bench even though a live
pass is not. The orbital
propagator is the vendored sgp4sdp4, which traces to 2001 and has not
been re-checked against the Vallado et al. 2006 revisions, so its
accuracy claims are qualified accordingly. And coverage is deliberately
uneven: the framing, command, and orbit cores are tested hard because a
mistake there is expensive, while the ncurses rendering and the
hardware drivers - where a mistake is visible and recoverable in the
moment - lean on the operator's eyes and a teammate in viewer mode.

## Architecture notes

### IPC: one operator at a time

A satellite admits one hand at a time. Two operators keying the same
rotator and radio would be a brief and expensive comedy, so the
software elects a single operator and makes everyone else a spectator.

The operator UI binds a Unix-domain socket at
`/run/sso/simple_sat_ops.sock` and writes its PID to
`/run/sso/simple_sat_ops.pid`. Viewers (and helpers like
`tx_frame_sdr`'s operator mode) connect, send a `hello`, and read
back a `welcome` that carries the operator's Unix user and pass
folder. Helpers verify the user matches their own `$USER` before
proceeding. This stops `bob`'s `tx_frame_sdr` from accidentally
posting events to `alice`'s operator session.

`simple_sat_ops --control` refuses to start when another operator
is already running. It probes first (as a transient viewer
connection), then prints the live operator's user and PID and
points at the force-claim path:

```
simple_sat_ops: --control refused: operator already running as user=alice pid=12345.
  To take over, run a viewer (no --control) and press
  'c' then 'y' to force-claim; the running operator
  will yield and your viewer will re-exec into --control.
```

The force-claim sends `SIGUSR1` to the running operator (which
treats it as a clean-exit signal), waits up to 5 s for the socket
to disappear, then `execv`s itself into `--control` with the same
TLE and pass folder. No hardware race.

If the bind fails with no operator detected by the probe, the most
likely cause is a stale socket and pid file from a crashed previous
operator. The error message tells you to remove
`/run/sso/simple_sat_ops.{sock,pid}` and retry.

### Worker threads

The main loop is cooperative single-threaded for the ncurses
surface but pushes three blocking-I/O domains onto dedicated
pthreads:

* **RX session worker** (`src/pipeline/rx_session.c`). Owns the
  B210 / UHD pump and the WAV / IQ writers, and receives continuously
  for the whole pass. The main loop submits TX bursts asynchronously via
  `rx_session_submit_burst` and `rx_session_poll_burst`; each burst runs
  on its own thread and brings the transmit chain up and back down
  *without* stopping, retuning, or reclocking receive - so the USB link
  keeps draining and the radio's buffer can't overflow during a burst
  (an earlier stop-the-world transmit flooded the log right when the
  reply was due). Powering the transmit chain down between bursts still
  guarantees nothing is left on the air while receiving.

* **Rotator worker** (`src/hw/antenna_rotator_async.c`). Polls the
  SPID STATUS at 2 Hz and drains a latest-wins SET slot. The UI
  reads a snapshot non-blockingly. A 500 ms VTIME hang from an
  unplugged cable no longer freezes the operator panel.

* **Audit-log writer** (`src/ipc/sso_audit.c`). A 256-slot ring
  buffer drained by a writer thread that opens, flocks, writes, and
  closes `runs.log` per event. The producer side
  (`sso_audit_event`) is non-blocking and stays sub-microsecond per
  call.

The spectrum-render path (`:spectrum N`) is also threaded: an
on-demand worker forks `gen_waterfall` and waits for completion
without blocking the UI.

### TX safety gates

All TX-capable tools default to TX-inhibited so refactors and
bring-up runs can't accidentally key the PA. Three gates, all
opt-in:

| Gate | Required when |
|------|----------------|
| `--allow-tx` | Any PTT-on or burst-commit. Without it the tool configures the radio (frequency, mode, MOD source, power) but stops at PTT with a clear stderr message. |
| `--allow-high-power` | `--tx-power` above 10%. |
| `--allow-hf-tx` | PTT below 100 MHz (HF). |

PTT-off is always passed through, even with the inhibit set;
releasing TX is never blocked.

In `simple_sat_ops` the same three gates appear as checkboxes on
the TX compose modal and the auto-tcmd modal. The values are
broadcast to viewers in the `tx-preview` event so a watching
operator can see them before commit.

### Pursuit planner internals

`src/orbit/pursuit.c` is the pure-function planner. Inputs:

* pass window `[jul_aos, jul_los]`,
* rotator slew rates `r_az_dps`, `r_el_dps`,
* antenna bounds (`ANTENNA_ROTATOR_MINIMUM_*`, `MAXIMUM_*`),
* antenna's starting position `(a0_unwrapped, e0)`,
* a `pursuit_sat_sample_fn_t` callback that returns the satellite's
  unwrapped mech-frame `(az, el)` at an arbitrary Julian date.

The planner discretises the pass into waypoints at
`waypoint_dt_s = 5 s` and the cost grid at `dense_dt_s = 1 s`.
Initial waypoints seed at the satellite's predicted positions; the
first waypoint is pinned to `(a0, e0)`. Iteration is alternating
forward and backward sweeps. For each interior waypoint the
planner projects the unconstrained optimum (`sat_pos(T_k)`) into
the intersection of the two rate-feasible boxes implied by its
neighbors. When the intersection is empty (the sat is moving
faster than the rotator can keep up), it falls back to the
forward-feasible box only and aims its boundary closest to the next
waypoint. Iteration stops once the cost stops improving by
`cost_improvement_eps = 0.5 %` or after `max_iter = 6` (clamped at
16).

The result is a rate-feasible trajectory whose waypoints are
already in unwrapped mech coords. `pursuit_aim_at(plan, jul_utc)`
returns the *next* waypoint after `jul_utc`. That's where the
operator UI tells the rotator to go, and the constant-rate slew
between waypoints interpolates the segment for free.

The selftest at `unit_tests/pursuit_selftest.c` covers 38 cases:
linear within rate, linear above rate, an apex pass (which beats a
naive trail-the-sat baseline), az wrap, boundary clamps,
degenerate inputs (NULL ptrs, empty window, zero rate), the
iteration cap, plan-lookup window, and the rate-file I/O
round-trip (with HOME redirected to a tempdir so the user's saved
values are not disturbed).

## File layout

| Path | What's there |
|------|---------------|
| `/FrontierSat/` | Top-level data root. Default when `$FRONTIERSAT_ROOT` is unset; set `$FRONTIERSAT_ROOT` to use a different tree (e.g. on a dev host). If the default root doesn't exist, every tool prints a one-time notice with the options (create it, or set `$FRONTIERSAT_ROOT`). |
| `/<satname>/TLEs/` (e.g. `/FrontierSat/TLEs/`, `$TLES`) | Dated TLE files, conventionally `<date>/tle-<date>.tle`, populated daily by `fetch_tle.sh` (see [First-run setup](#first-run-setup)). `simple_sat_ops --control` with no `<satellite_id>`, and `next_in_queue <satellite_name>`, both load the newest dated `*.tle` found here (searched recursively). Note: an explicit `--tle <path>` is **not** resolved under this directory - it is taken relative to the working directory (a CSV TLE is auto-converted to a temp `.tle`). |
| `/FrontierSat/Operations/<yyyymmdd>/<HHMMLT>/` | Per-pass folder. Holds the pass's WAV, IQ, decoded frames, TLE snapshot, doppler / lo_offset / burst sidecars, and the end-of-pass spectrogram and waterfall PNG. |
| `/FrontierSat/Operations/current` | Symlink the operator UI keeps pointing at the most recent pass folder. |
| `/FrontierSat/Operations/Agendas/` | Agendas (`YYYY-MM-DD-THHMML_agenda.txt`) and the team CSVs beside them; where `mission_planner` offers to save a new plan, which it keeps in the agenda's `#:` lines. |
| `/FrontierSat/captures/` | One-off `b210_rx_capture` outputs. |
| `/FrontierSat/Testing/` | Bench captures and analysis. |
| `~/.local/state/simple_sat_ops/active.tle` | Default TLE file (the `--tle` default). |
| `~/.local/share/simple_sat_ops/rotator_az_rate_dps` | Calibrated rotator azimuth slew rate (deg/s). |
| `~/.local/share/simple_sat_ops/rotator_el_rate_dps` | Calibrated rotator elevation slew rate (deg/s). |
| `~/.local/share/simple_sat_ops/carrier-trim-hz` | Per-host carrier-trim offset that lands the B210's analog LO on the requested frequency. |
| `~/.local/state/simple_sat_ops/tr_switch.state` | The T/R switch as it was last found - USB serial, ids and port. Written by the startup search so later runs go straight to it; delete it to search from scratch. |
| `/FrontierSat/packet_db.sqlite` | Shared SQLite packet database: received packets plus a `sent_tcmd` table of transmitted telecommands (keyed by `@tssent` for response correlation). Under `$FRONTIERSAT_ROOT` when set; override the path with `$SSO_PACKET_DB` or `--db=`. |
| `~/.local/share/simple_sat_ops/runs.log` | Audit log (dev-host fallback when `/var/log/sso/` isn't writable). |
| `/run/sso/simple_sat_ops.sock` | Operator IPC socket. |
| `/run/sso/simple_sat_ops.pid` | Operator PID. |
| `/var/log/sso/runs.log` | Audit log (production path). |

## Troubleshooting

Before guessing, three tools narrow almost anything down:

- **`simple_sat_ops --self-test`** prints the fully resolved
  configuration and exits without touching hardware: the active mode,
  the SDR backend and TLE, the HMAC keyfile path *and whether it
  loaded*, Doppler/frequency settings, and the rotator/observer config.
  A missing file or a flag that didn't take shows up here - including
  the exact path a keyfile or TLE was expected at.
- **`sdr_probe`** (see [SDR backends](#sdr-backends)) confirms which SDR
  is attached, which FPGA image will load, and which ports are RX vs TX.
- **The TX log panel** (and the `tx.log` in the pass folder) record one
  line per composed command with the outcome, and - when a burst didn't
  reach the air - the reason. Most TX problems are answered right there.

The audit log and the stderr printed at startup are the next places to
look. Specific symptoms:

**`simple_sat_ops: --control refused: operator already running as user=alice pid=12345`**

Another operator is already there. Confirm with `ps -p 12345 -o
user,pid,cmd`. If you legitimately need to take over, run a viewer
(`simple_sat_ops` with no `--control`) and press `c` then `y`.

**`simple_sat_ops: --control: socket bind failed. If this is from a crashed previous operator, remove /run/sso/simple_sat_ops.{sock,pid} and retry.`**

The probe saw no operator but the bind still failed. Almost always
a stale socket and pid file from a crashed previous operator.
Confirm with `ls -la /run/sso/simple_sat_ops.*`, then `rm` both
files and retry.

**`pursuit: no calibration on disk; run \`simple_sat_ops --calibrate-rotator --confirm-rotator-calibrate\` to enable lead-aim`**

The pursuit planner needs rotator slew rates to plan a pass
trajectory. Without them, tracking falls back to today's
aim-where-sat-is-now logic. That works fine; it's just slightly
less accurate at apex on high-elevation passes. Run calibration
once to enable the planner.

**`pursuit: plan max_err=N.N deg > 30; disabled`**

The planner produced a plan whose worst-case pointing error exceeds
$30^\circ$. Most often this means the calibrated rates are way off (the
SPID can't actually keep up with the predicted angular velocity).
Re-run `--calibrate-rotator`. Tracking falls back to the aim-now
logic for this pass.

**`Warning: could not read SPID position; check that the Rot2ProG is in 'A' mode`**

The async rotator worker didn't see an OK STATUS reply in the
1500 ms startup window. Check the SPID front panel; it should read
something like `A 0000 0000` (mode A = remote control).
Power-cycle the SPID if it's stuck. With the cable unplugged or
the controller off, the operator UI still starts; it just renders
`?` on the rotator panel and the track loop won't drive the
antenna.

**`(BAD - see --self-test)` or `(MISSING)` on the HMAC banner (or `hmac: ... status=bad` in `--self-test`)**

The HMAC key signs every uplink, so a key problem means the next TX
request is refused before the PA is keyed. It does *not* affect
receiving - the downlink is verified by its CSP CRC32, not the HMAC -
so you can keep tracking and decoding while you sort the key out.

- **`(MISSING)`** - no keyfile was found at any of the three
  locations. Create one (see the keyfile step under
  [First-run setup](#first-run-setup)) or point the run at an
  existing key with `--hmac-keyfile <path>`.
- **`(BAD)`** - a keyfile was found but rejected. The exact reason is
  printed once at startup, before the UI paints over it, so the
  reliable way to read it is the dry run, which never takes the
  screen:

  ```sh
  simple_sat_ops <tle> <satellite> --self-test
  ```

  Look for the `hmac_keyfile:` line in that output. The two common
  causes:

  - **Permissions or a stray ACL** - "`must be chmod 0600 or 0640 (got
    0NNN)`". Repair it in place:

    ```sh
    uplink_test --fix-permissions          # default keyfile path
    uplink_test --fix-permissions --keyfile=/FrontierSat/HMAC/frontiersat_hmac
    ```

    That strips any ACL (`setfacl -b`) - which can grant access the
    plain mode bits don't show - and then `chmod`s to `0600`, or
    `0640` for the shared keyfile. (Fixing the shared key under
    `/FrontierSat` needs write permission on it, so run it as the
    owner/admin.)
  - **Malformed contents** - "`non-hex or lowercase char ...`",
    "`... hex chars (must be even)`", or "`is empty`". The key must be
    plain uppercase hex with no spaces or separators; recreate it per
    the keyfile setup step.

A quick existence-and-length check, independent of all the above:

```sh
ls -la /FrontierSat/HMAC/frontiersat_hmac
ls -la "$HOME/.local/state/simple_sat_ops/frontiersat_hmac"
wc -c "$HOME/.local/state/simple_sat_ops/frontiersat_hmac"
```

**TX-inhibit messages**

The TX compose modal won't commit until the `allow-tx` checkbox is
ticked (and `allow-high-power` if `--tx-power > 10%`, and
`allow-hf-tx` below 100 MHz). The auto-tcmd modal works the same
way. Toggle them once per pass.

**TX composed but nothing transmits (no TRX LED, no RF)**

The PA only keys for the brief moment a burst is on the air, and a
burst that's refused never keys at all - so this is almost always a
refused burst, not a hardware fault. Read the TX log line for that
command (or `tx.log`): `sent>` means it went out (the LED flash is just
short - raise the repeat count to see it); `notsent>` / `err>` carry the
reason. The usual refusals:

- **Missing/invalid HMAC key** - CTS1 requires every uplink to be
  signed, so an absent or bad keyfile blocks *every* burst. The banner
  reads `(MISSING)` / `(BAD)`, and `--self-test` prints the exact path
  it looked for on the `hmac:` line. Put the key there, or pass
  `--hmac-keyfile <path>`.
- **`allow-tx` not ticked** in the compose modal (it resets each pass).
- **`--no-tx`** (preview only) or **`--tx-dry-run`** (composes but never
  keys) on the command line - both show in `--self-test`.
- An **RX-only SDR** (RTL-SDR): transmit is unavailable by design; the
  RX panel shows `(RX-only)`.

If the log says `sent>` yet there is genuinely no RF or TRX LED on a
B210 clone, that points at the clone's FPGA not driving the transmit
ATR/PA the way stock UHD expects - re-check the
[clone FPGA setup](#sdr-backends).

**RX shows only noise / nothing decodes**

- Confirm the antenna is on the port the software receives on - for a
  B210 that is the `RX2` antenna of channel 0 (a clone may silk-screen
  it differently; `sdr_probe` names the ports).
- Check the status panel's carrier/Doppler is near the satellite's
  downlink, and the predictions panel shows the pass is actually
  overhead.
- Tune RX gain with `:gain <dB>` while watching the IQ peak/RMS on the
  RX panel - too low buries the signal, too high clips it.
- Render the last N seconds with `:spectrum <sec>` to see whether the
  carrier is even present before chasing the decoder.

**SDR unplugged mid-pass / `Abort trap: 6`**

Pulling the SDR's USB cable (or losing its power) while receiving raises
a fatal fault inside the radio library that can't be caught and resumed
from within the process. `simple_sat_ops` no longer dies raw and leaves
a wrecked terminal: it restores the terminal directly, closes the
waterfall window, prints one line about what happened and where the log
is, and exits cleanly. (If two threads hit the fault at once, only the
first runs the cleanup; the second waits for it to finish, so the
message prints and the screen is restored reliably.) Ctrl-C and
termination signals also quit through this same clean shutdown. If a
device error ever surfaces as an ordinary error rather than an abort,
the receive worker parks, the RX panel shows
`SDR DISCONNECTED - RX stopped`, and the rest of the program keeps
running. Fully *surviving* an unplug (rather than exiting cleanly) would
need the SDR in a separate process; that is designed and parked, not yet
built.

**`simple_sat_ops: data root /FrontierSat does not exist`**

The shared data root isn't present on this host. Tools still resolve to
`/FrontierSat` (the default when `$FRONTIERSAT_ROOT` is unset), so output
would fail to land there. Either create it
(`sudo mkdir -p /FrontierSat && sudo chown "$(whoami)" /FrontierSat`) or
point the tools at an existing tree with
`export FRONTIERSAT_ROOT=/path/to/your/tree`. For the packet database
specifically you can instead pass `--db=<path>` or set `$SSO_PACKET_DB`.

**`audit-overflow dropped=N`**

The audit-log writer thread fell behind the producer. Almost always
means another process holds an exclusive flock on `runs.log` for an
extended period (10s+). Check for stuck CI or other tooling
appending to the same file. The overflow line is informational;
in-flight events were dropped, not the persisted log.

## A note on feel

Everything in this manual can be read in an afternoon. The part that
takes longer, and that no manual can hand you, is feel: the operator's
growing sense of when a pass is going well and when it is quietly going
wrong. You start to read the Doppler drift without thinking about it.
You notice when the frame counter stalls a beat too long. You learn
the particular hesitation the rotator makes when it is about to lose
the satellite over the back of a high pass, and you reach for the stop
key before the panel has caught up.

This comes from passes, not pages. Run them as a viewer until the
rhythm is familiar, then run them with the controls. Keep the
captures; a pass that decoded badly is the best teacher you have.
Before long the software fades into the background, which is exactly
what good tools are supposed to do, and you are simply talking to a
satellite.

## Glossary

| Term | Meaning |
|------|---------|
| **AOS / LOS** | Acquisition of Signal / Loss of Signal. Pass start and end times. |
| **AX100** | The frame format used on FrontierSat's UHF link: 32-bit ASM, Golay-coded length, CCSDS scrambling, Reed-Solomon FEC. |
| **B210** | Ettus USRP B210 software-defined radio. Two-channel, 70 MHz to 6 GHz; receives on `RX2` and transmits on `TX/RX`, with receive running continuously through a transmit burst. |
| **CAT** | Computer-Aided Transceiver. The serial control protocol on the FT-991A (see [Appendix A](#appendix-a-what-didnt-stick---the-ft-991a-and-ic-9700-radio-path)). |
| **CSP** | Cubesat Space Protocol. The frame inside the AX100 wrapper. |
| **CTS-SAT-1 / FrontierSat** | CalgaryToSpace's first satellite. Often called "FrontierSat" in this codebase. |
| **Doppler** | The frequency shift from line-of-sight velocity. Computed each tick from the SGP4 range-rate. |
| **Flip mode** | Tracking mode for high-elevation passes ($>75^\circ$ peak). The boom swings through zenith on the back hemisphere instead of slewing $180^\circ$ in azimuth at apex. |
| **HMAC** | Hash-based Message Authentication Code. Every uplink frame carries one; the satellite drops unsigned frames. |
| **Pass folder** | `/FrontierSat/Operations/<yyyymmdd>/<HHMMLT>/`. Holds every artifact from one pass. |
| **PCM shadow** | The FM-demod-side decoder that runs in parallel to the live IQ chain. Counts frames only; doesn't drive the DB. |
| **Pursuit** | The whole-pass antenna trajectory planner that aims slightly ahead of the satellite so the rotator's constant-rate slew tracks the curve. |
| **Rot2ProG** | The SPID rotator controller. Talks W-frame BCD-ish over USB-serial. |
| **SPID** | The rotator manufacturer. |
| **SGP4 / SDP4** | The standard NORAD orbit propagators. SDP4 is the deep-space variant. |
| **TC (telecommand)** | A single uplink command, e.g. `CTS1+fs_list_directory_json(/,0,20)@tsexec=1779961244000!`. |
| **TLE** | Two-Line Element set, the standard format for NORAD orbital elements. We use the 3-line variant (name plus two element lines). |
| **TX compose modal** | The `t`-key modal in `simple_sat_ops` for hand-composing an uplink burst. |
| **Viewer** | A read-only `simple_sat_ops` instance connected to a running operator via IPC. |

---

## Appendix A: What didn't stick - the FT-991A and IC-9700 radio path

Every project has a road not taken, and this is ours. Before the B210
became the live RF path, the plan was the obvious one: drive a real
amateur transceiver. The code still builds, the tools below still run,
and on a good day you can key a frame through one of these radios. We
do not operate this way anymore, and it is worth saying plainly why,
because the reasons are instructive rather than embarrassing.

We started with an Icom IC-9700 and a used SignaLink into the Linux
box. The IC-9700 is advertised as having a "satellite mode," and for
working FM voice repeaters through a bird that is exactly true. But
its bandwidth for 9600-baud MSK data simply was not there. We worked
through every configuration the radio exposes - every menu, every
audio routing, every filter setting - short of opening the case to
look for capacitors to swap, and never got a clean data path out of
it.

So we moved to the Yaesu FT-991A, which became the default backend in
the code (the IC-9700 stayed as a secondary one, `radio-type=icom-civ`).
The Yaesu did better: moderate success on receive, enough that you
could *hear* the satellite's beacon bursts come up out of the noise as
clear pulses of static. But we could almost never decode them - the
frames came through corrupted nearly every time. We tried the obvious
fixes, then the unobvious ones, and eventually found ourselves
searching the forums for *hidden* FT-991A configuration settings.
That is usually the sign that you are asking a piece of equipment to
do something it was never built to do.

And that is the real lesson of this appendix. These are excellent
radios for what they are designed for: lower data rates, comfortable
signal-to-noise, or simple FM voice through a satellite repeater. A
9600-baud MSK cubesat downlink at the edge of the link budget is none
of those things. The B210 succeeded where both transceivers were
marginal because it puts the whole signal chain - filtering, timing,
demodulation - under software we control, instead of behind a front
panel and a fixed IF.

The FT-991A's specific frustrations on the data path are worth
recording, because they are concrete and they recur on any voice
radio pressed into data service:

* **The USB CODEC is low-pass filtered.** Tones up to about 12 kHz
  pass cleanly, but the 9600 GFSK pre-emphasis above roughly 5 kHz is
  attenuated, which rounds off exactly the edges the modem cares about.
  The intended cure is to route audio through the rear DATA jack with a
  SignaLink instead of the radio's own USB audio. That works, and it is
  also one more box, one more cable, and one more thing to get wrong at
  3 a.m.
* **The radio rewrites your settings behind your back.** The FT-991A
  force-resets Menu 072 (DATA PORT SELECT) to USB every single time it
  enters DATA-FM, regardless of what you wrote over CAT a moment
  earlier. `radio_yaesu_cat.c` deliberately does not fight this; the
  menu has to be pinned on the front panel by hand. This is the radio
  quirk promised in the foreword, and it is the kind that no amount of
  software will fix for you.
* **Half-duplex by hand.** Keying TX, releasing it, and getting back to
  RX cleanly meant choreographing CAT, audio, and PTT against a radio
  that has its own ideas about timing.

The B210 dissolved all three at once, and brought one quirk of its own
(an analog TX-LO that leaks if the transmit chain idles hot, see
`src/hw/b210_rx_tx_core.h`) - but that one we can hold inside our own
code rather than behind a front panel.

The radio path is preserved, not deleted: it is the right tool for
bench bring-up of a conventional station, and if a future ground
station needs a hardware transceiver the scaffolding is here. What
follows is how to use it.

### `radio_ctl`

CAT-control verification tool for the FT-991A. Most-used subcommands:

```sh
radio_ctl --radio-device=/dev/ttyUSB1 --radio-serial-speed=38400 \
          --store-device --store-serial-speed identify

radio_ctl set-freq 145.900e6
radio_ctl set-mode FM
radio_ctl set-mod-input acc      # rear DATA jack (SignaLink), default
radio_ctl set-mod-input usb      # rear USB CODEC
radio_ctl set-power 10
radio_ctl ptt on --allow-tx
radio_ctl ptt off
radio_ctl power on
radio_ctl power off
radio_ctl uplink-prep            # tune, FM mode, MOD source, DATA mode
```

`--store-device` and `--store-serial-speed` persist the values to
`~/.local/share/simple_sat_ops/radio_device` and `radio_serial_speed`.
Subsequent unadorned invocations pick them up.

The IC-9700 backend (`radio_icom_civ.c`) speaks binary CI-V with
BCD-packed payloads instead of the FT-991A's ASCII CAT, but presents
the identical command set to `radio_ctl`. Select it with
`--radio-type=icom-civ`; the FT-991A is `--radio-type=yaesu-cat`
(default).

**Safety.** TX-capable subcommands honour the same three TX safety
gates the operator UI does (see [TX safety gates](#tx-safety-gates)).
`ptt on` does nothing without `--allow-tx`; `ptt off` is always
allowed.

### FT-991A front-panel checklist

A handful of menu items must be set once on the radio's front panel.
They persist across power cycles, and several of them cannot be driven
reliably over CAT (Menu 072 is the one the radio keeps resetting, as
above). The authoritative list lives in the project root `CLAUDE.md`;
in brief:

| Menu | Setting | Why |
|------|---------|-----|
| 031 CAT RATE | match `--radio-serial-speed` (38400 is comfortable) | CAT link baud. |
| 033 CAT RTS | `DISABLE` | The USB-serial driver can't toggle RTS reliably; with it enabled the radio drops every CAT command. |
| 070 DATA IN SELECT | `REAR` | Pinned over CAT, but set it here too. |
| 071 DATA PTT SELECT | `DAKY` | Gates the rear-DATA audio path open under CAT keying. |
| 072 DATA PORT SELECT | `DATA` | The radio force-resets this to USB on entry to DATA-FM; the software does not fight it, so you must pin it here. |
| 079 PKT MODE | `9600` | The uplink baud. |

### ALSA TX helpers: `tx_tone`, `tx_white_noise`, `tx_frame`

ALSA-based TX helpers from the legacy transceiver path. `tx_tone` keys
the radio and plays a sine (or stepped sweep) through the modulator,
which is how the USB-CODEC bandwidth limit above was first measured.
`tx_white_noise` is the same idea with full-band noise for combined
TX/RX bandshape characterisation. `tx_frame` is a single-shot CSP and
AX100 frame transmitter from the command line. All three honour the TX
safety gates and use `radio_ctl`'s persistent device and baud.

### Persistent files

| Path | What's there |
|------|---------------|
| `~/.local/share/simple_sat_ops/radio_device` | Persisted transceiver tty path. |
| `~/.local/share/simple_sat_ops/radio_serial_speed` | Persisted transceiver baud. |

---

## Appendix B: Trial and error - the git repository

This whole project was built by trial and error, and the git history
is the record of it: not a tidy after-the-fact narrative but the
actual logbook of what was tried, what broke, and what fixed it. That
makes the repository unusually worth reading - and unusually hard to
walk into cold, because the one thing it will not tell you on its own
is where to start. This appendix is that starting point.

**The headline: it is all on `main` now.** For most of this project's
life `main` was a frozen, published baseline - parked at one reviewed
merge, `1dd038a` (2026-05-02, "multi-radio: pluggable backends, FT-991A
canonical, RX/TX tooling (#3)") - while the live ground station grew on
a long-lived development line off to the side. That split is over. The
development line has been fast-forwarded onto `main` and the side
branches deleted, so `main` now carries the full history this manual
describes. Clone the repo, build `main`, and you have the SDR ground
station - there is nothing else to check out. The radio-first design
from
[Appendix A](#appendix-a-what-didnt-stick---the-ft-991a-and-ic-9700-radio-path)
is still in there, as the early stretch of the same history, not a
different branch.

### The line of development

The SDR ground station grew commit by commit into one long, nearly
*linear* chain: very little rebasing and, for most of its length, no
merges - just one small change after another. (The one exception is the
last stretch, which folds the refactoring work in through a single
merge commit, `e0bab3c`; everything else is a straight line.) That
chain is now the bulk of `main`'s history. Read end to end it is the
development history of the SDR ground station, in six phases. Each phase
was written on its own branch at the time - all since folded into `main`
and deleted - so the names below are descriptions, not branches you can
check out. The commit ranges are `git log` arguments you can paste
directly.

| Phase | Commit range | Dates | What it introduced |
|-------|--------------|-------|--------------------|
| Multi-operator / SDR RF path | `1dd038a..afe29d4` (~107) | 05-02 to 05-15 | The B210 becomes the live RF path. SDR RX/TX chain, the `rx_session` decode loop, the shared packet database and `packet_browser`, the SatNOGS audio pull, and the SatNOGS-style IQ waterfall. |
| Coherent IQ demod | `afe29d4..394b7c7` (~66) | 05-15 to 05-19 | A shadow IQ-domain demodulator running alongside the FM path for A/B sensitivity, coherent demod work, and a long run of format-truncation fixes. |
| Live graphics | `394b7c7..00f6ba6` (~67) | 05-19 to 05-24 | raylib graphics: the `live_waterfall` real-time spectrogram and the `iq_annotator` waveform panel (phase and split-channel views), plus `--tx-dry-run`. |
| Decode inspector | `00f6ba6..92f428a` (~91) | 05-24 to 05-29 | `decode_inspector` (the renamed `iq_annotator`): a staged decoder visualizer walking ASM, Golay, descrambler, Reed-Solomon, and CSP, with a Viterbi slicer and a `--live` mode. Then AD9361 tracking-loop defaults, the T/R switch driver (`14b8d23`), the B210 TX-LO-leak fix (`86c5c6d`, power the TX chain down between bursts), `agenda_check --tle`/`--prune-dups`, `next_in_queue --tle`, the async threading pass (TX, rotator, and audit log on worker threads), elevation jog keys, rotator slew-rate calibration with the pursuit planner, the one-operator `--control` refusal, and the Mission Operations ICD docs. |
| Refactoring / code-sharing | `92f428a..6bf39b5` (~144) | 05-29 to 06-16 | Mostly `move`/`extract` commits paying down duplication: one shared ISO-UTC timestamp formatter, shared modal text-field editing across the two editors, one ASM finder across the four demods, shared GNSS fragment helpers, `live_waterfall` linked against `waterfall_core`. Plus hardening: validate numeric CLI options instead of silently accepting garbage, bound CLI-driven size math, and the first removal of dead RX-side HMAC plumbing. |
| SDR-only cutover and hardening | `6bf39b5..a970b01` (~87) | 06-16 to 06-23 | Drop HMAC from the live and offline decoders and always validate the downlink CSP CRC32 instead (`cfb4c1f`, `0206aa8`, `ebdad4b`); pin the uplink frame to the pycsplink reference (`e214aa7`); serialize UHD device access between the RX and TX threads and close the cross-thread races (`01b6116`, `3252f68`). Then the GNSS->OPM space-safety upload pipeline (`gnss_opm`, `gnss_reports`, short-arc OPM determination), the `ham_listen`/`ham_speak` amateur-band voice tools (with CW mode and Ogg/Vorbis streaming for remote monitoring), live receiver audio relayed to viewers, pausable auto-command runs, the test-suite audit + continuous integration of [Appendix C](#appendix-c-the-test-suite-audit-and-continuous-integration), and the round of new selftests that followed it. This phase folds in the refactoring work via the one merge commit on the line. |

To walk any phase:

```sh
git log --oneline 1dd038a..afe29d4          # the multi-operator / SDR RF phase
git log -p --reverse 6bf39b5..HEAD -- apps/main.c   # the latest phase, one file
```

### How the commits are meant to be read

The commit history is not bookkeeping; it is the troubleshooting
record. Development happened across two machines. Why a Mac dev host,
you ask? No grand reason - it happened to be Burchill's work laptop,
and it had Claude Code installed, so that is where the code got
written. It builds the non-hardware tools (no ALSA, no SGP4SDP4, no
UHD by default); the actual radio, rotator, and antenna live on the
RAO ground station. So the loop was: write and commit on the Mac,
push, pull on RAO, test against the hardware, and watch for errors,
limitations, or features worth adding - then back to the Mac to do it
again. The commits are
therefore deliberately small, one observable change each, so that a
regression can be cornered with `git bisect` and a behavior can be
explained with `git log -p`. A run of forty near-identical
`decode_inspector:` commits is not noise; it is one debugging session,
written down. When you want to know *why* a line is the way it is, the
commit message that introduced it is usually the answer:

```sh
git log -p -S'the string or symbol you are chasing' main
git bisect start HEAD 1dd038a       # good=baseline, find the change
```

For most of the project's life `main` advanced only by reviewed pull
request, squash-merged, which is why the multi-radio baseline near the
bottom of its history is a single squashed commit (`1dd038a`, "(#3)")
rather than a record of the branch behind it. The development line
caught up with `main` only once it was complete; from here the same
review discipline applies to new work landing on `main`.

If you are new and reading this: clone the repo, build `main`
per [Build and install](#build-and-install), and run a pass as a
viewer per the drill in
[Modes: operator vs. viewer](#modes-operator-vs-viewer). The phase map
above is here for the day you need to know why something changed, which
on a system debugged one commit at a time is a day that comes often.

---

## Appendix C: The test-suite audit and continuous integration

[Section 14](#testing-and-validation) describes what the tests check and
how to run them. This appendix is the other half of the story: how we
came to *trust* the tests, and how they came to run on their own. It is
written for transparency - the suite was largely machine-written, and a
suite you do not understand the weaknesses of is a suite you should not
lean on.

### The question: are machine-written C tests worth anything?

Most of this code, and most of its tests, were written with an AI
assistant. There is a widely repeated claim about that arrangement:
that large language models write *plausible but meaningless* tests for C
- assertions that read well, that pass, and that would never have caught
the bug they purport to guard against. Tautological checks
(`x == x` dressed up), round-trips that only prove a function is the
inverse of itself, loose tolerances that swallow real errors, "golden"
values copied out of the very code under test. A green suite full of
those is worse than no suite, because it buys false confidence about a
link to a satellite you cannot recall.

Rather than argue the point, we audited it. The method had to be
empirical, because reading a test and judging it "looks fine" is exactly
the failure mode under suspicion.

### How the audit was done: mutation testing

The audit ran several independent reviewers in parallel, each taking a
slice of the suite, and each held to one discipline: **mutation
testing**. For a test to earn its place it is not enough that it passes;
it must *fail* when the code it covers is deliberately broken. So for
each block of behaviour the reviewer introduced a small, realistic bug
into the source - flip a comparison, swap two struct fields, drop a
byte, widen a window - rebuilt, and watched whether some assertion went
red. A mutation that survives a green suite is a hole in the suite,
named and located. A mutation that is caught is a test doing its job,
proven rather than asserted.

Around two dozen such mutations were injected across the framing, orbit,
DSP, database, and command modules. All but a few were caught
immediately. The headline finding was therefore the opposite of the
claim: **the suite was, in the main, effective** - these were not
decorative tests. But the survivors were not random, and they pointed at
a specific, instructive weakness.

### What the survivors had in common: symmetric bugs

Every mutation that slipped through shared one shape. It was a
*symmetric* error in a piece of code tested only by round-trip - encode
then decode, write then read, frame then unframe. When both directions
run the same code, a matching pair of mistakes cancels: the AX100
scrambler with one wrong table byte still descrambles its own output;
an HMAC with the wrong truncation still matches the trailer it just
produced. The round-trip stays green while the bytes that would go on
the air are wrong. A round-trip proves a function is consistent with
itself; it cannot prove the function is *correct*. For anything that has
to interoperate with the spacecraft, that gap matters, because the
spacecraft does not run our encoder.

The audit also turned up coverage simply missing rather than weak: the
Golay length code was exercised only through the framing that wraps it,
never directly; the rotator's two-step homing logic - which once wound
the dish to 360 deg because it trusted the first status reply after a
move - had no test for the echo it must reject; the packet database had
never been hit by two writers at once, the way two replay jobs sharing
one file would; and the orbit propagator's topocentric output was
checked only for *plausible ranges*, not against an independent
calculation, so a swap of azimuth for elevation or range for range-rate
would have sat inside the bands.

And above all of it: **there was no continuous integration.** The
selftests existed, but nothing ran them unless an operator remembered
to. The only aggregator was an interactive ncurses runner - useless on a
build server. Tests that no one runs are tests that rot.

### What got fixed

Each finding became a concrete change, and each change was held to the
same mutation standard before it was committed - shown to fail on the
old or broken code first, the way the TX command-history fix was in
[Section 14](#every-bug-leaves-a-test-behind). A test that cannot fail
proves nothing.

- **External oracles where round-trips were blind.** The CCSDS scrambler
  is now checked against the randomizer sequence generated independently
  from its shift-register polynomial (and the published CCSDS opening
  bytes), all 255 bytes of it; a single wrong table byte now fails even
  though the round-trip still passes. The HMAC trailer is pinned to
  values computed separately with the `openssl` command line, for fixed
  key/data pairs, with the derivation in a comment so anyone can redo
  it; a wrong truncation or key step now fails even though determinism,
  key-sensitivity, and the round-trip all still pass.
- **The orbit propagator gained an independent oracle.** The prediction
  selftest now re-propagates the satellite, rebuilds the observer
  position, redoes the south-east-zenith projection by hand, and compares
  azimuth/elevation/range/range-rate to what the code reported - on both
  the near-Earth (SGP4) and deep-space (SDP4) branches - and exercises
  the pass-search interface end to end. A field swap now reddens the
  oracle on both branches.
- **The missing direct tests were written:** Golay(24,12) on its own
  (weight-enumerator and correction-radius checks against the code's
  external definition), the rotator's status-echo rejection as a pure
  predicate with its own test, and a parallel-writer test for the packet
  database.
- **The parallel-writer test found a real, latent bug.** With four
  writers on one database file, one of the concurrent opens could fail
  and silently lose its rows, because the busy-timeout was being set
  *after* the WAL-mode pragma rather than before it. The fix was to set
  the timeout first; the test now passes repeatably and would have
  caught the original.

### The continuous-integration job

The orphaning was closed by wiring the selftests into CTest (see
[Running the unit tests](#running-the-unit-tests)) and adding a GitHub
Actions workflow, `.github/workflows/unit-tests.yml`, that runs them on
every push and pull request to `main`. The job is deliberately lean: it installs only the handful of
libraries the selftests actually need (a toolchain, OpenSSL, SQLite,
ncurses headers), turns the SDR and voice backends off at configure time
so it never probes for UHD or ALSA on the runner, builds the aggregate
`selftests` target, and runs `ctest`. New selftests are picked up
automatically, so the workflow file itself rarely changes.

One wrinkle is worth recording, because it will bite anyone who forks
the build. The orbit math depends on the bundled `sgp4sdp4` library,
which is a separate CMake project with no install rule and was
originally kept out of version control. CI cannot build what is not
committed, so the library - a small C port of the NORAD SGP4/SDP4
models, carried with its original attribution and licensing intact - is
now tracked in the repository, and the workflow builds and caches it
before configuring the main tree. Only its local build directory is
ignored.

### What this appendix does not claim

The audit raised the floor; it did not make the suite complete.
Mutation testing samples; it does not enumerate every possible bug, and
a reviewer can only mutate code they thought to look at. The
limits in [What isn't covered](#what-isnt-covered) still stand - no
hardware-in-the-loop on the build server, an orbit propagator whose
absolute accuracy is unverified against modern references, and thin
coverage of the UI and drivers by deliberate choice. What changed is
narrower and worth stating plainly: the tests that exist have been shown
to fail when the code they cover is broken, the ones that were blind to
symmetric errors now have outside references, and the whole set runs on
its own on every push. That is the claim, and no more than it.
