# RT-21 AzEl 2.013 serial protocol

This is a map of one PIC18F26K22 firmware image, not a specification for all
RT-21 models. Addresses below are **program byte addresses** unless marked RAM.
The image identifies itself as `AzEl 2.013` at `0x0624`. SHA-256 of the supplied
Intel HEX file: `63dc96ba43ce70ca64ece832806e68d95dca81debc5d7c3d7f90e9641fbe9cdc`.

The [stopped capture](../tests/fixtures/azel-2.013-stopped.json) confirms the
three client queries on both axes. The [transition capture](../tests/fixtures/azel-2.013-azimuth-transition.json)
also confirms `00` and `01`. Other behavior below is from static analysis,
not a hardware test. The comparison is with [Appendix F, printed page 43](https://www.greenheronengineering.com/wp-content/uploads/2019/08/RT-21_Manual_current.pdf#page=47),
the [client](../src/rt21/client.py), [wire parsers](../src/rt21/protocol.py)
and [console](../src/rt21/console.py).

## What a client can rely on

- Use the physical port to select the axis. Both captured boards accept `1`.
  The parser changes a third-character `2` to `1` **before** command matching
  (`0x2FE2`). `R22;` therefore aliases `R21;` on the same board, not the other
  axis. The manual's general `n = 0-9` is not a general address range here.
- Use ASCII commands terminated by `;` (`3B`), without a line ending. Lowercase
  ASCII letters are uppercased as received, including payloads. An initial CR
  clears the command under construction; LF is not generally stripped. A CR
  inside a target command can change its meaning. **Never send a bare `;` as a
  harmless flush**: it has the same command ID as `ST1;`.
- Replies are byte sequences, not lines. `SOH` means one byte `01`, not the
  character `1` (`31`). Preserve NUL, spaces and the final `;`. There is no
  transaction ID, checksum or general negative acknowledgement in these paths.
  Keep one request outstanding per channel and retain exclusive access.
- The UART initialization (`0x8840`, `0x8BBE`) is consistent with the manual's
  4800/9600 8N1 at a 20 MHz clock (divisors `0411`/`0208`, option T bit 8).
  The RX and TX queues each wrap at 32 bytes (`0x05BC`, `0x05F6`, `0x3DC8`).
  The separate command accumulator resets on the twentieth byte (`0x2FA4`,
  `0x12B6`); keep commands within 19 bytes including `;`. The client's
  `max_frame_bytes` limits incoming replies, not controller command capacity.
  Reply routing depends on the command. `BI1;` and `R21;` queue a UART reply
  (`0x3DC8`) and also use a software serial output (`0x3C8E`) if RB4 is high.
  In contrast, the normal `R11;` and `R01;` paths select one output: software
  if RB4 is high, UART otherwise (`0x6460`, `0x6152`). This does not establish
  which physical connector uses which output.

## Dispatch matters

The shared parser (`0x2F4C`) consumes a character per invocation. The handler
that processes the terminator determines what happens to the parsed command.
The **normal** handler (`0x60C4`) and **busy** handler (`0x442E`) are names for
code paths here, not independent motor sensors. Busy runs during control loops
but also during display refresh (`0x4914`), fault display (`0x4C48`) and
other UI work. An unhandled command can be silent.

### Read commands

`H` below denotes unsigned ASCII degrees with one decimal place. The formatter
uses a minimum of two places before the point, space-padding a single digit:
`" 0.0;"`, `"12.3;"`, `"180.0;"`. The quotes are not transmitted.

| Request | Normal handler reply | Busy handler | Firmware evidence |
|---|---|---|---|
| `R11;` | ASCII `1`, SOH, `AzEl 2.013;` | No reply branch | `0x341C`, `0x6460` |
| `BI1;` | `H;` without SOH | Same | `0x3072`, `0x3ED8`, `0x4476`, `0x6BC2` |
| `R21;` | SOH, ASCII `0`, binary `00`, `>`, heading, `;` | Same framing, binary `01` or `09` | `0x3452`, `0x40F4`, `0x4482`, `0x6BCE` |
| `AI1;` | Three zero-padded integer degrees and `;` | Same | `0x3064`, `0x40AC`, `0x445A`, `0x6BA6` |
| `A?1;` / `E?1;` | `BI1;` format if the board is in azimuth / elevation mode respectively | Same role check | `0x30AC`, `0x30EA` |
| `R01;` | ASCII `0`, SOH, four zero-padded decimal ADC digits, `;` | Same envelope | `0x1372`, `0x44BA`, `0x6152` |
| `RX1;` (`X` = letter A-Z) | Letter `X`, SOH, decimal value, `;` | No reply branch | `0x357A`, `0x64C8` |

`R01;` requests an average of 30 fresh conversions on ADC channel AN0
(`0x1372`). This is the analog feedback input, not a heading, pulse count,
or motor-current reading. The first two reply bytes are in the opposite order
from the `R21;` prefix.
`AI1;` clears the precision flag; `BI1;` sets it. Neither is an instruction
to change the precision of `R21;`.

### Read-only diagnostics worth considering

- **Configured board role:** `RT1;` reads the stored advanced-options word
  and returns `T`, SOH, an unsigned decimal value, `;`. In this image, bit 3
  (`0x0008`) of that word selects elevation at startup. The loader reads
  EEPROM `0x26` into RAM `0x0A1`/`0x0A2` (`0x0A9A`), then startup assigns
  the role flag in RAM `0x0B2` bit 0 from it (`0x8BD4`-`0x8BEA`).
  This is a one-query check for a swapped endpoint on a normally initialized
  board, not a live sensor reading. Like other parameter reads, it is
  handled only by normal dispatch.
- **Active-role heading:** `A?1;` and `E?1;` are not listed in Appendix F
  or the [Az/El Version 2 addendum](https://www.greenheronengineering.com/wp-content/uploads/2022/11/RT-21-Az-El-Version-2-Manual.pdf).
  They return an unsigned `BI1;`-style heading only on the matching role;
  the wrong role is silent. Both legacy AzEl samples also have the role
  checks, but the standard 4.13.2 parser does not. A timeout does not
  establish the opposite role; do not make these the default poll.
- **Feedback troubleshooting:** `R01;` is documented, but its exact reply here
  is `0`, SOH, four digits, `;` (for example `30 01 30 35 31 32 3B` in hex
  for an ADC count of 512). It can help distinguish a steady or erratic analog
  signal from the reported heading on a potentiometer or analog inclinometer
  setup. It does not expose live pulse counts on a pulse-feedback installation.
- **Stored timeout:** `RP1;` reads the rotor-fail setting, not the live timer
  or last fault. It returns `P`, SOH, a decimal value, `;`. EEPROM `0x1E`
  loads into RAM `0x13A`/`0x13B` (`0x0A4A`), and the no-motion check uses
  that value (`0x4CB4`-`0x4CD4`).

These are static findings, not validated replies from installed hardware.
None of these additional commands is currently on the client's allowlist.

### Status and elevation

The formatter copies RAM `0x30F` into the third byte of the reply unchanged
(`0x413C`, `0x418E`, `0x41E8`, `0x4230`). The callers supply constants:

| Hex | Meaning in this image | Current console |
|---|---|---|
| `00` | Normal handler | Normal |
| `01` | Busy handler, calibration flag clear | Busy |
| `09` | Busy handler, RAM `0x064` bit 6 set on the auto-calibration path (`0x585C`) | Busy (auto-calibration) |

There is no `02`-`05` assignment at these call sites. Fault messages are
selected separately using RAM `0x063` (`0x4B02`). The no-motion check stores
`01` in that register (`0x4CD4`); the display branch selects `NO MOTION`
(`0x4B5A`) and sends it to the display driver (`0x4BFC`). The serial
dispatcher called from the same fault path (`0x4C48`) still uses the ordinary
busy `R21;` codes. Reviewing the normal and busy reply paths did not reveal
another live fault query or an unsolicited `NO MOTION` event. Neither the manual's
running/stopped values nor the standard RT-21's fault codes describe this image's
`R21;` generator. A stationary `01` is possible without a corrupted packet.
Use **Normal / Busy / Busy (auto-calibration)** as descriptions of these
paths; do not use them as proof of motion, stopping or absence of faults.

The heading calculation wraps tenths modulo 3600 (`0x1F42`). `BI1;` prints
that unsigned value. `R21;` additionally tests elevation mode (RAM `0x0B2`
bit 0) and the **whole-degree** field (RAM `0x065`-`0x068`) against 260
(`0x40F4`). Above 260 it prints `-` and the magnitude `3600 - tenths` with
one decimal place (`0x4110`, `0x419E`). It does not use a 180-degree cutoff.
For example, the same synthetic 355.0-degree reading would yield `355.0;`
from `BI1;` but `01 30 00 3E 2D 35 2E 30 3B` (normal, `-5.0`) from `R21;`.
No negative sample is present in the captures.

### Client implications

1. `parse_model` and `parse_heading` support the captured framing, unlike a
   literal reading of Appendix F's SOH rule. The other model's SOH-prefixed
   forms are compatibility cases, not outputs established for this image.
2. `parse_status(..., model="AzEl 2.013")` preserves the signed measurement,
   status octet, and raw frame without converting unsigned readings. The client
   selects this parser format after `read_model()` on the same connection.
   `BI1;` parsing and target validation remain unsigned.
3. The console identifies each board using `R11;` before polling. A timeout
   there, or on a manual `model` command, can be consistent with a busy board
   even when heading queries work. A timeout alone cannot distinguish busy
   dispatch, output routing, or a link failure. It is not `unsolicited_input`.
   The transport still closes on failure and requires explicit reconnection.
4. The remaining reads are not on the client's allowlist. In particular,
   **reading slot C is not passive**: `RC1;` saves the live four-byte count
   to EEPROM at offset `0x3C` before reading it back (`0x64C8`-`0x657A`).
   Do not add a blanket `R` passthrough or scan the alphabet.

## Motion and other state-changing commands

This is a recognition map, not a recommended test sequence. Only `AP`, `AM`
and `ST` below are exposed by `MotionClient`. None has a positive acceptance
reply in the traced branches. A successful write only means bytes were sent.

| Form | Firmware behavior | Evidence |
|---|---|---|
| `AP1ddd[.t];` | Parses three fixed digit positions and optional tenths into RAM `0x115`-`0x116`. Ordinary `AP` stages; the normal handler clears the command buffer. | `0x2E8E`, `0x3278`, `0x6BDA`, `0x6D58` |
| `AM1;` | Uses the stored target. Normal path checks the target, applies offset/wrap and route logic, and can skip the move. Busy path has separate conditional retarget/stop logic. | `0x31D2`, `0x6D60`, `0x4552`, `0x441C` |
| `ST1;` or `;` | Same parser ID `04`. Busy handler sets a stop-request flag (RAM `0x0B2` bit 7); no corresponding normal-handler action or stop confirmation. | `0x2FEC`, `0x3128`, `0x454A`, `0x43F2` |
| `AW1ddd[.t];` | Shares target parsing but takes the counter/heading calibration path, not ordinary staging. | `0x3286`, `0x6BDC` |
| `AA1;` / `AB1;` | Directional jog paths. In the busy handler both refresh the same timer; not a guaranteed direction change. | `0x320A`, `0x3240`, `0x5C34`, `0x5CC4`, `0x449E` |
| `C01;` / `C11;` | Calibration routines; reply formatter emits ASCII `6;`, not the binary ACK used for parameter writes. | `0x61EE`, `0x6232`, `0x5AAC` |
| `AV...` | Special parser branch checks `?` at zero-based offset 6 and stores a bounded value. No matching general reply case found for ID `0E`. | `0x3160` |
| `AZ1;` / `EL1;` | Role-gated **exact literal** comparisons leading to target parsing and potentially the start path. Not evidence for a usable variable-length target grammar. | `0x3344`, `0x338A`, `0x2E16` |

The parser tests CR at zero-based offset 6 or 8 **before the terminating
semicolon** (`0x32A0`). This selects the start ID rather than the stage ID
for both `AP` and `AW`. Do not add terminal line endings. The client correctly
uses fixed-width `AP1ddd.t;` without CR. It also rejects 360.0, although the
initial firmware start check permits up to 3600 tenths. That check is not a
mechanical travel limit.

**Staging during busy handling is particularly uncertain.** The common parser
stores the target before returning ID `02`. The busy dispatcher has no `02`
case and lacks the normal path's accumulator clear. A subsequent command may
therefore be parsed against retained input. Do not assume `AP` and `AM` form
an atomic operation, infer acceptance from `R21;`, or retry a movement
automatically. This is a static risk, not an observed hardware failure.

## Configuration and service families (not client features)

- Ordinary letter reads index two-byte EEPROM slots by `2 * (X - 'A')`
  (`0x65F6`). H and I pass through an offset/wrap conversion (`0x5DD8`).
  C is the counter exception above, not simply "reserved" as in Appendix F.
  The startup loader (`0x0920`) also reads slots W and Z; a letter being
  accepted does not establish its units or that it is safe to change.
- The write parser recognizes `WXn<value>;` for letters A-Z with selector
  `0` or `1` after normalization (`0x34F8`). The normal handler queues
  `06 <letter> 3B` **before** the persistence path (`0x688C`, `0x6AC0`).
  D and U have upper clamps of 359 and 180, H/I have special conversions,
  and J can reinitialize multiple settings. Selector `0` additionally saves
  the count and reloads settings (`0x6B00`); this is not evidence of a
  full processor reset for every write. An ACK does not verify stored data.
- `W00;` invokes defaults handling in the shared parser (`0x3540`).
  The message branch matches `W88` (`0x3524`, `0x66B8`), not the manual's
  generic `W0n` notation. `!>1;` has a mode-gated auto-calibration path
  (`0x6140`). `B21;` and `BU1;` lead to service/restart paths (`0x6342`,
  `0x6428`), not telemetry. Do not probe these to discover capabilities.

The map does not establish pin-to-connector routing, physical limits, exact
timing under load, installed settings, or whether other firmware revisions
implement the same branches.
