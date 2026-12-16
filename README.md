# greenheron-rt21

Independent, pre-alpha Python library for read-only Green Heron RT-21 and
RT-21 Az/El observations. It has no runtime dependencies.
Python 3.11+, POSIX (including Linux); no Windows transport support yet.
Source: [getpwnam/greenheron-rt21](https://github.com/getpwnam/greenheron-rt21).
The Python import is `rt21`; the distribution name is `greenheron-rt21`.
Not published to PyPI.

## Local installation

```sh
git clone https://github.com/getpwnam/greenheron-rt21.git
cd greenheron-rt21
uv venv --python python3 .venv
uv pip install --python .venv/bin/python3 -e '.[test]'
.venv/bin/python3 -m pytest -q
.venv/bin/python3 -m ruff check .
```

## Read-only terminal console

Run `rt21-console` in an interactive POSIX terminal (at least 32 columns by
6 rows for one axis or 8 rows for both) after confirming exclusive ownership
of each channel, idle hardware,
operator supervision and an independent local stop. The TCP example uses a
documentation address; replace it only with an authorized endpoint.

```sh
.venv/bin/rt21-console --az tcp://192.0.2.10:10001
.venv/bin/rt21-console --az tcp://192.0.2.10:10001 --el /dev/ttyUSB0 --baud 4800
```

Specify either axis or both, using a distinct endpoint for each. TCP accepts
a hostname or IP address (bracket IPv6 addresses); hostnames are resolved at
startup. Direct serial accepts POSIX device paths such as `/dev/ttyUSB0`
or `/dev/serial/by-id/...`. `COM` ports are recognized but not supported by the
POSIX-only transport. `--baud` applies to all configured serial endpoints.

The status strip puts each axis's model/firmware and status on its header,
above the controller-reported heading. Each axis is polled independently about
once a second; use `--poll SECONDS` or the `poll SECONDS` command to choose an
interval from 0.1 to 60 seconds (`poll` alone shows the current interval).
The verified firmware versions below use `R21;` to get heading and status in
one reply. Recognized model strings with unverified versions use `BI1;` for
heading only and show `Motor: Unknown`. The console labels `01` as
`Controller: Busy`: the busy handler can answer even when the heading is
unchanged. The first status
and subsequent changes are logged in the transcript even with debug off, so
sampled pulses remain visible. Pulses between polls can be missed.
`Position changing` means the last two heading readings differ. Neither heading
changes nor controller status prove that a motor is running or stopped.

Type `model` (`R11;`), `heading` (`BI1;`), or `help`. Use Up/Down to recall
recent commands and `quit`/`q`, Ctrl-D, or Ctrl-C to exit. Queries apply to all connected
axes. On AzEl 2.013, the explicit `heading` command logs the unsigned `BI1;`
reading without replacing the live `R21;` sample, which can be signed.
If a query fails, the console clears that axis's readings and stops
polling it until you explicitly enter `connect`.
No arbitrary commands, motion, or configuration operations are available.
Type `clear` or `cls` to clear the scrollback without clearing the live status
or command history.

Start with `--debug`, or type `debug`, `debug on`, or `debug off`, to show the
bytes of each transaction in the transcript as hex with a printable-ASCII
column, for example `AZ SEND 52 32 31 3b |R21;|`. Background polls are
included. RECV shows every byte read during the query, including unexpected
data read before the connection is closed. Debug mode also shows the raw status
code and the age of the last heading reading in the status strip.

Start with `--timestamps`, or use `timestamps [on|off]` (alias `ts [on|off]`),
to prefix each log line with its local arrival time
(`HH:MM:SS.mmm`). Lines are stamped when logged, so toggling also applies to
existing history.

### Watching an expected move

`watch AXIS TARGET TIMEOUT TOLERANCE` declares a target locally. It **does
not move the antenna**, send extra queries, or stop the motor. For example:

```text
watch az 185.0 5 0.5
watch el -5.0 8 0.2
watch az off
```

Each axis has its own watch. Target and tolerance are in degrees; timeout is
in seconds. Both timeout and tolerance are required. Select a timeout longer
than the polling interval and the longest expected gap between heading
changes, including startup, slow pulses and deceleration. The numbers above
are examples, not hardware defaults. Repeating `watch` replaces that axis's
target. `off` cancels only the watch.

The first fresh sample starts the timer. Each change resets it, even if the
heading is moving away. An unchanged reading at or beyond the timeout, outside
tolerance, produces **Suspected stall**. Monitoring continues so a later
change can clear the warning. The first sample within tolerance ends the
watch; this does not confirm settling or stopping. The live heading line
shows the active watch state and the transcript logs transitions. Losing the
connection or changing model cancels the watch.

The watchdog cannot distinguish a stall from lost pulse feedback, a canceled
move, or a move that never started. Jitter can mask a stall. Controller busy
status alone neither arms nor resets it.

### Library watchdog

`MovementWatchdog` performs no I/O. Create one per expected move and pass
fresh readings from your existing polling loop. For example, using simulated
samples with monotonic timestamps:

```python
from rt21 import MovementWatchdog, MoveState

watch = MovementWatchdog(axis="az", target_deg=0.2, timeout_s=5, tolerance_deg=0.1)
watch.observe(359.0, now=10)
assert watch.observe(359.0, now=15) is MoveState.SUSPECTED_STALL
assert watch.observe(0.2, now=16) is MoveState.ARRIVED
```

Omit `now` to use the monotonic clock. Only fresh observations advance the
watch; never feed cached values while disconnected. Discard the watch on
lost telemetry, cancellation or retargeting. Azimuth uses shortest angular
distance across north, not the controller's planned route. Elevation compares
linearly: keep the target and readings in the same signed or unsigned
representation. Use `read_status().raw_heading_deg` for signed AzEl 2.013
readings after `read_model()`. The watchdog does not change motion commands
or replace the controller's protection.

## Read-only use

Only run these examples after confirming exclusive ownership of the exact
channel, idle hardware, operator supervision and an independent local stop.
Construction does not connect; entering the context opens the connection.

```python
from rt21 import Client, TCP

# Documentation address: replace only with an explicitly authorized endpoint.
with Client(TCP("192.0.2.10", 10001)) as controller:
    print(controller.read_model())
    print(controller.read_heading())
```

For direct serial use `Serial("/dev/serial/by-id/your-controller", baud=4800)`
instead of `TCP(...)`. The serial transport sets 8N1 with no flow control and
requests OS terminal exclusivity; that does not prove no prior process owns it.
Do not connect two clients to the same hardware or displace another bridge
client. A composite Az/El setup uses separate physical channels; both use query
digit `1`. The transport bridge vendor is irrelevant.

`Options` defaults: `connect_timeout_s=2`, `write_timeout_s=1`,
`read_timeout_s=2`, `max_frame_bytes=128`. Timeouts must be finite, greater than
zero and at most 30 seconds; frame size must be an integer from 32 through 1024.
Read/write deadlines cover the whole operation, not individual fragments.
The read timeout also bounds a competing transaction's lock wait. Serial open
and configuration use nonblocking operations with elapsed-budget checks, not
kernel-level cancellation. TCP requires a numeric IPv4/IPv6 address so DNS
cannot bypass the connection deadline.

Transactions are serialized within a client. Any query/parsing failure closes
the connection; subsequent reads fail until explicit `connect()`. There is no
automatic reconnect, retry or command replay. Extra queued bytes after a frame
are rejected, including a short read ending exactly at its semicolon; clean
EOF after a complete response is accepted. A later reply arriving after the
queue check cannot be ruled out. Serial reconnects may retain delayed data.
Transport connectivity or a returned heading is not proof of stopping.

Pass `trace=callback` to `Client` or `MotionClient` to observe wire bytes for
debugging. The callback receives `("SEND", bytes)` for each write, including
any partial write before a failure, and `("RECV", bytes)` once per query with
every byte read, including rejected unexpected data. It is called on the
transaction thread while the lock is held, so keep it fast and non-raising.

## Supported wire variants

See the [AzEl 2.013 serial protocol map](docs/azel-2.013-serial.md) for
firmware-specific framing and commands. `R11;` can go unanswered while busy
on all four sampled versions.

| Model returned by `read_model()` | `R21;` field after SOH, before raw status | Heading | Console status codes |
|---|---|---|---|
| `AzEl/RT-21 1.03`, `AzEl/RT-21 1.04` | ASCII `0` | Unsigned | `00` Normal, `01` Busy |
| `AzEl 2.013` | ASCII `0` | Can be signed in elevation mode | `00` Normal, `01` Busy, `09` Busy (auto-calibration) |
| `RT-21 4.13.2` | ASCII decimal field of variable width | Unsigned | `00` Normal, `01` Busy, `02`–`05` fault mappings |

- Model replies from these images are `1`, SOH, model text, `;`. The
  manual-derived `SOH RT-21 Version X.Y ;` form is also accepted. Returned text
  excludes framing bytes. Only the exact identities in the table select a
  firmware profile; a recognized model family alone is not enough.
- Heading: the manual-derived SOH plus three digits and tenths, or an unprefixed
  one-to-three-digit number with optional single leading space and exactly one
  decimal place. Range 0.0–359.9. No integer fallback, trailing whitespace,
  arbitrary stripping of control bytes or signed elevation conversion.
- `Client.read_status()` sends `R21;`. Call `read_model()` on the same connection
  first to select that model's reply format. Without a verified model, an
  explicit status query retains the original unsigned ASCII-`0` reply parser.
  The raw frame and status octet are preserved. No status is proof of movement,
  stopping, or the absence of a fault.

The read-only client and console send only `R11;`, `BI1;`, and `R21;`. There is no
arbitrary command passthrough, stop assurance, reset, calibration or EEPROM operation.
Never use a bare semicolon for initialization: it is also a stop command.
Freshness policy, per-axis health, physical calibration, resource ownership
and application integration belong to the caller.

## Offline raw-status parsing

```python
from rt21 import parse_status

reply = parse_status(b"\x010\x01>184.2;")
print(reply.raw_heading_deg, reply.raw_status_code, reply.raw_frame)

elevation = parse_status(b"\x010\x09>-5.0;", model="AzEl 2.013")
print(elevation.raw_heading_deg)
```

`StatusReply` is immutable. `raw_status_code` is the original octet, not a
boolean or a qualified enum: fault-like and unknown codes are preserved without
being labelled stopped. NUL and SOH-valued status bytes are not stripped.
Malformed framing, extra replies, trailing line endings, unsupported precision
and headings outside the selected wire format's range raise classified
`RT21Error`. Signed elevation and the standard decimal prefix require the
matching model; neither is inferred from the reply. This pure parser performs
no I/O; `Client.read_status()` uses the same parser.

## Explicit motion transport

`MotionClient` is a separate opt-in subclass, not an automatic upgrade of
`Client`. It adds `stage_heading(degrees)` (`AP1xxx.y;`, without CR), `start()`
(`AM1;`) and `stop()` (`ST1;`). It inherits `read_status()` from `Client`.
Targets must be finite, unsigned, within 0.0-359.9 and on the 0.1-degree grid.
The caller must enforce installed mechanical limits, route safety, exclusive
ownership and operation authority before dispatch.

All methods share the same connection and transaction lock. Writes have bounded
deadlines, return no device acknowledgement, and are never retried or replayed.
A transport/protocol failure closes the channel; subsequent methods fail until
the caller explicitly reconnects. Reconnection is not safe motion reconciliation.
Construction, connection and shutdown never start or stop the motor.
The transport cannot establish physical stopping or interpret raw status codes.
There is no immediate-CR command, arbitrary console or heartbeat.

`stage_heading` and `start` accept an optional `before_write` callback. It
revalidates caller authority, cancellation and deadlines after acquiring the
transaction lock and again after each writable wait, before every partial write.
An exception aborts and closes the channel without replay; a partially written
command remains uncertain. Stop requests are not blocked by this movement guard.

## Evidence

The sanitized fixture contains the authorized 2026-12-12 stopped-axis capture:
both controllers returned `AzEl 2.013`, with headings 180.0 and 0.0 independently
confirmed by the operator. Endpoints are intentionally omitted.

The [RT-21 manual, Appendix F, printed page 43](https://www.greenheronengineering.com/wp-content/uploads/2019/08/RT-21_Manual_current.pdf#page=47)
describes `R21;` as heading plus status (`1` running / `2` stopped), but gives
no byte layout. Those values do not establish the meaning of the observed
Az/El binary prefix. Both axes were stopped, yet one prefix byte differed.
The exact captured prefixes were `01 30 00 3e` (azimuth) and `01 30 01 3e`
(elevation), each followed by its `BI1;` heading reply. ASCII `0` is `30`;
neither the common ASCII `0` nor the differing binary byte can be equated to
the manual's `1`/`2` status values. The AzEl 2.013 firmware supplies `00`
in normal dispatch, `01` in busy dispatch, and `09` in busy dispatch with
the auto-calibration flag set. Standard 4.13.2 maps `02` to no motion, `03` to
pot calibration error (mapping exists, but reachability was not established),
`04` to pot out of range, and `05` to counter range error. The console only
uses these fault labels for that standard firmware profile. The other firmware
variants were analyzed statically, not verified on hardware.
The later 2026-12-13 capture recorded azimuth changing from 184.0 to 186.1,
with sustained status `01` followed by `00`, while unchanged elevation still
produced isolated `01` pulses. The transition fixture preserves six exact
samples; tests cover every split boundary.
That is why the display reports controller status rather than treating it as
physical running/stopped evidence.
The [Az/El addendum](https://www.manualslib.com/manual/1481759/Green-Heron-Rt-21.html)
describes separate boards and serial ports, not a complete `R21;` grammar.

## Release status

PyPI name availability, license selection and release workflow remain to be
established before a package release; no license grant is asserted by this scaffold.
