# greenheron-rt21

Independent, pre-alpha Python library for read-only Green Heron RT-21 and
RT-21 Az/El observations. No WaveScope or third-party runtime dependencies.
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

## Supported wire variants

- Model: the manual-derived `SOH RT-21 Version X.Y ;` form (no surrounding
  spaces/quotes), or observed `1 SOH AzEl 2.013 ;` with the same exact framing
  and a numeric version. Returned text excludes framing bytes.
- Heading: the manual-derived SOH plus three digits and tenths, or an unprefixed
  one-to-three-digit number with optional single leading space and exactly one
  decimal place. Range 0.0–359.9. No integer fallback, trailing whitespace,
  arbitrary stripping of control bytes or signed elevation conversion.
- Read-only `Client` does not transmit `R21;`. Offline `parse_status` accepts only
  the captured `SOH / ASCII 0 / opaque byte / > / heading / ;` family, retaining
  exact bytes and an uninterpreted status code. Running/stopped mapping remains
  unqualified; no generic ASCII status format is guessed.

The public client sends only `R11;` and `BI1;`. There is no arbitrary command
console, stop assurance, reset, calibration or EEPROM operation.
Never use a bare semicolon for initialization: it is also a stop command.
Freshness policy, per-axis health, physical calibration, resource ownership
and application integration belong to the caller.

## Offline raw-status parsing

```python
from rt21 import parse_status

reply = parse_status(b"\x010\x01>184.2;")
print(reply.raw_heading_deg, reply.raw_status_code, reply.raw_frame)
```

`StatusReply` is immutable. `raw_status_code` is the original octet, not a
boolean or a qualified enum: fault-like and unknown codes are preserved without
being labelled stopped. NUL and SOH-valued status bytes are not stripped.
Malformed framing, extra replies, trailing line endings, unsupported precision
and headings outside 0.0-359.9 raise classified `RT21Error`. Signed elevation
and other prefix families remain unsupported rather than normalized or guessed.
This pure parser performs no I/O; `Client` and the query whitelist are unchanged.

## Explicit motion transport

`MotionClient` is a separate opt-in subclass, not an automatic upgrade of
`Client`. It adds `stage_heading(degrees)` (`AP1xxx.y;`, without CR), `start()`
(`AM1;`), `stop()` (`ST1;`) and `read_status()` (`R21;`, opaque `StatusReply`).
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
the manual's `1`/`2` status values. Axis/mode and movement flags are hypotheses,
not decoded fields. A supervised running-state capture or vendor clarification
is needed before exposing motion status on both axes and in both directions.
The later 2026-12-13 capture recorded azimuth changing from 184.0 to 186.1,
with sustained status `01` followed by `00`, while unchanged elevation still
produced isolated `01` pulses. The transition fixture preserves six exact
samples with pinned WaveScope provenance; tests cover every split boundary.
This supports lossless parsing, not a physical running/stopped interpretation.
The [Az/El addendum](https://www.manualslib.com/manual/1481759/Green-Heron-Rt-21.html)
describes separate boards and serial ports, not a complete `R21;` grammar.
[Hamlib's RT-21 readback implementation](https://github.com/Hamlib/Hamlib/blob/195ed0154378d6a0d6413036e73a5a056d9e3243/rotators/rotorez/rotorez.c)
independently documents unprefixed, space-padded tenths replies. No code from
external controller projects was copied.

The [usa4148/rt21-controller decoder](https://github.com/usa4148/rt21-controller/blob/80404011bd7ab84ed68f228b42a004258f5f7775/rt21_web.py#L375)
reports the same binary shape on a different firmware/bridge combination and
interprets binary `0` as idle and `1` as moving. That mapping conflicts with
our operator-confirmed stopped elevation sample (`01`). It is a useful lead,
not an established mapping for AzEl 2.013, and is not adopted here.

## Origin and release status

Extracted from the WaveScope RT-21 work, separating protocol/transport from
equipment policy. The library-backed equipment adapter and read-only position
indicator are proposed in
[getpwnam/wavescope#2124](https://github.com/getpwnam/wavescope/pull/2124).
The projects remain separately packaged; WaveScope pins an immutable Git revision.
PyPI name availability, license selection and release workflow remain to be
established before a package release; no license grant is asserted by this scaffold.
