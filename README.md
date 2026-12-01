# succorfish_driver

A transparent ROS 2 **serial bridge** for the Succorfish Delphis modem and the
Teensy 4.1 OWTT front-end. One node exclusively owns a single serial port and
exposes it to the rest of the ROS graph as a protocol-agnostic serial pipe, so
other nodes never open the port themselves — they just publish/subscribe topics
(or call a service).

This repo is normally consumed as a git submodule of the `serial_ping` meta-repo,
but it builds standalone in any ROS 2 (Jazzy) workspace.

## Packages

| Package | Build type | Purpose |
|---------|-----------|---------|
| `succorfish_driver` | `ament_python` | The bridge node (`succorfish_driver_node`). |
| `succorfish_msgs` | `ament_cmake` / `rosidl` | `Topics.msg` (centralized names), `SerialLine.msg`, `SerialFrame.msg`, `SendCommand.srv`. |

## Architecture

```
            RX_TOPIC (SerialLine)            +-----------------+
   clients <----------------------------     |                 |
            RX_BYTES_TOPIC (SerialFrame)     | succorfish_     |  serial   +--------+
   clients <----------------------------     | driver_node     | <-------> | modem  |
                                             | (owns the port) |           +--------+
   clients ---------------------------->     |                 |
            TX_TOPIC (std_msgs/String)       |                 |
   clients ---------------------------->     |                 |
            TX_BYTES_TOPIC (SerialFrame)     +-----------------+
                                             |
   clients <===== SendCommand srv =====>
            STATUS_TOPIC (std_msgs/Bool, latched)
```

Existing nodes keep using the string topics. Binary NM3 payloads (`$B`/`$U` data
that may include CR/LF) use the byte topics. The driver understands **only** the
vendor length prefix on inbound `#B`/`#U` so those frames are not split on an
interior newline; everything else is still newline-delimited. Application
codecs stay client-side.

The serial link itself is pluggable: the `backend` parameter swaps the real port
for an in-memory pretend modem without the client nodes noticing (see
[Backends](#backends-where-the-bytes-come-from)). The `test` backend reads TX
as text lines, apart from a whole `$B<nn><payload>` written in one go, which it
echoes like the modem. In the SMaRC Unity sim no driver runs: each vehicle's
`SuccorfishModem_PubSub` serves this same ROS interface itself.

## ROS interface

Names are constants in `succorfish_msgs/msg/Topics.msg` (import as
`from succorfish_msgs.msg import Topics`). Defaults (relative, namespaced at runtime):

| Constant | Name | Type | Direction |
|----------|------|------|-----------|
| `RX_TOPIC` | `succorfish/rx` | `succorfish_msgs/SerialLine` | driver -> clients, inbound **text** lines (printable `#B`/`#U` included) |
| `TX_TOPIC` | `succorfish/tx` | `std_msgs/String` | clients -> driver, raw command written to the port (driver appends `\r\n`) |
| `RX_BYTES_TOPIC` | `succorfish/rx_bytes` | `succorfish_msgs/SerialFrame` | driver -> clients, every inbound frame as raw bytes (CRLF stripped) |
| `TX_BYTES_TOPIC` | `succorfish/tx_bytes` | `succorfish_msgs/SerialFrame` | clients -> driver, raw UART bytes (**no** terminator appended) |
| `STATUS_TOPIC` | `succorfish/connected` | `std_msgs/Bool` (latched) | driver -> clients, link up/down |
| `SEND_COMMAND_SERVICE` | `succorfish/send_command` | `succorfish_msgs/SendCommand` | synchronous request/response |
| `SHUTDOWN_COMMAND_TOPIC` | `succorfish/shutdown_command` | `std_msgs/String` (latched) | clients -> driver, command to write on graceful exit |

### Shutdown command (on-exit hook)

The driver stays protocol-agnostic but can guarantee a final command reaches the
wire when *it* shuts down. A client publishes an opaque string (latched) to
`SHUTDOWN_COMMAND_TOPIC` **once at startup**; the driver remembers the last value
and writes it to the port — then flushes and closes — on a graceful exit. Because
the registration happens up front and the driver is the last holder of the open
port, the command is delivered regardless of shutdown ordering (no race even when
the driver and the client are torn down together).

The meaning of the string lives entirely with the registering node. For example,
OWTT-capable nodes register `$Y<id>W` (Teensy wire mode) so the modem is always
returned to wire mode; the plain Succorfish profile registers nothing and the
driver writes nothing on exit. Clients using `serial_ping_pkg` do this via
`DriverClient.register_shutdown_command(...)`.

### Byte pipe (`SerialFrame`)

NM3 `$B` / `$U` / `$M` payloads may be any byte value, including CR/LF. The
string topics cannot carry that: `std_msgs/String` is UTF-8, and a newline in
the payload would split a line-based RX parser.

`SerialFrame.data` is the raw UART bytes. On TX the driver writes them as-is
(NM3 commands need no terminator). On RX it publishes one frame per complete
record:

- `#B<aaa><nn><data>[trailer]` / `#U<nn><data>[trailer]` — consume `nn` payload
  bytes first, then the ASCII LQI/Doppler/timestamp trailer until CRLF.
- Everything else — split on newline as before.

If a `#B`/`#U` payload is 7-bit printable ASCII it is **also** published on
`succorfish/rx`, so existing OWTT/GPS nodes keep working. Binary payloads appear
only on `succorfish/rx_bytes`. `$C` CIR dumps are out of scope (not length-
prefixed the same way).

`DriverClient.write_bytes(...)` / `on_frame=` wrap this. DCCL `$K` and `$B` go out `write_bytes`. ASCII relay `$B` and `$Y` stay on `tx`. ASCII digits vs packed DCCL bits is the codec, not these topics — in the usual checkout see `serial_ping_pkg/proto/README.md`.

### SendCommand service

Write a command and (optionally) wait for a reply line — useful for the blocking
request/response interactions (e.g. a ping):

```
string command                 # raw command to write
bool   append_terminator true  # append the configured terminator (\r\n)
string expect_regex            # if non-empty, wait for a line matching this regex
float64 timeout                # seconds to wait (<=0 = write and return)
---
bool     success               # written, and (if expect_regex) matched before timeout
string   matched_line          # first line matching expect_regex
string[] lines                 # all lines received during the wait
string   message               # status / error detail
```

An `expect_regex` that does not compile is refused before anything is written:
`success` is false and `message` starts with `bad expect_regex`.

## Hardware profiles (the two configs)

Two bundled config files, one per hardware stack:

| File | Port | Baud | Talks to |
|------|------|------|----------|
| `config/succorfish.yaml` | `/dev/ttyUSB0` (fallback `ttyUSB1`) | 9600 | Succorfish Delphis modem directly |
| `config/teensy.yaml` | `/dev/ttyACM0` (fallback `ttyACM1`) | 115200 | Teensy 4.1 OWTT front-end |

Parameters: `serial.port`, `serial.port_fallback`, `serial.baudrate`,
`serial.timeout`, `command_terminator`, `encoding`, `reconnect_delay_s`,
`reader_stall_s`,
`recent_lines_buffer`, `min_tx_gap_s`, `profile`, `backend`. The node
reconnects automatically on link loss. A port given with `serial_port:=`
(`serial.port_override`, e.g. a `/dev/serial/by-id/` link) is the only port the
driver opens: while it is missing the driver waits for it and says so, and never
falls back to the profile's ports, which may belong to another box. An unknown
`backend` stops the node at startup. `reader_stall_s` (default 10) is how long
the reader may go without marking progress before the process exits. A FastDDS
shared-memory deadlock sticks the publish inside the reader and raises nothing,
so a fresh process is the way out. The limit has to be longer than
`serial.timeout` and `reconnect_delay_s`.

`succorfish_driver.launch` respawns the driver 3 s after it exits, so a
stalled reader comes back on its own: a stall exits without writing anything,
the new process reopens the same port and serves the same topics and service,
and the shutdown command a client registered is latched and reaches it. A
driver killed by hand (SIGTERM) shuts down gracefully instead: it writes that
shutdown command (WIRE on a Teensy) and then comes back, while the leader or
follower does not send its `$Y` again. To stop the driver, stop the launch
(Ctrl-C stops it for good); to restart it, restart the whole bringup. A
startup error such as an unknown `backend` exits too, and then repeats in the
log every 3 s, its traceback between launch's "process has died" and "process
started" lines, until the launch is fixed.

Outbound writes share one TX session: `SendCommand` holds it until the optional
reply wait finishes, so a second node publishing on `succorfish/tx` cannot land
`$B` while a ping is in flight. `min_tx_gap_s` (default 0) adds extra spacing
after each write; set ~0.8–1.0 if a fire-and-forget command must not overlap a
modem acoustic burst.

## Backends (where the bytes come from)

The driver's value is its ROS contract, not the wire underneath it. The
`backend` parameter selects the byte source; every backend exposes the same
interface to the driver, so RX/TX/SendCommand/shutdown behave identically no
matter which one is active:

| `backend` | Needs hardware? | What it is |
|-----------|-----------------|------------|
| `serial` (default) | yes | The real `pyserial` port (a Succorfish modem or Teensy). |
| `test` (alias `dummy`) | no | An in-memory **pretend modem** that answers commands the way the firmware would. |

This is what lets you swap the Succorfish for anything that speaks the same
language (a different physical modem, a simulator, a stub) by changing only the
driver — the client nodes never notice.

### `test` backend — pretend modem

Answers per the active `profile`, deterministically and with no port:

- both: a `$B<nn><payload>` broadcast → `$B<nn>`, the NM3's answer when it
  takes the frame.
- both: `$P<id>` → `#R<id>T<ticks>`, where `ticks` encodes `test.range_m`
  at `test.sound_velocity` (one count is `nm3_frame.PING_TICK_S`, 31.25 µs of
  one-way flight), so the client recovers that range. The Teensy forwards it
  to the modem as the board does every line that is not its own
  (`$Y`/`$G`/`$K`/`$Z`).
- `teensy`: a `$Y` config is answered as the board answers it: `#A<id>` then
  `#Y,OK,<id>,<mode>` (`#Y,OK,<id>,T,<listen>,<period>` for a transmitter), or
  `#E,Y,<reason>,<command>` with the firmware's reason (`BAD_OWN_ID`,
  `BAD_MODE`, `BAD_EXTRA`, `BAD_ARGS`, `BAD_LISTEN_ID`, `BAD_PERIOD`). The OWTT
  nodes gate on `#Y,OK` and retry on `#E,Y`.

Optional fault injection stress-tests client robustness: `test.fault.drop_prob`
drops replies, `test.fault.garble_prob` corrupts them (both logged). Knobs:
`test.range_m`, `test.sound_velocity`, `test.fault.drop_prob`,
`test.fault.garble_prob`.

## Run

```bash
# Succorfish modem profile (default)
ros2 launch succorfish_driver succorfish_driver.launch

# Teensy front-end profile
ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy

# Namespace the node per robot (e.g. 'sam')
ros2 launch succorfish_driver succorfish_driver.launch profile:=teensy namespace:=sam

# Bring your own params file (overrides the profile file)
ros2 launch succorfish_driver succorfish_driver.launch config_file:=/abs/path/to/serial.yaml

# No hardware: in-memory pretend modem
ros2 launch succorfish_driver succorfish_driver.launch backend:=test

# Or run the node directly
ros2 run succorfish_driver succorfish_driver_node --ros-args \
    --params-file $(ros2 pkg prefix succorfish_driver)/share/succorfish_driver/config/succorfish.yaml
```

Quick manual check once running:

```bash
# After the namespace:=sam launch above. A driver with no namespace publishes /succorfish/…
ros2 topic echo /sam/succorfish/rx
ros2 topic echo /sam/succorfish/rx_bytes
ros2 topic pub --once /sam/succorfish/tx std_msgs/String '{data: "$P001"}'
ros2 service call /sam/succorfish/send_command succorfish_msgs/srv/SendCommand \
    '{command: "$P001", append_terminator: true, expect_regex: "T\\d+", timeout: 3.0}'
```

## Tests

```bash
colcon test --packages-select succorfish_driver
# or, from the inner package directory that contains test/:
python3 -m pytest test/ -q
```

`test/test_first_match.py` covers the `SendCommand` reply match; `test/test_frame_assembler.py`
covers length-prefixed `#B`/`#U` (including an interior LF). The pty-based
`test/test_driver_integration.py` exercises RX/TX/SendCommand, the byte topics,
and the on-exit shutdown-command write over a virtual serial port. `test/test_backends.py`
unit-tests the `test` backend logic (no ROS), and
`test/test_backend_modes.py` runs the `test` backend end-to-end over a real
rclpy graph (no hardware).

## Using it from other nodes

All `serial_ping_pkg` nodes now talk to the driver instead of opening a port. The
`serial_ping_pkg.common.driver_client.DriverClient` helper wraps the interface:

1. Construct `DriverClient(node, on_line=...)` — it sets up the RX subscription,
   TX publisher, status subscription, and the `SendCommand` client. Pass
   `on_frame=...` if you need raw `#B`/`#U` bytes.
2. Handle inbound lines in your `on_line` callback (run the existing parser on
   `line`). Binary frames never arrive there; they arrive on `on_frame`.
3. Publish outbound commands with `client.write(...)`, or `client.write_bytes(...)`
   for a raw UART payload, or use `client.request(...)` for blocking
   request/response (ping).
4. Optionally call `client.register_shutdown_command(...)` at startup to have the
   driver replay a final command on its own exit (see above).

## License

MIT — Shekhar Devm Upadhyay (sdup@kth.se).
