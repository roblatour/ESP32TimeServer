# Host firmware regression tests

## Windows setup

Install Node.js, Python 3.9 or later, and Visual Studio with the **Desktop
development with C++** workload. ESP-IDF v6.1's Python environment is suitable
for the profile-helper tests. Include the MSVC x64/x86 build tools and a Windows
SDK. The confirmed Visual Studio Community installation path is
`C:\Program Files\Microsoft Visual Studio\18\Community`.

Run the following in **Command Prompt**, not directly in PowerShell, to load the
x64 compiler environment and confirm that `cl.exe` is available:

```cmd
set "VSROOT=C:\Program Files\Microsoft Visual Studio\18\Community"
call "%VSROOT%\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64
where cl
```

For another Visual Studio version or edition, replace the installation path. An
**x64 Native Tools Command Prompt** shortcut can be used instead, if present. A
**Developer Command Prompt for VS 18** terminal profile is also suitable after
loading the x64 environment above. If `where cl` cannot find the compiler, do
not run the tests yet. `spawnSync cl.exe ENOENT` means this environment is not
loaded or the C++ tools are missing. Repeat this setup for each new session.

Run the regression commands from this same Visual Studio x64 environment. If the
ESP-IDF environment is needed for compiler-variant checks, load it first as
shown below; then reload the Visual Studio environment if necessary and verify
`where cl` again.

## Run the regression suite

Run from `.\testing\firmware_regression`:

```cmd
node .\run_all.js C:\Temp\ESP32TimeServer-regression
```

In the example above `C:\Temp\ESP32TimeServer-regression` is where the results
of the tests will be stored ( in a file called `results.txt` ). Here is an
example [results.txt](./example_results.txt) report.

Optional arguments are `--build-dir <idf-build-directory>` and `--overwrite`.
All relative arguments are resolved from the directory where you run the
command.

The output directory must be outside the source tree. In the example above, the
combined log is `C:\Temp\ESP32TimeServer-regression\results.txt`. Generated
artifacts are in `C:\Temp\ESP32TimeServer-regression\host` and, when
compiler-variant checks run, `C:\Temp\ESP32TimeServer-regression\variants`. The
runner sends stdout and stderr from suite commands to the log; it displays suite
progress in the console, but not live compiler output.

By default, the runner executes the full suite of tests in
`.\testing\firmware_regression\run.js`, plus the additional `--network-only`
tests for `DEBUG=1` network modes. The full suite already includes the
authentication and PTP-focused tests, the isolated profile-helper tests, and the
native GNSS UART and startup tests, so those suites are not run again
separately.

For focused MQTT live-policy validation, use the existing runner with
`node .\run.js <output-directory> --mqtt-only` in the same compiler environment.
This covers owner/readiness failures, live reconnects and rapid toggles,
reporting options and limits, QoS backlog reuse, TF startup, and destination
isolation. The owner and destination cases also run as part of the normal suite.
The report cases also cover temporary snapshot/payload allocation failures,
cleanup, and preservation of counters when snapshot allocation fails. Host tests
do not detect an ESP32 task-stack overflow: validate compiler stack usage and
exercise periodic reports and controlled-restart reports on the device.

The C++ host tests compile the real firmware sources from `main/custom`; nothing
is copied or extracted from them. `host_tests.js` runs the tests declared in
`specs/*.js`. Each entry lists its test sources, the firmware modules it links
and its settings variants. A test that needs file-local functions includes the
module's `.cpp` file directly. `host/build.js` compiles each variant against a
settings header generated from the public settings template:

- `debugEnabled` is a compile-time value.
- Other lowercase names set a setting's initial value.
- Uppercase names set the value of a `#define`.

ESP-IDF, FreeRTOS, lwIP and mbedtls are represented by declaration-only headers
in `host/include`. Pure utilities such as byte order and address text have real
implementations in `host/src`. Any firmware or platform function a test leaves
undefined receives a generated do-nothing default (zero, false or empty) at link
time. A test therefore defines only the boundary functions whose behaviour it
observes. Compiled objects are cached per configuration under
`<output-directory>\host`.

The GNSS tests drive the production UART and native UBX parser with synthetic
timing/configuration frames, reject oversized identity-version numbers, validate
bounded NAV-SAT snapshots and complete NMEA GSV sequences, and check that
unrelated payloads and excluded PVT fields are not retained. They also check
pre-PPS UART draining with a full queue, at the deadline, and on zero progress.
The WebUI host tests also cover satellite signal ratings and row ordering, live
sky chart updates, count and signal parity with the table, marker selection,
distance estimates, and selection persistence across missing and returning
satellite reports. Board tests cover both target pin maps, S31 PHY failure
propagation, its LCD wrapper, and optional SPI TF pins with the other
accessories enabled. TF tests run the production setup function and cover P4
SDMMC and enabled/disabled S31 SPI, QoS 0/1/2, both debug modes,
driver/mount/FAT32/directory/probe failures, resource cleanup, RAM fallback, and
persistent backlog restoration. These host checks do not validate physical
readers, power capacity, or timing during I/O. MQTT storage tests also cover
`mqttUseTFCard`, dynamic allocation only when needed, runtime
read/write/directory failures, bounded full-card eviction, allocation failure
and heap-reserve thresholds. Fallback allocation is attempted once per boot and
never uses PSRAM: it must leave at least 64 KB of internal 8-bit heap and a 16
KB contiguous block. If those guards fail, or heap allocation is configured to
abort on failure, MQTT queuing is disabled without disabling publishing or time
services. Failed-card backlog remains on the card for a subsequent boot; Q/q
status persists until restart, below existing timekeeping and network faults but
above MQTT backlog/broker status. A card unavailable at startup, or
intentionally disabled or unsupported TF storage, uses RAM without a TF-failure
indicator. Native OTE tests are separate; see
`testing/ote/run_native_ote_tests.ps1` for the host harness covering wrong-chip,
incompatible-revision, and truncated-image rejection. It discovers Visual Studio
with `vswhere`, or uses `VSROOT` if explicitly set.

The MAC regression verifies that `MACAddress` configures the Ethernet interface
MAC directly, rejects malformed, multicast and all-zero addresses, and that
reporting uses the six-byte Ethernet-driver readback. A guarded buffer checks
the six-byte read boundary, while a source scan rejects use of the expanded
eFuse MAC API in this path.

Startup logging checks the full lowercase WebUI hostname URL, including
one-character and maximum-length hostnames, with WebUI enabled and disabled. The
opening-banner tests check that it reports the effective WebUI access mode,
labels Debug as a firmware setting, and reports the TF card MQTT queue based on
the effective QoS, the TF card setting, and the storage initialization results.

MQTT checks parse generated NTP-only, PTP-only, and combined JSON, including
NTP-nested client details, a typical ten-IPv4-client report, and full client
lists of maximum-length IPv6 addresses at the configured limits. A worst-case
report (every counter at its maximum, every optional block present) must fit the
computed report buffer and the RAM queue. Queue tests cover FIFO order, wrap
markers, drop-oldest and oversized reports. PTP checks cover actual MAC
formatting, identity deduplication, period continuity, expiry/clear/rejoin, the
MAC report limit with continuous clients retained, frozen snapshots, and
exact/undersized serialization buffers. Physical delivery and task stack
high-water measurements still require hardware validation.

The UDP PTP harness exercises production framing and task code with mocked
sockets and Ethernet timestamps: multicast addresses and checksums, truncation,
separate IPv4/IPv6 event/general bindings, IPv6-only sockets and interface
membership, the IPv6 all-nodes EMAC filter needed for MLD query visibility
(including fail-closed startup when registration fails), two-step
Sync/Follow_Up, E2E responses, queue overflow, independent elections, stale PHC
epochs, configured holdover continuation and zero-duration withdrawal, and
socket cleanup. Shared MQTT PTP objects include all enabled transports. See
[PTP transports](../../misc/PTP_transports.md) for on-device release gates.

If the output directory already contains results, the runner asks before
replacing them. The default answer is no. In a noninteractive invocation, pass
`--overwrite` to permit replacement. Declining leaves the existing log
untouched. Pressing Ctrl+C can leave a partial `results.txt`.

For focused WebUI settings, access and bounded snapshot tests, run
`node .\run.js C:\Temp\ESP32TimeServer-webui --webui-only` from the same Visual
Studio environment. These tests exercise the production record parser and the
settings, logout, key and certificate handlers and the real storage,
authentication and certificate code, with NVS, PSA and mbedtls faked. They do
not verify physical flash power-loss recovery or the on-device HTTPS server.
Static-asset checks cover both clock favicon URLs before login, their SVG
content type, the page's icon link and the existing page, CSS, script and help.
Live-setting tests cover commit failure isolation, PTP policy generations,
authentication constraints, MQTT snapshots, local display publication and POSIX
time-zone validation, including applying the saved time zone at boot. OTE checks
cover live enable/disable, password replacement and removal, readiness failures,
and failed-save isolation. GNSS refresh bounds accept 1 and 60 minutes and
reject 0 and 61. JavaScript checks retain both themes after sign-out and share
password reveal/mask and recap behavior with OTE. Load-shedding proposals are
tested at 99, 100, the firmware ceiling and one above it; they remain staged
while mixed MQTT changes apply live. Boot tests verify that thresholds saved
above the firmware limits are lowered and persisted once, while in-range values
are unchanged. Schema 1 records round-trip with fixed field numbers, require
every schema 1 field, skip unknown field numbers, reject duplicates, and retain
records of any other schema unchanged. They also cover assigned IPv4 and all
IPv6 scopes (including missing and multiple addresses), live 0/5..60-minute
session timeouts with stored 1..4 and 61 rejected, controlled WebUI restart with
session invalidation and RGB module selection. The external switch tests cover
fail-closed GPIO setup, interrupt-driven debounce, and session invalidation
after listener shutdown. The JavaScript action regression checks that
unavailable apply/restart/cancel buttons cannot open confirmations, while stored
restart changes and valid proposals remain actionable. It also checks that the
renamed Web User Interface group retains its settings, HTTPS entries and
expanded state across refreshes. Board/peripheral tests check disabled, WS2812
and KY-016 cathode/anode output, including inverted anode off duty. JavaScript
checks also cover the timeout helper text and bounds, idle logout on Settings,
zero-timeout behavior, bounded user activity and the Logon transition after an
accepted restart. Receiver-mode checks reject changes to the build-only setting
without saving other proposed changes. The NMEA baud setting remains editable
and is staged until restart. GNSS tests compile both receiver modes to check
stationary-command and NMEA GSV filtering behavior.

Service-selection checks cover live NTP/L2/UDP enable and disable, all-off
operation, failed-save isolation and initialization readiness. PTP task tests
cover initially disabled activation, fresh election listening, rapid-cycle
stale-request rejection, UDP socket withdrawal/rejoin and preservation of the
other transport's activity. Ethernet recovery restores filters for prepared
workers even while their service is disabled. Firmware prepares service workers
once and retains their resources; on-device heap/stack margins, packet cutoff,
multicast membership and timing accuracy still need hardware verification. Live
timing checks apply the three holdover durations without restart only after a
durable commit (a failed save leaves the running values unchanged), store 0 for
PTP holdover when the free-running servo is unavailable, and keep other timing
fields staged. JavaScript checks cover seconds-based holdover display and input
bounds, exact conversion to microsecond proposals, disabled holdover, fractional
seconds and unchanged stored values. Active PTP key checks apply the ID live
while the stored ring matches the running ring, stage it with a pending ring
change, and apply it when the ring returns to the running ring. The
authentication test checks that the next signed PTP message uses a newly
selected key and that an unknown active ID fails closed.

NTP key checks cover four stacked four-row sources, read-only source values,
ID-only retention, replacement and removal, one password-free HTTPS reveal/mask
control for all 16 values, and live publication only after a successful durable
save. Authentication vectors verify that new keys work immediately and removed
or replaced keys stop verifying. NTP holdover dispersion growth is checked for
build-only rejection and is never stored. History checks cover sample-time
satellite capture, serialization of zero/unavailable counts, and the six-column
display order. Live response checks also verify UTC request-age mapping against
the displayed device-time snapshot, requests arriving during a slow response,
unavailable time, and preservation of the original 60-second history sample
timestamps. Device-time checks cover the first GNSS fix before the system clock
is set, startup PPS discipline, continued time in holdover/free run, and color
precedence for every combination of enabled NTP, PTP L2 and PTP L3 UDP Multicast
states. NTP row checks retain event timestamps across different polling phases
and exercise separate repeated-IP requests, newest-first IP/time pairing,
oldest-row eviction and ring wrap using the production request recorder.

## Results and exit status

After all suites finish, the runner scans the saved log. Each `PASS:` line
counts as one pass; the legacy `PTP host tests passed` line also counts as one
pass. These are grouped results, not counts of individual C++ assertions or
Python tests. Each `FAIL:` line counts as one failure. If a suite exits nonzero,
reports an error, or produces no pass result without already emitting a failure
marker, the runner adds one `FAIL:` line for that unsuccessful suite. A zero
exit code with failure markers is also treated as a failure.

An incomplete suite stops internally, but the runner proceeds to the next suite.
A low pass count after a failure usually means later checks in the failed suite
did not run. Look in that suite's section of `results.txt` for the first error.
The runner exits nonzero if any suite fails, returns `130` on interruption
during test execution, and returns `1` for a usage error or declined overwrite.

## Firmware compiler-variant checks

Pass `--build-dir` to enable
`.\testing\firmware_regression\check_build_variants.js` against an existing,
successful ESP-IDF build. For example, load ESP-IDF v6.1 and then run the
regression command with `--build-dir .\build-esp32p4-rev-3-1`:

```cmd
call C:\esp\v6.1\esp-idf\export.bat
set "VSROOT=C:\Program Files\Microsoft Visual Studio\18\Community"
call "%VSROOT%\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64
where cl
node .\testing\firmware_regression\run_all.js ^
  C:\Temp\ESP32TimeServer-regression ^
  --build-dir .\build-esp32p4-rev-3-1
```

The selected build directory must match the board profile. The variant checks
are compiler syntax checks, not full builds or links of NTP-only, PTP-only, and
combined firmware. They use the shareable settings template and synthetic test
credentials rather than copying the active deployment settings into their
output. The variants also check the always-compiled WebUI backend with all
transports enabled, NMEA with NTP but no MQTT, and Layer 2 only. If
`--build-dir` is omitted, compiler-variant checks are reported as `SKIP`; that
run is not full firmware validation. The NTP, PTP L2 and PTP L3 UDP Multicast
enable, authentication, domain, interval, priority, timeout and holdover
settings are runtime variables, so every variant compiles all three services;
the variants change only their initial values. All services disabled is a valid
saved/live selection in IP-enabled modes. Invalid initial values (required
authentication without authentication, an out-of-range domain, or NTP or UDP PTP
in mode 7) must compile and are corrected at startup. MQTT, its reporting
options, OTE, the LCD, both RGB LED modules and the restart button are also
runtime variables: every variant compiles them, and mode 7 with OTE or MQTT
enabled compiles and turns them off at startup. Both GNSS receiver modes are
checked; the NMEA variants set the compile-time constant
`ubloxCompliantGnssReceiverEnabled` to `false`. UDP-only and all-transport
builds cover every IP-enabled `PreferIPvX` mode. The checks still reject
build-time errors such as out-of-range PTP capacities. They do not establish
on-device PTP interoperability or timing accuracy; see
[PTP transports](../../misc/PTP_transports.md) for hardware release gates.

To run the syntax checker directly after loading ESP-IDF, instead of using the
runner's `--build-dir` option:

```cmd
node .\testing\firmware_regression\check_build_variants.js ^
  .\build-esp32p4-rev-3-1 C:\Temp\ESP32TimeServer-variants
```

`debugEnabled` is a `static constexpr bool`; its console guards are ordinary
`if (debugEnabled)` checks that the optimized firmware build eliminates when it
is `false`. Set it to `true` in the settings header to enable them.
`calculateStackSizesEnabled`, also configured there, is independent of
`debugEnabled`. Compiler variants cover both debug values and stack measurement
with and without debug. The host suite also checks both debug values, links an
optimized disabled debug branch without its debug-only function definition, and
compiles every debug/stack-measurement combination. Run just these cases with
`node .\run.js <output-directory> --debug-only`.

Run the check before building a different target in the same checkout: Component
Manager can prune target-specific headers from `managed_components/`. Replace
the build directory for a different board profile. This check is not a
substitute for building and linking NTP-only, PTP-only, and combined firmware.
Run it for each fresh P4 revision and S31 build after loading the matching
ESP-IDF environment; S31 compiler checks do not establish physical timing
accuracy or validate the provisional load threshold.

P4 and S31 builds in one checkout must run sequentially: the Component Manager
can remove the other target's packages from the shared `managed_components`
directory even when build directories and lock files are separate.

After each target build, check its native GNSS component graph, link map,
application and bootloader chip/revision, flash settings, and partition fit. For
example:

```cmd
node .\testing\firmware_regression\check_build_graph.js .\build_s31 s31
```

Use `pre_v3`, `v3_0`, or `v3_1` with the corresponding P4 build directory. CI
runs the same graph/image check for all four profiles. The host suite also tests
the audit itself, including paths containing retired dependency names and
injected retired components, compile inputs, link artifacts, and wrong-chip
application/bootloader images.

## Individual host runs and coverage

To run the complete host suite directly without the master log or summary:

```cmd
node .\testing\firmware_regression\run.js ^
  C:\Temp\ESP32TimeServer-host-tests
```

From `.\testing\firmware_regression`, use `node .\run.js` with the same output
directory and optional filter instead. Running the repository-relative script
path from that subdirectory duplicates the path and causes `MODULE_NOT_FOUND`.

The output directory holds generated harnesses and executables, not firmware
sources. The suite covers the 3.0.5 NTP cache, one-use interleaved cookies,
holdover (including zero and short positive durations measured from holdover
start, and expiry), timestamps, ingress/load limits, recovery, GNSS, and restart
paths in both debug modes. PTP tests cover the restricted L2 parser, bounded
follower lifecycle, service qualification with and without PTP holdover, wire
headers, shared transmit handling, recovery-aware ingress, and shared timestamp
conversion in free-running and legacy PHC modes. MQTT tests parse the actual
generated JSON for all three protocol modes, including follower snapshots and
buffer bounds. PPS capture tests enforce same-core MCPWM callback registration
while allowing cross-core Ethernet activation, and cover optional-loopback
failures and recovery. Timing-outage tests cover the PPS input pull-down,
GNSS-confirmed PPS reacquisition, the locked phase limit, both PTP step guards,
IPv4 and IPv6 NTP software receive timestamp fallback, and Ethernet watchdog
deferral for timing-state drops.

Leap-second tests cover synthetic insertion/deletion, exact UTC/TAI boundaries,
NTP repetition/skipping, announcement windows, dynamic offsets, stale/invalid
data, GPS week rollover, and historical timestamp conversion. They do not
announce a real leap or replace GNSS-simulator and on-device transition tests.
Policy tests also cover NMEA/PPS qualification for both protocols, optional or
incomplete NAV-TIMELS, source conflicts/recovery, the 20 May 2027 continuous-UTC
boundary, and operation after the preceding bulletin expires. See
[leap-second handling](../../misc/leap_second_handling.md) for the authoritative
sources and receiver-specific behavior.

Authentication tests cover all four independent NTP/PTP mixed/required policy
combinations, PTP HMAC-SHA256-128 and unchanged NTP digest reference vectors,
all outgoing PTP message types, key rotation, tampering, malformed packets,
invalid configurations, and signed/legacy transmit paths. The host crypto
adapter uses Windows BCrypt; actual PSA integration is checked by ESP-IDF
builds. Optional empty rings check one-time warnings, policy-ready but
unavailable crypto, and no PSA calls. Required empty rings, malformed records
under both policies, PSA initialization/import errors, cleanup, and cached
failures must fail closed. Populated C arrays and `std::array` rings are both
exercised.

To run only the key/policy/crypto tests:

```cmd
node .\testing\firmware_regression\run.js ^
  C:\Temp\ESP32TimeServer-host-tests --auth-only
```

To include the parser, master-selection and real PTP startup/service-loop tests:

```cmd
node .\testing\firmware_regression\run.js ^
  C:\Temp\ESP32TimeServer-host-tests --ptp-only
```

This focused suite checks unsigned v2.0 version/control/length fields for every
outgoing message in optional keyless mode, rejection of signed/tampered input
before selection or Delay_Resp generation, no PTP task publication for invalid
policies, and no unsigned resend on signing failure. Link-generation recovery,
UTC metadata and GNSS/holdover qualification remain covered. Keys and crypto
failures use isolated public fixtures, not deployment secrets.

To run only the Ethernet/static-IP tests in both debug modes:

```cmd
node .\testing\firmware_regression\run.js ^
  C:\Temp\ESP32TimeServer-host-tests --network-only
```

These tests cover static IP addressing with neither DNS server, either DNS
server alone, or both DNS servers, plus invalid DNS settings and DHCP behavior.
They also verify L2-only interface attachment without IP-stack, DHCP, static-IP,
DNS, or IPv6 setup; link reconnection; all supported network-mode readiness
rules; full MAC display at 20/22 columns; and disabled-service health-check
gating. IPv6 tests enforce netif link-up before link-local creation with DHCP,
static IPv4, and reconnection. Display tests cover startup before the Ethernet
driver exists, retry after MAC-read errors, successful MAC caching, and the
combined NTP/PTP 15-second address rotation in both debug modes. The full suite
checks release of non-PTP traffic without an IP interface, routing of NTP, PTP
L2 and PTP L3 UDP Multicast frames by the runtime service flags, and restoration
of the enabled PTP multicast filters after Ethernet recovery.

See [PTP authentication setup](../../misc/PTP_authentication_setup.md) for
LinuxPTP configuration and pending device interoperability/accuracy tests.

GNSS-only master-selection tests cover startup listening, dataset ranking,
two-message qualification, duplicate/wrapped sequences, changing datasets,
expiry, capacity, solitary/multiple masters, and legacy suppression. The real
PTP service loop is also driven with controlled queue/time inputs for both
selection settings and unsigned/mixed/required authentication. It checks
better/inferior masters, invalid authentication, standby Delay_Resp suppression
and failover, stale-generation messages, ranked startup listening restarting
when reception resumes after a link outage or Ethernet recovery longer than the
listening interval, and PTP L2 holdover: service continues within
`ptpL2HoldoverDurationUs` and withdraws when it is 0. Host substitutes for
hardware timestamps do not establish physical accuracy.
