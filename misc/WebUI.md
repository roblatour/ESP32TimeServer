# Web UI (User Interface) Help

ESP32TimeServer's Web User Interface is used to view the server's Live Action
operations and to manage its settings.

## First time connect and sign in

1. With ESP32TimeServer connected to a USB port on your computer, start the
   program with a serial monitor attached.
2. Look for the line `To access the Web User interface browse to: ` and then
   open the specified address (normally `https://esp32timeserver.local` ) in
   your browser.
3. The first connection may show a certificate warning because the device uses
   its own self-signed certificate. Before entering a password, compare the
   certificate's SHA-256 fingerprint with the value shown on the physical serial
   console. If they do not match, stop and check that you have reached the right
   device.
4. Sign in with the default password `esp32timeserver` if it has not been
   changed. You will be asked to choose a new password before changing settings.

The certificate is tied to a device name, so using its IP address may also show
a name warning. For instructions on trusting the certificate in your browser,
see `secured_WebUI_access_setup.md` in the project files.

## Use the WebUI

The WebUI has two main tabs, **Live Action** and **Settings**:

- **Live Action**: where real time server activity and related history are shown

  > Of note, Live Action updates are paused when the 'Live Action' tab or
  > browser page is hidden. Also, while the default refresh rate of once per
  > second may be changed in the `Settings` tab. That default rate shouldn't
  > impact ESP32TimeServer's performance or accuracy for most home labs
  > environments under normal load (as requests from them are normally no where
  > near the server's capacity which is measured in thousands of request per
  > second). While Live Action is open, the NTP load-shedding threshold is
  > reduced by 10% to leave processing headroom for the WebUI.

The **Device date and time** section shows **Date and time not yet
synchronized** in red until the first GNSS fix. It then always displays the date
and time, in yellow until startup PPS discipline passes the **Open for
business** checkpoint. After that, an enabled NTP, PTP L2 or PTP L3 UDP
Multicast service in free run makes the display red. Otherwise, enabled NTP or
PTP L2 holdover makes it orange; PTP L3UDP Multicast holdover alone does not.
Red takes precedence over orange, and normal synchronized time retains its usual
color (black in the light theme).

The **NTP Recent requests** table lists individual requests, newest first,
including repeated requests from the same IP address. Each new request moves
older rows down and removes the oldest displayed row when the configured limit
is reached. Each request's local date and time is assigned from the device's UTC
snapshot when first displayed, with up to one second of rounding, and is
retained across refreshes rather than recalculated.

In the **PTP L2 and PTP L3 UDP Multicast follower tables**, **Last seen** shows
elapsed time (for example, `<=1 s`). Only the elapsed-time text is colored:
black below 50% of the follower timeout, amber at 50%, and red at 80%.

In the **Current satellites** section a table and Sky view chart are shown.
These can show up to 32 satellites at a time, and indicate when a report is
limited.

The table shows the constellation (GPS, Galileo, BeiDou, etc.) which the
satellite belongs to, its ID and signal strength. The Sky view shows the
satellite's ID and position. However, the table can show a satellite’s ID and
signal strength without the program knowing its position at the time the table
and the Sky view chart are shown.

The Sky view chart requires a valid azimuth and an elevation at or above the
horizon. Also, the legend only includes constellations with at least one plotted
point. So it is possible to have a table entry without a current Sky view chart
entry.

IDs are only unique within their own constellation. Accordingly, points on the
Sky view chart are colour coded. However, for accessibility, hovering the mouse
pointer over a dot on in the Sky view chart causes a pop-up appear that identify
which constellation the corresponding satellite belongs to.

- **Settings**: where you can view and update device settings. Setting types
  include:
  > - **Firmware defaults** which are compiled from the program's settings file,
  > - **Stored** which supersede the Firmware defaults and may be changed by
  >   you, and
  > - **Proposed** which are your pending changes to be stored.

If a stored NTP load-shedding threshold exceeds the firmware limit, the device
logs a warning at startup, applies the firmware limit, and saves the lower
value.

> **Note:** Some settings may be changed in real time (live), others require a
> restart, and some can only be viewed and need to be updated by rebuilding

After changing a setting, use **Apply now** when shown to save a live change,
otherwise it will be queued along with other changes that you make, including
those that require a restart, in the `Configuration Changes` area at the bottom
of the window.

In the `Configuration changes` area choose **Apply all proposed changes** to
save them (and automatically restart the program if needed). Alternatively, you
can also **Cancel all proposed changes** here as well. Note: proposed changes
remain queued until you either apply or cancel them; this includes across
browser sign offs and system restarts. To cancel only one particular change, as
opposed to all of them, go back to its setting and change its proposed value
back its current stored value.

## Keep access secure

HTTPS and login are enabled by default. Avoid enabling HTTP or turning off login
unless the device is on a trusted, isolated network. Do not expose WebUI access
to the internet. If you use the optional external access switch, the WebUI is
available only while the switch is in the `on` position (closed) - this being a
simple method to further secure the server if needed.

You can manage the HTTPS certificate in **Settings**, under the WebUI security
options. An uploaded certificate must match its private key. After changing a
certificate, verify its fingerprint on the serial console before signing in
again. The device does not renew certificates automatically. **Reset the
self-signed certificate** creates a new self-signed certificate from GNSS time,
enables HTTP if it is disabled, and signs you out.

Use **Change administrator password** to replace the current password. New
passwords must be 6 to 128 bytes; `esp32timeserver` is reserved for system use
and cannot be chosen.

Turning **Web UI Login Required** off does not erase or change the administrator
password, including after a restart. You can turn it off or back on from the
HTTPS WebUI, including when HTTP is enabled. Apply the proposal and confirm the
restart with the current administrator password; no `webui http-bypass` serial
command is required. While login is off, a fresh `webui authorize` code is also
accepted over HTTPS. Keep HTTPS enabled if you want to manage sensitive settings
without serial recovery.

All supported settings not marked **Firmware rebuild required** can be changed
in the WebUI, subject to valid values, linked proposals and available hardware.
External-switch mode requires the switch to be on. Login-policy changes, keys,
MQTT/OTE credentials, certificates, broker destinations and restoring defaults
require HTTPS; using HTTP does not remove these safeguards.

Actions requiring administrator authorization still prompt: enter the current
password, or, over HTTPS, a fresh single-use code from `webui authorize` on the
physical serial console. Turning login back on requires the same current
password to sign in. Password changes remain available while login is off and
require either form of authorization. Explicit password recovery and
factory-default resets still restore the system default password.

## If you cannot sign in

The WebUI may be unavailable until the device is **Open for business**. Check
the GNSS fix, PPS synchronization, network address, and (if configured) the
external access switch. Browser access is also unavailable in Layer 2-only
network mode.

For recovery, enter commands in the running physical serial console, not in a
computer's shell. Commands that ask for confirmation must be followed by the
exact confirmation line printed by the device within 60 seconds.

- `webui recover` restores the default password and ends browser sessions.
- `webui access-defaults` restores the default WebUI access policy: HTTPS with
  login required.
- `webui network-defaults` restores the firmware's network settings and restarts
  the device.
- `webui self-signed-certificate-reset` creates and selects a new self-signed
  certificate. The device must be **Open for business**.

After recovering access or changing a certificate, verify the certificate
fingerprint before signing in.

For more information please see the Secured Web UI access setup documentte
(misc/secured_WebUI_access_setup.md) in the project repository.
