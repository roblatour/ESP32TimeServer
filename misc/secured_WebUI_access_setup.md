# Secure Web UI access setup

This guide helps you open your ESP32TimeServer's WebUI securely from a computer
on the same internal network. It includes instructions for Windows 11, Linux,
and macOS.

If you already use Caddy for HTTPS on your network, see
[Appendix A](#appendix-a---using-caddy-as-an-alternative) for a quick and easy
alternative to trusting ESP32TimeServer's certificate in each browser.

## Setup on Windows, Linux, or macOS:

This approach:

- uses ESP32TimeServer's built-in self-signed certificate and teaches your
  computer or browser to trust that particular certificate.
- doesn't need internet access, router port forwarding, or changes to your
  NTP/PTP client settings.

## A few helpful terms

- **HTTPS** encrypts the connection. It also checks the server's identity when
  its certificate is trusted and matches the name you typed.
- A **certificate** is the server's electronic identity card. Its **subject
  alternative name (SAN)** lists the names it is valid for.
- A **self-signed certificate** is issued by the device itself, rather than a
  certificate authority your computer already trusts. An initial browser warning
  is expected, but you must verify the identity before trusting it.
- A **SHA-256 fingerprint** identifies one specific certificate. Comparing it
  with the device's physical serial console helps you avoid trusting an
  impostor.

## Before starting

Have the following ready:

1. A computer with a current browser. The Windows instructions below target
   Microsoft Edge or Google Chrome. On Linux and macOS, browser certificate
   handling can vary; the platform-specific sections describe the trust options.
2. The device's current IP address, shown on its LCD or serial console.
3. Access to the device's **physical USB serial console**, using your usual
   serial monitor. You will use it to verify the certificate independently of
   the network connection. Do not type firmware commands into PowerShell.
4. The current WebUI administrator password, if it has already been changed.
5. A stable (static) device IP address. A DHCP reservation on your router is
   usually the easiest choice. If you instead change static addressing in the
   WebUI, record the new address before applying and restarting.
6. A device that is **Open for Business**: it has a GNSS fix and its clock is
   disciplined by the GNSS pulse-per-second (PPS) signal. The WebUI does not
   accept connections before then. See
   [When the WebUI and its certificate become available](#when-the-webui-and-its-certificate-become-available).

The examples use the following made-up values. Replace them with your own:

| Purpose                                      | Example                 |
| -------------------------------------------- | ----------------------- |
| Device IP address                            | `192.168.1.50`          |
| Name in the device's self-signed certificate | `esp32timeserver.local` |

## When the WebUI and its certificate become available

The WebUI's HTTPS and HTTP ports open only after the device is **Open for
Business**, which means it has a GNSS fix and its clock is PPS-disciplined. The
serial console then prints the `Open for business` banner. Until then, a browser
cannot connect, but the serial console WebUI commands still work.

The built-in self-signed certificate takes its dates from GNSS time. **The GNSS
fix and PPS discipline must therefore happen before the certificate is
created.** On a new device, the startup messages say that the self-signed
certificate will be created when the device is Open for Business, and show no
certificate fingerprint. The device creates and saves the certificate the first
time it becomes Open for Business, then prints its fingerprint. If the device
cannot get a GNSS fix, for example because the antenna has no clear view of the
sky, the certificate is not created and the WebUI stays closed.

The built-in certificate:

- is valid from 24 hours before it was created until 824 days after that start
  (about two years and three months). This is within the 825-day limit that
  Apple platforms apply to TLS server certificates.
- is marked for server authentication (`serverAuth`) and as not being a
  certificate authority (`CA:FALSE`).

A certificate created by earlier firmware keeps its original dates (2020-01-01
to 2049-12-31) and lacks these markings. Updating the firmware does not replace
it. It may not be accepted on macOS; to replace it, see
[Renewing the built-in certificate](#renewing-the-built-in-certificate).

## First connection and firmware settings (both options)

### 1. Verify the device before signing in

1. Open the physical serial monitor. At WebUI startup the device prints a line
   beginning with `WebUI self-signed certificate SHA-256:` or
   `WebUI uploaded certificate SHA-256:`. On a new device, this line appears
   when the certificate is created at Open for Business. If necessary, arrange a
   controlled restart to see the startup messages; a restart interrupts time
   services.
2. In your browser, open the device's IP address, for example
   `https://192.168.1.50/`. The HTTPS port is **443**.
3. If a certificate warning appears, inspect the certificate **before entering a
   password**. Depending on the browser version, use the address-bar site
   information icon, **Not secure**, or **Certificate is not valid**, then open
   the certificate viewer. Look under **Details** for its SHA-256 fingerprint.
4. Compare the entire SHA-256 fingerprint with the physical serial console.
   Letter case, spaces and colon separators do not matter; every hexadecimal
   digit must match. Do not compare a SHA-1 thumbprint with a SHA-256 value.
5. If they differ, stop. Check the IP address and device; do not sign in or
   install that certificate. If they match, you may use **Advanced** and the
   browser's continue/proceed option for this initial setup.

An IP-address URL can produce two warnings: your computer or browser does not
yet trust the self-signed certificate, and the certificate contains a DNS name
rather than the IP address. The platform-specific instructions address both.
Simply dismissing the warning is not the finished setup.

If your browser does not show a SHA-256 fingerprint, export the device's
certificate as **DER encoded binary X.509 (.CER)** to your Downloads folder.
Open PowerShell and run:

```powershell
certutil -hashfile "$env:USERPROFILE\Downloads\esp32timeserver.cer" SHA256
```

Use your actual filename. This hashes the certificate correctly only when the
export is **DER/binary**, not Base-64/PEM. Compare the result with the serial
console before proceeding.

### 2. Sign in to the ESP32TimeServer's Web UI and check the security controls

1. Sign in to the Web UI. On a new/default installation, the password is
   `esp32timeserver`. The Web UI requires you to replace it before making other
   changes. Choose a unique password, then sign in again.
2. Open the **Settings** tab, then expand the **Web User Interface** section.
3. Keep **Web UI Enabled** enabled, **Web UI HTTPS Enabled** on, **Web UI HTTP
   Enabled** off, and **Web UI Login Required** on. Keep an automatic timeout
   unless you have a specific reason to disable it.
4. If you changed the access controls, select **Apply all proposals and
   restart** in the Configuration changes area, enter the administrator
   password, then reconnect after restart. These access-policy changes need a
   restart; an ordinary page refresh is not enough. If they were already
   correct, no restart is needed.

Do not enable HTTP or disable login just to remove a certificate warning.
Neither fixes certificate trust.

### 3. Understand the Web UI Security Self-signed HTTPS Identity entry

In the same **Web User Interface** section, read **Web UI Security Self-signed
HTTPS Identity**. The identity and management entries are always expanded within
this section. Record the **SHA-256 fingerprint**, **Subject alternative names**,
and validity dates. The fingerprint should agree with the serial console.

**For the built-in certificate, there is nothing to type or upload here.** The
device generated and saved its own certificate and private key when it first
became Open for Business. You will trust its public certificate for direct HTTPS
access (more information below for Windows, Linux, and macOS).

The default certificate's DNS name is the hostname used when the identity was
generated, followed by `.local`. Use the SAN actually shown, not the example
name in this guide. Changing **Host Name** later does **not** regenerate the
existing certificate.

The **Web UI Security Manage HTTPS Certificate** form is only needed if you want
to replace the device's certificate. After an upload, the entry is called
**HTTPS certificate identity** instead. The optional replacement procedure
appears later in this guide.

## Windows direct HTTPS access

### A1. Make the certificate's name reach the device

Try opening the exact DNS name from the certificate, for example:

```text
https://esp32timeserver.local/
```

If the name resolves quickly and correctly, move to A2. A certificate trust
warning is still expected at this point.

If Windows cannot find the name, or if the browser is slow in presenting the
webpage, add a local hosts-file entry:

1. Open Start, search for **Notepad**, right-click it, and select **Run as
   administrator**. Approve the Windows prompt.
2. Choose **File > Open**, select **All files**, and open
   `C:\Windows\System32\drivers\etc\hosts`.
3. Add a line using your device's IP and the **exact certificate SAN**:

   ```text
   192.168.1.50    esp32timeserver.local
   ```

4. Save the existing file. Make sure it remains named `hosts`, not `hosts.txt`.
5. Open PowerShell with Administration Privileges and run `ipconfig /flushdns`,
   then reopen the browser and visit the HTTPS name again.

This entry affects only this Windows computer. Update it if the device's IP
changes, and don't give multiple ESP32TimeServer devices the same host name.

### A2. Export and verify the public certificate

1. Open the browser's certificate viewer for the device, as described above.
2. Select the **device/server certificate**, not a different certificate in a
   chain, and export it to your Downloads folder as `esp32timeserver.cer`, using
   **DER encoded binary X.509 (.CER)**. Chromium browsers may offer **Export**
   on the Details tab.
3. Run the `certutil -hashfile` command above and compare its SHA-256 value with
   the physical serial console again.

Only the **public certificate** is needed. You do not need, and should not
attempt to extract or share, the device's private key.

### A3. Trust that certificate for your Windows account

Only do this for the certificate you have just verified. Installing certificates
from an unknown device or website is unsafe.

1. Press **Win+R**, type `certmgr.msc`, and press Enter. This opens certificate
   management for your current Windows user.
2. Expand **Trusted Root Certification Authorities**, then select
   **Certificates**.
3. Right-click **Certificates**, choose **All Tasks > Import**, and select the
   verified `esp32timeserver.cer` file.
4. Choose **Place all certificates in the following store** and confirm the
   store is **Trusted Root Certification Authorities**.
5. Complete the wizard. Accept the security warning only for the device
   certificate you verified.
6. Fully close your Edge or Chrome browser (this includes close any other
   unrelated browser sessions which may be open), and reopen that same browser
   and open the HTTPS **name** (`https://esp32timeserver.local`), not the
   numeric IP address.
7. In Chrome, if you are not seeing a secured connection, try entering
   `chrome://restart` in the Chrome browser url, and repeating step 6 above.

This applies to your Windows account, not every user or computer on the network.
Repeat the verification and import for other Windows accounts that need direct
access.

### A4. Check the result

Your direct-access setup is complete when:

- The exact HTTPS name opens without a certificate/privacy warning.
- The browser's site information reports a secure connection. Modern browsers
  may show a site-controls icon rather than a padlock.
- The displayed certificate matches the device's recorded identity.
- You can sign in, load Live Action, open Settings and sign out.

Bookmark that name. The IP-address URL may still report a name mismatch, even
after the certificate is trusted.

If you later retire the device or replace its certificate, remove only its old
certificate from your user's **Trusted Root Certification Authorities** store.
Verify the subject and fingerprint carefully; leave unrelated roots alone.
Verify any replacement before importing it.

## Optional: install a different certificate on the device

You do not need this for the recommended setup above. Use it if you already have
a suitable certificate from your own certificate authority or another external
certificate process.

1. Obtain a server certificate whose Subject Alternative Name (SAN) includes the
   exact name you will use. If you need direct IP access without a name warning,
   the certificate needs that IP address as an **IP SAN**, not merely as its
   common name.
2. Prepare these two files:
   - **PEM certificate chain:** server/leaf certificate first, followed by at
     most two intermediate certificates; maximum **4,095 bytes total**.
   - **PEM private key:** matching **unencrypted ECDSA P-256** key; maximum
     **767 bytes**. An RSA key is not compatible.
3. Sign in over the device's verified HTTPS connection. Open **02 Settings > 08
   WebUI > Web UI Security Manage HTTPS Certificate**.
4. Choose the files in **PEM certificate chain** and **PEM private key**.
5. Select **Upload certificate and key**, confirm the replacement and supply the
   current administrator password when requested.
6. Expect to be signed out: the firmware saves the identity and restarts the
   HTTPS listener. This operation does not reboot the time server and does not
   use **Apply all proposals and restart**.
7. Verify the new SHA-256 fingerprint against the physical serial console before
   signing in again. Check the metadata under the now-renamed **HTTPS
   certificate identity** entry.
8. Ensure Windows trusts the issuing authority and the address you open matches
   a SAN. Uploading a certificate alone does not establish trust.

The firmware validates the key/certificate pair and certificate chain. Importing
needs a valid GNSS date and time, and that GNSS date and time must fall within
the validity period (from and to dates) of every certificate in the chain. The
browser's computer clock is never used. Otherwise the WebUI shows a message
explaining why, which you dismiss with **OK**, and the certificate is not
imported.

**There is no built-in ACME enrollment or automatic renewal**; plan to renew and
upload before expiry. Protect any unencrypted private-key file and remove
unnecessary working copies after provisioning.

To undo an upload, select **Revert to device self-signed certificate** and
authorize the operation. This reselects the retained original device identity;
it does not generate a new certificate for a changed hostname. Reverify the
fingerprint and adjust client/proxy trust as needed.

## Renewing the built-in certificate

The built-in certificate lasts 824 days and is not renewed automatically. The
device warns you before it expires:

- **Serial console:** every boot, the Open for Business messages include the
  certificate's expiry date and time. The message is information while more than
  six weeks remain, a warning when fewer than six weeks remain, and an error
  when fewer than two weeks remain or the certificate has expired.
- **WebUI:** after every sign-in, a single message shows the date and time the
  certificate expires, if it expires within six weeks or has expired. Select
  **OK** to dismiss it. Without login, the message appears each time you open
  the console.

These warnings also cover an uploaded certificate; renew that by uploading a
replacement.

To renew the built-in certificate:

1. Wait until the device is Open for Business. A new certificate needs GNSS
   time; before then, the command refuses and changes nothing.
2. On the physical serial console, enter `webui self-signed-certificate-reset`.
   The device creates a new certificate and private key, saves them, and selects
   them in place of the old built-in certificate or any uploaded one. The WebUI
   listener restarts and signs out current sessions; the time server does not
   reboot.
3. The serial console prints the new SHA-256 fingerprint and the date the new
   certificate is valid until.
4. Repeat the export, fingerprint check and trust steps for your platform with
   the new certificate, then remove the old certificate from your trust store.

The same command replaces a certificate created by earlier firmware with one
that meets the requirements described in
[When the WebUI and its certificate become available](#when-the-webui-and-its-certificate-become-available).

### Alternative: reset the certificate from the WebUI

While the device's self-signed certificate is in use, you can create its
replacement from the WebUI instead of the serial console. The new certificate
follows the same rules as `webui self-signed-certificate-reset`: it is created
from GNSS time (never from the browser's computer clock), is valid from 24 hours
before it was created, and lasts 824 days from that start. If the device does
not yet have a valid GNSS date and time, the WebUI shows a message saying the
certificate cannot be reset until one is established; select **OK** to dismiss
it. The certificate is not changed.

1. Wait until the device is Open for Business, then sign in over HTTPS.
2. Open **02 Settings > 08 WebUI > Web UI Security Manage HTTPS Certificate**.
3. Select **Self-signed certificate reset** (shown in red). The button is
   available only while the device self-signed certificate is in use; after an
   upload, use **Revert to device self-signed certificate** first.
4. Read the warning. Resetting the certificate:
   - enables unencrypted HTTP access, if it is currently disabled;
   - signs you out of the WebUI;
   - loses secured HTTPS access until you verify and trust the new certificate.
5. Enter the current administrator password and select **Continue**, or select
   **Cancel** to leave everything unchanged.
6. The device saves the new certificate and private key, enables HTTP and
   restarts the WebUI listeners; the time server does not reboot. The serial
   console prints the new SHA-256 fingerprint and the date the new certificate
   is valid until.
7. Repeat the export, fingerprint check and trust steps for your platform with
   the new certificate, then remove the old certificate from your trust store.

HTTP is enabled so that the WebUI stays reachable while browsers do not yet
trust the new certificate. Once HTTPS works again, turn **Web UI HTTP Enabled**
off and select **Apply all proposals and restart**. If login is off and HTTP is
disabled, the reset is refused; use `webui self-signed-certificate-reset`
instead.

## Troubleshooting and recovery

- **The browser cannot connect after power-up or a restart:** the WebUI opens
  only when the device is Open for Business. Wait for the `Open for business`
  banner on the serial console. Check the GNSS antenna if it never appears.
- **The certificate has expired or expires soon:** see
  [Renewing the built-in certificate](#renewing-the-built-in-certificate).
- **Windows still says the certificate is untrusted:** verify you imported the
  correct self-signed device certificate into the current user's Trusted Root
  store. Restart the browser (ensuring no other instances are running), or with
  Chrome enter `chrome://restart` in the browser's url.
- **Certificate name mismatch:** use the exact SAN. Trusting a certificate does
  not make an IP address or another hostname valid. Changing firmware Host Name
  does not update the existing certificate.
- **The HTTPS name cannot be found:** check the hosts entry for Option A, or
  internal DNS for Option B. Check the device's current IP and browser Secure
  DNS behaviour.
- **Certificate upload is rejected:** check PEM format, total byte limits, chain
  order, matching unencrypted P-256 key and validity dates. Read the displayed
  error before retrying.
- **A certificate changes unexpectedly:** stop and verify its fingerprint over
  the physical serial console. Do not blindly accept a new certificate.
- **Access stopped after firmware settings changed:** reconnect using the new
  IP/name if changed; otherwise use physical serial recovery below.

## Additional information about WebUI Commands

Please **Appendix 1: Serial console WebUI commands** for additional information
related to `webui` commands.

## Linux direct HTTPS access

These steps work with common Linux distributions. You need administrator access
for the system trust-store option. If your browser has its own certificate
store, use its certificate settings instead.

### Add the certificate name to the hosts file

Use the exact DNS name shown in the certificate's SAN. If it does not already
resolve to the device, edit `/etc/hosts` with an editor that has administrator
privileges, for example:

```sh
sudoedit /etc/hosts
```

Add a line with your device's current IP address and certificate name:

```text
192.168.1.50    esp32timeserver.local
```

Save the file, then reopen the HTTPS name in your browser. Update this entry if
the device's IP address changes.

### Export and verify the public certificate

1. Use your browser's certificate viewer to export the device/server certificate
   as a DER-encoded X.509 file, for example `~/Downloads/esp32timeserver.cer`.
   Export only the device certificate, not a certificate from another part of a
   chain.
2. Compare its SHA-256 fingerprint with the value from the physical serial
   console:

   ```sh
   openssl x509 -inform DER -in ~/Downloads/esp32timeserver.cer \
     -noout -fingerprint -sha256
   ```

   Every hexadecimal digit must match. If the fingerprints differ, do not trust
   or install the certificate. The command expects a DER/binary export; for a
   PEM export, omit `-inform DER`.

Only the public certificate is needed. Do not extract or share the device's
private key.

### Trust the verified certificate

Choose one of these methods, and only use the certificate after verifying its
fingerprint:

- **Firefox:** Open **Settings > Privacy & Security > Certificates > View
  Certificates > Authorities**, import the verified certificate, and enable the
  option to trust it to identify websites. Restart Firefox.
- **System trust store for Chromium-based browsers:** Convert the DER export to
  PEM with OpenSSL:

  ```sh
  openssl x509 -inform DER \
    -in ~/Downloads/esp32timeserver.cer \
    -out ~/Downloads/esp32timeserver.crt
  ```

  On Debian or Ubuntu, install it and refresh the trust store:

  ```sh
  sudo install -m 0644 ~/Downloads/esp32timeserver.crt \
    /usr/local/share/ca-certificates/esp32timeserver.crt
  sudo update-ca-certificates
  ```

  On Fedora or RHEL, install it and refresh the trust store:

  ```sh
  sudo install -m 0644 ~/Downloads/esp32timeserver.crt \
    /etc/pki/ca-trust/source/anchors/esp32timeserver.crt
  sudo update-ca-trust
  ```

  Use your distribution's documented local-CA procedure on other distributions.
  Restart the browser after installing the certificate. Some sandboxed browser
  packages may require their own certificate import or a package-specific
  trust-store refresh.

Open `https://` followed by the exact certificate DNS name, not the numeric IP
address. Confirm that the browser shows a secure connection and that the
certificate identity matches the serial-console value. If the browser still
warns, check its certificate-store integration and restart it; do not bypass a
remaining warning when signing in.

## Additional information about WebUI Commands

Please **Appendix 1: Serial console WebUI commands** for additional information
related to `webui` commands.

## macOS direct HTTPS access

These steps target current macOS releases. The examples use Safari, Microsoft
Edge, or Google Chrome with the macOS login keychain. Firefox maintains its own
certificate store unless configured to use system certificates.

### Add the certificate name to the hosts file

Use the exact DNS name shown in the certificate's SAN. If it does not already
resolve to the device, open Terminal and edit the hosts file:

```sh
sudo nano /etc/hosts
```

Add a line with your device's current IP address and certificate name:

```text
192.168.1.50    esp32timeserver.local
```

Save and exit (`Control-O`, Enter, then `Control-X` in nano). Update this entry
if the device's IP address changes.

### Export and verify the public certificate

1. Use your browser's certificate viewer to export the device/server certificate
   as a DER-encoded X.509 file, for example `~/Downloads/esp32timeserver.cer`.
   Export only the device certificate, not a certificate from another part of a
   chain.
2. In Terminal, compare its SHA-256 fingerprint with the value from the physical
   serial console:

   ```sh
   openssl x509 -inform DER -in ~/Downloads/esp32timeserver.cer \
     -noout -fingerprint -sha256
   ```

   Every hexadecimal digit must match. If the fingerprints differ, do not trust
   or install the certificate. The command expects a DER/binary export; for a
   PEM export, omit `-inform DER`.

Only the public certificate is needed. Do not extract or share the device's
private key.

### Trust the verified certificate

Only trust the certificate after verifying its fingerprint:

1. Open **Keychain Access** and select the **login** keychain.
2. Choose **File > Import Items**, select the verified `esp32timeserver.cer`
   file, and import it into the login keychain.
3. Find and open the imported certificate. Expand **Trust**, set **When using
   this certificate** to **Always Trust**, then close the window and
   authenticate if prompted. Verify that you changed trust for the certificate
   whose fingerprint you checked.
4. Fully quit and reopen Safari, Edge, or Chrome, then open `https://` followed
   by the exact certificate DNS name, not the numeric IP address.

For Firefox, import the verified certificate through **Settings > Privacy &
Security > Certificates > View Certificates > Authorities** and enable the
option to trust it to identify websites. Restart Firefox. Browser menu labels
can vary by version.

The setup is complete when the browser shows a secure connection, the displayed
certificate identity matches the serial-console value, and you can sign in and
use the WebUI. If a certificate warning remains, do not enter your password;
check the exact SAN, the certificate trust settings and the browser's
trust-store behavior first.

## Additional information about WebUI Commands

Please **Appendix 1: Serial console WebUI commands** for additional information
related to `webui` commands.

### Changing WebUI access settings

Use the verified HTTPS WebUI to enable or disable **Web UI Login Required**,
**Web UI HTTP Enabled** and **Web UI HTTPS Enabled**. Apply all linked proposals
and confirm the restart with the current administrator password. While login is
off, a fresh single-use `webui authorize` code is also accepted over HTTPS.
Enabling HTTP with login off no longer requires `webui http-bypass` on the
serial console.

Turning login off preserves the administrator password, including across
restarts. Turning it back on restores sign-in with that same password. Keep
HTTPS enabled to continue managing sensitive settings from the browser. HTTP
sends passwords and configuration in clear text, and login bypass lets anyone on
the network use ordinary controls; use either only on a trusted, isolated
network.

All supported settings not marked **Firmware rebuild required** remain editable
through the WebUI. Valid values, linked proposals, compiled feature availability
and hardware requirements still apply; external-switch mode requires the switch
to be on. Login-policy changes, symmetric keys, MQTT/OTE credentials,
certificates, broker destinations and restoring defaults require HTTPS. Serial
authorization codes are accepted only over HTTPS, expire after 60 seconds and
are single-use. If you disable HTTPS, use the physical console to recover secure
access before making sensitive changes.

### Appendix 1: Serial console WebUI commands

WebUI commands are entered in the **running physical serial monitor**. Typing
any other line beginning with `webui` lists the available commands. On the
Waveshare ESP32-P4 boards, use the USB-C port. On the ESP32-S31 Function
CoreBoard 1, commands work on both the board's USB port and the UART0 pins (GPIO
58/59).

Some commands print a confirmation line such as `webui confirm 0123abcd...`.
Type (or copy and paste) that exact line within **60 seconds** to proceed. If
the code is wrong or has expired, type the original command again to get a new
one.

Commands that need this confirmation:

- `webui recover`: resets a lost administrator password to `esp32timeserver`,
  turns login on and cancels any HTTP login bypass. Current sessions are signed
  out. Replace the password when prompted at the next sign-in. The device
  restarts only if login was off.
- `webui network-defaults`: restores the compiled network settings and restarts.
  These may not match the addresses in your current setup. If the device was in
  Layer 2 only mode (no IP access), it also restores the default services and
  WebUI access settings.
- `webui access-defaults`: restores the compiled WebUI access settings (by
  default: WebUI enabled, HTTPS only, login required), cancels any HTTP login
  bypass and restarts.
- `webui http-bypass`: enables the WebUI and unencrypted HTTP, turns login off
  and restarts. Use this only on an isolated, trusted network; anyone who can
  reach the device can then use ordinary controls. This is a recovery
  alternative to changing the same settings in the HTTPS WebUI with
  administrator authorization. Undo it in the HTTPS WebUI or with
  `webui access-defaults`.
- `webui factory-reset`: erases everything the WebUI has stored and restarts, so
  the device starts as if this firmware had never run before. Every WebUI
  setting returns to its firmware (compiled) default, including network, access,
  service, timing, MQTT, display and symmetric-key settings. The administrator
  password returns to `esp32timeserver` and must be changed at the next sign-in.
  Uploaded certificates and the built-in self-signed certificate are erased; a
  new self-signed certificate is created from GNSS time when the device is next
  Open for Business, as `webui self-signed-certificate-reset` would. Unapplied
  WebUI proposals are discarded. Verify and trust the new certificate before
  signing in again. GNSS state, timing calibration and restart history are not
  WebUI settings and are kept.

Commands that act immediately:

- `webui enable`: re-enables a disabled WebUI (or one waiting for its external
  switch), leaving its other access settings unchanged, then restarts. If those
  settings cannot be used, nothing changes; use `webui access-defaults` instead.
- `webui self-signed-certificate-reset`: creates a new self-signed HTTPS
  certificate from GNSS time and selects it in place of the old built-in
  certificate or an uploaded one. It works only while the device is Open for
  Business. The WebUI listener restarts and signs out current sessions; the time
  server does not reboot. Verify and trust the new certificate before signing in
  again. See
  [Renewing the built-in certificate](#renewing-the-built-in-certificate). While
  you can still sign in, **Self-signed certificate reset** in the WebUI is an
  alternative; see
  [Alternative: reset the certificate from the WebUI](#alternative-reset-the-certificate-from-the-webui).
- `webui authorize`: available only while login is off. Prints a single-use
  authorization code, valid for 60 seconds. Enter it in the WebUI, over HTTPS,
  where it asks for the **Current administrator password or physical serial
  authorization code**, for example to change a password or authorize a
  sensitive change. The current administrator password is also accepted while
  login is off. Disabling login and restarting does not erase that password;
  enabling login again requires it for sign-in. While login is on, use the
  administrator password instead.

Use **Change administrator password** to replace the remembered password,
whether login is on or off. New passwords must be 6 to 128 bytes.
`esp32timeserver` is reserved for system use and cannot be chosen. Explicit
recovery and factory-default resets still restore it as the system default
password.

For general WebUI behavior, see the existing [offline help](WebUI.md).

## Appendix A - using Caddy as an alternative

This example adds LAN-only access at `https://esp32timeserver.example.com/` to
an existing Caddy setup. It assumes Caddy is already working along side Unbound
or a similar DNS resolver, Cloudflare already hosts the public DNS zone, Caddy
can already obtain certificates using Cloudflare's DNS-01 challenge, and LAN
clients already use Unbound or an equivalent local resolver. Replace
`example.com` with a domain you control. The examples use `192.168.1.1` for
Caddy on OPNsense and `192.168.1.50` for the ESP32TimeServer.

Caddy presents its publicly trusted certificate to the browser and opens a
separate HTTPS connection to the ESP32TimeServer. Keep WebUI HTTPS and login
enabled, leave WebUI HTTP disabled, and keep the device's built-in certificate.
There is no need to upload Caddy's certificate or private key to the ESP32, or
to import the device's certificate into each browser for proxied access.

### 1. Cloudflare DNS

No new Cloudflare record is required for this LAN-only setup. Reuse Caddy's
existing Cloudflare API token, which must be able to edit DNS in your zone.
Caddy creates and removes the temporary TXT record at
`_acme-challenge.esp32timeserver.example.com` for certificate issuance and
renewal. DNS-01 does not require a public A, AAAA, or CNAME record for the WebUI
hostname, a Cloudflare-proxied record, or a new WAN port forward. Do not publish
the ESP32's private IP address in Cloudflare DNS.

### 2. Caddy Domains entry

In **Services > Caddy Web Server > Reverse Proxy > Domains**, add and enable a
frontend with these settings:

- **Protocol**: `https://`
- **Domain**: `esp32timeserver.example.com`
- **Port**: Leave blank for the default HTTPS port (`443`).
- **Certificate**: Auto HTTPS (no custom certificate).
- **DNS-01 Challenge**: Enabled. Reuse the existing Cloudflare DNS provider.
- **Access List**: Use a list that allows only the intended LAN or VPN clients.
  The absence of a public DNS record does not by itself restrict access.

Save the entry.

### 3. Caddy Headers entry

Under **Reverse Proxy > Headers**, add a header with these settings:

- **Header**: `header_up`
- **Header Type**: `Host`
- **Header Value**: `{hostport}`
- **Description**: `Preserve the original WebUI host`

Save the entry. The WebUI checks that the browser's `Origin` matches the
upstream request's `Host` and HTTPS scheme. Caddy 2.11 and newer may otherwise
replace `Host` with the upstream address, causing sign-in to fail with
`Origin or CSRF token not accepted.` Preserve the original `Host` and leave
`Origin` unchanged. Setting `X-Forwarded-Host` instead does not satisfy this
check.

### 4. Caddy Handlers entry

Under **Reverse Proxy > Handlers**, add and enable a reverse proxy handler:

- **Frontend Domain**: `esp32timeserver.example.com`
- **Path**: Leave blank to serve the WebUI and its API at their original paths.
- **Upstream Protocol**: `https://`
- **Upstream Domain**: `192.168.1.50` (the stable IP address of the ESP32).
- **Upstream Port**: `443`
- **Transport > HTTP Headers**: Select the `header_up Host {hostport}` entry
  from the previous step.

For verified upstream TLS, verify the device's public certificate fingerprint
against the serial console as described above. Import the verified public PEM
certificate under **System > Trust > Authorities**, select it as the handler's
**TLS Trust Pool**, and set **TLS Server Name** to the exact DNS SAN on that
certificate (for example, `esp32timeserver.local`). Leave **TLS Insecure Skip
Verify** off. Update the trust pool if the device's certificate changes.

On a trusted, isolated network, **TLS Insecure Skip Verify** is an alternative
if you have not configured a trust pool. It keeps the upstream encrypted but
does not authenticate the ESP32 to Caddy. It does not change browser trust in
Caddy's certificate. Do not switch the upstream to plain HTTP: the WebUI's
origin check uses the actual connection scheme.

Save the handler and apply the Caddy changes.

### 5. Unbound DNS host override

In add and enable a **Host Override**:

- **Host**: `esp32timeserver`
- **Domain**: `example.com`
- **Type**: `A`
- **IP address**: `192.168.1.1` (Caddy's LAN address, not the ESP32's address).

Save and apply. With another local DNS resolver, add the equivalent local A
record. If you also use an AAAA record for this hostname, it must point to a
reachable IPv6 address on Caddy, not to the ESP32.

From a client using your local resolver, verify that the hostname resolves to
Caddy and open `https://esp32timeserver.example.com/`. The browser should show a
trusted certificate for that hostname, and you should be able to sign in and
open Settings. If the browser shows the device's `.local` certificate, check
local DNS. If HTTPS is trusted but sign-in fails with the origin or CSRF
message, check that the handler uses upstream HTTPS and that the `Host` header
entry is attached to it.

Outside OPNsense, use the same arrangement: a Caddy HTTPS site with a working
DNS-01 provider, an HTTPS `reverse_proxy` that preserves the original `Host`
with `header_up Host {hostport}`, and a local DNS record pointing to Caddy.
