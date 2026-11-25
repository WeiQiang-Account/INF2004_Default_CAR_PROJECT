# SE14 robot dashboard

`dashboard.html` shows the robot's MQTT data live: state and why it stopped,
wheel speeds, line sensors, ultrasonic, IMU, Wi-Fi, faults, an event log, and
START / STOP / RESUME / CANCEL / RESET buttons. It needs no internet.

## One-time setup: let browsers talk to Mosquitto

A web page can only use MQTT over WebSockets. Add a second listener to
`C:\Program Files\mosquitto\mosquitto.conf` (Administrator PowerShell):

    Add-Content "C:\Program Files\mosquitto\mosquitto.conf" "`nlistener 9001 0.0.0.0`nprotocol websockets"

## Every time

1. Start Mosquitto as usual (Administrator PowerShell):

       net stop mosquitto
       & "C:\Program Files\mosquitto\mosquitto.exe" -c "C:\Program Files\mosquitto\mosquitto.conf" -v

   It should print "Opening websockets listen socket on port 9001".
2. Double-click `dashboard.html` (opens in Chrome / Edge).
3. Broker = your laptop's IP from `ipconfig`, port `9001`, Connect.
   The page remembers them.

MQTT Explorer still works at the same time (port 1883).

## Barcodes (2026-11-18)

Everything is on `dashboard.html`:

- **Barcodes and junctions** card: the letter just read (big tile), what it will do at
  the next junction, the mapping (send it before START), read counts and the picture of
  the last failed read.
- **Barcode scan test** card (link at the top): with the robot READY, it drives itself
  straight over a barcode (distance = barcode length + 10 cm, speed 50 mm/s) and the
  wave shows what the left sensor saw. "Live sensor" streams the wave without moving.

- **Scan log** (same card, 2026-11-20): every finished read (good or failed) arrives on
  `se14/robot/bcscan` with what the left sensor saw (every 5 ms sample, sent after the read so
  Wi-Fi gaps do not lose it), the bar/gap widths the robot measured and its result. Type the
  letter really printed on the barcode into each scan, then **Download scan log** (JSON). The
  log stays in the browser after a reload until **Clear log**.
- The robot plays a short rising tune (buzzer) each time a barcode is read completely, and
  slows to 60 mm/s while it is over a barcode (`S5_BC_SLOW_MM_S`).

- **Obstacle scan log** (2026-11-22, own card): every ultrasonic scan arrives on `se14/robot/oscan`
  with all its readings (servo angle + distance), the box the robot worked out, the bypass it
  planned (drawn from above, blue band = robot width) and the side-guard pings while passing.
  Type the real box width / depth / distance, then **Download obstacle log** (JSON).

- **Hump test** (2026-11-25, v27, own card): after every hump (and on **Capture last 8 s**, command
  `{"cmd":"htrace"}`) the robot sends its 20 ms trace on `se14/robot/hscan`: pitch, the height it
  worked out under its front, the height of ONE wheel above the other (one-side hump, v28), distance and hump state. **Drive over hump** uses the same straight
  test drive as the barcode scan. Type the real (ruler) height; the table shows the error per height
  and speed. **Download hump log** (JSON).

`barcode_test.html` is the older stand-alone version of the scan test (same commands).
It is no longer needed.
