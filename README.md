# TH-D75 PAT Bridge

An AGWPE ↔ KISS bridge that lets [PAT](https://getpat.io) (open-source Winlink client) work with the **Kenwood TH-D75** on macOS via USB.

## Why this exists

PAT's built-in `serial-tnc` driver does not assert DTR on macOS, which the TH-D75 requires to activate KISS mode over USB. This bridge:

- Opens the TH-D75 USB serial port with `DTR=True`
- Speaks the [AGWPE protocol](http://www.soundcardpacket.org/agwformat.aspx) to PAT on TCP port 8000
- Translates to/from KISS frames and full AX.25 (I/S/U-frames with sequence tracking)

## Requirements

- macOS (tested on macOS 15)
- Kenwood TH-D75 connected via USB
- Python 3 + pyserial: `pip3 install pyserial`
- [PAT Winlink client](https://getpat.io)

## Radio setup

1. On the TH-D75: set Data Band to the VHF band tuned to your local RMS frequency (e.g. 145.630 MHz)
2. Enable KISS mode: **Menu → KISS** (the radio will show `KISS`)
3. Connect the radio to your Mac via USB-C cable

## Configuration

Edit the top of `agwpe_kiss_bridge.py`:

```python
SERIAL_PORT = '/dev/cu.usbmodem101'   # TH-D75 USB port (check ls /dev/cu.*)
BAUD        = 9600
AGWPE_PORT  = 8000
MYCALL      = b'KO6NVG'               # Your callsign
```

In PAT's config (`~/Library/Application Support/pat/config.json`), set:

```json
"ax25": {
  "engine": "agwpe"
},
"agwpe": {
  "addr": "localhost:8000",
  "radio_port": 0
}
```

## Usage

Run the bridge first, then start PAT:

```bash
python3 agwpe_kiss_bridge.py
```

```bash
pat http          # opens web UI at http://localhost:8080
# or
pat connect ax25://N6ZX-10   # direct CLI connect
```

## How it works

```
PAT (Winlink) ←─ AGWPE/TCP ─→ agwpe_kiss_bridge.py ←─ KISS/USB ─→ TH-D75
```

The bridge implements:
- Full AGWPE handshake (version, port capabilities, callsign registration)
- AX.25 connection management: SABM → UA, I-frames with V(R)/V(S) sequence tracking, RR acknowledgements, DISC/DM handling
- KISS framing/escaping over serial with DTR asserted

## Note on Bluetooth

The TH-D75's Bluetooth serial port (`/dev/cu.TH-D75`) does not reliably carry KISS TNC data. Use the USB cable.
