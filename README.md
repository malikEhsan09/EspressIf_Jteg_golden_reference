# Espressif USB JTAG/Serial GUI (Tkinter)

This GUI shows:
- Common fields that can be read from an Espressif USB JTAG/Serial device.
- Live serial data from wire (raw HEX + decoded text).

## Install

```bash
pip install pyserial
```

## Run

```bash
python3 app.py
```

## Typical readable fields

- USB bus/device information (from system tools)
- USB VID/PID (`303a:1001` for many Espressif JTAG/serial interfaces)
- Product/manufacturer/serial string descriptors
- Serial port path (like `/dev/ttyACM0` or `/dev/ttyUSB0`)
- Firmware logs over serial (boot log, app log lines, debug prints)
