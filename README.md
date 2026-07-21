# Spectrometer Drivers (ROS 2)

ROS 2 (Humble / Ubuntu 22.04) driver stack for the Ibsen VNIR and NIR
spectrometers, used to measure the ambient light spectrum during hyperspectral
data collection.

The stack is split into two packages:

- **`spectrometer_interfaces`** — the message and service definitions
  (`Spectra`, `SpectraArray`, and the `StartCollect` / `EndCollect` /
  `RequestOnce` / `Light` / `Integration` services). Must be built first.
- **`spectrometer_drivers`** — the nodes: the C++ Ibsen driver
  (`spectral_data_streamer`) plus the Python `combine_ibsen` and
  `spectral_plot` nodes, and the launch file.

The pipeline: two `spectral_data_streamer` nodes (one VNIR, one NIR) publish
raw spectra, `combine_ibsen` stitches them into one continuous spectrum, and
`spectral_plot` shows a live plot.

```
ibsen_vnir ┐
           ├─► combine_ibsen ─► /combined_spectra ─► spectral_plot
ibsen_nir  ┘
```

---

## 1. Hardware

- Ibsen VNIR spectrometer (~500–1100 nm)
- Ibsen NIR spectrometer (~900–1700 nm)

Each spectrometer connects over an **FTDI FT4222H USB-to-SPI bridge**
(USB ID `0403:601c`). The driver talks to the Ibsen DISB board directly over
SPI, so the Ibsen protocol is implemented in the driver itself — there is no
separate "Ibsen SDK" to install. The only external library needed is FTDI's.

---

## 2. Prerequisite: FTDI LibFT4222

The C++ streamer links against FTDI's `libft4222` (which has the D2XX driver
built in on Linux — there is no separate `libftd2xx.so`).

### Download

FTDI's direct download links expire, and `wget` against their CDN is often
blocked with `403 Forbidden`. Download through a browser instead:

1. Go to <https://ftdichip.com/software-examples/ft4222h-software-examples/>
2. Under **Linux Examples**, download the Linux `.tgz`
   (x86_64 / ARMv6-hf, includes C examples).

If you must use the command line, spoof a browser user-agent:

```bash
wget --user-agent="Mozilla/5.0 (X11; Linux x86_64)" \
     --referer="https://ftdichip.com/software-examples/ft4222h-software-examples/" \
     "<current-url-from-the-page>"
```

### Install

```bash
tar zxvf libft4222-linux-*.tgz
sudo ./install4222.sh
sudo ldconfig
```

This places the library in `/usr/local/lib` and headers in
`/usr/local/include`. Verify:

```bash
ls /usr/local/lib | grep -i ft4222      # libft4222.so -> libft4222.so.x.y.z.w
ls /usr/local/include/libft4222.h /usr/local/include/ftd2xx.h
```

### Make the library findable at runtime

Building may succeed while running fails with
`libft4222.so: cannot open shared object file`, because `/usr/local/lib` is not
always on the dynamic loader's search path. Add it once:

```bash
echo "/usr/local/lib" | sudo tee /etc/ld.so.conf.d/ftdi.conf
sudo ldconfig
ldconfig -p | grep ft4222               # should now list libft4222.so
```

---

## 3. USB permissions (udev rule)

By default a normal user cannot open the raw FT4222 USB device, so the driver
enumerates the devices but reads **blank descriptions** and reports
`NUMBER OF DEVICES: 0`. Grant access with a udev rule instead of running as
root:

```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="601c", MODE="0666", GROUP="dialout"' | \
  sudo tee /etc/udev/rules.d/99-ftdi-ft4222.rules

sudo udevadm control --reload-rules
sudo udevadm trigger
```

Then **unplug and replug** the spectrometers so the new permissions apply.

> A one-off `sudo chmod 666 /dev/bus/usb/<BUS>/<DEV>` also works but resets on
> every replug/reboot — use the udev rule for a persistent fix.

> **Note on `ftdi_sio`:** on some systems the kernel's `ftdi_sio` serial driver
> claims the device and exposes it as `/dev/ttyUSB*`, which blocks D2XX access.
> If `ls /dev/ttyUSB*` shows a device appearing when you plug in the
> spectrometer, unbind or blacklist `ftdi_sio` for these devices. On this setup
> `ftdi_sio` does **not** grab the FT4222, so no action was needed — check
> before doing anything global, since unbinding affects all FTDI serial
> devices.

---

## 4. Build

Place both packages in your workspace `src/` directory, then build the
interfaces first (the driver depends on them):

```bash
cd ~/ibex_ws
colcon build --packages-select spectrometer_interfaces
source install/setup.bash
colcon build --packages-select spectrometer_drivers
source install/setup.bash
```

A plain `colcon build` also works — colcon orders the two packages
automatically via their dependency graph.

Verify the executables registered:

```bash
ros2 pkg executables spectrometer_drivers
# spectrometer_drivers combine_ibsen.py
# spectrometer_drivers spectral_data_streamer
# spectrometer_drivers spectral_plot.py
```

### Build notes

- The C++ build prints two `-Wvla` warnings (variable-length arrays) from the
  Ibsen device code. These are harmless and come from the original driver.
- If the build fails with *"Could not locate libft4222"*, LibFT4222 is not
  installed or landed outside `/usr/local` — see section 2, or edit the
  `HINTS` in `spectrometer_drivers/CMakeLists.txt`.

---

## 5. Run

```bash
ros2 launch spectrometer_drivers ibsen_launch.py
```

On startup each streamer prints device info (PCB serial, firmware, detector
type, calibration coefficients). Seeing that means it is talking to the
hardware.

### Verify data is flowing

```bash
ros2 topic list
ros2 topic echo /ibsen_vnir/spectral_data --once
ros2 topic echo /combined_spectra --once
```

### Run a single streamer (useful for debugging one spectrometer)

```bash
ros2 run spectrometer_drivers spectral_data_streamer --ros-args \
  -p wavelength_range:=vnir -p integration_time:=25.0 \
  -p min_wavelength:=500.0 -p max_wavelength:=1100.0
```

---

## 6. Parameters

Set per streamer node in the launch file:

| Parameter          | VNIR   | NIR    | Meaning                              |
|--------------------|--------|--------|--------------------------------------|
| `wavelength_range` | `vnir` | `nir`  | Selects which spectrometer to match  |
| `min_wavelength`   | 500.0  | 900.0  | Lower bound (nm)                     |
| `max_wavelength`   | 1100.0 | 1700.0 | Upper bound (nm)                     |
| `integration_time` | 25.0   | 250.0  | Exposure time (ms)                   |

`combine_ibsen` parameters: `vnir_topic`, `nir_topic`, `rate` (Hz).
`spectral_plot` parameters: `data_topic`, `min_wavelength`, `max_wavelength`,
`min_count`, `max_count`, `spectrometer_model`.

> **All numeric values in the launch file must be written with a decimal point**
> (`25.0`, not `25`). ROS 2 rejects an integer value overriding a
> double-typed parameter.

---

## 7. Staggered startup (important)

Each physical FT4222 exposes several sub-interfaces. If both streamer nodes
enumerate and open the FTDI devices at the same instant they collide — device
descriptions come back blank and one node aborts with
`INVALID NUMBER OF DETECTED DEVICES`.

The launch file avoids this by starting the VNIR node immediately and delaying
the NIR node with a `TimerAction` (`NIR_START_DELAY`, default 5 s). If you still
see collisions, increase the delay; if startup feels slow and both come up
reliably, you can reduce it.

> This is a timing workaround. The underlying matching logic keys off
> enumeration order and `FT4222 A/B` description strings rather than device
> serial numbers, so it is inherently order-sensitive. Binding each node to a
> spectrometer by serial number would be the robust long-term fix.

---

## 8. Troubleshooting

| Symptom | Cause / Fix |
|---|---|
| `libft4222.so: cannot open shared object file` | Loader can't find the lib. Add `/usr/local/lib` via `/etc/ld.so.conf.d/ftdi.conf` + `sudo ldconfig` (section 2). |
| Blank device descriptions, `NUMBER OF DEVICES: 0` | USB permissions. Add the udev rule (section 3) and replug. |
| One node aborts with `INVALID NUMBER OF DETECTED DEVICES` | Enumeration race. Increase `NIR_START_DELAY` in the launch file (section 7). |
| `Could not locate libft4222` at build time | LibFT4222 not installed / not in `/usr/local`. See section 2. |
| `/dev/ttyUSB*` appears on plug-in and D2XX fails | `ftdi_sio` claimed the device; unbind it (section 3). |
| Plot font warning: `Times New Roman not found` | Cosmetic; matplotlib falls back to DejaVu Sans. Install `ttf-mscorefonts-installer` if desired. |

---

## 9. Package layout

```
spectrometer_interfaces/
├── CMakeLists.txt
├── package.xml
├── msg/
│   ├── Spectra.msg
│   └── SpectraArray.msg
└── srv/
    ├── StartCollect.srv
    ├── EndCollect.srv
    ├── RequestOnce.srv
    ├── Light.srv
    └── Integration.srv

spectrometer_drivers/
├── CMakeLists.txt
├── package.xml
├── src/
│   └── spectral_data_streamer.cpp     # C++ Ibsen/FT4222 driver
├── spectrometer_drivers/
│   ├── __init__.py
│   ├── combine_ibsen.py
│   └── spectral_plot.py
└── launch/
    └── ibsen_launch.py
```

