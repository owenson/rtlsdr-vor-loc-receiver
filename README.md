# rtl-sdr-vor-loc-receiver

A small SDR receiver for aeronautical navigation beacons in the
108–118 MHz band. Given an RTL-SDR or Airspy dongle and a tuned
frequency, `rtl-sdr-vor-loc-receiver` prints:

- the **radial** (bearing from the station) when tuned to a **VOR**
- the **course deviation** (DDM, fly-left / fly-right) when tuned to an
  **ILS localizer**
- the station's **morse ident** in both cases

The receive mode is chosen automatically from the tuned frequency.

## How it works

The SDR front-end tunes the station, decimates the I/Q stream down to a
50 kHz AM envelope, and feeds that envelope sample-by-sample to the
decoders:

- **Morse ident** — a 1020 Hz keyed tone that both VOR and ILS stations
  transmit. Decoded by heterodyning to DC, tracking an adaptive
  tone/silence threshold, and classifying pulses as dits/dahs.

- **VOR radial** — a VOR transmits a 30 Hz reference tone FM-modulated
  onto a 9960 Hz subcarrier, and a 30 Hz variable tone AM-modulated
  directly on the carrier. The phase difference between the two 30 Hz
  tones equals the receiver's magnetic bearing from the station.

- **Localizer deviation** — an ILS localizer radiates overlapping 90 Hz
  (left) and 150 Hz (right) AM tones. The receiver measures the
  modulation depth of each tone and reports the DDM
  (`m150 − m90`), the fractional full-scale CDI deflection
  (full scale at DDM ±0.155 per ICAO Annex 10), and a fly-left /
  fly-right hint.

### VOR / LOC frequency split

The program detects the mode from the tuned frequency:

| Band               | Decimals                              | Mode |
|--------------------|---------------------------------------|------|
| 108.00–111.95 MHz  | *odd* first-decimal (108.10, 108.15…) | LOC  |
| 108.00–111.95 MHz  | *even* first-decimal (108.00, 108.20) | VOR  |
| 112.00–118.00 MHz  | any                                   | VOR  |

## Usage

```
rtl-sdr-vor-loc-receiver [-g gain] [-l interval] [-p ppm] [-r device] [-v] frequency_MHz
```

| Flag           | Meaning                                                  |
|----------------|----------------------------------------------------------|
| `-g gain`      | RTL: tuner gain in tenths of dB (e.g. `400` = 40 dB). Airspy: linearity gain `0–21` |
| `-l interval`  | Seconds between measurement prints (default 2)           |
| `-p ppm`       | RTL only: frequency correction in ppm                    |
| `-r n`         | RTL only: device index                                   |
| `-v`           | Verbose logging (mode, morse edge events, etc.)          |

### Examples

```sh
# VOR on 109.20 MHz -> radial + ident
rtl-sdr-vor-loc-receiver -r 0 109.20

# ILS localizer on 109.15 MHz -> DDM, deflection, ident
rtl-sdr-vor-loc-receiver -r 0 109.15
```

## Building

Depends on `libusb-1.0` and either `librtlsdr` or `libairspy`.

```sh
# RTL-SDR
make -f Makefile.rtl

# Airspy
make -f Makefile.airspy
```

A hardware-free test harness that feeds the VOR decoder a synthetic
signal at a set of known bearings is also available:

```sh
make -f Makefile.rtl test
./test
```

## Project layout

| File          | Purpose                                              |
|---------------|------------------------------------------------------|
| `vortrack.c`  | CLI parsing, mode detection, sample dispatcher       |
| `vortrack.h`  | Shared definitions and inter-module API              |
| `morse.c`     | 1020 Hz morse ident decoder                          |
| `vor.c`       | VOR bearing decoder (30 Hz reference vs. variable)   |
| `loc.c`       | ILS localizer 90/150 Hz DDM decoder                  |
| `rtl.c`       | RTL-SDR front-end                                    |
| `airspy.c`    | Airspy front-end                                     |
| `test.c`      | Synthetic-signal test harness for the VOR decoder    |

## Credits

- Original VOR receiver and signal-processing core by
  **Thierry Leconte (F4DWV)** — <https://github.com/TLeconte>.
- Morse ident decoding, ILS localizer support, project restructuring
  and documentation by **Gareth Owenson**.

## License

Released under the same terms as the original project (see `LICENSE`).
