# Bit Fractal Explorer

27 fractals and strange attractors for the **CircuitMess Bit** handheld (hardware revision 3, ESP32-S3), rendered on both CPU cores on its 128×128 display.

**Flash it from your browser:** https://elwimen.github.io/bit-fractal-explorer/ (Chrome, Edge or Opera on desktop)

> Flashing replaces the Bit's stock CircuitMess firmware (games, settings, unlocks). Make a backup first if you want to go back (see below). Not affiliated with CircuitMess.

## Modes

| Family | Modes | D-pad | A / B |
|---|---|---|---|
| Escape-time | Mandelbrot, Julia, Julia morph (animated), Burning Ship, Tricorn, Multibrot (power 2–8), Newton z³−1, Lyapunov (AB logistic) | pan | zoom |
| Density histograms | Buddhabrot, Clifford, De Jong, Hénon, Ikeda, Tinkerbell, Gumowski–Mira, Barnsley fern, Sierpinski | parameters a / b | zoom |
| 3D flows (RK4, auto-fit) | Lorenz, Aizawa, Thomas, Rössler, Halvorsen, Chen | rotate | zoom |
| Ray-marched 3D | Mandelbulb (power 8, trig-free), Menger sponge, Mandelbox, quaternion Julia | orbit camera | distance |

- **Menu tap**: next mode.
- **Menu hold**: settings panel. The first row jumps to any mode; Up/Down select, Left/Right change, **A** resets the mode, **B** or Menu closes. Rows depend on the mode: iterations, power, colours, attractor parameters and presets, flow speed, auto-rotate, ray-march steps.
- Mandelbrot → Julia uses the current Mandelbrot centre as the Julia constant *c*.
- Escape-time modes switch from float to double precision at deep zoom (down to ~1e-12 view width).

## Build and flash locally

Needs [PlatformIO](https://platformio.org/) and esptool.

```sh
pio run                      # build
./flash.sh                   # flash (PORT=/dev/ttyACM0 by default)
bash scripts/merge.sh        # single image at offset 0 for the web flasher -> docs/firmware/
```

Over the Bit's native USB-Serial/JTAG port the esptool **flasher stub crashes**, so all flashing uses ROM mode: `esptool --no-stub` at the default baud rate. The web flasher does the same with esptool-js (it skips `runStub()`).

### Backup and restore the stock firmware

```sh
esptool --chip esp32s3 -p /dev/ttyACM0 --no-stub read-flash 0 0x1000000 my-bit-backup.bin   # before flashing
./restore-stock.sh my-bit-backup.bin                                                         # later
```

## Hardware notes (Bit rev 3)

From the stock firmware sources: ST7735S 128×128 panel on SPI (SCK 4, MOSI 5, DC 6, RST 7, offset 2/1), backlight GPIO 8 (active low), buttons Up 11, Down 13, Left 12, Right 9, A 14, B 15, Menu 21 (active low, pull-ups), buzzer GPIO 16.
`lcd.init()` (LovyanGFX) claims GPIO 13 as SPI MISO, so the buttons are configured after the display.

## Web flasher

`docs/` is published to GitHub Pages by `.github/workflows/pages.yml`, which builds the firmware from source on every push and adds the merged image. The page uses a vendored copy of [esptool-js](https://github.com/espressif/esptool-js) 0.7.1 (Apache-2.0, see `docs/esptool-js/LICENSE`).

## License

MIT, see [LICENSE](LICENSE). Uses [LovyanGFX](https://github.com/lovyan03/LovyanGFX) (FreeBSD license) and esptool-js (Apache-2.0).
