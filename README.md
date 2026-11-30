# AcHuaweiEc

Huawei EC UCSI / Type-C mux and hotplug kernel extension for [A64Core](https://github.com/A64Core/A64CorePkg).

> [!WARNING]
> `AcHuaweiEc` is in early alpha development and is not yet finalized.

## Build

Requires macOS with Xcode / Command Line Tools and `make`.

```bash
make            # Build build/AcHuaweiEc.kext
make fmt-check  # Check code formatting
make clean      # Remove build/
```

## Credits

- [Linux](https://github.com/torvalds/linux) -- Huawei EC I2C and UCSI protocol reference (`drivers/platform/arm64/huawei-gaokun-ec.c`, `drivers/usb/typec/ucsi/ucsi.h`, `GPL-2.0-only`).

## License

GNU General Public License v2.0 only (`GPL-2.0-only`). See [LICENSE](LICENSE).
