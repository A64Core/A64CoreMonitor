# A64CoreMonitor

EL2 monitor for [A64Core](https://github.com/A64Core/A64CorePkg).

> [!WARNING]
> `A64CoreMonitor` is in early alpha development and is not yet finalized.

## Build

Requires LLVM/Clang (`clang`, `ld.lld`, `llvm-objcopy`, `llvm-readelf`, `clang-format`) and `make`.

```bash
make            # Build build/A64CoreMonitor.bin
make fmt-check  # Check code formatting
make clean      # Remove build/
```

Deploy `build/A64CoreMonitor.bin` to `EFI/AC/Monitor/A64CoreMonitor.bin` on the ESP.

## USB GDB Bridge

```bash
python3 tools/usb_gdb_bridge.py
```

## License

BSD 3-Clause License. See [LICENSE](LICENSE).
