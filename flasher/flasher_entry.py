"""PyInstaller standalone entry point for CMFOC Firmware Flasher."""

from cmfoc_flasher.main import main

if __name__ == "__main__":
    raise SystemExit(main())
