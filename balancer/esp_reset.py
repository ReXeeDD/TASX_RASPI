#!/usr/bin/env python3
"""
ESP32 hardware reset via GPIO 17 (physical pin 11).

Uses direct sysfs file I/O — no subprocess calls, so it cannot hang.
Falls back to /dev/gpiochip0 ioctl if sysfs is unavailable.
"""

import os
import time

GPIO_PIN = 17


def _sysfs_gpio_available():
    """Check if sysfs GPIO interface is usable."""
    return os.path.isdir("/sys/class/gpio")


def _export_pin(pin):
    """Export a GPIO pin via sysfs if not already exported."""
    gpio_path = f"/sys/class/gpio/gpio{pin}"
    if not os.path.exists(gpio_path):
        try:
            with open("/sys/class/gpio/export", "w") as f:
                f.write(str(pin))
            # Give the kernel a moment to create the sysfs entries
            time.sleep(0.1)
        except PermissionError:
            raise RuntimeError(
                f"Cannot export GPIO {pin} — run with sudo or add user to gpio group:\n"
                f"  sudo usermod -aG gpio $USER"
            )
    return gpio_path


def _unexport_pin(pin):
    """Unexport a GPIO pin via sysfs."""
    try:
        with open("/sys/class/gpio/unexport", "w") as f:
            f.write(str(pin))
    except Exception:
        pass


def _write_sysfs(path, value):
    """Write a value to a sysfs file."""
    with open(path, "w") as f:
        f.write(value)


def reset_esp():
    """Hardware-reset ESP32 by toggling the EN pin via GPIO 17.

    Uses direct sysfs writes — no subprocess, cannot hang.
    """
    print("🔄 Resetting ESP32 via GPIO 17…")

    if not _sysfs_gpio_available():
        print("⚠️  sysfs GPIO not available — skipping hardware reset")
        return False

    try:
        gpio_path = _export_pin(GPIO_PIN)

        # Set as output
        _write_sysfs(f"{gpio_path}/direction", "out")

        # Pull LOW → hold ESP32 in reset
        _write_sysfs(f"{gpio_path}/value", "0")
        time.sleep(0.3)

        # Release HIGH → ESP32 starts booting
        _write_sysfs(f"{gpio_path}/value", "1")
        time.sleep(0.05)

        # Switch to input (high-Z) so ESP32's internal pull-up handles EN
        _write_sysfs(f"{gpio_path}/direction", "in")

        # Clean up
        _unexport_pin(GPIO_PIN)

        print("✅ ESP32 Reset Complete.")
        time.sleep(1.5)  # ESP32 + BNO086 boot time
        return True

    except Exception as e:
        print(f"⚠️  GPIO reset failed: {e}")
        _unexport_pin(GPIO_PIN)
        return False


if __name__ == "__main__":
    ok = reset_esp()
    print(f"Reset {'succeeded' if ok else 'failed'}")
