"""Open the ESP32-S3 USB serial port without rebooting the ESP32.

The S3's USB serial port resets the chip when DTR is low while RTS is high.
macOS raises both lines when a port opens. Clearing DTR first then passes
through the reset state: on 14 December 2026 every open rebooted the ESP32
(rst:0x15 USB_UART_CHIP_RESET) and added about 398 UART errors on the STM32.
Opening with RTS low and only then clearing DTR never enters that state, on
macOS or Windows, and leaves both lines low as before.
"""
import serial


def open_port(name: str, timeout: float = 0.2) -> serial.Serial:
    port = serial.Serial()
    port.port, port.baudrate, port.timeout = name, 921600, timeout
    port.dtr = True
    port.rts = False
    port.open()
    port.dtr = False
    return port
