from machine import FPIOA, UART
import os
import time


UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUD = 115200

fpioa = FPIOA()
fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
uart = UART(UART.UART2, UART_BAUD)

print("UART2_RX_TEST_READY,TX:IO11,RX:IO12,BAUD:115200")

try:
    while True:
        os.exitpoint()
        if uart.any() > 0:
            data = uart.read()
            if data:
                text = " ".join("%02X" % value for value in data)
                print("UART2_RX,LEN:%d,HEX:%s" % (len(data), text))
                uart.write(data)
        time.sleep_ms(10)
except KeyboardInterrupt:
    print("UART2_RX_TEST_STOPPED")
