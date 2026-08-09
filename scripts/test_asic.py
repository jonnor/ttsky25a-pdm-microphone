
"""
Testing script for the PDM peripheral when running on TinyTapeout ASIC (ttysky25a).
"""

import time
import machine
from machine import SoftSPI, Pin

# Setup buffer for error reports in interrupts
import micropython
micropython.alloc_emergency_exception_buf(100)

REG_ENABLE = 0x00
REG_PERIOD = 0x04
REG_SAMPLE = 0x08
REG_SAMPLE = 0x0c

class PeripheralCommunicationSPI():

    """
    Read/write data in TinyQV peripheral over SPI 
    On an FPGA that is flashed with test_harness

    | Bits | Meaning |
    | ---- | ------- |
    | 31    | Read or write command: 1 for a write, 0 for a read |
    | 30-29 | Transaction width 0, 1 or 2 for 8, 16 or 32 bits |
    | 28-6  | Unused |
    | 5-0   | The register address |
    """

    def __init__(self, spi, cs_n):
        self.spi = spi
        self.cs_n = cs_n

    @micropython.native
    def read32_into(self, addr : int, buf, cmd):
        """
        Read into a pre-allocated buffer. Fastest
        """

        self.cs_n.value(0)
        self.spi.write(cmd)
        self.spi.readinto(buf)
        self.cs_n.value(1)

    @micropython.native
    def read32(self, addr : int):
        if addr < 0 or addr > 2**5:
            raise ValueError("Invalid address")

        cmd = bytearray([ 0b01000000, 0, 0, addr ])
        read_data = bytearray([0xFF, 0, 0xFF, 0])
        self.read32_into(addr, read_data, cmd)
        return read_data


    def write32(self, addr, data):
        if addr < 0 or addr > 2**5:
            raise ValueError("Invalid address")

        self.cs_n.value(0)
        cmd = [ 0b11000000, 0, 0, addr ]
        p = bytearray(cmd + list(data))
        #print('write', p)

        #spi.write(b'\xC0\x00\x00' + struct.pack('>B', address) + struct.pack('>L', data))

        self.spi.write(p)
        self.cs_n.value(1)

def main():

    #machine.reset()

    from ttboard.demoboard import DemoBoard
    from ttboard.boot.demoboard_detect import DemoboardDetect
    DemoboardDetect.probe()

    tt = DemoBoard.get()

    print('configuring TT')

    tt.shuttle.tt_um_jonnor_pdm_microphone.enable()

    tt.clock_project_PWM(64e6)

    print('Settin up SPI')
    spi_miso = Pin(28, Pin.IN)
    spi_clk = Pin(30, Pin.OUT)
    spi_cs_n = Pin(29, Pin.OUT)
    spi_mosi = Pin(31, Pin.OUT)
    interrupt_pin = Pin(25, Pin.IN)

    from machine import SPI

    spi = machine.SoftSPI(baudrate=100_000,
        sck=spi_clk,
        mosi=spi_mosi,
        miso=spi_miso,
        polarity=0,
        phase=0,
        bits=8,
        firstbit=SPI.MSB,
    )

    peri = PeripheralCommunicationSPI(spi, spi_cs_n)

    if False:
        ctrl = peri.read32(REG_ENABLE)
        while True:
            ctrl = peri.read32(REG_ENABLE)
            #print('control', ctrl)
            time.sleep_ms(2)

    ctrl = peri.read32(REG_ENABLE)
    print('control', ctrl)


    # Set and check scale
    clkp = peri.read32(REG_PERIOD)
    scale_config = bytearray([0x00, 0x00, 0x00, 64])
    peri.write32(REG_PERIOD, scale_config)

    clkp = peri.read32(REG_PERIOD)
    assert clkp == scale_config, (clkp, scale_config)
    print('clkp', clkp)

    # Enable the PDM clock
    print('enable clock')
    clock_config = bytearray([0x00, 0x00, 0x00, 0x01])
    peri.write32(REG_ENABLE, clock_config)
    ctrl = peri.read32(REG_ENABLE)
    assert ctrl == clock_config, (ctrl, clock_config)
    print('ctrl', ctrl)

    while True:
        pass


if __name__ == '__main__':
    main()
