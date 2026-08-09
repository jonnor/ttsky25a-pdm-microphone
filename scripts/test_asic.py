
"""
Testing script for the PDM peripheral when running on TinyTapeout ASIC (ttysky25a).
"""

import time
import machine
from machine import SoftSPI, Pin, SPI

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

# From https://github.com/miketeachman/micropython-i2s-examples/blob/master/examples/record_mic_to_sdcard_blocking.py
def create_wav_header(sampleRate, bitsPerSample, num_channels, num_samples):
    datasize = num_samples * num_channels * bitsPerSample // 8
    o = bytes("RIFF", "ascii")  # (4byte) Marks file as RIFF
    o += (datasize + 36).to_bytes(
        4, "little"
    )  # (4byte) File size in bytes excluding this and RIFF marker
    o += bytes("WAVE", "ascii")  # (4byte) File type
    o += bytes("fmt ", "ascii")  # (4byte) Format Chunk Marker
    o += (16).to_bytes(4, "little")  # (4byte) Length of above format data
    o += (1).to_bytes(2, "little")  # (2byte) Format type (1 - PCM)
    o += (num_channels).to_bytes(2, "little")  # (2byte)
    o += (sampleRate).to_bytes(4, "little")  # (4byte)
    o += (sampleRate * num_channels * bitsPerSample // 8).to_bytes(4, "little")  # (4byte)
    o += (num_channels * bitsPerSample // 8).to_bytes(2, "little")  # (2byte)
    o += (bitsPerSample).to_bytes(2, "little")  # (2byte)
    o += bytes("data", "ascii")  # (4byte) Data Chunk Marker
    o += (datasize).to_bytes(4, "little")  # (4byte) Data size in bytes
    return o


@micropython.native
def read_pcm_samples_loop(peri, samples, interrupt):

    n_samples = len(samples) # 1 byte per each, for now
    print('s', n_samples)

    # pre-allocate buffers
    mem = memoryview(samples) 
    tx = bytearray([ 0b01000000, 0, 0, REG_SAMPLE, 0, 0, 0, 0 ])
    rx = bytearray(8)

    # cache member references, avoids lookup
    # and we do not have the function call overhead
    cs_n = peri.cs_n
    spi = peri.spi

    i = 0
    while i < n_samples:
        ready = interrupt()
        if ready:
            #print('ready')
            cs_n(0)
            spi.write_readinto(tx, rx)
            mem[i+1] = rx[6]
            mem[i] = rx[7]
            i += 2
            cs_n(1)


def main():

    #machine.reset()

    from ttboard.demoboard import DemoBoard
    from ttboard.boot.demoboard_detect import DemoboardDetect
    DemoboardDetect.probe()

    tt = DemoBoard.get()

    print('configuring TT')

    tt.shuttle.tt_um_jonnor_pdm_microphone.enable()

    tt.clock_project_PWM(64e6)

    # Set all inputs as inputs
    GPIO_UI_IN = [17, 18, 19, 20, 21, 22, 23, 24]
    for no in GPIO_UI_IN:
        p = Pin(no, Pin.IN)


    print('Settin up SPI')
    jumper_spi = True
    if jumper_spi:

        # set bidirs as input
        Pin(28, Pin.IN)
        Pin(30, Pin.IN)
        Pin(31, Pin.IN)

        spi_clk = Pin(18, Pin.OUT)
        spi_mosi = Pin(19, Pin.OUT)
        spi_miso = Pin(20, Pin.IN)
        spi = machine.SPI(0, baudrate=4000_000,
            sck=spi_clk,
            mosi=spi_mosi,
            miso=spi_miso,
            polarity=0,
            phase=0,
            bits=8,
            firstbit=SPI.MSB,
        )

    else:
        # standard pins, works without jumpers
        # but needs SoftSPI
        spi_miso = Pin(28, Pin.IN)
        spi_clk = Pin(30, Pin.OUT)
        spi_mosi = Pin(31, Pin.OUT)

        spi = machine.SoftSPI(baudrate=800_000,
            sck=spi_clk,
            mosi=spi_mosi,
            miso=spi_miso,
            polarity=0,
            phase=0,
            bits=8,
            firstbit=SPI.MSB,
        )

    spi_cs_n = Pin(29, Pin.OUT)
    interrupt = Pin(25, Pin.IN)


    peri = PeripheralCommunicationSPI(spi, spi_cs_n)

    if False:
        ctrl = peri.read32(REG_ENABLE)
        while True:
            ctrl = peri.read32(REG_ENABLE)
            #print('control', ctrl)
            time.sleep_ms(2)

    ctrl = peri.read32(REG_ENABLE)
    print('control', ctrl)


    while False:
        for scale in [32, 64]:
            # Set and check scale
            #clkp = peri.read32(REG_PERIOD)
            start = time.ticks_us()
            for i in range(16000):
                scale_config = bytearray([0x00, 0x00, 0x00, scale])
                peri.write32(REG_PERIOD, scale_config)
                #print(scale_config)
            duration = time.ticks_diff(time.ticks_us(), start)
            print('duration (ms)', duration/1000)
            #time.sleep(1.0)


    # Set and check scale
    clkp = peri.read32(REG_PERIOD)
    scale_config = bytearray([0x00, 0x00, 0x00, 64])
    peri.write32(REG_PERIOD, scale_config)
    clkp = peri.read32(REG_PERIOD)
    assert clkp == scale_config, (clkp, scale_config)

    # Enable the PDM clock
    print('enable clock')
    clock_config = bytearray([0x00, 0x00, 0x00, 0x01])
    peri.write32(REG_ENABLE, clock_config)
    ctrl = peri.read32(REG_ENABLE)
    assert ctrl == clock_config, (ctrl, clock_config)
    print('ctrl', ctrl)

    import gc
    gc.collect()

    record = Pin(11, Pin.OUT)

    samplerate = 16000
    duration = 5.0
    time.sleep(0.5)
    print("\n!!! Recording PCM\n", duration, 'seconds')
    time.sleep(0.5)
    record.value(1) # signal it

    pcm_start = time.ticks_us()
    n_samples = int(duration*samplerate)
    samples = bytearray(2*n_samples)
    read_pcm_samples_loop(peri, samples, interrupt)
    pcm_read_duration = time.ticks_diff(time.ticks_us(), pcm_start)
    per_sample = pcm_read_duration / n_samples
    deadline = 65 # at 16khz, only have 62 us between each sample

    # done
    record.value(0)
    print('PCM read duration', per_sample)
    assert per_sample < deadline, (per_sample, deadline)



    wav_header = create_wav_header(
        samplerate,
        16,
        1,
        n_samples,
    )

    file_path = 'pcm.wav'
    with open(file_path, 'wb') as f:
        header_length = f.write(wav_header)
        f.write(samples)

    print('Wrote', file_path)

    while True:
        pass

if __name__ == '__main__':
    main()
