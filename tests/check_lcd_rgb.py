"""Run: python tests/check_lcd_rgb.py firmware/CH32V305CCT6_LCD_RGB_V2.bin

Requires Unicorn 2.1 and a standard RV32IMAC build from firmware/build-lcd.ps1.
Execute the firmware, reconstructing bytes on the rising edges of GPIO SCL.
This checks register writes, not physical timing or the panel's response.
"""

import argparse
from pathlib import Path

import unicorn as uc
from unicorn.riscv_const import UC_RISCV_REG_PC


RCC, EXTEN = 0x40021000, 0x40023800
PA, PC, SPI1, TICK = 0x40010800, 0x40011000, 0x40013000, 0xE000F000
TIM1, TIM4, TIM8 = 0x40012C00, 0x40000800, 0x40013400
HUB_PWM = {TIM1 + 0x34, TIM1 + 0x38, TIM1 + 0x3C, TIM4 + 0x40, TIM8 + 0x34}
RESET, DC, CS, BACKLIGHT = 1 << 4, 1 << 6, 1 << 4, 1 << 5
SCL, SDA = 1 << 5, 1 << 7


def check_rgb(image, cs_high=False):
    cpu = uc.Uc(uc.UC_ARCH_RISCV, uc.UC_MODE_RISCV32)
    cpu.mem_map(0, 256 * 1024)
    cpu.mem_map(0x1FFFF000, 4096)  # chip ID read by the timer library
    cpu.mem_map(0x20000000, 64 * 1024)
    cpu.mem_map(0x40000000, 0x24000)
    cpu.mem_map(TICK, 4096)
    cpu.mem_write(0, image)
    pins = {PA: 0, PC: 0}
    packets, delays, frames = [], [], []
    lights = []
    bits = 1
    expected = [0xF800, 0x07E0, 0x001F, 0xF800]

    def reg(address, size=4):
        return int.from_bytes(cpu.mem_read(address, size), "little")

    def selected():
        return bool(pins[PC] & CS) == cs_high

    def interrupt(_, cause, data):
        # Only ignore QingKe's pipeline and interrupt nesting CSR writes.
        pc = cpu.reg_read(UC_RISCV_REG_PC)
        assert cause == 2 and reg(pc - 4) in (0xBC029073, 0x80429073), hex(pc)

    def clock(_, access, address, size, value, data):
        v = reg(address)
        if address == RCC:
            v |= (v & (1 << 24)) << 1  # PLL ready when enabled
        else:
            v = (v & ~12) | ((v & 3) << 2)  # SWS follows SW
        cpu.mem_write(address, v.to_bytes(4, "little"))

    def output(_, access, address, size, value, data):
        nonlocal bits
        if address in HUB_PWM:
            assert value == 0, "HUB power enabled during LCD test"
        port = address & ~0x3FF
        if port in pins and address - port in (16, 20):
            before = pins[port]
            if address == port + 16:
                pins[port] = (before & ~(value >> 16)) | (value & 0xffff)
            else:
                pins[port] = before & ~value
            changed = before ^ pins[port]
            if port == PC and changed & BACKLIGHT:
                lights.append(bool(pins[PC] & BACKLIGHT))
            if port == PC and changed & CS:
                assert bits == 1, "CS switched mid-byte"
            if port == PA and changed & SCL and pins[PA] & SCL and selected():
                assert pins[PA] & RESET and not changed & SDA
                bits = (bits << 1) | bool(pins[PA] & SDA)
                if bits >= 256:
                    if pins[PA] & DC:
                        packets[-1][1].append(bits & 255)
                    else:
                        packets.append((bits & 255, bytearray()))
                    bits = 1

    def tick(_, access, address, size, value, data):
        mode = reg(TICK)
        if not (mode & 1):
            return
        assert reg(TICK + 4) == 0, "previous tick not acknowledged"
        period = reg(TICK + 16, 8)
        if mode & 16:  # SDK Delay_Ms counts down at HCLK / 8
            if selected():
                assert period == 60, "expected a 5 us bit delay"
                cpu.mem_write(TICK + 4, b"\x01\x00\x00\x00")
                return
            delays.append((bool(pins[PA] & RESET), period // 12000))
        else:
            assert mode == 9 and period + 1 == 12_000_000
            assert pins[PC] & BACKLIGHT and not selected()
            if not frames:
                assert [c for c, _ in packets[:4]] == [1, 0x11, 0x36, 0x3A]
                assert packets[2:4] == [(0x36, b"\x00"), (0x3A, b"\x55")]
                assert len(packets) == 10
                assert [c for c, _ in packets[-6:-3]] == [0x21, 0x13, 0x29]
                assert sum(c == 0x2C for c, _ in packets) == 1
            else:
                assert len(packets) == 3
            assert packets[-3] == (0x2A, b"\x00\x00\x00\xef")
            assert packets[-2] == (0x2B, b"\x00\x00\x01\x3f")
            color = expected[len(frames)]
            assert packets[-1] == (0x2C, color.to_bytes(2, "big") * (240 * 320))
            frames.append(color)
            packets.clear()
            if frames == expected:
                cpu.emu_stop()
        cpu.mem_write(TICK + 4, b"\x01\x00\x00\x00")

    cpu.hook_add(uc.UC_HOOK_INTR, interrupt)
    cpu.hook_add(uc.UC_HOOK_MEM_READ, clock, begin=RCC, end=RCC + 4)
    cpu.hook_add(uc.UC_HOOK_MEM_READ, tick, begin=TICK + 4, end=TICK + 4)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, output, begin=TIM4, end=TIM8 + 0x40)
    cpu.emu_start(0, len(image), timeout=60_000_000)

    assert frames == expected, frames
    assert lights == [True, False, True, False, True], lights
    assert delays == [(True, 180)] * 4 + [(True, 20), (False, 50), (True, 150),
                      (True, 150), (True, 150), (True, 10), (True, 10), (True, 50)], delays
    assert reg(EXTEN) & 16 and reg(RCC + 4) & 0x003F38FF == 0x0028000A
    assert reg(RCC + 24) & 0x1214 == 0x14  # GPIOC/A on, SPI1/ADC1 off
    assert reg(PA) >> 16 == 0x3333 and reg(PC) >> 16 & 255 == 0x33
    polarity = "high" if cs_high else "low"
    print(f"PASS: active-{polarity} CS, reset, ST7789 init, GPIO bitstream, backlight, 1 Hz, 240x320 R G B R")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("image", type=Path)
    parser.add_argument("--cs-high", action="store_true", help="check the inverted CS diagnostic build")
    args = parser.parse_args()
    check_rgb(args.image.read_bytes(), args.cs_high)
