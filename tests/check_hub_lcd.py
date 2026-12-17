"""Run the shipped RV32 image with simulated ADC inputs and a GPIO ST7789 sink.

Requires Unicorn 2.1. Pillow is only needed for --preview. The virtual timer
advances on polls: this verifies decisions and pixels, not real-time latency.
"""

import argparse
import json
import struct
import zlib
from pathlib import Path

import unicorn as uc
from unicorn.riscv_const import UC_RISCV_REG_PC


RCC, TICK, ADC, DMA = 0x40021000, 0xE000F000, 0x40012400, 0x40020000
PA, PC, COUNT = 0x40010800, 0x40011000, 0x40000024
PB = 0x40010C00
EXTI, PFIC, IRQ = 0x40010400, 0xE000E000, 56
PORTS = (0x40012C34, 0x40012C38, 0x40012C3C)
ADP, UP = 0x40013434, 0x40000840
FLASH, STORE = 0x40022000, 0x0801F000
ERASED = struct.pack("<H", 0xE339) * 2048  # CH32V305 erased half-words
BENCH_ID = (0x0DE0ABCD, 0x75CFBC22, 0xE339E339)
UNIT_ID = (0x11223344, 0x55667788, 0xE339E339)
BENCH_TRIM = (200, 1440, 91818, 185, 1382, 90268, 115, 832, 91473, 91567, 99040)
UNIT_TRIM = (150, 1055, 101000, 220, 1390, 84000, 100, 722, 97000, 95000)
SCL, SDA, DC, CS = 32, 128, 64, 16

# One load moved from socket to socket without switching supply.
PC_STEPS = ((5, 5, 5), (105, 5, 5), (5, 85, 5), (5, 5, 65), (5, 5, 5))
# Actual ADC windows with the calibrated board, expected display mA and cV.
EMPTY = ((90793, 90314, 89388, 90574, 98638, 99150, 261, 98779, 99024),
         (2, 0, 0), (497, 499, 497, 499, 1))
PC_CAPTURE = (
    EMPTY,
    ((87089, 87229, 86391, 88106, 94936, 96103, 262, 95399, 95646),
     (207, 0, 0), (478, 482, 480, 484, 1)),
    ((87074, 87229, 87011, 87473, 95251, 96100, 326, 95387, 95292),
     (3, 207, 0), (480, 480, 480, 484, 2)),
    ((87056, 87854, 86358, 87444, 95224, 96082, 270, 95031, 95605),
     (2, 0, 204), (480, 481, 479, 484, 1)),
    EMPTY,
)
STEP_BLOCKS = 96  # startup / partial window, full average, then time to draw
ADAPTER_BLOCK = len(PC_STEPS) * STEP_BLOCKS
STALL_TICK = (ADAPTER_BLOCK + STEP_BLOCKS) * 8


def record(uid, trim):
    payload = struct.pack("<14I", *uid, *trim)
    return payload + struct.pack("<II", zlib.crc32(payload), 0x314c4143)


def run(image, preview, calibrated, vibration=False, *, factory=False, sector=ERASED, cut=False,
        fault=None):
    delay = 160 if factory else 0
    uid, trim = (BENCH_ID, BENCH_TRIM) if calibrated else (UNIT_ID, UNIT_TRIM)
    if calibrated:
        sector = record(uid, trim) + ERASED[64:]
    if factory:
        offset = next(i for i in range(0, 4096, 64) if sector[i:i+64] == ERASED[:64])
    cpu = uc.Uc(uc.UC_ARCH_RISCV, uc.UC_MODE_RISCV32)
    for base, size in [(0, 256 << 10), (0x1FFFF000, 4096), (0x20000000, 64 << 10),
                       (0x40000000, 0x24000), (PFIC, 4096), (TICK, 4096), (STORE, 4096)]:
        cpu.mem_map(base, size)
    cpu.mem_write(0, image)
    cpu.mem_write(0x1FFFF7E8, struct.pack("<III", *uid))
    cpu.mem_write(STORE, sector)
    programmed = []
    release = None
    pins = {PA: 0, PC: 0}
    display = bytearray(240 * 320 * 2)
    args = {}
    bits, cmd, clock, frames = 1, 0, 0, 0
    startup_checked = False
    edges = {}
    stall = STALL_TICK + delay * 8
    if vibration:
        # Each 25 ms slot spans 50 timer ticks. The replay starts armed for
        # each trace, independent of the state of the original recording.
        traces = json.loads(Path(__file__).with_name("vibration_traces.json").read_text())

        def play(start, counts):
            for i, count in enumerate(counts):
                if count:
                    edges[start + i*50 + 25] = count

        rhythm = (10, 4, 2, 0, 0, 0) * 4
        play(50, rhythm)                             # ignore startup motion
        play(3000, [40]*4)                           # one hard knock
        play(4000, (16, 5, 0, 0, 0, 0, 0, 0)*2)     # pick up, put down
        play(5300, (10, 0, 0)*9)                     # too fast: 75 ms
        play(7600, (10, 0, 0, 0)*3 + (24,)*12)      # fourth peak never drops in time
        play(9400, ((8,) + (0,)*12)*4)               # too slow: 325 ms
        play(12800, traces["dense"])                 # 1,298 edges, no rhythm
        play(17000, traces["intermittent"])          # peaks at slots 31,40,47,59
        first = 17000 + 61*50 + 2
        play(29800, rhythm)                          # still within quiet period
        play(33000, traces["hand_tail"])             # peaks at slots 53,60,64,71
        second = 33000 + 74*50 + 2
        # Inclusive 100/300 ms spacing and a 125 ms final peak. An ADC
        # outage during this activation must cancel RGB and cut power.
        play(48000, (8, 0, 0, 0) + (8,) + (0,)*11 + (8,) + (0,)*5 + (8,)*5 + (2,))
        third = 48000 + 28*50 + 2
        colors = {third + 280: 0xf800}
        for event in (first, second):
            colors.update({event + 400: 0xf800, event + 2400: 0x07e0, event + 4400: 0x001f})
        stall = third + 350
    irq_pending = 0
    sweeps = []
    # Glyph '0' locates the firmware's linked 8x16 ASCII table.
    font = image.index(bytes.fromhex("0000001c2241434d596141221c000000")) - 16 * 16

    def reg(addr, size=4):
        return int.from_bytes(cpu.mem_read(addr, size), "little")

    def write(addr, val):
        cpu.mem_write(addr, val.to_bytes(4, "little"))

    def program(_, access, addr, size, value, data):
        assert factory and size == 2 and reg(FLASH+16) & 1
        assert reg(addr, size) == 0xe339 and not any(reg(p, 2) for p in (*PORTS, UP, ADP))
        programmed.append(addr)
        if cut and addr == STORE + offset + 60:
            cpu.emu_stop()  # Interrupt the commit marker between half-words.

    def biased(pin):
        mode = (reg(PB + 4 * (pin // 8)) >> (4 * (pin % 8))) & 15
        assert mode in (0, 8)
        return mode == 8

    def expect(x, y, text, zoom=2):
        bg = display[480*y:480*y+2]
        for ch in text:
            start = font + (ord(ch) - 32) * 16
            for r in range(16):
                for c in range(8):
                    pos = ((y + r * zoom) * 240 + x + c * zoom) * 2
                    lit = display[pos:pos+2] != bg
                    assert lit == bool(image[start+r] & (128 >> c)), (x, y, ch, text)
            x += 8 * zoom

    def save_preview():
        from PIL import Image
        rgb = bytearray()
        for (p,) in struct.iter_unpack(">H", display):
            rgb.extend(((p >> 11) * 255 // 31, (p >> 5 & 63) * 255 // 63, (p & 31) * 255 // 31))
        Image.frombytes("RGB", (240, 320), bytes(rgb)).save(preview)

    def lcd(_, access, addr, size, value, data):
        nonlocal bits, cmd, frames
        port = addr & ~0x3FF
        if port not in pins or addr - port not in (16, 20):
            return
        before = pins[port]
        pins[port] = before & ~value if addr == port + 20 else (before & ~(value >> 16)) | (value & 65535)
        if port == PC and (before ^ pins[PC]) & CS:
            assert bits == 1
            if pins[PC] & CS and cmd == 0x2C:
                x, end_x = struct.unpack(">HH", args[0x2A])
                y, end_y = struct.unpack(">HH", args[0x2B])
                assert x <= end_x < 240 and y <= end_y < 320
                w = (end_x - x + 1) * 2
                assert len(args[cmd]) == w * (end_y - y + 1)
                if clock:
                    assert len(args[cmd]) <= 2 * 512  # no blocking full-screen refresh
                    if (x, y) == (0, 318):
                        sweeps.append(clock)
                for row in range(end_y - y + 1):
                    start = 2 * ((y + row) * 240 + x)
                    display[start:start+w] = args[cmd][row*w:(row+1)*w]
                frames += 1
                cmd = 0
                if clock > stall and (x, y) == (224, 290):
                    cpu.emu_stop()
        if port == PA and (before ^ pins[PA]) & pins[PA] & SCL and not pins[PC] & CS:
            bits = (bits << 1) | bool(pins[PA] & SDA)
            if bits >= 256:
                if pins[PA] & DC:
                    args[cmd].append(bits & 255)
                else:
                    cmd = bits & 255
                    args[cmd] = bytearray()
                bits = 1

    def check_setup():
        assert reg(0x40023804) & 0xffff == 0x1111  # OPA1..4 CH0, OUT0
        assert reg(RCC + 4) & 0xC000 == 0xC000
        assert reg(ADC + 4) == 0x100 and reg(ADC + 8) & 0x103 == 0x103
        assert reg(ADC + 44) >> 20 == 8
        ranks = reg(ADC + 52) | (reg(ADC + 48) << 30)
        assert [(ranks >> (5*i)) & 31 for i in range(9)] == [0, 1, 2, 3, 8, 10, 11, 12, 13]
        assert reg(DMA + 12) == 1152 and reg(DMA + 16) == ADC + 0x4C
        assert reg(COUNT + 4, 2) == 47999 and pins[PC] & 32
        assert (reg(PA+4) >> 12) & 15 == 4 and reg(0x40010010) & 0xF000 == 0
        assert all(reg(EXTI + offset) & 0x800 for offset in (0, 8, 12))
        assert reg(PFIC + 0x104) & (1 << (IRQ - 32))

    def sample(n):
        nonlocal startup_checked, release
        adapter = not vibration and n >= delay + ADAPTER_BLOCK
        step = min(max(0, n - delay) // STEP_BLOCKS, len(PC_STEPS) - 1)
        if vibration:
            step = 0 if n * 8 < first + 600 else 2  # change load under the RGB overlay
        ma = [818, 426, 123] if reg(ADP, 2) else list(PC_STEPS[step])
        if not calibrated and step == 0:
            # First power-up is empty. A subsequent power-up starts loaded.
            ma = [0, 0, 0] if factory else [105, 5, 5]
            if fault == "load" and n < 100:
                ma[0] = 90
        # The new board commissions on a 4.89 V host and subsequently
        # boots with a load on a different 5.06 V host.
        mv = [4870, 4880, 4860] if factory and not adapter else [4980, 4920, 4860]
        if fault == "low":
            mv[1] = 4400
        for i, port in enumerate(PORTS):
            if not reg(port, 2):
                ma[i] = mv[i] = 0
        pc_mv = 4890 if factory else 5060
        if fault and n >= 100:
            pc_mv = 5030
        channels = [0] + [v * .0495 for v in reversed(ma)] + [
            mv[0]/4, pc_mv/4, 5120/4 if adapter else 0, mv[2]/4, mv[1]/4]
        # Supply all 64 scans, with a +2 code error corrected by SDK calibration.
        q6 = [round(v * 4096 * 64 / 3300) for v in channels]
        assert biased(1)
        q6[0] = round(q6[5] * trim[9] / 100000) - (0 if reg(ADP, 2) else round(sum(ma) * 4.53))
        if factory and not fault and not cut and not programmed:
            # Empty port signatures: a small PC0 rise previously produced
            # a false UNPLUG LOAD. Model the charged tail after gate-off.
            if reg(PORTS[0], 2):
                q6[5] += 171
                q6[0] -= 45
                release = 0
            elif release is not None and release < 3:
                q6[5] += 171
                q6[0] += 10
                q6[4] = q6[7] = q6[8] = (96000, 91000, 87000)[release]
                release += 1
        for i, (pin, vch) in enumerate(((11, 4), (10, 8), (2, 7))):
            zero, slope, ratio = trim[3*i:3*i+3]
            ratio /= 100000
            if biased(pin):
                diff_mv = ma[i] * .033 * (1.5 + ratio / 4)
                q6[3-i] = round(q6[vch] * ratio) + round(diff_mv * 4096 * 64 / 3300)
            else:
                q6[3-i] = zero + round(slope * mv[i] / 1000)
        if calibrated and not adapter and all(biased(p) for p in (11, 10, 2)):
            q6 = PC_CAPTURE[step][0]
        values = [2 + (v + i) // 64 for i in range(64) for v in q6]
        if calibrated and not startup_checked and not adapter and reg(PORTS[0], 2):
            # Replay the empty P1 spike, preserving all measured sums. Only
            # the shape of the rising voltage within that block is synthetic.
            assert not biased(11)
            q6 = (90706, 390, 541, 4290, 16142, 98896, 340, 1365, 1261)
            values = [2 + (v + i) // 64 for i in range(64) for v in q6]
            edge = [0] * 36 + [round(i * q6[4] / sum(range(28))) for i in range(28)]
            edge[-1] += q6[4] - sum(edge)
            values[4::9] = [2 + v for v in edge]
            startup_checked = True
        half = n % 2
        cpu.mem_write(reg(DMA+20) + half * 1152, struct.pack("<576H", *values))
        write(DMA+12, 1152 if half else 576)
        write(DMA, 2 if half else 4)

    def read(_, access, addr, size, value, data):
        nonlocal clock, irq_pending
        if addr == RCC:
            write(addr, reg(addr) | (reg(addr) & (1 << 24)) << 1)
        elif addr == RCC + 4:
            write(addr, (reg(addr) & ~12) | (reg(addr) & 3) << 2)
        elif addr == TICK + 4 and reg(TICK) & 1:
            write(addr, 1)
        elif addr == ADC + 8:
            write(addr, reg(addr) & ~12)
            write(ADC + 0x4C, 2050)
        elif addr == FLASH + 12:
            write(addr, 0)  # W1C status, synchronous half-word programming
        elif addr == COUNT:
            if not clock:
                check_setup()
            assert not (reg(ADP, 2) and reg(UP, 2))
            if clock in edges:
                irq_pending = edges.pop(clock)
                cpu.emu_stop()
                return
            if vibration:
                if clock in colors:
                    assert display == struct.pack(">H", colors[clock]) * (240 * 320), (clock, sweeps)
                    assert all(reg(p, 2) == 4800 for p in (*PORTS, UP))
                if clock in (first - 100, first + 6800, second + 6800):
                    expect(8, 2, "USB HUB")
                    expect(8, 42, "PORT", 1)
                    expect(152, 106, "    0" if clock < first else "  207")
                    expect(152, 194, "   2+" if clock < first else " 210+")
                    expect(136, 290, "      NORMAL", 1)
            elif factory and clock == 300:
                expect(136, 290, " CALIBRATING", 1)
            elif fault:
                if clock >= 600:
                    assert not programmed and not any(reg(p, 2) for p in (*PORTS, UP, ADP))
                if clock in (720, 1400):
                    expect(136, 290, " UNPLUG LOAD" if fault == "load" else "LOW P2      ", 1)
                    expect(8, 290, "CYCLE POWER", 1)
                    expect(56, 194, " 4.89" if clock == 720 else " 5.03")
                    expect(152, 194, "  ---")
                    if clock == 1400:
                        cpu.emu_stop()
                        return
            elif delay * 8 <= clock < stall and (clock - delay * 8 + 40) % (STEP_BLOCKS * 8) == 0:
                external = clock >= (delay + ADAPTER_BLOCK) * 8
                assert reg(ADP if external else UP, 2) == 4800
                assert all(reg(p, 2) == 4800 for p in PORTS)
                assert all(biased(p) for p in (1, 2, 10, 11))
                if external and preview:
                    save_preview()
                volt = (" 4.98", " 4.92", " 4.86", " 5.06", " 5.12" if external else " 0.00")
                if factory:
                    volt = (*volt[:3], " 4.89", " 5.12") if external else (
                        " 4.87", " 4.88", " 4.86", " 4.89", " 0.00")
                if external:
                    vals = ("  818", "  426", "  123", "   0+", "~1367")
                else:
                    step = (clock - delay * 8) // (STEP_BLOCKS * 8)
                    ma = PC_STEPS[step]
                    if calibrated:
                        _, ma, cv = PC_CAPTURE[step]
                        volt = [f"{v//100:2d}.{v%100:02d}" for v in cv]
                    elif step == 0:
                        ma = (0, 0, 0) if factory else (105, 5, 5)
                    vals = [f"{m:5d}" for m in ma] + [f"{sum(ma):4d}+", "~   0"]
                for i, name in enumerate(("P1", "P2", "P3", "UP", "ADP")):
                    y = 62 + 44 * i
                    expect(8, y, name)
                    expect(56, y, volt[i])
                    expect(152, y, vals[i])
                expect(136, 290, "      NORMAL", 1)
            if clock < stall and not clock % 8:
                sample(clock // 8)
            write(COUNT, (clock - (first + 1000 if vibration else 0)) & 0xffff)
            clock += 1

    def clear(_, access, addr, size, value, data):
        write(DMA, reg(DMA) & ~value)

    def intr(_, cause, data):
        pc = cpu.reg_read(UC_RISCV_REG_PC)
        assert cause == 2 and reg(pc-4) in (0xBC029073, 0x80429073), hex(pc)

    cpu.hook_add(uc.UC_HOOK_INTR, intr)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, lcd, begin=PA+16, end=PC+20)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, clear, begin=DMA+4, end=DMA+4)
    cpu.hook_add(uc.UC_HOOK_MEM_WRITE, program, begin=STORE, end=STORE+4095)
    for addr in (RCC, RCC+4, ADC+8, TICK+4, COUNT, FLASH+12):
        cpu.hook_add(uc.UC_HOOK_MEM_READ, read, begin=addr, end=addr)
    pc = 0
    while True:
        cpu.emu_start(pc, len(image), timeout=60_000_000)
        if not irq_pending:
            break
        # Execute the linked EXTI vector up to mret. Simulate the hardware
        # interrupt context restore and the write-one-to-clear pending flag.
        pc = cpu.reg_read(UC_RISCV_REG_PC)
        context = cpu.context_save()
        handler = reg(4 + IRQ * 4)
        mret = image.index(struct.pack("<I", 0x30200073), handler)
        # Captures store counts, not individual timestamps within a 25 ms
        # slot. Run the ISR once per edge before continuing the main loop.
        for _ in range(irq_pending):
            write(EXTI + 20, 0x800)
            cpu.emu_start(handler, mret, count=100)
            assert cpu.reg_read(UC_RISCV_REG_PC) == mret
            write(EXTI + 20, 0)
            cpu.context_restore(context)
        irq_pending = 0
    saved = bytes(cpu.mem_read(STORE, 4096))
    if fault:
        assert clock == 1400 and saved == sector
        print(f"PASS: {fault} rejected, live UP voltage, cycle power prompt, no retry or Flash writes")
        return
    if cut:
        assert programmed[-1] == STORE + offset + 60
        assert saved[offset+60:offset+64] == b"CA" + ERASED[:2]
        assert saved[:offset] == sector[:offset]
        return saved
    assert startup_checked == calibrated
    assert clock > stall and not any(reg(p, 2) for p in (*PORTS, UP, ADP)), clock
    expect(136, 290, "   ADC ERROR", 1)
    if factory:
        assert release == 3
        measured = struct.unpack_from("<11i", saved, offset+12)
        assert all(abs(a-b) <= 1 for a, b in zip(measured, trim)), measured
        assert measured[10] == round(4880 * 65536 / 3300)
        entry = record(uid, measured)
        expected = [STORE + offset + j + half for j in range(0, 64, 4)
                    if entry[j:j+4] != ERASED[:4] for half in (0, 2)]
        assert reg(FLASH+16) & 0x80 and programmed == expected
        assert saved == sector[:offset] + entry + sector[offset+64:]
        print("PASS: factory calibration, 4 zeros, gates off for Flash write, CRC, commit last")
    else:
        assert not programmed and sector == saved
    if vibration:
        expected = [t + d for t in (first, second) for d in (0, 2000, 4000, 6000)] + [third]
        assert not edges and len(sweeps) == len(expected) + 1 and sweeps[-1] > stall, sweeps
        assert all(abs(t - exp) <= 2 for t, exp in zip(sweeps, expected)), sweeps
        print(f"PASS: PA11 rhythm, 3 board traces, knocks/buzz rejected, RGB, wrap, live readings, rearm, ADC alarm; ticks {sweeps}")
        return
    print(f"PASS: {frames} LCD windows, 9 ADC ranks, P1/P2/P3, UP sum, ADP, ADC stall shuts all gates")
    return saved


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--preview", type=Path)
    parser.add_argument("--calibrated", action="store_true")
    parser.add_argument("--vibration", action="store_true")
    parser.add_argument("--power-cut", action="store_true")
    parser.add_argument("--cal-faults", action="store_true")
    args = parser.parse_args()
    image = Path("firmware/CH32V305CCT6_HUB_METER.bin").read_bytes()
    if args.cal_faults:
        for fault in ("load", "low"):
            run(image, None, False, factory=True, fault=fault)
    elif args.calibrated or args.vibration:
        run(image, args.preview, True, args.vibration)
    else:
        sector = ERASED
        if args.power_cut:
            foreign = record((*UNIT_ID[:2], 1), BENCH_TRIM)
            corrupt = bytearray(record(UNIT_ID, BENCH_TRIM))
            corrupt[56] ^= 1
            invalid = record(UNIT_ID, (*BENCH_TRIM[:9], 0, 99040))
            # Programmed FFs are not an available slot on this MCU.
            sector = foreign + corrupt + invalid + b"\xff" * 64 + ERASED[256:]
            sector = run(image, None, False, factory=True, sector=sector, cut=True)
        saved = run(image, args.preview, False, factory=True, sector=sector)
        run(image, None, False, sector=saved)
        print("PASS: loaded restart with original calibration, no further Flash programming")
        if args.power_cut:
            print("PASS: preserved wrong UID, CRC, invalid coefficients, programmed FFs and torn write")
