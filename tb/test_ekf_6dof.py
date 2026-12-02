import random, cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

def s16(x):
    x &= 0xFFFF
    return x - 0x10000 if (x & 0x8000) else x

def sat16(x):
    return 32767 if x > 32767 else (-32768 if x < -32768 else x)

class EkfGolden:
    def __init__(self):
        self.roll = self.pitch = self.yaw = self.bx = self.by = self.bz = 0
        self.p = 0x2000

    def step(self, gx, gy, gz, oroll, opitch, oyaw, dt, q, r):
        pr = sat16(self.roll  + (((gx - self.bx) * dt) >> 15))
        pp = sat16(self.pitch + (((gy - self.by) * dt) >> 15))
        py = sat16(self.yaw   + (((gz - self.bz) * dt) >> 15))
        ppred = min(32767, self.p + q)
        ppr = ppred + r
        if ppr == 0: k = 0x4000
        elif ppred >= ppr: k = 0x7FFF
        elif (ppred << 1) >= ppr: k = 0x6666 if (ppred + (ppred >> 2)) >= ppr else 0x4CCC
        elif (ppred << 2) >= ppr: k = 0x2800
        elif (ppred << 3) >= ppr: k = 0x1400
        else: k = 0x0800
        ir, ip, iy = oroll - pr, opitch - pp, oyaw - py
        self.roll, self.pitch, self.yaw = sat16(pr + ((ir * k) >> 15)), sat16(pp + ((ip * k) >> 15)), sat16(py + ((iy * k) >> 15))
        self.bx, self.by, self.bz = sat16(self.bx - ((ir * k) >> 19)), sat16(self.by - ((ip * k) >> 19)), sat16(self.bz - ((iy * k) >> 19))
        self.p = max(0x0100, (ppred * (32768 - k)) >> 15)
        return (self.roll, self.pitch, self.yaw, self.bx, self.by, self.bz, self.p)

async def reset_dut(dut):
    dut.rst_n.value = 0; dut.in_valid.value = 0; dut.out_ready.value = 1
    for s in (dut.gyro_x, dut.gyro_y, dut.gyro_z, dut.obs_roll, dut.obs_pitch, dut.obs_yaw, dut.dt_q15, dut.q_noise_q15, dut.r_noise_q15):
        s.value = 0
    for _ in range(3): await RisingEdge(dut.clk)
    dut.rst_n.value = 1; await RisingEdge(dut.clk)

async def drive_step(dut, gx, gy, gz, oroll, opitch, oyaw, dt, q, r, stall=0):
    while int(dut.in_ready.value) == 0: await RisingEdge(dut.clk)
    dut.in_valid.value = 1
    dut.gyro_x.value, dut.gyro_y.value, dut.gyro_z.value = gx, gy, gz
    dut.obs_roll.value, dut.obs_pitch.value, dut.obs_yaw.value = oroll, opitch, oyaw
    dut.dt_q15.value, dut.q_noise_q15.value, dut.r_noise_q15.value = dt, q, r
    await RisingEdge(dut.clk)
    dut.in_valid.value = 0; dut.out_ready.value = 0 if stall > 0 else 1
    while int(dut.out_valid.value) == 0: await RisingEdge(dut.clk)
    for _ in range(stall): await RisingEdge(dut.clk)
    dut.out_ready.value = 1; await Timer(1, units="ns")
    got = (s16(int(dut.est_roll.value)), s16(int(dut.est_pitch.value)), s16(int(dut.est_yaw.value)),
           s16(int(dut.est_bias_x.value)), s16(int(dut.est_bias_y.value)), s16(int(dut.est_bias_z.value)), int(dut.cov_p_q15.value))
    await RisingEdge(dut.clk)
    return got

@cocotb.test()
async def test_static_bias_convergence(dut):
    cocotb.start_soon(Clock(dut.clk, 25, units="ns").start())
    await reset_dut(dut); g = EkfGolden()
    for _ in range(32):
        exp = g.step(800, -400, 200, 4096, -2048, 1024, 328, 256, 1024)
        got = await drive_step(dut, 800, -400, 200, 4096, -2048, 1024, 328, 256, 1024)
        assert got == exp, f"{got} != {exp}"
    assert abs(got[0] - 4096) < 256

@cocotb.test()
async def test_dynamic_step_and_backpressure(dut):
    cocotb.start_soon(Clock(dut.clk, 25, units="ns").start())
    await reset_dut(dut); g = EkfGolden(); rng = random.Random(2026)
    for i in range(40):
        args = (rng.randint(-6000, 6000), rng.randint(-6000, 6000), rng.randint(-6000, 6000),
                rng.randint(-12000, 12000), rng.randint(-12000, 12000), rng.randint(-12000, 12000), 655, 512, 1024)
        assert await drive_step(dut, *args, stall=i % 4) == g.step(*args)

@cocotb.test()
async def test_saturation_and_reset(dut):
    cocotb.start_soon(Clock(dut.clk, 25, units="ns").start())
    await reset_dut(dut); g = EkfGolden()
    args = (32767, -32768, 32767, 32767, -32768, 32767, 16384, 4096, 256)
    assert await drive_step(dut, *args) == g.step(*args)
    await reset_dut(dut)
    assert int(dut.cov_p_q15.value) == 0x2000 and s16(int(dut.est_roll.value)) == 0
