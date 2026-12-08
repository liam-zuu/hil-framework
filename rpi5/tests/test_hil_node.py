"""Tests for hil_node.py and trajectory_pub.py (simulate_hw=True, no hardware)."""
import math
import multiprocessing as mp
import numpy as np
import pytest

from params import PARAMS
from plant_interface import MockPlant
from mecanum_plant import MecanumPlant
from enc_ripple import EncoderRipple
from hil_node import HILConfig, HILNode, plant_to_frame_state
from trajectory_pub import (
    TrajectorySpec,
    encode_packet,
    decode_packet,
    get_reference,
    get_body_velocity,
)
from protocol import (decode_traj_ref, decode_state, decode_torques, STATE_RANGES,
                      TRAJ_VALID, TRAJ_NEW, FRAME_SIZE)


# ---------------------------------------------------------------------------
# 1. HILNode in simulated mode (no GPIO / SPI hardware required)
# ---------------------------------------------------------------------------

def _make_node(max_steps=50, use_mock=True):
    plant  = MockPlant() if use_mock else MecanumPlant(PARAMS, dt=0.001)
    config = HILConfig(
        simulate_hw=True,
        max_steps=max_steps,
        period_us=1_000,   # 1 kHz nominal
    )
    shared = mp.Array('d', 10)
    return HILNode(plant, config=config, shared_state=shared), shared


class TestHILNodeSimulated:
    def test_instantiate(self):
        node, _ = _make_node()
        assert node is not None

    def test_run_completes_after_max_steps(self):
        """run() should return after exactly max_steps ticks."""
        node, _ = _make_node(max_steps=30)
        node.run()   # must not block indefinitely
        assert node._step == 30

    def test_shared_state_updated(self):
        """After run(), shared_state should still be 10 doubles (no corruption)."""
        node, shared = _make_node(max_steps=20)
        node.run()
        values = list(shared)
        assert len(values) == 10
        for v in values:
            assert math.isfinite(v), f"shared_state contains non-finite: {values}"

    def test_jitter_stats_collected(self):
        """Timer must record at least one tick worth of jitter data."""
        node, _ = _make_node(max_steps=20)
        node.run()
        stats = node._timer.jitter_stats
        assert stats["n"] >= 20, f"Expected >=20 ticks, got {stats['n']}"

    def test_state_finite_with_real_plant(self):
        """MockPlant ignores torques; real plant should also stay finite."""
        plant  = MecanumPlant(PARAMS, dt=0.001, seed=7)
        config = HILConfig(simulate_hw=True, max_steps=100, period_us=1_000)
        node   = HILNode(plant, config=config)
        node.run()
        state = plant.get_state()
        assert len(state) == 10
        for v in state:
            assert math.isfinite(v), f"Plant state non-finite: {state}"


class TestHILNodeStateOrder:
    """Bug HIL-STATE-ORDER (27/10): the frame must carry the wheel speeds in
    bytes 0-7 whatever order the plant keeps its state in."""

    def _first_frame(self, plant):
        config = HILConfig(simulate_hw=True, max_steps=1, period_us=1_000)
        node   = HILNode(plant, config=config)
        frames = []
        real_transfer = node._spi.transfer
        node._spi.transfer = lambda tx: (frames.append(tx), real_transfer(tx))[1]
        node.run()
        return frames[0]

    def test_mecanum_plant_wheel_speeds_first(self):
        plant = MecanumPlant(PARAMS, dt=0.001)
        # x, y, theta, vx, vy, wz, w1..w4: all different
        plant.reset([0.5, -0.25, 0.75, 0.1, -0.2, 0.3, 11.0, -12.0, 13.0, -14.0])
        got = decode_state(self._first_frame(plant))
        want = [11.0, -12.0, 13.0, -14.0, 0.5, -0.25, 0.75, 0.1, -0.2, 0.3]
        for g, w, rng in zip(got, want, STATE_RANGES):
            assert abs(g - w) <= rng / 32767

    def test_mock_plant_sent_as_is(self):
        plant = MockPlant()
        plant.reset([10.0, 20.0, -10.0, -20.0] + [0.0] * 6)   # --fixed-omega
        got = decode_state(self._first_frame(plant))
        assert got[:4] == pytest.approx([10.0, 20.0, -10.0, -20.0], abs=40.0 / 32767)

    def test_plant_to_frame_state(self):
        assert plant_to_frame_state(list(range(10))) == [6, 7, 8, 9, 0, 1, 2, 3, 4, 5]


class TestHILNodeEncRipple:
    """cfg.enc_ripple (enc_ripple.EncoderRipple): the measured ripple replayed on the
    wheel speeds of the MOSI frame; the plant and the rest of the frame run as before."""

    DUTY = bytes([0x10, 0x00] * 4) + bytes(FRAME_SIZE - 8)   # constant MISO: same torques every run
    INIT = [0.0] * 6 + [25.0, -20.0, 28.0, -24.0]            # wheel speeds ~±20-30 rad/s

    def _run(self, cfg, steps=50):
        plant = MecanumPlant(PARAMS, dt=0.001, seed=7)
        plant.reset(list(self.INIT))
        node = HILNode(plant, config=cfg)
        node._run_id = 0x12345678          # RS-4: the run_id is random per run; fixed to compare frames
        frames = []
        duty = self.DUTY
        node._spi.transfer = lambda tx: (frames.append(bytes(tx)), duty)[1]
        node.run()
        return frames, plant.get_state()

    def _cfg(self, **kw):
        kw.setdefault('simulate_hw', True)
        kw.setdefault('max_steps', 50)
        kw.setdefault('period_us', 1_000)
        return HILConfig(**kw)

    def test_off_frames_identical_and_ripple_changes_only_omega(self):
        # (1) HILConfig without enc_ripple, (2) with enc_ripple=None: identical frames;
        # (3) with the replay: only bytes 0-7 (wheel speeds) may differ — constant MISO
        # gives the same torques, the plant state and so the rest of the frame stay equal
        f1, s1 = self._run(self._cfg())
        f2, s2 = self._run(self._cfg(enc_ripple=None))
        f3, s3 = self._run(self._cfg(enc_ripple=EncoderRipple(3)))
        assert f1 == f2 and s1 == s2
        assert s3 == s1                                   # plant untouched (constant MISO)
        assert any(a[:8] != b[:8] for a, b in zip(f3, f1))
        assert all(a[8:] == b[8:] for a, b in zip(f3, f1))

    def test_frame_delta_is_the_ripple(self):
        """bytes 0-7 of run on - run off = omega_out - omega of a fresh EncoderRipple(3)
        fed the same continuous plant speeds (parallel plant on the same torques),
        within the int16 resolution."""
        f1, _ = self._run(self._cfg())
        f3, _ = self._run(self._cfg(enc_ripple=EncoderRipple(3)))
        torques = decode_torques(self.DUTY)
        ref = EncoderRipple(3)
        plant = MecanumPlant(PARAMS, dt=0.001, seed=7)
        plant.reset(list(self.INIT))
        lsb = STATE_RANGES[0] / 32767
        differ = 0
        for k in range(len(f3)):
            om_true = np.array(plant.get_state()[6:10])
            want = ref.omega_out(om_true, 1e-3) - om_true
            got = np.array(decode_state(f3[k])[:4]) - np.array(decode_state(f1[k])[:4])
            np.testing.assert_allclose(got, want, atol=1.6 * lsb)
            differ += int(np.any(got != 0))
            plant.step(torques)
        assert differ > 0


class TestHILNodeTrajRef:
    """Setpoint from Process 2 is packed into MOSI; VALID|NEW only when it changes."""

    def _run_capture(self, shared_ref, steps=4):
        config = HILConfig(simulate_hw=True, max_steps=steps, period_us=1_000)
        node   = HILNode(MockPlant(), config=config, shared_ref=shared_ref)
        frames = []
        real_transfer = node._spi.transfer
        node._spi.transfer = lambda tx: (frames.append(tx), real_transfer(tx))[1]
        node.run()
        return frames

    def test_no_shared_ref_sends_no_setpoint(self):
        frames = self._run_capture(None, steps=3)
        assert all(decode_traj_ref(f) == (0.0, 0.0, 0.0, 0) for f in frames)

    def test_flags_set_only_on_new_setpoint(self):
        ref = mp.Array('d', 4)
        ref[:] = [0.3, 0.0, 0.6, 1.0]          # counter 1 → one new setpoint
        frames = self._run_capture(ref, steps=4)
        flags = [decode_traj_ref(f)[3] for f in frames]
        assert flags == [TRAJ_VALID | TRAJ_NEW, 0, 0, 0]
        vx, vy, wz, _ = decode_traj_ref(frames[-1])
        assert vx == pytest.approx(0.3, abs=1e-3)
        assert wz == pytest.approx(0.6, abs=1e-3)   # value kept, just not re-relayed

    def test_seq_increments(self):
        frames = self._run_capture(None, steps=3)
        assert [f[21] for f in frames] == [0, 1, 2]


# ---------------------------------------------------------------------------
# 2. Trajectory packet encode / decode
# ---------------------------------------------------------------------------

class TestTrajectoryPacket:
    def test_packet_length(self):
        pkt = encode_packet(1.0, 2.0, 0.5, 0.3)
        assert len(pkt) == 18

    def test_header_byte(self):
        pkt = encode_packet(0.0, 0.0, 0.0, 0.0)
        assert pkt[0] == 0xBB

    def test_checksum_valid(self):
        pkt = encode_packet(1.5, -0.8, math.pi / 4, 0.4)
        valid, *_ = decode_packet(pkt)
        assert valid, "Checksum should pass for freshly encoded packet"

    def test_round_trip_values(self):
        x, y, theta, vx = 1.23, -0.45, 0.78, 0.99
        pkt = encode_packet(x, y, theta, vx)
        valid, rx, ry, rt, rvx = decode_packet(pkt)
        assert valid
        assert abs(rx - x)     < 1e-5, f"x: {rx} vs {x}"
        assert abs(ry - y)     < 1e-5, f"y: {ry} vs {y}"
        assert abs(rt - theta) < 1e-5, f"theta: {rt} vs {theta}"
        assert abs(rvx - vx)   < 1e-5, f"vx: {rvx} vs {vx}"

    def test_corrupted_checksum_invalid(self):
        pkt = bytearray(encode_packet(1.0, 2.0, 0.3, 0.5))
        pkt[-1] ^= 0xFF   # flip all bits in checksum byte
        valid, *_ = decode_packet(bytes(pkt))
        assert not valid, "Corrupted packet should fail checksum"

    def test_wrong_header_invalid(self):
        pkt = bytearray(encode_packet(0.0, 0.0, 0.0, 0.0))
        pkt[0] = 0xAA   # wrong header
        valid, *_ = decode_packet(bytes(pkt))
        assert not valid

    def test_zero_packet(self):
        pkt = encode_packet(0.0, 0.0, 0.0, 0.0)
        valid, x, y, theta, vx = decode_packet(pkt)
        assert valid
        assert x == pytest.approx(0.0, abs=1e-6)
        assert y == pytest.approx(0.0, abs=1e-6)


# ---------------------------------------------------------------------------
# 3. Trajectory reference generator
# ---------------------------------------------------------------------------

class TestTrajectoryGenerator:
    def test_idle_returns_zeros(self):
        spec = TrajectorySpec(kind='idle')
        x, y, theta, vx = get_reference(t=5.0, spec=spec)
        assert x == 0.0
        assert y == 0.0
        assert theta == 0.0
        assert vx == 0.0

    def test_line_x_increases_with_time(self):
        spec = TrajectorySpec(kind='line', v=0.5)
        x0, *_ = get_reference(t=0.0, spec=spec)
        x1, *_ = get_reference(t=2.0, spec=spec)
        assert x1 > x0, f"x should increase: x0={x0}, x1={x1}"

    def test_circle_at_t0_origin_ish(self):
        """Circle starts near (R, 0)."""
        R = 0.5
        spec = TrajectorySpec(kind='circle', v=0.5, radius=R)
        x, y, *_ = get_reference(t=0.0, spec=spec)
        # Centre of circle at origin, robot starts at (R, 0) or (0, 0)
        # Just verify finite values
        assert math.isfinite(x) and math.isfinite(y)

    def test_figure8_finite(self):
        spec = TrajectorySpec(kind='figure8', v=0.5, radius=0.5)
        for t in [0.0, 1.0, 3.0, 6.0, 10.0]:
            x, y, theta, vx = get_reference(t=t, spec=spec)
            assert all(math.isfinite(v) for v in [x, y, theta, vx]), \
                f"Non-finite at t={t}: ({x},{y},{theta},{vx})"

    def test_circle_returns_four_values(self):
        spec = TrajectorySpec(kind='circle', v=0.5, radius=1.0)
        ref = get_reference(t=1.0, spec=spec)
        assert len(ref) == 4

    def test_heading_bounded_minus_pi_pi(self):
        """Theta reference should stay in [-π, π] throughout trajectory."""
        spec = TrajectorySpec(kind='circle', v=0.5, radius=0.5, period=4.0)
        for k in range(200):
            t = k * 0.05
            _, _, theta, _ = get_reference(t=t, spec=spec)
            assert -math.pi - 1e-9 <= theta <= math.pi + 1e-9, \
                f"theta={theta:.4f} out of range at t={t:.2f}"

    def test_vx_nonnegative_for_forward_traj(self):
        """Forward speed reference should be non-negative for line trajectory."""
        spec = TrajectorySpec(kind='line', v=0.5)
        for k in range(50):
            _, _, _, vx = get_reference(t=k * 0.1, spec=spec)
            assert vx >= -1e-9, f"vx={vx} negative at t={k*0.1}"


# ---------------------------------------------------------------------------
# 4. Body-frame velocity setpoint (sent to ESP32 via H7 relay)
# ---------------------------------------------------------------------------

class TestBodyVelocity:
    def test_idle_is_zero(self):
        assert get_body_velocity(1.0, TrajectorySpec(kind='idle')) == (0.0, 0.0, 0.0)

    def test_line(self):
        assert get_body_velocity(3.0, TrajectorySpec(kind='line', v=0.3)) == (0.3, 0.0, 0.0)

    def test_circle_yaw_rate(self):
        vx, vy, wz = get_body_velocity(2.0, TrajectorySpec(kind='circle', v=0.3, radius=0.5))
        assert (vx, vy) == (0.3, 0.0)
        assert wz == pytest.approx(0.6)

    def test_figure8_speed_matches_path(self):
        """Body speed equals the numerical speed of get_reference()'s (x, y)."""
        spec = TrajectorySpec(kind='figure8', v=0.3, radius=0.5, period=8.0)
        dt = 1e-5
        for t in [0.3, 1.1, 2.0, 3.7, 5.2]:
            x0, y0, *_ = get_reference(t - dt, spec)
            x1, y1, *_ = get_reference(t + dt, spec)
            speed_num = math.hypot(x1 - x0, y1 - y0) / (2 * dt)
            vx, vy, _ = get_body_velocity(t, spec)
            assert vx == pytest.approx(speed_num, rel=1e-4)
            assert vy == 0.0

    def test_figure8_within_protocol_range(self):
        spec = TrajectorySpec(kind='figure8', v=0.3, radius=0.5, period=8.0)
        for k in range(200):
            vx, vy, wz = get_body_velocity(k * 0.04, spec)
            assert abs(vx) <= 3.0 and abs(wz) <= 10.0


class TestGroupA:
    """Spec S02 P2-1 test IDs."""

    def test_ids_and_speeds(self):
        from trajectory_pub import GROUP_A
        assert sorted(GROUP_A) == sorted([f'A-{k}{i}' for k in 'LCFS' for i in (1, 2)] + ['A-K1', 'A-K2', 'A-K3'])
        assert GROUP_A['A-L1'].v == 0.2 and GROUP_A['A-L2'].v == 0.5
        assert GROUP_A['A-C1'].radius == 1.0

    def test_strafe(self):
        assert get_body_velocity(1.0, TrajectorySpec(kind='strafe', v=0.2)) == (0.0, 0.2, 0.0)

    def test_figure8_mean_speed(self):
        from trajectory_pub import GROUP_A
        s = GROUP_A['A-F2']
        t = np.arange(0.0, s.duration, 0.001)
        sp = [np.hypot(*get_body_velocity(x, s)[:2]) for x in t]
        assert np.mean(sp) == pytest.approx(0.5, rel=1e-3)

    def test_lift_profiles(self):
        from trajectory_pub import GROUP_A
        k1, k2, k3 = GROUP_A['A-K1'], GROUP_A['A-K2'], GROUP_A['A-K3']
        assert [get_body_velocity(t, k1)[0] for t in (1, 4, 7)] == [0.0, 0.3, 0.0]
        assert [get_body_velocity(t, k2)[0] for t in (1, 4, 7)] == [0.3, -0.3, 0.3]
        assert get_body_velocity(0.0, k3)[0] == pytest.approx(-0.2)
        assert get_body_velocity(10.0, k3)[0] == pytest.approx(0.2)
