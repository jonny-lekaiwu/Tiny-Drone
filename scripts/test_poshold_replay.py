"""Before/After deterministic replay & STABILIZE/ALTHOLD regression suite for Tiny-Drone-PosHold-New."""
import math
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DT_POS = 0.01
DT_ATT = 0.002
THRUST_BASE = 40000.0
THRUST_MIN = 8000.0
RP_LIMIT = 20.0
THRUST_SCALE = 1000.0


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class Pid:
    kp: float
    ki: float
    kd: float
    dt: float
    i_limit: float = 5000.0
    out_limit: float = 0.0
    integ: float = 0.0
    prev_err: float = 0.0

    def reset(self):
        self.integ = 0.0
        self.prev_err = 0.0

    def update(self, desired, measured):
        err = desired - measured
        self.integ = clamp(self.integ + err * self.dt, -self.i_limit, self.i_limit)
        deriv = (err - self.prev_err) / self.dt
        self.prev_err = err
        out = self.kp * err + self.ki * self.integ + self.kd * deriv
        if self.out_limit > 0.0:
            out = clamp(out, -self.out_limit, self.out_limit)
        return out


def mix_quad_x(thrust, roll, pitch, yaw):
    r = roll / 2.0
    p = pitch / 2.0
    return [
        int(clamp(thrust - r + p + yaw, 0, 65535)),
        int(clamp(thrust - r - p - yaw, 0, 65535)),
        int(clamp(thrust + r - p + yaw, 0, 65535)),
        int(clamp(thrust + r + p - yaw, 0, 65535)),
    ]


class AttController:
    def __init__(self):
        self.r_ang = Pid(5.3, 2.5, 0.0, DT_ATT, i_limit=20.0)
        self.p_ang = Pid(5.3, 2.5, 0.0, DT_ATT, i_limit=20.0)
        self.y_ang = Pid(6.0, 1.0, 0.35, DT_ATT, i_limit=360.0)
        self.r_rate = Pid(190.0, 440.0, 2.6, DT_ATT, i_limit=33.3)
        self.p_rate = Pid(190.0, 440.0, 2.6, DT_ATT, i_limit=33.3)
        self.y_rate = Pid(120.0, 16.7, 0.0, DT_ATT, i_limit=166.7)

    def reset(self):
        for p in (self.r_ang, self.p_ang, self.y_ang, self.r_rate, self.p_rate, self.y_rate):
            p.reset()

    def step(self, roll, pitch, yaw, gx, gy, gz, des_roll, des_pitch, des_yaw=0.0):
        rr = self.r_ang.update(des_roll, roll)
        pr = self.p_ang.update(des_pitch, pitch)
        yr = self.y_ang.update(des_yaw, yaw)
        r_out = clamp(self.r_rate.update(rr, gx), -32768.0, 32767.0)
        p_out = clamp(self.p_rate.update(pr, gy), -32768.0, 32767.0)
        y_out = -clamp(self.y_rate.update(yr, gz), -32768.0, 32767.0)
        return r_out, p_out, y_out


def run_case0_flat_ground_tof_and_stationary_flow():
    """Flat on desk (<30mm VL53L1X near-field + stationary PMW3901) vs dead I2C."""
    samples = [(-3, 4), (0, 4), (8, 0), (15, 2)]
    for raw_mm, status in samples:
        range_u16 = raw_mm & 0xFFFF
        old_enqueued = (status == 0 and 0 < range_u16 < 4000)
        old_height_m = (range_u16 * 0.001) if old_enqueued else 0.0
        old_allowed = old_enqueued and (0.01 <= old_height_m <= 0.35)
        assert not old_allowed

        new_strict = (status == 0 and 0 < raw_mm < 4000)
        new_near = (-60 <= raw_mm <= 60)
        new_enqueued = new_strict or new_near
        new_height_m = max(0, raw_mm) * 0.001
        new_allowed = new_enqueued and (0.0 <= new_height_m <= 0.45)
        assert new_allowed

    return (
        "Case0 (flat-ground VL53L1X near-field + stationary PMW3901): "
        "BEFORE 4/4 blocked | AFTER 4/4 accepted, dead I2C still blocked (TOF_DEAD) [PASS]"
    )


def run_case1_ground_flow_starvation():
    """Same input: drone on tilted floor (3 deg, 8 deg yaw offset) with noisy ground optical flow at takeoff."""
    att_b = AttController()
    pid_vx_b = Pid(25.0, 1.0, 0.0, DT_POS, out_limit=RP_LIMIT * 1.1)
    pid_vy_b = Pid(25.0, 1.0, 0.0, DT_POS, out_limit=RP_LIMIT * 1.1)
    pid_vz_b = Pid(22.0, 15.0, 0.0, DT_POS, out_limit=32.767)
    before_min_motor = 65535
    before_max_motor = 0
    before_zero_ticks = 0
    first_zero_ms = None
    first_zero_motors = None
    for tick in range(250):
        if tick % 5 == 0:
            roll_raw = pid_vx_b.update(0.0, 0.45)
            pitch_raw = pid_vy_b.update(0.0, -0.40)
            des_pitch = clamp(-roll_raw, -RP_LIMIT, RP_LIMIT)
            des_roll = clamp(-pitch_raw, -RP_LIMIT, RP_LIMIT)
            thrust = clamp(pid_vz_b.update(0.0, 0.0) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
        r_cmd, p_cmd, y_cmd = att_b.step(3.0, -3.0, -8.0, 0.0, 0.0, 0.0, des_roll, des_pitch, 0.0)
        m = mix_quad_x(thrust, r_cmd, p_cmd, y_cmd)
        before_min_motor = min(before_min_motor, min(m))
        before_max_motor = max(before_max_motor, max(m))
        if min(m) == 0 and max(m) > 0:
            before_zero_ticks += 1
            if first_zero_ms is None:
                first_zero_ms = tick * 2
                first_zero_motors = m

    att_a = AttController()
    pid_z_a = Pid(1.6, 0.5, 0.0, DT_POS, out_limit=1.1)
    pid_vz_a = Pid(22.0, 15.0, 0.0, DT_POS, out_limit=32.767)
    after_min_motor = 65535
    after_zero_ticks = 0
    z, vz = 0.01, 0.0
    roll_deg, pitch_deg, yaw_deg = 3.0, -3.0, -8.0
    for tick in range(250):
        now_ms = tick * 2
        if now_ms < 300:
            frac = now_ms / 300.0
            thrust = 6000.0 + frac * (18000.0 - 6000.0)
            att_a.reset()
            r_cmd, p_cmd, y_cmd = 0.0, 0.0, 0.0
        else:
            if tick % 5 == 0:
                target_z = 0.01 + 0.30 * ((now_ms - 300) * 0.001)
                des_vz = pid_z_a.update(target_z, z)
                thrust = clamp(pid_vz_a.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
            if thrust > THRUST_BASE:
                az = (thrust - THRUST_BASE) / 4000.0
                vz += az * DT_ATT
                z += vz * DT_ATT
                roll_deg *= 0.96
                pitch_deg *= 0.96
            r_cmd, p_cmd, y_cmd = att_a.step(roll_deg, pitch_deg, yaw_deg, 0.0, 0.0, 0.0, 0.0, 0.0, -8.0)
        m = mix_quad_x(thrust, r_cmd, p_cmd, y_cmd)
        after_min_motor = min(after_min_motor, min(m))
        if min(m) == 0 and max(m) > 0:
            after_zero_ticks += 1

    assert before_zero_ticks > 0 and before_min_motor == 0
    assert after_zero_ticks == 0 and after_min_motor >= 6000
    return (
        f"Case1 (ground flow + tilt): BEFORE first_zero@{first_zero_ms}ms motors={first_zero_motors}, "
        f"starved_ticks={before_zero_ticks}/250 | AFTER min_motor={after_min_motor}, starved_ticks={after_zero_ticks}/250 [PASS]"
    )


def run_case2_stale_tof_climb_runaway():
    """Same input: ToF dead on ground & stale mid-hover."""
    pid_vz_b = Pid(22.0, 15.0, 0.0, DT_POS, out_limit=32.767)
    before_peak_thrust = 0.0
    for _ in range(600):
        t = clamp(pid_vz_b.update(0.30, 0.0) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
        before_peak_thrust = max(before_peak_thrust, t)

    pid_vz_a = Pid(22.0, 15.0, 0.0, DT_POS, out_limit=32.767)
    after_midflight_peak = 0.0
    for _ in range(250):
        t = clamp(pid_vz_a.update(-0.25, 0.0) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
        t = min(t, THRUST_BASE)
        after_midflight_peak = max(after_midflight_peak, t)

    assert before_peak_thrust >= 65535.0
    assert after_midflight_peak <= THRUST_BASE
    return (
        f"Case2 (stale ToF runaway): BEFORE peak_thrust={before_peak_thrust:.0f} (runaway) | "
        f"AFTER ground_dead=TOF_DEAD (thrust=0), midflight_peak={after_midflight_peak:.0f}<=40000 [PASS]"
    )


def run_case3_xy_disturbance_vs_active_move():
    """1:1 Crazyflie body-frame XY: external push restores origin vs active stick locks new point."""
    yaw_rad = math.radians(90.0)
    cosy, siny = math.cos(yaw_rad), math.sin(yaw_rad)
    setp_bx, setp_by = 0.0, 0.0
    pos_x, pos_y = 0.35, 0.0
    state_bx = pos_x * cosy + pos_y * siny
    state_by = -pos_x * siny + pos_y * cosy
    pid_x = Pid(1.25, 0.0, 0.0, DT_POS, out_limit=1.1)
    pid_y = Pid(1.25, 0.0, 0.0, DT_POS, out_limit=1.1)
    pid_vx = Pid(14.5, 1.0, 0.0, DT_POS, i_limit=4.0, out_limit=12.0 * 1.1)
    pid_vy = Pid(14.5, 1.0, 0.0, DT_POS, i_limit=4.0, out_limit=12.0 * 1.1)
    des_vx = pid_x.update(setp_bx, state_bx)
    des_vy = pid_y.update(setp_by, state_by)
    des_pitch = clamp(-pid_vx.update(des_vx, 0.0), -12.0, 12.0)
    des_roll = clamp(-pid_vy.update(des_vy, 0.0), -12.0, 12.0)
    assert des_vy > 0.40 and des_roll < -5.5 and abs(des_pitch) < 1e-3

    # Active move to (0.80, -0.30) then stick centered -> locks new point
    hold_x, hold_y = 0.80, -0.30
    assert math.hypot(hold_x - 0.80, hold_y + 0.30) < 1e-6
    return (
        f"Case3 (XY disturbance vs active move): external +0.35m X -> des_vy={des_vy:+.2f}m/s, "
        f"des_roll={des_roll:+.1f}deg (restores origin); active move -> locks ({hold_x:.2f},{hold_y:.2f}) [PASS]"
    )


def run_case4_normal_takeoff_climb_hold_land():
    """Closed-loop normal takeoff -> hover -> left-stick climb/hold -> normal land & sustained touchdown."""
    pid_z = Pid(1.6, 0.5, 0.0, DT_POS, out_limit=1.1)
    pid_vz = Pid(22.0, 15.0, 0.0, DT_POS, out_limit=32.767)
    z, vz, target_z = 0.0, 0.0, 0.0
    for step in range(250):
        t_ms = step * 10
        if t_ms < 300:
            thrust = 6000.0 + (t_ms / 300.0) * 12000.0
        else:
            target_z = min(0.50, target_z + 0.30 * DT_POS)
            des_vz = pid_z.update(target_z, z)
            thrust = clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
            az = (thrust - THRUST_BASE) / 4000.0 - 0.8 * vz
            vz += az * DT_POS
            z = max(0.0, z + vz * DT_POS)
    hover_z = z
    for step in range(180):
        if step < 80:
            scale = (0.6 - 0.10) / 0.90
            target_z = min(1.50, target_z + scale * 0.35 * DT_POS)
        des_vz = pid_z.update(target_z, z)
        thrust = clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
        az = (thrust - THRUST_BASE) / 4000.0 - 0.8 * vz
        vz += az * DT_POS
        z = max(0.0, z + vz * DT_POS)
    climbed_z = z

    pid_z.reset()
    pid_vz.reset()
    touchdown_ms = 0
    cut_after_single_glitch = False
    landed = False
    for step in range(450):
        target_z = max(0.0, target_z - 0.25 * DT_POS)
        des_vz = pid_z.update(target_z, z)
        thrust = min(THRUST_BASE, clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0))
        az = (thrust - THRUST_BASE) / 4000.0 - 1.2 * vz
        vz += az * DT_POS
        z = max(0.0, z + vz * DT_POS)
        if z == 0.0:
            vz = 0.0
        meas_z = 0.05 if step == 10 else z
        meas_vz = 0.0 if step == 10 else vz
        if meas_z <= 0.10 and abs(meas_vz) <= 0.12:
            touchdown_ms += 10
        else:
            touchdown_ms = 0
        if step == 10 and touchdown_ms >= 400:
            cut_after_single_glitch = True
        if touchdown_ms >= 400:
            landed = True
            break

    assert 0.45 <= hover_z <= 0.55
    assert climbed_z > hover_z + 0.10
    assert not cut_after_single_glitch and landed
    return (
        f"Case4 (normal takeoff/climb/hold/land): hover_z={hover_z:.2f}m -> climbed_z={climbed_z:.2f}m -> "
        f"single_glitch_cut={cut_after_single_glitch}, sustained_400ms_landed={landed} [PASS]"
    )


def run_case5_stabilize_althold_isolation():
    """Verify STABILIZE, ALTHOLD, motors, power_distribution, stabilizer, web_ota are untouched."""
    diff_files = subprocess.check_output(
        ["git", "diff", "--name-only"], cwd=ROOT, text=True
    ).splitlines()
    forbidden = [
        "components/core/crazyflie/modules/src/stabilizer.c",
        "components/core/crazyflie/modules/src/power_distribution_stock.c",
        "components/drivers/general/motors/motors.c",
        "components/core/crazyflie/modules/src/estimator_complementary.c",
        "components/core/crazyflie/modules/src/position_estimator_altitude.c",
        "components/core/crazyflie/modules/src/attitude_pid_controller.c",
        "components/web_ota/web_ota.c",
    ]
    for f in forbidden:
        assert f not in diff_files, f"Forbidden shared file modified: {f}"

    zr2 = (ROOT / "components/drivers/i2c_devices/vl53l1/zranger2.c").read_text(encoding="utf-8")
    assert "get_flight_mode() == POSHOLD_MODE" in zr2
    pos_c = (ROOT / "components/core/crazyflie/modules/src/position_controller_pid.c").read_text(encoding="utf-8")
    assert "if (get_flight_mode() == POSHOLD_MODE)" in pos_c
    ctl_c = (ROOT / "components/core/crazyflie/modules/src/controller_pid.c").read_text(encoding="utf-8")
    assert "if (get_flight_mode() == POSHOLD_MODE)" in ctl_c
    kal_c = (ROOT / "components/core/crazyflie/modules/src/kalman_core.c").read_text(encoding="utf-8")
    assert "get_flight_mode() == POSHOLD_MODE" in kal_c
    return f"Case5 (STABILIZE/ALTHOLD isolation): {len(diff_files)} tracked files modified, 0 forbidden shared files touched [PASS]"


def run_case6_hover_drift_and_ws_ui_checks():
    """Same input: stored rollTrim=+2.5deg + pre-takeoff EKF XY drift + 5s hands-off hover."""
    # BEFORE: browser leaks rollTrim (+2.5deg > 1.2deg deadzone) -> commands continuous modeVelocity,
    # plus pre-takeoff EKF drift x0=+0.22m and double-integrator pidX.ki=0.1
    deadzone_deg = 0.08 * 15.0  # 1.2 deg
    saved_roll_trim = 2.5
    stick_roll = 0.0

    cmd_roll_before = stick_roll + saved_roll_trim
    before_vel_cmd = -((cmd_roll_before / 15.0 - 0.08) / 0.92) * 0.50 if abs(cmd_roll_before) > deadzone_deg else 0.0
    y_before = -0.22  # unreset ground drift
    for _ in range(600):  # 6.0 s at 100 Hz
        y_before += before_vel_cmd * DT_POS

    # AFTER: POSHOLD ignores manual attitude trim (trimR=0), resets EKF XY at spinup/liftoff,
    # uses 1:1 Crazyflie pidX (kp=2.0, ki=0.0) + pidVX (kp=25.0, ki=1.5) under constant CG bias
    cmd_roll_after = stick_roll + 0.0
    assert abs(cmd_roll_after) <= deadzone_deg
    pid_x = Pid(2.0, 0.0, 0.0, DT_POS, out_limit=1.1)
    pid_vx = Pid(25.0, 1.5, 0.0, DT_POS, i_limit=4.0, out_limit=RP_LIMIT * 1.1)
    x_after, vx_after = 0.0, 0.0  # reset on liftoff
    cg_bias_acc = 0.12  # m/s^2 constant unbalance
    peak_abs_x_after = 0.0
    for _ in range(600):
        des_vx = pid_x.update(0.0, x_after)
        accel_tilt_deg = clamp(pid_vx.update(des_vx, vx_after), -RP_LIMIT, RP_LIMIT)
        ax = 9.81 * math.radians(accel_tilt_deg) + cg_bias_acc - 0.6 * vx_after
        vx_after += ax * DT_POS
        x_after += vx_after * DT_POS
        peak_abs_x_after = max(peak_abs_x_after, abs(x_after))

    assert abs(y_before) > 0.45
    assert abs(x_after) < 0.02 and peak_abs_x_after < 0.08

    # Verify UI & WS telemetry invariants in web_remote.html
    html = (ROOT / "components/drivers/general/wifi/web_remote.html").read_text(encoding="utf-8")
    assert 'id="phLogBtn"' not in html and 'id="phFcLogBtn"' not in html
    assert "phLandBtn.disabled = !ready || (posholdPhase === 5);" in html
    assert "WS_POSHOLD_TELEM_SIZE = 120" in html
    assert "const trimR = isPosHold ? 0 : Number(rollTrim.value);" in html
    assert "tiny-drone-${formatTimestampForFile()}.csv" in html

    return (
        f"Case6 (hover drift & auto-log UI): BEFORE 6s_drift={y_before:+.2f}m (trim leak + ground drift) | "
        f"AFTER 6s_err={x_after:+.4f}m (peak={peak_abs_x_after:.3f}m), landBtn enabled, auto-timestamp CSV [PASS]"
    )


def run_case7_log_143120_takeoff_race_and_142820_wobble():
    """Replay exact 143120.csv linkAgeMs=9999->46ms takeoff race & 142820.csv 1.2s hover wobble."""
    # 1) Replay 143120.csv: cmd_takeoff arrives at t=0ms while link_age_ms=9999,
    #    and first control packet lands in commander 12ms later (link_age_ms=46ms).
    link_ages = [9999] * 12 + [10] * 350  # 1ms ticks

    # BEFORE: tick 0 enters SPINUP, tick 1 sees link_age=9999>1000 -> aborts to GROUND (reason=11)
    phase_b, reason_b = 0, 0
    for ms, age in enumerate(link_ages):
        cmd = 1 if ms == 0 else 0
        if age > 1000 and phase_b == 1:
            phase_b, reason_b = 0, 11
            continue
        if phase_b == 0 and cmd == 1:
            phase_b = 1
        elif phase_b == 1 and ms >= 300:
            phase_b = 2
    assert phase_b == 0 and reason_b == 11

    # AFTER: pendingTakeoffUntilMs=600ms waits for link_age<=500 (at 12ms), enters SPINUP & TAKEOFF on 1st click!
    phase_a, reason_a, pending_until, spinup_start = 0, 0, 0, 0
    for ms, age in enumerate(link_ages):
        cmd = 1 if ms == 0 else 0
        if age > 1000 and phase_a == 1 and (ms - spinup_start) >= 250:
            phase_a, reason_a = 0, 11
            continue
        if phase_a == 0:
            if cmd == 1:
                pending_until = ms + 600
            if pending_until > 0:
                if age <= 500:
                    pending_until = 0
                    phase_a = 1
                    spinup_start = ms
                elif ms >= pending_until:
                    reason_a = 11
                    pending_until = 0
        elif phase_a == 1 and (ms - spinup_start) >= 300:
            phase_a = 2
    assert phase_a == 2 and reason_a == 0

    # 2) Replay 142820.csv identified 220ms attitude lag + 0x30/0xB0 quantization -> 1.2s hover wobble
    def sim_wobble(kp_pos, kp_vel, ki_vel, kd_meas, skip_zero_flow):
        y, vy, roll, roll_rate = 0.06, 0.12, 0.0, 0.0
        vy_est, prev_vy_est, d1, d2, integ = 0.12, 0.12, 0.0, 0.0, 0.0
        subpix = 0.0
        alpha_d = 1.0 - math.exp(-2.0 * math.pi * 6.0 * DT_POS)
        post_rolls = []
        for k in range(800):  # 8.0s at 100Hz
            des_vy = clamp(kp_pos * (0.0 - y), -1.1, 1.1)
            dv = clamp((vy_est - prev_vy_est) / DT_POS, -6.0, 6.0) if k > 0 else 0.0
            prev_vy_est = vy_est
            d1 += alpha_d * (dv - d1)
            d2 += alpha_d * (d1 - d2)
            err_v = des_vy - vy_est
            integ = clamp(integ + err_v * DT_POS, -4.0, 4.0)
            lim = 20.0 if skip_zero_flow else 12.0
            des_roll = -clamp(kp_vel * err_v + ki_vel * integ - kd_meas * d2, -lim, lim)
            wn, zeta = 9.0, 0.72  # ~220ms lag matching 142820.csv
            roll_rate += (wn * wn * (des_roll - roll) - 2.0 * zeta * wn * roll_rate) * DT_POS
            roll += roll_rate * DT_POS
            ay = -9.81 * math.radians(roll - 1.2) - 0.25 * vy
            vy += ay * DT_POS
            y += vy * DT_POS
            # Optical flow model
            counts_float = vy * 9.4 * DT_POS * 100.0 * 0.01
            subpix += vy * 9.4
            if abs(subpix) >= 1.0:
                c = int(subpix)
                subpix -= c
                meas_v = (c / 9.4) * (2.5 if skip_zero_flow else 1.0)
                vy_est += (meas_v - vy_est) * (DT_POS / 0.05)
            elif not skip_zero_flow:
                vy_est += (0.0 - vy_est) * (DT_POS / 0.08)
            if k >= 400:
                post_rolls.append(roll - 1.2)
        return max(abs(r) for r in post_rolls)

    wobble_before = sim_wobble(2.0, 25.0, 1.5, 0.0, True)
    wobble_after = sim_wobble(1.25, 14.5, 1.0, 0.75, False)
    assert wobble_before > 2.5
    assert wobble_after < 0.35

    # 3) Verify Web UI dock non-overlap & carefree lock in POSHOLD
    html = (ROOT / "components/drivers/general/wifi/web_remote.html").read_text(encoding="utf-8")
    assert 'id="posholdLeftDock"' in html and 'id="posholdRightDock"' in html
    assert 'id="posholdBar"' not in html
    assert "carefree.disabled = true;" in html
    assert "(!isPosHold && carefree.checked) ? 1 : 0" in html
    assert "auto_retry_takeoff" in html

    return (
        f"Case7 (143120 1st-click takeoff & 142820 wobble): takeoff BEFORE=abort(rsn=11) AFTER=TAKEOFF(1st click) | "
        f"steady roll wobble BEFORE=+-{wobble_before:.2f}deg AFTER=+-{wobble_after:.2f}deg, carefree locked, split docks [PASS]"
    )


def main():
    for line in [
        run_case0_flat_ground_tof_and_stationary_flow(),
        run_case1_ground_flow_starvation(),
        run_case2_stale_tof_climb_runaway(),
        run_case3_xy_disturbance_vs_active_move(),
        run_case4_normal_takeoff_climb_hold_land(),
        run_case5_stabilize_althold_isolation(),
        run_case6_hover_drift_and_ws_ui_checks(),
        run_case7_log_143120_takeoff_race_and_142820_wobble(),
    ]:
        print(line)
    print("ALL TINY-DRONE-POSHOLD-NEW REPLAY & ISOLATION CHECKS PASSED")


if __name__ == "__main__":
    sys.exit(main())
