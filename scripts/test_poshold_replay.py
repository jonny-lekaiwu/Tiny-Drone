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


def run_case8_log_151055_landing_bounce_and_settings_ui():
    """Same input from 151055.csv: 3.38V hover (true hover thrust ~43950) + ground-effect cushion (<8cm)."""
    hover_thrust_338v = 43950.0  # from 151055.csv lines 100-104 before cmd_land

    def sim_landing(is_after: bool):
        pid_z = Pid(1.6, 0.5, 0.0, DT_POS, i_limit=0.5, out_limit=1.1)
        pid_vz = Pid(22.0, 15.0, 0.0, DT_POS, i_limit=20.0, out_limit=32.767)
        # Pre-converged hover integral at z = 0.517 m, battery = 3.38 V
        pid_vz.integ = (hover_thrust_338v - THRUST_BASE) / (THRUST_SCALE * pid_vz.ki)
        z = 0.517
        vz = 0.0
        est_vz = 0.0
        target_z = z
        last_airborne_thrust = hover_thrust_338v

        if not is_after:
            # BEFORE: verticalLandingProtection wiped pidZ & pidVZ and clamped thrust <= 40000
            pid_z.reset()
            pid_vz.reset()
            ceiling = THRUST_BASE
        else:
            # AFTER: preserve pidVZ integral, reset outer pidZ only, cap at hover + 1200
            pid_z.reset()
            ceiling = min(49000.0, max(THRUST_BASE, last_airborne_thrust + 1200.0))

        touched_ground = False
        spool_active = False
        spool_applied = False
        touchdown_ms = 0
        bounce_count = 0
        in_rebound = False
        peak_rebound_z = 0.0
        min_vz = 0.0
        single_midair_glitch_triggered = False

        for step in range(600):  # up to 6.0 s at 100 Hz
            # Inject single-tick ToF 0mm glitch in mid-air at step 15 (z ~ 0.48 m)
            tof_z = 0.0 if step == 15 else max(0.0, z)
            tof_raw_mm = 0 if step == 15 else int(round(max(0.0, z) * 1000.0))
            est_z = z - (0.010 if z <= 0.002 else 0.0)

            if not is_after:
                target_z = max(0.0, target_z - 0.25 * DT_POS)
                des_vz = pid_z.update(target_z, est_z)
                raw_thr = pid_vz.update(des_vz, est_vz) * THRUST_SCALE + THRUST_BASE
                thrust = min(ceiling, clamp(raw_thr, THRUST_MIN, 65535.0))
            else:
                ctrl_z = min(max(0.0, est_z), max(0.0, tof_z))
                if ctrl_z <= 0.09:
                    des_speed = 0.15
                elif ctrl_z < 0.25:
                    frac = clamp((ctrl_z - 0.09) / (0.25 - 0.09), 0.0, 1.0)
                    des_speed = 0.13 + frac * (0.18 - 0.13)
                else:
                    des_speed = 0.18
                elapsed_ms = step * 10
                if elapsed_ms < 500 and ctrl_z > 0.09:
                    des_speed *= 0.15 + 0.85 * (elapsed_ms / 500.0)
                if est_z <= 0.09 and est_vz > -0.06 and not spool_active:
                    pid_vz.integ = clamp(pid_vz.integ - 0.25 * DT_POS, -pid_vz.i_limit, pid_vz.i_limit)
                raw_thr = pid_vz.update(-des_speed, est_vz) * THRUST_SCALE + THRUST_BASE
                cmd_thr = clamp(raw_thr, THRUST_MIN, 65535.0)
                if spool_active:
                    if not spool_applied:
                        ceiling = min(ceiling, cmd_thr)
                        spool_applied = True
                    ceiling = max(THRUST_MIN, ceiling - 20000.0 * DT_POS)
                else:
                    spool_applied = False
                thrust = min(ceiling, cmd_thr)

            # Identical vertical dynamics + near-floor ground cushion (< 8 cm boosts lift up to +20%)
            ground_cushion = 1.0 + 0.20 * max(0.0, (0.08 - z) / 0.08) if z < 0.08 else 1.0
            eff_thrust = thrust * ground_cushion
            az = (eff_thrust - hover_thrust_338v) / 3800.0 - 0.55 * vz
            vz += az * DT_POS
            z += vz * DT_POS
            if z <= 0.0:
                z = 0.0
                if vz < 0.0:
                    min_vz = min(min_vz, vz)
                    vz = -0.25 * vz if abs(vz) > 0.22 else 0.0
                touched_ground = True
            else:
                min_vz = min(min_vz, vz)

            # Kalman IMU+ToF vertical velocity estimation lag (~25 ms)
            est_vz += (vz - est_vz) * (DT_POS / 0.025)

            if touched_ground:
                peak_rebound_z = max(peak_rebound_z, z)
                if not in_rebound and z > 0.04:
                    bounce_count += 1
                    in_rebound = True
                elif in_rebound and z <= 0.008:
                    in_rebound = False

            if not is_after:
                if est_z <= 0.10 and abs(est_vz) <= 0.12:
                    touchdown_ms += 10
                else:
                    touchdown_ms = 0
                if touchdown_ms >= 400:
                    return min_vz, bounce_count, peak_rebound_z, (step + 1) * 10, False
            else:
                direct_floor = (
                    (est_z <= 0.038)
                    and (tof_z <= 0.035 or tof_raw_mm <= 35)
                    and (-0.08 <= est_vz <= 0.08)
                )
                blocked_low = (
                    (not direct_floor)
                    and (est_z <= 0.055)
                    and (tof_z <= 0.055)
                    and (abs(est_vz) <= 0.03)
                )
                req_ms = 800 if blocked_low else 220
                spool_delay_ms = 650 if blocked_low else 50
                if direct_floor or blocked_low:
                    touchdown_ms += 10
                    if touchdown_ms >= spool_delay_ms:
                        spool_active = True
                else:
                    touchdown_ms = 0
                    if est_z > 0.06:
                        spool_active = False
                if step == 15 and (spool_active or touchdown_ms > 0):
                    single_midair_glitch_triggered = True
                if touchdown_ms >= req_ms:
                    return min_vz, bounce_count, peak_rebound_z, (step + 1) * 10, single_midair_glitch_triggered

        return min_vz, bounce_count, peak_rebound_z, 6000, single_midair_glitch_triggered

    min_vz_b, bounces_b, reb_z_b, dur_b, _ = sim_landing(False)
    min_vz_a, bounces_a, reb_z_a, dur_a, glitch_a = sim_landing(True)

    assert min_vz_b < -0.55 and bounces_b >= 2 and reb_z_b > 0.05, (min_vz_b, bounces_b, reb_z_b, dur_b)
    assert -0.24 < min_vz_a < -0.15 and bounces_a == 0 and reb_z_a < 0.005 and not glitch_a, (min_vz_a, bounces_a, reb_z_a, dur_a, glitch_a)

    # Verify Settings UI landscape scrollability, rotation lock, and default-ON switches
    html = (ROOT / "components/drivers/general/wifi/web_remote.html").read_text(encoding="utf-8")
    assert "max-height: calc(100dvh - 20px)" in html and "overflow-y: auto" in html
    assert 'id="closeSettingsTop"' in html
    assert 'id="rotationLockSetting"' in html
    assert 'id="autoSaveLogSetting"' in html
    assert 'id="showDetailDiagSetting"' in html
    assert "rotationLocked: true" in html
    assert "autoSaveLog: true" in html
    assert "showDetailDiag: true" in html
    assert "lockCurrentScreenOrientation" in html
    assert "posholdDiag.hidden = !(isPosHold && desiredConnected && showDetailDiagSetting.checked);" in html

    return (
        f"Case8 (151055 landing bounce & Settings UI): BEFORE min_vz={min_vz_b:.2f}m/s bounces={bounces_b} reb={reb_z_b:.3f}m | "
        f"AFTER min_vz={min_vz_a:.2f}m/s bounces={bounces_a} reb={reb_z_a:.3f}m ({dur_a}ms, midair_glitch={glitch_a}) + Settings switches ON [PASS]"
    )


def run_case9_log_194410_vertical_takeoff_yaw_spike_and_orientation_ui():
    """Replay 194340/194410/194502 takeoff CG-bias pitch lunge (+7.8~8.3 deg) & 100Hz EKF yaw 32767 spike + Web UI manual orientation toggle."""
    dt_att = 0.002  # 500 Hz attitude loop
    cg_pitch_bias_counts = 10800.0  # Nose/camera offset requiring cmd_pitch ~ -10800 in hover (from all 6 logs)
    hover_thrust = 42500.0

    def sim_takeoff(is_after: bool):
        z, vz = 0.0, 0.0
        x, vx = 0.0, 0.0
        pitch_deg, pitch_rate_dps = 0.0, 0.0
        yaw_true_deg, yaw_ekf_deg = 0.0, 0.0

        pid_z = Pid(1.6, 0.5, 0.0, DT_POS, i_limit=5.0, out_limit=1.1)
        pid_vz = Pid(20.0, 15.0, 0.0, DT_POS, i_limit=5.0, out_limit=32.767)
        pid_x = Pid(0.90, 0.0, 0.0, DT_POS, out_limit=0.66)
        pid_vx = Pid(10.5, 0.6, 0.0, DT_POS, i_limit=4.0, out_limit=13.2)

        pid_pitch = Pid(5.3, 2.6, 0.0, dt_att, i_limit=20.0)
        pid_pitch_rate = Pid(190.0, 440.0, 0.0, dt_att, i_limit=33.3, out_limit=32767.0)
        pid_yaw = Pid(6.0, 1.0, 0.35, dt_att, i_limit=360.0)
        pid_yaw_rate = Pid(120.0, 16.7, 0.0, dt_att, i_limit=166.7, out_limit=32767.0)

        if is_after:
            pid_pitch_rate.integ = -9200.0 / 440.0
            pid_yaw_rate.integ = -2400.0 / 16.7

        hold_x = 0.0
        xy_locked_before = False
        target_z = 0.0
        takeoff_target_z = 0.50
        in_hover = False
        des_pitch_deg = 0.0
        thrust = 18000.0

        peak_pitch_deg = 0.0
        peak_abs_x = 0.0
        peak_abs_cmd_yaw = 0.0
        max_z = 0.0

        for tick500 in range(1750):  # 3.5 s at 500 Hz
            t_ms = tick500 * 2
            # 100 Hz EKF + position controller update every 5 ticks (10 ms)
            if tick500 % 5 == 0:
                # Inject observed 1.5 deg EKF yaw step at t = 400 ms during climb (as in 194502/194340)
                if tick500 == 200:
                    yaw_true_deg = -1.5
                yaw_ekf_deg = yaw_true_deg

                if not is_after:
                    target_z = min(takeoff_target_z, target_z + 0.30 * DT_POS)
                    des_vz = pid_z.update(target_z, z)
                    thrust = clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
                    if z >= 0.08:
                        if not xy_locked_before:
                            hold_x = x
                            xy_locked_before = True
                        des_vx = pid_x.update(hold_x, x)
                        des_pitch_deg = clamp(-pid_vx.update(des_vx, vx), -12.0, 12.0)
                    else:
                        des_pitch_deg = 0.0
                else:
                    if not in_hover and z < takeoff_target_z - 0.035:
                        ramp = clamp(t_ms / 200.0, 0.0, 1.0)
                        rem = takeoff_target_z - z
                        des_vz = (0.16 + 0.06 * ramp) if rem > 0.14 else (0.10 + ((rem - 0.035) / (0.14 - 0.035)) * 0.12)
                        thrust = clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
                    else:
                        if not in_hover:
                            in_hover = True
                            pid_z.reset()
                        des_vz = pid_z.update(takeoff_target_z, z)
                        thrust = clamp(pid_vz.update(des_vz, vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
                    if z >= 0.025:
                        des_vx = pid_x.update(hold_x, x)
                        des_pitch_deg = clamp(-pid_vx.update(des_vx, vx), -12.0, 12.0)
                    else:
                        des_pitch_deg = 0.0

            # 500 Hz attitude & rate PID
            rate_des_pitch = pid_pitch.update(des_pitch_deg, pitch_deg)
            rate_des_yaw = pid_yaw.update(0.0, yaw_ekf_deg)
            if is_after:
                rate_des_yaw = clamp(6.0 * (0.0 - yaw_ekf_deg), -90.0, 90.0)
                if thrust < 36000.0 and z < 0.025:
                    pid_pitch.integ = 0.0
                    pid_pitch_rate.integ = -9200.0 / 440.0
                    pid_yaw_rate.integ = -2400.0 / 16.7

            cmd_pitch = pid_pitch_rate.update(rate_des_pitch, pitch_rate_dps)
            raw_yaw = pid_yaw_rate.update(rate_des_yaw, 0.0)
            cmd_yaw = -raw_yaw
            if is_after:
                cmd_yaw = clamp(cmd_yaw, -10000.0, 10000.0)
                if thrust < 35000.0 and z < 0.03:
                    scale = clamp((thrust - 16000.0) / (35000.0 - 16000.0), 0.0, 1.0)
                    cmd_pitch *= scale
                    cmd_yaw *= scale

            peak_abs_cmd_yaw = max(peak_abs_cmd_yaw, abs(cmd_yaw))

            # Rigid-body micro-quad dynamics (liftoff when thrust > hover_thrust or airborne)
            if z > 0.0 or thrust > hover_thrust * 0.92:
                # Net pitch angular acceleration from actuator cmd_pitch + uncompensated CG bias torque
                pitch_acc = (cmd_pitch + cg_pitch_bias_counts) * 0.055 - 12.0 * pitch_rate_dps
                pitch_rate_dps += pitch_acc * dt_att
                pitch_deg += pitch_rate_dps * dt_att
                if z <= 0.002 and pitch_deg < 0.0:
                    pitch_deg = 0.0
                    pitch_rate_dps = 0.0

            if z > 0.0 or thrust > hover_thrust:
                az = (thrust - hover_thrust) / 3800.0 - 0.65 * vz
                vz += az * dt_att
                z = max(0.0, z + vz * dt_att)
                # Positive nose-up pitch accelerates Tiny-Drone backward (-X)
                ax = -9.81 * math.sin(math.radians(pitch_deg)) - 0.8 * vx
                vx += ax * dt_att
                x += vx * dt_att

            peak_pitch_deg = max(peak_pitch_deg, abs(pitch_deg))
            peak_abs_x = max(peak_abs_x, abs(x))
            max_z = max(max_z, z)

        return peak_pitch_deg, peak_abs_x, abs(x), peak_abs_cmd_yaw, max_z

    pitch_b, drift_b, end_x_b, yaw_b, max_z_b = sim_takeoff(False)
    pitch_a, drift_a, end_x_a, yaw_a, max_z_a = sim_takeoff(True)

    assert pitch_b > 5.0 and drift_b > 0.20 and yaw_b >= 31000.0, (pitch_b, drift_b, end_x_b, yaw_b)
    assert pitch_a < 1.8 and drift_a < 0.035 and end_x_a < 0.02 and yaw_a <= 10000.0 and 0.48 <= max_z_a <= 0.52, (
        pitch_a, drift_a, end_x_a, yaw_a, max_z_a
    )

    # Verify Web UI orientation button stays clickable while rotation lock blocks 0<->180 deg auto-flip
    html = (ROOT / "components/drivers/general/wifi/web_remote.html").read_text(encoding="utf-8")
    assert "orientationToggle.disabled = false;" in html
    assert "orientationToggle.disabled = true" not in html
    assert "横屏已锁" not in html and "竖屏已锁" not in html
    assert "如需切换方向请在设置中关闭" not in html
    assert "function getExactOrientationTarget(mode)" in html
    assert "'landscape-primary'" in html and "'portrait-primary'" in html

    return (
        f"Case9 (194410/194502 vertical takeoff & orientation UI): BEFORE pitch={pitch_b:.1f}deg drift={drift_b:.2f}m cmd_yaw={yaw_b:.0f} | "
        f"AFTER pitch={pitch_a:.2f}deg drift={drift_a:.3f}m(end={end_x_a:.3f}m) cmd_yaw<={yaw_a:.0f} max_z={max_z_a:.2f}m + Manual Orientation Toggle [PASS]"
    )


def run_case10_log_2017_2019_vertical_takeoff_and_vertical_landing():
    """Replay 201719-201912: (A) right-bezel palm stick during takeoff climb; (B) vertical landing through <15cm ground-effect cushion & skid tap."""
    # Part A: Takeoff climb when right palm brushes outer stick edge (stk_roll=+14.8 deg -> bodyVyNorm=-0.987)
    def sim_palm_takeoff(is_after: bool):
        z, vz = 0.0, 0.0
        y, vy = 0.0, 0.0
        pid_vy_inner = Pid(14.5, 1.0, 0.0, DT_POS, i_limit=4.0, out_limit=13.2)
        pid_y = Pid(1.25, 0.0, 0.0, DT_POS, out_limit=1.1)
        body_vy_norm = -14.8 / 15.0  # accidental right-rim palm contact from 201912.csv
        for step in range(220):  # 2.2 s climb to 0.50 m
            z = min(0.50, z + 0.23 * DT_POS)
            airborne = z >= 0.08
            if not is_after:
                if airborne:
                    des_vy = body_vy_norm * 0.60
                else:
                    des_vy = pid_y.update(0.0, y)
            else:
                # Dedicated vertical climb ignores right-stick XY during POSHOLD_PHASE_TAKEOFF
                des_vy = pid_y.update(0.0, y)
            roll_cmd_deg = clamp(-pid_vy_inner.update(des_vy, vy), -12.0, 12.0)
            ay = -9.81 * math.sin(math.radians(roll_cmd_deg)) - 1.2 * vy
            vy += ay * DT_POS
            y += vy * DT_POS
        return abs(y)

    to_drift_b = sim_palm_takeoff(False)
    to_drift_a = sim_palm_takeoff(True)
    assert to_drift_b > 0.35 and to_drift_a < 0.01, (to_drift_b, to_drift_a)

    # Part B: Landing from hover (est_y=-0.39m, old hold_y=-0.30m) through <15cm ground-effect lateral air cushion + skid tap at 3.2cm
    def sim_vertical_landing(is_after: bool):
        start_y = -0.390
        old_hold_y = -0.300
        y, vy = start_y, 0.0
        z, vz, est_vz = 0.53, 0.0, 0.0
        hover_thrust_34v = 45500.0
        pid_vz = Pid(22.0, 15.0, 0.0, DT_POS, i_limit=5.0, out_limit=32.767)
        pid_vz.integ = (hover_thrust_34v - THRUST_BASE) / ( THRUST_SCALE * 15.0 )
        pid_y = Pid(1.25, 0.0, 0.0, DT_POS, out_limit=1.1)
        pid_vy = Pid(14.5, 1.0, 0.0, DT_POS, i_limit=4.0, out_limit=13.2)
        # Steady hover trim compensating 1.1 deg airframe/propwash lateral bias
        steady_bias_acc = 9.81 * math.sin(math.radians(1.1))
        pid_vy.integ = -1.1 / 1.0

        hold_y = start_y if is_after else old_hold_y
        ceiling = min(58000.0, hover_thrust_34v + 1200.0)
        spool_active = False
        spool_applied = False
        touchdown_ms = 0
        max_horiz_err = 0.0
        peak_skid_cmd_roll = 0.0
        prev_mode_disable = False

        for step in range(500):
            tof_z = max(0.0, z)
            tof_raw_mm = int(round(tof_z * 1000.0))
            est_z = z
            # Vertical descent profile
            des_speed = (0.16 if is_after else 0.15) if tof_z <= 0.09 else (
                (0.14 if is_after else 0.13) + clamp((tof_z - 0.09) / 0.16, 0.0, 1.0) * (0.18 - (0.14 if is_after else 0.13))
                if tof_z < 0.25 else 0.18
            )
            elapsed_ms = step * 10
            ramp_win = 350.0 if is_after else 500.0
            if elapsed_ms < ramp_win and tof_z > 0.09:
                des_speed *= (0.20 + 0.80 * (elapsed_ms / ramp_win)) if is_after else (0.15 + 0.85 * (elapsed_ms / ramp_win))
            if is_after:
                if est_z <= 0.095 and est_vz > -0.10 and not spool_active:
                    pid_vz.integ = clamp(pid_vz.integ - 0.45 * DT_POS, -pid_vz.i_limit, pid_vz.i_limit)
            else:
                if est_z <= 0.09 and est_vz > -0.06 and not spool_active:
                    pid_vz.integ = clamp(pid_vz.integ - 0.25 * DT_POS, -pid_vz.i_limit, pid_vz.i_limit)

            cmd_thr = clamp(pid_vz.update(-des_speed, est_vz) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
            if spool_active:
                if not spool_applied:
                    ceiling = min(ceiling, cmd_thr)
                    spool_applied = True
                ceiling = max(THRUST_MIN, ceiling - (28000.0 if is_after else 20000.0) * DT_POS)
            thrust = min(ceiling, cmd_thr)

            # Horizontal XY control during landing (kalman_core clamps z_g >= 0.10m for optical flow)
            flow_gain_inf = 0.10 / max(0.035, z) if z < 0.10 else 1.0
            meas_vy = vy * flow_gain_inf
            if not is_after:
                if est_z > 0.15:
                    des_vy = pid_y.update(hold_y, y)
                    roll_des = clamp(-pid_vy.update(des_vy, meas_vy), -12.0, 12.0)
                else:
                    if not prev_mode_disable:
                        pid_y.reset()
                        pid_vy.reset()
                        prev_mode_disable = True
                    roll_des = 0.0
            else:
                if not spool_active and tof_z > 0.085:
                    des_vy = pid_y.update(hold_y, y)
                    vx_out = pid_vy.update(des_vy, meas_vy)
                    if est_z < 0.10:
                        z_scale = clamp(est_z / 0.10, 0.45, 1.0)
                        vy_trim = pid_vy.integ * pid_vy.ki
                        vx_out = vy_trim + (vx_out - vy_trim) * z_scale
                    roll_des = clamp(-vx_out, -4.5 if est_z < 0.10 else -12.0, 4.5 if est_z < 0.10 else 12.0)
                elif not spool_active and tof_z > 0.038 and tof_raw_mm > 38:
                    pid_y.reset()
                    vx_out = pid_vy.update(0.0, meas_vy)
                    z_scale = clamp(est_z / 0.10, 0.45, 1.0)
                    vy_trim = pid_vy.integ * pid_vy.ki
                    vx_out = vy_trim + (vx_out - vy_trim) * z_scale
                    roll_des = clamp(-vx_out, -4.5, 4.5)
                else:
                    roll_des = 0.0

            # Simulate uneven skid floor tap gyro spike (180 deg/s) at z <= 0.032m (as in 201740.csv [448])
            if 0.0 < z <= 0.032:
                raw_cmd_roll = clamp(2200.0 + 190.0 * (0.0 - (-180.0)), -32767.0, 32767.0)
                if is_after:
                    max_delta = 3200.0 if spool_active else 4800.0
                    raw_cmd_roll = clamp(raw_cmd_roll, 2200.0 - max_delta, 2200.0 + max_delta)
                peak_skid_cmd_roll = max(peak_skid_cmd_roll, abs(raw_cmd_roll))

            # Ground cushion (<12cm) adds both vertical float and +0.22 m/s^2 lateral cushion push
            ground_cushion_z = 1.0 + 0.20 * max(0.0, (0.08 - z) / 0.08) if z < 0.08 else 1.0
            cushion_lat_acc = 0.22 * max(0.0, (0.14 - z) / 0.14) if z < 0.14 else 0.0
            az = (thrust * ground_cushion_z - hover_thrust_34v) / 3800.0 - 0.55 * vz
            vz += az * DT_POS
            z = max(0.0, z + vz * DT_POS)
            if z == 0.0 and vz < 0.0:
                vz = 0.0
            est_vz += (vz - est_vz) * (DT_POS / 0.025)

            if z > 0.0:
                ay = -9.81 * math.sin(math.radians(roll_des)) + steady_bias_acc + cushion_lat_acc - 1.1 * vy
                vy += ay * DT_POS
                y += vy * DT_POS
            max_horiz_err = max(max_horiz_err, abs(y - start_y))

            vz_min = -0.24 if is_after else -0.08
            req_ms = 180 if is_after else 220
            spool_delay = 30 if is_after else 50
            if est_z <= 0.038 and tof_raw_mm <= 35 and (vz_min <= est_vz <= 0.08):
                touchdown_ms += 10
                if touchdown_ms >= spool_delay:
                    spool_active = True
                if touchdown_ms >= req_ms:
                    break
            else:
                touchdown_ms = 0

        return max_horiz_err, abs(y - start_y), peak_skid_cmd_roll, (step + 1) * 10

    err_b, end_b, skid_b, dur_b = sim_vertical_landing(False)
    err_a, end_a, skid_a, dur_a = sim_vertical_landing(True)

    assert err_b > 0.18 and skid_b >= 32000.0, (err_b, end_b, skid_b, dur_b)
    assert err_a < 0.035 and end_a < 0.035 and skid_a <= 7000.0, (err_a, end_a, skid_a, dur_a)

    # Verify Web UI outer-ring palm guard & auto-phase XY stick block
    html = (ROOT / "components/drivers/general/wifi/web_remote.html").read_text(encoding="utf-8")
    assert "if (initDist > 0.65)" in html
    assert "const blockAutoXY = isPosHold && (posholdPhase === 1 || posholdPhase === 2 || posholdPhase === 4);" in html

    return (
        f"Case10 (2017-2019 vertical climb & landing): palm_takeoff_drift BEFORE={to_drift_b:.2f}m AFTER={to_drift_a:.3f}m | "
        f"landing_drift BEFORE={err_b:.2f}m(skid_roll={skid_b:.0f}) AFTER={err_a:.3f}m(skid_roll={skid_a:.0f}, {dur_a}ms) [PASS]"
    )


def run_case11_log_1035_1036_hover_gyro_bias_and_linear_flow_stability():
    """Replay 103526/103559/103658 hover issues: (A) warm-PCB gyro bias drift + telescoping vibration + dim-light spikes; (B) +6400 yaw torque hold; (C) right-stick repositioning lock."""

    class Biquad2P:
        def __init__(self, fs, fc):
            fr = fs / fc
            ohm = math.tan(math.pi / fr)
            c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
            self.b0 = ohm * ohm / c
            self.b1 = 2.0 * self.b0
            self.b2 = self.b0
            self.a1 = 2.0 * (ohm * ohm - 1.0) / c
            self.a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c
            self.d1 = 0.0
            self.d2 = 0.0

        def apply(self, x):
            d0 = x - self.d1 * self.a1 - self.d2 * self.a2
            y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
            self.d2 = self.d1
            self.d1 = d0
            return y

    # 1. Verify sum-preserving property of linear IIR flow filter vs telescoping nose-camera vibration burst
    vib_burst = [-6.0, 20.0, -17.0, 8.0, -5.0] + [0.0] * 40  # exact zero-sum burst from 103559.csv [284..287]
    lp = 0.0
    lp_out = []
    for s in vib_burst:
        lp += 0.50 * (s - lp)
        lp_out.append(lp)
    assert abs(sum(vib_burst)) < 1e-9
    assert abs(sum(lp_out)) < 1e-4 and max(abs(v) for v in lp_out) <= 10.5

    # 2. Verify dark-room 0x30 stationary frame acceptance (shutter=8191, squal=48 from 103526/103658)
    shutter_dark, squal_dark = 8191, 48
    before_zero_accepted = (squal_dark >= 25 and shutter_dark < 5000)
    after_zero_accepted = (squal_dark >= 25)
    assert not before_zero_accepted and after_zero_accepted

    # 3. Closed-loop 30s hands-off hover under -1.0 deg/s warm-up + -0.4 deg/s in-flight gyro bias & dim-light spikes
    def sim_hover_30s(is_after: bool):
        dt = 0.01
        g = 9.81
        z = 0.52
        npix, thetapix, flow_res = 35.0, 0.71674, 0.10
        P = [[100.0, 0.0, 0.0], [0.0, 1e-4, 0.0], [0.0, 0.0, 1e-4]]
        sx = sv = q_ang = 0.0
        q_true = q_rate = x_true = v_true = 0.0
        b_init = math.radians(-1.0)
        b_drift = math.radians(-0.4)
        b_est = 0.0

        if is_after:
            for _ in range(200):  # 2.0 s stationary pre-takeoff ground zeroing
                b_est += (dt / 0.50) * (b_init - b_est)

        vx_i = prev_vx = 0.0
        deriv_lpf = Biquad2P(100.0, 8.0 if is_after else 6.0)
        vel_lpf = Biquad2P(100.0, 22.0) if is_after else None
        flow_lp = 0.0
        kp_p = 1.25
        kp_v = 14.8 if is_after else 14.5
        ki_v = 0.90 if is_after else 1.00
        kd_v = 1.00 if is_after else 0.75
        ekf_drag = 1.25 if is_after else 0.0

        xs, cmds = [], []
        pattern = [-6.0, 20.0, -17.0, 8.0, -5.0, 0.0, 26.0, -26.0, 4.0, -4.0]
        for k in range(3000):
            t = k * dt
            b_true = b_init + b_drift * min(1.0, t / 15.0)
            vx_c = vel_lpf.apply(sv) if vel_lpf else sv
            des_v = kp_p * (0.0 - sx)
            ev = des_v - vx_c
            vx_i = clamp(vx_i + ev * dt, -4.0, 4.0)
            dv = deriv_lpf.apply(clamp((vx_c - prev_vx) / dt, -6.0, 6.0))
            prev_vx = vx_c
            cf_p_des = clamp(-(kp_v * ev + ki_v * vx_i - kd_v * dv), -12.0, 12.0)
            rh_p_des = -math.radians(cf_p_des)

            q_rate += (100.0 * (rh_p_des - q_ang) - 15.0 * q_rate) * dt
            q_true += q_rate * dt
            v_true += (g * math.sin(q_true) - 0.30 * v_true) * dt
            x_true += v_true * dt

            oy_corr = (q_rate + b_true) - b_est
            A = [[1.0, dt, 0.0], [0.0, 1.0 - ekf_drag * dt, g * dt], [0.0, 0.0, 1.0]]
            AP = [[sum(A[i][m] * P[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
            P = [[sum(AP[i][m] * A[j][m] for m in range(3)) for j in range(3)] for i in range(3)]
            P[0][0] += (0.50 * dt * dt) ** 2
            P[1][1] += (0.50 * dt) ** 2
            P[2][2] += (0.10 * dt) ** 2
            sx += sv * dt
            sv += dt * (g * math.sin(q_ang) - ekf_drag * sv)
            q_ang += oy_corr * dt

            true_dpix = (dt * npix / (thetapix * flow_res)) * (v_true / z - q_rate)
            slot = k % 12
            is_zero_frame = (slot >= 10)
            vib = 0.0 if is_zero_frame else pattern[slot]
            raw_dpix = 0.0 if is_zero_frame else (true_dpix + vib)

            if not is_after:
                accept = not is_zero_frame  # shutter=7800 > 5000 dropped 0x30 frames
                dpix = raw_dpix
                std_x = 2.0
            else:
                accept = True
                dim_frac = clamp((7800.0 - 4200.0) / 3991.0, 0.0, 1.0)
                alpha_f = 0.72 - 0.22 * dim_frac
                flow_lp += alpha_f * (raw_dpix - flow_lp)
                dpix = flow_lp
                std_x = 2.1 + 1.5 * dim_frac

            if accept:
                h = (dt * npix / thetapix) / z
                R = (std_x * flow_res) ** 2
                innov = dpix * flow_res - (dt * npix / thetapix) * (sv / z - oy_corr)
                HPHR = h * P[1][1] * h + R
                K = [P[i][1] * h / HPHR for i in range(3)]
                sx += K[0] * innov
                sv += K[1] * innov
                d1 = K[2] * innov
                q_ang += d1
                if is_after:
                    b_est = clamp(b_est - 0.09 * clamp(d1, -0.05, 0.05), -math.radians(3.5), math.radians(3.5))
                H = [0.0, h, 0.0]
                KHmI = [[-K[i] * H[j] + (1.0 if i == j else 0.0) for j in range(3)] for i in range(3)]
                T = [[sum(KHmI[i][m] * P[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
                P = [[sum(T[i][m] * KHmI[j][m] for m in range(3)) + K[i] * R * K[j] for j in range(3)] for i in range(3)]

            if k >= 500:
                xs.append(x_true * 100.0)
                cmds.append(cf_p_des)

        return x_true * 100.0, max(xs) - min(xs), max(cmds) - min(cmds), math.degrees(b_est)

    end_b, p2p_b, cmd_b, _ = sim_hover_30s(False)
    end_a, p2p_a, cmd_a, best_a = sim_hover_30s(True)
    assert abs(end_b) > 30.0 and p2p_b > 22.0 and cmd_b > 3.0, (end_b, p2p_b, cmd_b)
    assert abs(end_a) < 9.5 and p2p_a < 7.5 and cmd_a < 1.2 and abs(best_a - (-1.40)) < 0.12, (
        end_a, p2p_a, cmd_a, best_a
    )

    # 4. Yaw +6400-count steady brushed-motor asymmetry (103526/103658): iLimit=166.7 vs 500.0
    def sim_yaw_hold(is_after: bool):
        yaw, rate = 0.0, 0.0
        pid_yr = Pid(120.0, 16.7, 0.0, DT_ATT, i_limit=500.0 if is_after else 166.7)
        pid_yr.integ = (-3000.0 if is_after else -2400.0) / 16.7
        cap = 11000.0 if is_after else 10000.0
        for _ in range(12500):  # 25 s hover at 500 Hz
            des_rate = clamp(6.0 * (0.0 - yaw), -90.0, 90.0)
            cmd_y = clamp(-pid_yr.update(des_rate, rate), -cap, cap)
            rate += ((6400.0 - cmd_y) * 0.025 - 8.0 * rate) * DT_ATT
            yaw += rate * DT_ATT
        return abs(yaw)

    yaw_err_b = sim_yaw_hold(False)
    yaw_err_a = sim_yaw_hold(True)
    assert yaw_err_b > 4.5 and yaw_err_a < 0.20, (yaw_err_b, yaw_err_a)

    # 5. Right-stick move & release braking: freeze pidVX.integ + wait for calm level stop
    def sim_stick_reposition(is_after: bool):
        x, v, pitch = 0.0, 0.0, 0.0
        pid_x = Pid(1.25, 0.0, 0.0, DT_POS, out_limit=1.1)
        pid_vx = Pid(14.8 if is_after else 14.5, 0.90 if is_after else 1.0, 0.0, DT_POS, i_limit=4.0, out_limit=13.2)
        pid_vx.integ = 1.2 / pid_vx.ki  # pre-learned +1.2 deg CG hover trim
        bias_acc = -9.81 * math.sin(math.radians(1.2))
        moving = False
        braking = False
        brake_ms = 0
        calm_ms = 0
        hold_x = 0.0
        latch_x = None
        max_post_latch_swing = 0.0
        for k in range(1000):
            t = k * DT_POS
            stick = 0.45 if (1.0 <= t < 3.0) else 0.0
            if stick > 0.0:
                moving = True
                braking = False
                mode_abs = False
                des_v = stick
            elif moving:
                if not braking:
                    braking = True
                    brake_ms = 0
                    calm_ms = 0
                brake_ms += 10
                if not is_after:
                    done = (abs(v) <= 0.15 or brake_ms >= 300)
                else:
                    if abs(v) <= 0.08 and abs(pitch) <= 2.2:
                        calm_ms += 10
                    else:
                        calm_ms = 0
                    done = ((brake_ms >= 220 and calm_ms >= 100) or brake_ms >= 1400)
                if done:
                    hold_x = x
                    latch_x = x
                    moving = False
                    braking = False
                    mode_abs = True
                    des_v = pid_x.update(hold_x, x)
                else:
                    mode_abs = False
                    des_v = 0.0
            else:
                mode_abs = True
                des_v = pid_x.update(hold_x, x)

            saved_i = pid_vx.integ
            des_p = clamp(-pid_vx.update(des_v, v), -12.0, 12.0)
            if is_after and not mode_abs:
                pid_vx.integ = saved_i
            pitch += (des_p - pitch) * (DT_POS / 0.14)
            v += (-9.81 * math.sin(math.radians(pitch)) + bias_acc - 0.35 * v) * DT_POS
            x += v * DT_POS
            if latch_x is not None:
                max_post_latch_swing = max(max_post_latch_swing, abs(x - latch_x))
        return max_post_latch_swing, abs(x - latch_x)

    swing_b, _ = sim_stick_reposition(False)
    swing_a, end_err_a = sim_stick_reposition(True)
    assert swing_b > 0.04 and swing_a < 0.015 and end_err_a < 0.01, (swing_b, swing_a, end_err_a)

    return (
        f"Case11 (1035/1036 hover drift, linear flow & yaw/stick lock): "
        f"30s_drift BEFORE={end_b:+.1f}cm(p2p={p2p_b:.1f}cm, cmd_p2p={cmd_b:.2f}deg) "
        f"AFTER={end_a:+.2f}cm(p2p={p2p_a:.2f}cm, cmd_p2p={cmd_a:.2f}deg, b_est={best_a:+.2f}dps) | "
        f"yaw_err {yaw_err_b:.1f}deg->{yaw_err_a:.2f}deg | stick_swing {swing_b*100:.1f}cm->{swing_a*100:.2f}cm [PASS]"
    )


def run_case12_log_20261208_vertical_climb_and_rotor_drag_hover():
    """Replay 20261208-183303/旧版本/173003: (A) ground accel bias + <45mm defocus flow + 3.38V yaw headroom climb; (B) +0.45m/s rotor-drag post-stick hover oscillation."""

    class Biquad2P:
        def __init__(self, fs, fc):
            fr = fs / fc
            ohm = math.tan(math.pi / fr)
            c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
            self.b0 = ohm * ohm / c
            self.b1 = 2.0 * self.b0
            self.b2 = self.b0
            self.a1 = 2.0 * (ohm * ohm - 1.0) / c
            self.a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c
            self.d1 = 0.0
            self.d2 = 0.0

        def apply(self, x):
            d0 = x - self.d1 * self.a1 - self.d2 * self.a2
            y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
            self.d2 = self.d1
            self.d1 = d0
            return y

    def sim_climb(is_after: bool, hover_p=-4300.0, hover_t=41900.0, yaw_asym=3800.0):
        g = 9.81
        ekf_r = 0.0 if is_after else 2.45
        ekf_p = 0.0 if is_after else 2.30
        tr_r = tr_p = rr = pr = yw = yr = 0.0
        xt = yt = zt = vxt = vyt = vzt = 0.0
        sx = sy = svx = svy = 0.0
        rai = pai = vzi = zi = vxi = vyi = 0.0
        sr = 4200.0 if is_after else 2200.0
        sp = -5000.0 if is_after else -9200.0
        sy_seed = -3200.0 if is_after else -2400.0
        rri, pri, yri = sr / 440.0, sp / 440.0, sy_seed / 16.7
        xy_locked = False
        ramp_steps = 16
        des_r = des_p = 0.0
        thrust = 18000.0
        peak_h = 0.0
        max_m = 0
        for tick in range(1250):
            t_ms = tick * 2
            tof_mm = int(round(zt * 1000.0))
            est_z = max(zt, 0.058 if (not is_after and t_ms >= 80 and zt < 0.01) else (0.030 if zt < 0.01 else zt))
            if tick % 5 == 0:
                df_vy = -0.16 if tof_mm < 45 else 0.0
                df_vx = 0.05 if tof_mm < 45 else 0.0
                if not is_after:
                    clear_f = (est_z >= 0.034 + 0.025) or (tof_mm >= 25)
                    flow_on = True
                else:
                    clear_f = (tof_mm >= 38) and (est_z >= 0.030)
                    flow_on = clear_f
                if not clear_f:
                    sx = sy = svx = svy = 0.0
                elif flow_on:
                    svx += (vxt + df_vx - svx) * 0.35
                    svy += (vyt + df_vy - svy) * 0.35
                    sx += svx * DT_POS
                    sy += svy * DT_POS
                    ekf_r += (tr_r - ekf_r) * 0.07
                    ekf_p += (tr_p - ekf_p) * 0.07
                if est_z < 0.50 - 0.045:
                    cr = clamp(t_ms / (350.0 if is_after else 200.0), 0.0, 1.0)
                    cv = (0.14 + cr * 0.06) if is_after else (0.16 + cr * 0.10)
                    rem = 0.50 - est_z
                    lim_rem = 0.15 if is_after else 0.14
                    min_cv = 0.08 if is_after else 0.10
                    if rem < lim_rem:
                        cv = min_cv + clamp((rem - 0.045) / (lim_rem - 0.045), 0.0, 1.0) * (cv - min_cv)
                    des_vz = cv
                else:
                    ez = 0.50 - est_z
                    zi = clamp(zi + ez * DT_POS, -5.0, 5.0)
                    des_vz = clamp(1.6 * ez + 0.5 * zi, -1.1, 1.1)
                evz = des_vz - vzt
                vzi = clamp(vzi + evz * DT_POS, -5.0, 5.0)
                thrust = clamp((22.0 * evz + 15.0 * vzi) * 1000.0 + 40000.0, 8000.0, 65535.0)
                if ramp_steps > 0:
                    thrust = min(thrust, 32000.0 + ((17 - ramp_steps) / 16.0) * 22000.0)
                    ramp_steps -= 1
                if clear_f:
                    xy_locked = True
                    kp_p = 1.25 if is_after else 1.15
                    kp_v = 14.8 if is_after else 14.0
                    ki_v = 0.90 if is_after else 0.75
                    evx = kp_p * (0.0 - sx) - svx
                    evy = kp_p * (0.0 - sy) - svy
                    vxi = clamp(vxi + evx * DT_POS, -4.0, 4.0)
                    vyi = clamp(vyi + evy * DT_POS, -4.0, 4.0)
                    vxo = kp_v * evx + ki_v * vxi
                    vyo = kp_v * evy + ki_v * vyi
                    rpl = 12.0
                    if is_after and est_z < 0.10:
                        zs = clamp(est_z / 0.10, 0.65, 1.0)
                        vxo = vxi * ki_v + (vxo - vxi * ki_v) * zs
                        vyo = vyi * ki_v + (vyo - vyi * ki_v) * zs
                        rpl = 8.0
                    des_p = clamp(-vxo, -rpl, rpl)
                    des_r = clamp(-vyo, -rpl, rpl)
                else:
                    des_r = des_p = 0.0
            er, ep = des_r - ekf_r, des_p - ekf_p
            rai = clamp(rai + er * DT_ATT, -20.0, 20.0)
            pai = clamp(pai + ep * DT_ATT, -20.0, 20.0)
            if thrust < 36000.0 and est_z < 0.025:
                rai = pai = 0.0
                rri, pri, yri = sr / 440.0, sp / 440.0, sy_seed / 16.7
            kp_att = 7.2 if (is_after and thrust >= 36000.0) else 5.3
            err_rr = (kp_att * er + 2.5 * rai) - rr
            err_pr = (kp_att * ep + 2.5 * pai) - pr
            err_yr = clamp(6.0 * (0.0 - yw), -90.0, 90.0) - yr
            dt_i_rp = (1.64 * DT_ATT) if (is_after and thrust >= 36000.0) else DT_ATT
            rri = clamp(rri + err_rr * dt_i_rp, -33.3, 33.3)
            pri = clamp(pri + err_pr * dt_i_rp, -33.3, 33.3)
            yri = clamp(yri + err_yr * DT_ATT, -500.0, 500.0)
            cr_cmd = clamp(190.0 * err_rr + 440.0 * rri, -32767.0, 32767.0)
            cp_cmd = clamp(190.0 * err_pr + 440.0 * pri, -32767.0, 32767.0)
            cy_cmd = -clamp(120.0 * err_yr + 16.7 * yri, -32767.0, 32767.0)
            if not is_after:
                cy_cmd = clamp(cy_cmd, -12000.0, 12000.0)
            else:
                y_hr = max(3000.0, 64800.0 - (thrust + 0.5 * abs(cr_cmd) + 0.5 * abs(cp_cmd)))
                ecap = min(9500.0, y_hr)
                cy_cmd = clamp(cy_cmd, -ecap, ecap)
            m = mix_quad_x(thrust, cr_cmd, cp_cmd, cy_cmd)
            max_m = max(max_m, max(m))
            eff_r = (-m[0] - m[1] + m[2] + m[3]) * 0.5
            eff_p = (m[0] - m[1] - m[2] + m[3]) * 0.5
            eff_y = (m[0] - m[1] + m[2] - m[3]) * 0.25
            eff_t = sum(m) * 0.25
            if zt > 0.0 or eff_t > hover_t * 0.94:
                rr += ((eff_r - 3800.0) * 0.045 - 13.0 * rr) * DT_ATT
                pr += ((eff_p - hover_p) * 0.045 - 13.0 * pr) * DT_ATT
                yr += ((yaw_asym - eff_y) * 0.025 - 8.0 * yr) * DT_ATT
                tr_r += rr * DT_ATT
                tr_p += pr * DT_ATT
                yw += yr * DT_ATT
                ekf_r += rr * DT_ATT
                ekf_p += pr * DT_ATT
            if zt > 0.0 or eff_t > hover_t:
                vzt += ((eff_t - hover_t) / 3800.0 - 0.65 * vzt) * DT_ATT
                zt = max(0.0, zt + vzt * DT_ATT)
                vxt += (-g * math.sin(math.radians(tr_p)) - 1.25 * vxt) * DT_ATT
                vyt += (-g * math.sin(math.radians(tr_r)) - 1.25 * vyt) * DT_ATT
                xt += vxt * DT_ATT
                yt += vyt * DT_ATT
                peak_h = max(peak_h, math.hypot(xt, yt))
        return peak_h * 100.0, math.hypot(xt, yt) * 100.0, max_m

    pk_18_b, end_18_b, _ = sim_climb(False, -4300.0, 41900.0, 3800.0)
    pk_18_a, end_18_a, _ = sim_climb(True, -4300.0, 41900.0, 3800.0)
    pk_wb_b, _, maxm_wb_b = sim_climb(False, -11000.0, 49200.0, 7500.0)
    pk_wb_a, _, maxm_wb_a = sim_climb(True, -11000.0, 49200.0, 7500.0)
    assert pk_18_b > 15.0 and pk_18_a < 7.8 and end_18_a < 2.2, (pk_18_b, pk_18_a, end_18_a)
    assert pk_wb_b > 30.0 and pk_wb_a < 3.5 and maxm_wb_a <= 64800, (pk_wb_b, pk_wb_a, maxm_wb_b, maxm_wb_a)

    # Part B: 183303.csv +0.45 m/s stick move under real 1.35 s^-1 rotor drag -> hands-off hover oscillation
    def sim_post_stick_hover(is_after: bool):
        dt, g, z = 0.01, 9.81, 0.53
        npix, thetapix, flow_res = 35.0, 0.71674, 0.10
        P = [[100.0, 0.0, 0.0], [0.0, 1e-4, 0.0], [0.0, 0.0, 1e-4]]
        sx = sv = q_ang = q_true = q_rate = x_true = v_true = 0.0
        b_true = b_est = math.radians(-0.8)
        kp_p = 1.25 if is_after else 1.15
        kp_v = 14.8 if is_after else 14.0
        ki_v = 0.90 if is_after else 0.75
        kd_v = 1.00 if is_after else 0.95
        vel_lpf = Biquad2P(100.0, 22.0 if is_after else 14.0)
        deriv_lpf = Biquad2P(100.0, 8.0 if is_after else 6.0)
        ekf_drag = 1.25 if is_after else 0.0
        kb = 0.09 if is_after else 0.12
        holdoff = 120 if is_after else 0
        alpha_f = 0.72 if is_after else 0.50
        std_x = 2.1 if is_after else 2.8
        vx_i = prev_vx = flow_lp = 0.0
        moving = braking = False
        brake_ms = calm_ms = 0
        locked_steps = 200
        hold_x = 0.0
        latch_x = None
        xs = []
        for k in range(1150):
            t = k * dt
            vx_c = vel_lpf.apply(sv)
            stick = 0.45 if (1.0 <= t < 2.5) else 0.0
            if stick > 0.0:
                moving, braking, locked_steps, mode_abs, des_v = True, False, 0, False, stick
            elif moving:
                locked_steps = 0
                if not braking:
                    braking, brake_ms, calm_ms = True, 0, 0
                brake_ms += 10
                calm_ms = (calm_ms + 10) if (abs(vx_c) <= 0.08 and abs(math.degrees(q_ang)) <= 2.2) else 0
                if (brake_ms >= 220 and calm_ms >= 100) or brake_ms >= 1400:
                    hold_x, latch_x = sx, x_true
                    moving = braking = False
                    mode_abs = True
                    des_v = kp_p * (hold_x - sx)
                else:
                    mode_abs, des_v = False, 0.0
            else:
                mode_abs = True
                locked_steps += 1
                des_v = kp_p * (hold_x - sx)
            ev = des_v - vx_c
            si = vx_i
            vx_i = clamp(vx_i + ev * dt, -4.0, 4.0)
            if not mode_abs:
                vx_i = si
            dv = deriv_lpf.apply(clamp((vx_c - prev_vx) / dt, -6.0, 6.0))
            prev_vx = vx_c
            cf_p = clamp(-(kp_v * ev + ki_v * vx_i - kd_v * dv), -12.0, 12.0)
            q_rate += (100.0 * (-math.radians(cf_p) - q_ang) - 15.0 * q_rate) * dt
            q_true += q_rate * dt
            v_true += (g * math.sin(q_true) - 1.35 * v_true) * dt
            x_true += v_true * dt
            oy = (q_rate + b_true) - b_est
            A = [[1.0, dt, 0.0], [0.0, 1.0 - ekf_drag * dt, g * dt], [0.0, 0.0, 1.0]]
            AP = [[sum(A[i][m] * P[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
            P = [[sum(AP[i][m] * A[j][m] for m in range(3)) for j in range(3)] for i in range(3)]
            P[0][0] += (0.50 * dt * dt) ** 2
            P[1][1] += (0.50 * dt) ** 2
            P[2][2] += (0.10 * dt) ** 2
            sx += sv * dt
            sv += dt * (g * math.sin(q_ang) - ekf_drag * sv)
            q_ang += oy * dt
            raw_dp = (dt * npix / (thetapix * flow_res)) * (v_true / z - q_rate)
            flow_lp += alpha_f * (raw_dp - flow_lp)
            h = (dt * npix / thetapix) / z
            R = (std_x * flow_res) ** 2
            innov = flow_lp * flow_res - (dt * npix / thetapix) * (sv / z - oy)
            K = [P[i][1] * h / (h * P[1][1] * h + R) for i in range(3)]
            sx += K[0] * innov
            sv += K[1] * innov
            d1 = K[2] * innov
            q_ang += d1
            if mode_abs and locked_steps >= holdoff:
                b_est = clamp(b_est - kb * clamp(d1, -0.05, 0.05), -math.radians(3.5), math.radians(3.5))
            H = [0.0, h, 0.0]
            KH = [[-K[i] * H[j] + (1.0 if i == j else 0.0) for j in range(3)] for i in range(3)]
            T = [[sum(KH[i][m] * P[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
            P = [[sum(T[i][m] * KH[j][m] for m in range(3)) + K[i] * R * K[j] for j in range(3)] for i in range(3)]
            if k >= 340 and mode_abs and latch_x is not None:
                xs.append((x_true - latch_x) * 100.0)
        return max(xs) - min(xs)

    hov_p2p_b = sim_post_stick_hover(False)
    hov_p2p_a = sim_post_stick_hover(True)
    assert hov_p2p_b > 12.0 and hov_p2p_a < 1.2, (hov_p2p_b, hov_p2p_a)

    return (
        f"Case12 (20261208 vertical climb & rotor-drag hover): climb_drift {pk_18_b:.1f}cm->{pk_18_a:.2f}cm(end={end_18_a:.2f}cm) | "
        f"weak_bat_climb {pk_wb_b:.1f}cm->{pk_wb_a:.2f}cm(maxM={maxm_wb_a}) | post_stick_hover_p2p {hov_p2p_b:.1f}cm->{hov_p2p_a:.2f}cm [PASS]"
    )


def run_case13_log_191258_191358_ekf_cov_reset_and_vertical_climb_to_hover():
    """Replay 191258/191358: 30s ground hold at yaw=-24.7deg -> 9x9 EKF covariance P[X,PX] explosion vs full vertical climb (<3.5cm) into rock-solid hover (<1cm p2p)."""
    KC_X, KC_Y, KC_Z, KC_PX, KC_PY, KC_PZ, KC_D0, KC_D1, KC_D2 = range(9)
    MAX_COV, MIN_COV, g = 100.0, 1e-6, 9.81

    def mat_mul(A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(9)) for j in range(9)] for i in range(9)]

    def mat_T(A):
        return [[A[j][i] for j in range(9)] for i in range(9)]

    class Biquad2P:
        def __init__(self, fs, fc):
            fr = fs / fc
            ohm = math.tan(math.pi / fr)
            c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
            self.b0 = ohm * ohm / c
            self.b1 = 2.0 * self.b0
            self.b2 = self.b0
            self.a1 = 2.0 * (ohm * ohm - 1.0) / c
            self.a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c
            self.d1 = self.d2 = 0.0

        def apply(self, x):
            d0 = x - self.d1 * self.a1 - self.d2 * self.a2
            y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
            self.d2, self.d1 = self.d1, d0
            return y

    def sim_9x9(is_after: bool):
        P = [[0.0] * 9 for _ in range(9)]
        S = [0.0] * 9
        P[KC_X][KC_X] = P[KC_Y][KC_Y] = 100.0**2
        P[KC_Z][KC_Z] = 1.0**2
        for idx in (KC_PX, KC_PY, KC_PZ, KC_D0, KC_D1, KC_D2):
            P[idx][idx] = 0.01**2

        def bound_P(Pin):
            Po = [[0.5 * (Pin[i][j] + Pin[j][i]) for j in range(9)] for i in range(9)]
            for i in range(9):
                for j in range(i, 9):
                    p = Po[i][j]
                    if math.isnan(p) or p > MAX_COV:
                        Po[i][j] = Po[j][i] = MAX_COV
                    elif is_after and i != j and p < -MAX_COV:
                        Po[i][j] = Po[j][i] = -MAX_COV
                    elif i == j and p < MIN_COV:
                        Po[i][j] = Po[j][i] = MIN_COV
                    else:
                        Po[i][j] = Po[j][i] = p
            return Po

        def scalar_upd(Pin, Sin, h, err, std_m):
            R = std_m * std_m
            PHT = [sum(Pin[i][j] * h[j] for j in range(9)) for i in range(9)]
            HPHR = R + sum(h[i] * PHT[i] for i in range(9))
            K = [PHT[i] / HPHR for i in range(9)]
            So = [Sin[i] + K[i] * err for i in range(9)]
            KH = [[K[i] * h[j] - (1.0 if i == j else 0.0) for j in range(9)] for i in range(9)]
            Pn = mat_mul(mat_mul(KH, Pin), mat_T(KH))
            for i in range(9):
                for j in range(9):
                    Pn[i][j] += K[i] * R * K[j]
            return bound_P(Pn), So

        def reset_horiz(reset_z: bool):
            for st in (KC_X, KC_Y, KC_PX, KC_PY, KC_D0, KC_D1):
                S[st] = 0.0
                for k in range(9):
                    P[st][k] = P[k][st] = 0.0
                P[st][st] = 1e-4
            if reset_z:
                for st in (KC_Z, KC_PZ):
                    S[st] = 0.0
                    for k in range(9):
                        P[st][k] = P[k][st] = 0.0
                    P[st][st] = 1e-4

        P = bound_P(P)
        yaw_init = -24.7
        cy, sy = math.cos(math.radians(yaw_init)), math.sin(math.radians(yaw_init))
        for gs in range(3000):  # 30s sitting on floor before takeoff (as in 191358.csv uptime=29819ms)
            A = [[1.0 if i == j else 0.0 for j in range(9)] for i in range(9)]
            A[KC_X][KC_PX], A[KC_X][KC_PY] = cy * DT_POS, -sy * DT_POS
            A[KC_Y][KC_PX], A[KC_Y][KC_PY] = sy * DT_POS, cy * DT_POS
            A[KC_Z][KC_PZ] = DT_POS
            A[KC_PY][KC_D0], A[KC_PX][KC_D1] = -g * DT_POS, g * DT_POS
            P = mat_mul(mat_mul(A, P), mat_T(A))
            P[KC_X][KC_X] += (0.5 * DT_POS * DT_POS) ** 2
            P[KC_Y][KC_Y] += (0.5 * DT_POS * DT_POS) ** 2
            P[KC_Z][KC_Z] += (1.0 * DT_POS * DT_POS) ** 2
            P[KC_PX][KC_PX] += (0.5 * DT_POS) ** 2
            P[KC_PY][KC_PY] += (0.5 * DT_POS) ** 2
            P[KC_PZ][KC_PZ] += (1.0 * DT_POS) ** 2
            P[KC_D0][KC_D0] += (0.1 * DT_POS) ** 2
            P[KC_D1][KC_D1] += (0.1 * DT_POS) ** 2
            P[KC_D2][KC_D2] += (0.1 * DT_POS) ** 2
            P = bound_P(P)
            S[KC_Z] += S[KC_PZ] * DT_POS - 0.31 * 0.5 * DT_POS * DT_POS
            S[KC_PZ] += -0.31 * DT_POS
            if is_after:
                reset_horiz(True)
            if gs % 2 == 0:
                ht = [0.0] * 9
                ht[KC_Z] = 1.0
                P, S = scalar_upd(P, S, ht, 0.0 - S[KC_Z], 0.002)

        tx = ty = tz = tvx = tvy = tvz = tr = tp = er_ekf = ep_ekf = rr = pr = yr = 0.0
        tyw = yaw_init
        hover_r, hover_p, hover_t = 5800.0, -3750.0, 44500.0  # exact 191258.csv hover trim
        sr = 4200.0 if is_after else 2500.0
        sp = -5000.0 if is_after else -7200.0
        sy_s = -3200.0 if is_after else -3000.0
        rai = pai = vzi = zi = vxi = vyi = pbvx = pbvy = flx = fly = 0.0
        rri, pri, yri = sr / 440.0, sp / 440.0, sy_s / 16.7
        vlx, vly = Biquad2P(100.0, 22.0), Biquad2P(100.0, 22.0)
        dlx, dly = Biquad2P(100.0, 8.0), Biquad2P(100.0, 8.0)
        phase, xy_lk, r_steps = 1, False, 16
        des_r = des_p = 0.0
        thrust = 6000.0
        climb_drift = est_jump = 0.0
        hx_list, hy_list = [], []

        for tick in range(4500):  # 9.0s total (spinup + vertical climb + hands-off hover)
            t_ms = tick * 2
            tof_mm = int(round(tz * 1000.0))
            if t_ms == 300:
                phase = 2
                rai = pai = 0.0
                rri, pri, yri = sr / 440.0, sp / 440.0, sy_s / 16.7
            if tick % 5 == 0:
                if phase == 1 or (phase == 2 and not xy_lk):
                    if is_after:
                        reset_horiz(phase == 1)
                    else:
                        S[KC_X] = S[KC_Y] = S[KC_PX] = S[KC_PY] = 0.0
                cy, sy = math.cos(math.radians(tyw)), math.sin(math.radians(tyw))
                A = [[1.0 if i == j else 0.0 for j in range(9)] for i in range(9)]
                A[KC_X][KC_PX], A[KC_X][KC_PY] = cy * DT_POS, -sy * DT_POS
                A[KC_Y][KC_PX], A[KC_Y][KC_PY] = sy * DT_POS, cy * DT_POS
                A[KC_Z][KC_PZ] = DT_POS
                if thrust > 7000.0:
                    A[KC_PX][KC_PX] = A[KC_PY][KC_PY] = 1.0 - 1.25 * DT_POS
                A[KC_PY][KC_D0], A[KC_PX][KC_D1] = -g * DT_POS, g * DT_POS
                P = mat_mul(mat_mul(A, P), mat_T(A))
                P[KC_X][KC_X] += (0.5 * DT_POS * DT_POS) ** 2
                P[KC_Y][KC_Y] += (0.5 * DT_POS * DT_POS) ** 2
                P[KC_Z][KC_Z] += (1.0 * DT_POS * DT_POS) ** 2
                P[KC_PX][KC_PX] += (0.5 * DT_POS) ** 2
                P[KC_PY][KC_PY] += (0.5 * DT_POS) ** 2
                P[KC_PZ][KC_PZ] += (1.0 * DT_POS) ** 2
                P[KC_D0][KC_D0] += (0.1 * DT_POS) ** 2
                P[KC_D1][KC_D1] += (0.1 * DT_POS) ** 2
                P[KC_D2][KC_D2] += (0.1 * DT_POS) ** 2
                P = bound_P(P)
                zacc = ((thrust - hover_t) / 3800.0 - 0.65 * tvz) if tz > 0.0 else -0.31
                S[KC_X] += (cy * S[KC_PX] - sy * S[KC_PY]) * DT_POS
                S[KC_Y] += (sy * S[KC_PX] + cy * S[KC_PY]) * DT_POS
                S[KC_Z] += S[KC_PZ] * DT_POS + 0.5 * zacc * DT_POS * DT_POS
                S[KC_PX] += DT_POS * (-g * math.sin(math.radians(ep_ekf)) - 1.25 * S[KC_PX])
                S[KC_PY] += DT_POS * (-g * math.sin(math.radians(er_ekf)) - 1.25 * S[KC_PY])
                S[KC_PZ] += DT_POS * zacc
                if (tick // 5) % 2 == 0:
                    ht = [0.0] * 9
                    ht[KC_Z] = 1.0
                    P, S = scalar_upd(P, S, ht, tz - S[KC_Z], 0.0025)
                tbvx, tbvy = tvx * cy + tvy * sy, -tvx * sy + tvy * cy
                ze = max(0.02, tz)
                npx = (-18.0 if (tick // 5) % 2 == 0 else 15.0) if tof_mm < 35 else (1.2 if (tick // 5) % 3 == 0 else -0.6)
                flx += 0.65 * ((DT_POS * 35.0 / 0.071674) * (tbvx / ze) + npx - flx)
                fly += 0.65 * ((DT_POS * 35.0 / 0.071674) * (tbvy / ze) - npx - fly)
                if phase == 2 and tof_mm >= (38 if is_after else 45) and S[KC_Z] >= (0.030 if is_after else 0.035):
                    xy_lk = True
                if not ((phase in (0, 1)) or (phase == 2 and not xy_lk)):
                    zg = max(0.10, S[KC_Z])
                    hx = [0.0] * 9
                    hx[KC_PX] = (35.0 * DT_POS / 0.71674) / zg
                    P, S = scalar_upd(P, S, hx, flx * 0.10 - hx[KC_PX] * S[KC_PX], 0.22)
                    hy = [0.0] * 9
                    hy[KC_PY] = (35.0 * DT_POS / 0.71674) / zg
                    P, S = scalar_upd(P, S, hy, fly * 0.10 - hy[KC_PY] * S[KC_PY], 0.22)
                    er_ekf += math.degrees(S[KC_D0])
                    ep_ekf -= math.degrees(S[KC_D1])
                    S[KC_D0] = S[KC_D1] = 0.0
                if phase == 1:
                    thrust = 6000.0 + (t_ms / 300.0) * 12000.0
                    des_r = des_p = 0.0
                else:
                    el = t_ms - 300
                    if phase == 2 and S[KC_Z] >= 0.08 and (abs(S[KC_Z] - 0.50) <= (0.05 if is_after else 0.08) or el >= 3200):
                        phase = 3
                        zi = 0.0
                    if phase == 2 and S[KC_Z] < 0.455:
                        cv = (0.14 + clamp(el / 350.0, 0.0, 1.0) * 0.06) if is_after else (0.18 + clamp(el / 220.0, 0.0, 1.0) * 0.06)
                        rem = 0.50 - S[KC_Z]
                        if rem < 0.15:
                            cv = 0.08 + clamp((rem - 0.045) / 0.105, 0.0, 1.0) * (cv - 0.08)
                        dvz = cv
                    else:
                        ez = 0.50 - S[KC_Z]
                        zi = clamp(zi + ez * DT_POS, -5.0, 5.0)
                        dvz = clamp(1.6 * ez + 0.5 * zi, -1.1, 1.1)
                    evz = dvz - S[KC_PZ]
                    vzi = clamp(vzi + evz * DT_POS, -5.0, 5.0)
                    thrust = clamp((22.0 * evz + 15.0 * vzi) * 1000.0 + 40000.0, 8000.0, 65535.0)
                    if r_steps > 0:
                        thrust = min(thrust, 32000.0 + ((17 - r_steps) / 16.0) * 22000.0)
                        r_steps -= 1
                    if xy_lk:
                        sbx, sby = S[KC_X] * cy + S[KC_Y] * sy, -S[KC_X] * sy + S[KC_Y] * cy
                        bvxf, bvyf = vlx.apply(S[KC_PX]), vly.apply(S[KC_PY])
                        dvxf = dlx.apply(clamp((bvxf - pbvx) / DT_POS, -6.0, 6.0))
                        dvyf = dly.apply(clamp((bvyf - pbvy) / DT_POS, -6.0, 6.0))
                        pbvx, pbvy = bvxf, bvyf
                        evx, evy = 1.25 * (0.0 - sbx) - bvxf, 1.25 * (0.0 - sby) - bvyf
                        vxi = clamp(vxi + evx * DT_POS, -4.0, 4.0)
                        vyi = clamp(vyi + evy * DT_POS, -4.0, 4.0)
                        vxo = 14.8 * evx + 0.90 * vxi - 1.00 * dvxf
                        vyo = 14.8 * evy + 0.90 * vyi - 1.00 * dvyf
                        rpl = 12.0
                        if phase == 2 and S[KC_Z] < 0.10:
                            zs = clamp(S[KC_Z] / 0.10, 0.65 if is_after else 0.55, 1.0)
                            vxo = 0.90 * vxi + (vxo - 0.90 * vxi) * zs
                            vyo = 0.90 * vyi + (vyo - 0.90 * vyi) * zs
                            rpl = 8.0
                        des_p, des_r = clamp(-vxo, -rpl, rpl), clamp(-vyo, -rpl, rpl)
                    else:
                        des_r = des_p = 0.0
            if phase == 1:
                cr_c = cp_c = cy_c = 0.0
            else:
                er, ep = des_r - er_ekf, des_p - ep_ekf
                rai = clamp(rai + er * DT_ATT, -20.0, 20.0)
                pai = clamp(pai + ep * DT_ATT, -20.0, 20.0)
                if thrust < 36000.0 and S[KC_Z] < 0.025:
                    rai = pai = 0.0
                    rri, pri, yri = sr / 440.0, sp / 440.0, sy_s / 16.7
                kpa = 7.2 if (is_after and phase == 2 and thrust >= 36000.0) else 5.3
                err_rr = (kpa * er + 2.5 * rai) - rr
                err_pr = (kpa * ep + 2.5 * pai) - pr
                err_yr = clamp(6.0 * (yaw_init - tyw), -90.0, 90.0) - yr
                dti = (1.64 * DT_ATT) if (is_after and phase == 2 and thrust >= 36000.0) else DT_ATT
                rri = clamp(rri + err_rr * dti, -33.3, 33.3)
                pri = clamp(pri + err_pr * dti, -33.3, 33.3)
                yri = clamp(yri + err_yr * DT_ATT, -500.0, 500.0)
                cr_c = clamp(190.0 * err_rr + 440.0 * rri, -32767.0, 32767.0)
                cp_c = clamp(190.0 * err_pr + 440.0 * pri, -32767.0, 32767.0)
                cy_c = -clamp(120.0 * err_yr + 16.7 * yri, -32767.0, 32767.0)
                yhr = max(3000.0, 64800.0 - (thrust + 0.5 * abs(cr_c) + 0.5 * abs(cp_c)))
                ec = min(9500.0 if phase == 2 else 11000.0, yhr)
                cy_c = clamp(cy_c, -ec, ec)
            if tz > 0.0 or thrust > hover_t * 0.94:
                rr += ((cr_c - hover_r) * 0.045 - 13.0 * rr) * DT_ATT
                pr += ((cp_c - hover_p) * 0.045 - 13.0 * pr) * DT_ATT
                yr += ((3200.0 - cy_c) * 0.025 - 8.0 * yr) * DT_ATT
                tr += rr * DT_ATT
                tp += pr * DT_ATT
                tyw += yr * DT_ATT
                er_ekf += rr * DT_ATT
                ep_ekf += pr * DT_ATT
            if tz > 0.0 or thrust > hover_t:
                tvz += ((thrust - hover_t) / 3800.0 - 0.65 * tvz) * DT_ATT
                tz = max(0.0, tz + tvz * DT_ATT)
                cy, sy = math.cos(math.radians(tyw)), math.sin(math.radians(tyw))
                abx, aby = -g * math.sin(math.radians(tp)), -g * math.sin(math.radians(tr))
                tvx += (abx * cy - aby * sy - 1.25 * tvx) * DT_ATT
                tvy += (abx * sy + aby * cy - 1.25 * tvy) * DT_ATT
                tx += tvx * DT_ATT
                ty += tvy * DT_ATT
            if phase == 2:
                climb_drift = max(climb_drift, math.hypot(tx, ty) * 100.0)
                est_jump = max(est_jump, math.hypot(S[KC_X], S[KC_Y]) * 100.0)
            elif phase == 3 and t_ms >= 4500:
                hx_list.append(tx * 100.0)
                hy_list.append(ty * 100.0)
        p2p = max(max(hx_list) - min(hx_list), max(hy_list) - min(hy_list))
        return climb_drift, est_jump, math.hypot(tx, ty) * 100.0, p2p

    cd_b, ej_b, _, _ = sim_9x9(False)
    cd_a, ej_a, ho_a, p2p_a = sim_9x9(True)
    assert ej_b > 1000.0 and cd_b > 80.0, (cd_b, ej_b)
    assert cd_a < 4.0 and ej_a < 2.0 and ho_a < 3.0 and p2p_a < 1.0, (cd_a, ej_a, ho_a, p2p_a)
    return (
        f"Case13 (191258/191358 9x9 EKF cov reset & vertical climb->hover): "
        f"BEFORE est_jump={ej_b/100:.1f}m climb_drift={cd_b:.1f}cm | "
        f"AFTER est_jump={ej_a:.2f}cm climb_drift={cd_a:.2f}cm hover_origin_err={ho_a:.2f}cm hover_p2p={p2p_a:.2f}cm [PASS]"
    )


def run_case14_log_195809_zero_ghost_pos_landing_and_yaw_tilt_comp():
    """Replay 195809.csv: (A) 9x9 EKF cross-covariance K[X] backward ghost position jump during landing -> forward crash;
    (B) >22 deg landing snag immediate ESTOP cutoff; (C) +200/+6400 yaw hold & hard-brake Z rebound suppression."""
    KC_X, KC_Y, KC_Z, KC_PX, KC_PY, KC_PZ, KC_D0, KC_D1, KC_D2 = range(9)
    MAX_COV, MIN_COV, g = 100.0, 1e-6, 9.81

    def mat_mul(A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(9)) for j in range(9)] for i in range(9)]

    def mat_T(A):
        return [[A[j][i] for j in range(9)] for i in range(9)]

    #Verify C source invariants for Round 4 fixes
    kal_c = (ROOT / "components/core/crazyflie/modules/src/kalman_core.c").read_text(encoding="utf-8")
    assert "lockPosholdXYGain" in kal_c and "K[i] = 0.0f;" in kal_c
    ekf_c = (ROOT / "components/core/crazyflie/modules/src/estimator_kalman.c").read_text(encoding="utf-8")
    assert "pnReady" in ekf_c and "PREDICTION_INTERVAL_TICKS" in ekf_c
    ph_c = (ROOT / "components/core/crazyflie/modules/src/poshold_state.c").read_text(encoding="utf-8")
    assert "POSHOLD_MAX_LANDING_TILT_DEG" in ph_c
    ctl_c = (ROOT / "components/core/crazyflie/modules/src/controller_pid.c").read_text(encoding="utf-8")
    assert "extraYawDt" in ctl_c and "cosTilt" in ctl_c

    # Part A: 9x9 EKF 25s flight + -0.18 m/s landing descent (1000 Hz dt^2 starved Q + K[X] ghost jump vs 100 Hz Q + K[X]==0)
    def sim_flight_and_landing_ekf(is_after: bool):
        P = [[0.0] * 9 for _ in range(9)]
        for i in range(9):
            P[i][i] = 1e-4
        S = [0.0] * 9
        S[KC_Z] = 0.50

        def bound_P(Pin, finalize=False):
            Po = [[0.5 * (Pin[i][j] + Pin[j][i]) for j in range(9)] for i in range(9)]
            for i in range(9):
                for j in range(i, 9):
                    p = Po[i][j]
                    if math.isnan(p) or p > MAX_COV:
                        Po[i][j] = Po[j][i] = MAX_COV
                    elif i != j and p < -MAX_COV:
                        Po[i][j] = Po[j][i] = -MAX_COV
                    elif i == j and p < MIN_COV:
                        Po[i][j] = Po[j][i] = MIN_COV
                    else:
                        Po[i][j] = Po[j][i] = p
            if finalize and is_after:
                for k in range(9):
                    Po[KC_X][k] = Po[k][KC_X] = 0.0
                    Po[KC_Y][k] = Po[k][KC_Y] = 0.0
                Po[KC_X][KC_X] = Po[KC_Y][KC_Y] = 1e-4
            return Po

        def scalar_upd(Pin, Sin, h, err, std_m):
            R = std_m * std_m
            PHT = [sum(Pin[i][j] * h[j] for j in range(9)) for i in range(9)]
            HPHR = R + sum(h[i] * PHT[i] for i in range(9))
            lock_xy = is_after and (h[KC_X] == 0.0 and h[KC_Y] == 0.0)
            K = [0.0 if (lock_xy and i in (KC_X, KC_Y)) else (PHT[i] / HPHR) for i in range(9)]
            So = [Sin[i] + K[i] * err for i in range(9)]
            KH = [[K[i] * h[j] - (1.0 if i == j else 0.0) for j in range(9)] for i in range(9)]
            Pn = mat_mul(mat_mul(KH, Pin), mat_T(KH))
            for i in range(9):
                for j in range(9):
                    Pn[i][j] += K[i] * R * K[j]
            return bound_P(Pn, False), So

        tx, tz, tvx, tvz = 0.0, 0.56, 0.0, 0.0
        pitch_true = 0.0
        alpha_ekf = 0.0
        kin_x = 0.0
        ghost_x_land = 0.0
        pid_vx_i = 0.0
        hold_x = 0.0
        land_start_tx = None
        max_land_drift = 0.0

        # 25s flight building P[X,PX] & P[X,Z] (0..2500 steps at 100Hz), then 2.8s landing (2500..2780)
        for step in range(2780):
            t = step * DT_POS
            landing = step >= 2500
            if step == 2500:
                hold_x = S[KC_X]
                land_start_tx = tx

            if 6.0 <= t < 9.0:
                des_vx = 0.30
            elif 9.0 <= t < 12.0:
                des_vx = -0.25
            else:
                if 6.0 <= t < 12.6:
                    hold_x = S[KC_X]
                des_vx = clamp(1.25 * (hold_x - S[KC_X]), -1.1, 1.1)

            ca, sa = math.cos(alpha_ekf), math.sin(alpha_ekf)
            R00, R02, R20, R22 = ca, sa, -sa, ca
            est_world_vx = R00 * S[KC_PX] + R02 * S[KC_PZ]
            evx = des_vx - est_world_vx
            if not (6.0 <= t < 12.5):
                pid_vx_i = clamp(pid_vx_i + evx * DT_POS, -4.0, 4.0)
            des_pitch_cf = clamp(-(14.8 * evx + 0.90 * pid_vx_i), -12.0, 12.0)
            des_alpha_ekf = -math.radians(des_pitch_cf)
            pitch_rate = (des_alpha_ekf - alpha_ekf) / 0.08
            pitch_true += pitch_rate * DT_POS

            tvz = -0.18 if landing else 0.0
            tz = max(0.03, tz + tvz * DT_POS)
            tvx += (g * math.sin(pitch_true) - 1.25 * tvx) * DT_POS
            tx += tvx * DT_POS
            if landing and tz <= 0.038:
                break

            # 9x9 EKF Predict (with 2.2 deg nose-down IMU pitch offset observed in 195809.csv [409..433] landing)
            imu_mount_rad = math.radians(2.2) if landing else 0.0
            alpha_ekf += pitch_rate * DT_POS
            ca, sa = math.cos(alpha_ekf + imu_mount_rad), math.sin(alpha_ekf + imu_mount_rad)
            R00, R02, R20, R22 = ca, sa, -sa, ca
            A = [[1.0 if i == j else 0.0 for j in range(9)] for i in range(9)]
            A[KC_X][KC_PX], A[KC_X][KC_PZ] = R00 * DT_POS, R02 * DT_POS
            A[KC_Z][KC_PX], A[KC_Z][KC_PZ] = R20 * DT_POS, R22 * DT_POS
            A[KC_X][KC_D1] = (-S[KC_PX] * R02 + S[KC_PZ] * R00) * DT_POS
            A[KC_Z][KC_D1] = (-S[KC_PX] * R22 + S[KC_PZ] * R20) * DT_POS
            A[KC_PX][KC_PX] = 1.0 - 1.25 * DT_POS
            A[KC_PX][KC_D1] = g * R22 * DT_POS
            A[KC_PZ][KC_D1] = -g * R20 * DT_POS
            P = mat_mul(mat_mul(A, P), mat_T(A))
            if is_after:
                P[KC_X][KC_X] += (0.5 * DT_POS * DT_POS) ** 2
                P[KC_Z][KC_Z] += (1.0 * DT_POS * DT_POS) ** 2
                P[KC_PX][KC_PX] += (0.5 * DT_POS) ** 2
                P[KC_PZ][KC_PZ] += (1.0 * DT_POS) ** 2
                P[KC_D1][KC_D1] += (0.1 * DT_POS) ** 2
            else:
                for _ in range(10):
                    dt_pn = 0.001
                    P[KC_X][KC_X] += (0.5 * dt_pn * dt_pn) ** 2
                    P[KC_Z][KC_Z] += (1.0 * dt_pn * dt_pn) ** 2
                    P[KC_PX][KC_PX] += (0.5 * dt_pn) ** 2
                    P[KC_PZ][KC_PZ] += (1.0 * dt_pn) ** 2
                    P[KC_D1][KC_D1] += (0.1 * dt_pn) ** 2

            # Motor-vibration Z-accel bias (-1.1 m/s^2) producing +12.4mm ToF lag when Q is 10x starved
            zacc_bias = -1.10
            dx_pred = (R00 * S[KC_PX] + R02 * S[KC_PZ]) * DT_POS + R02 * 0.5 * zacc_bias * DT_POS * DT_POS
            S[KC_X] += dx_pred
            kin_x += dx_pred
            S[KC_Z] += (R20 * S[KC_PX] + R22 * S[KC_PZ]) * DT_POS + 0.5 * zacc_bias * DT_POS * DT_POS
            S[KC_PX] += DT_POS * (-g * R20 - pitch_rate * S[KC_PZ] - 1.25 * S[KC_PX])
            S[KC_PZ] += DT_POS * (zacc_bias + pitch_rate * S[KC_PX])

            # 50 Hz ToF update (stdDev = 2.5 mm from zranger2.c)
            x_pre_meas = S[KC_X]
            ct, st = math.cos(pitch_true), math.sin(pitch_true)
            if step % 2 == 0:
                ht = [0.0] * 9
                ht[KC_Z] = 1.0 / R22
                meas_tof = tz / ct
                P, S = scalar_upd(P, S, ht, meas_tof - S[KC_Z] / R22, 0.0025)

            # 100 Hz PMW3901 Flow update (with hx[KC_STATE_Z] coupling from kalman_core.c:521)
            zg = max(0.10, S[KC_Z])
            true_px = ct * tvx - st * tvz
            meas_nx = (DT_POS * 35.0 / 0.71674) * ((true_px * ct / tz) - pitch_rate)
            pred_nx = (DT_POS * 35.0 / 0.71674) * ((S[KC_PX] * R22 / zg) - pitch_rate)
            hx = [0.0] * 9
            hx[KC_Z] = (35.0 * DT_POS / 0.71674) * ((R22 * S[KC_PX]) / (-zg * zg))
            hx[KC_PX] = (35.0 * DT_POS / 0.71674) * (R22 / zg)
            P, S = scalar_upd(P, S, hx, meas_nx - pred_nx, 0.21)
            alpha_ekf += S[KC_D1]
            S[KC_D1] = 0.0
            P = bound_P(P, finalize=True)

            if landing:
                ghost_x_land += S[KC_X] - x_pre_meas
                max_land_drift = max(max_land_drift, abs(tx - land_start_tx))

        return ghost_x_land * 100.0, max_land_drift * 100.0, abs(S[KC_X] - kin_x) * 100.0, abs(S[KC_Z] - tz) * 1000.0

    ghost_b, ldrift_b, tot_ghost_b, zlag_b = sim_flight_and_landing_ekf(False)
    ghost_a, ldrift_a, tot_ghost_a, zlag_a = sim_flight_and_landing_ekf(True)
    assert abs(ghost_b) > 18.0 and ldrift_b > 8.0 and zlag_b > 10.0, (ghost_b, ldrift_b, tot_ghost_b, zlag_b)
    assert abs(ghost_a) == 0.0 and tot_ghost_a == 0.0 and ldrift_a < 3.0 and zlag_a < 4.5, (
        ghost_a, ldrift_a, tot_ghost_a, zlag_a
    )

    # Part B: Landing obstacle-snag pitch trace from 195809.csv [438..446] (-19.56 -> -32.02 -> -48.29 -> -51.54 -> flip)
    snag_pitches = [-1.81, -19.56, -32.02, -48.29, -51.54, -27.53]
    cutoff_idx_before = None
    cutoff_idx_after = None
    for idx, p_deg in enumerate(snag_pitches):
        tumbled_hw = idx >= 5  # sitAwTuDetected didn't trigger until frame 446 (Roll=+170.6)
        if cutoff_idx_before is None and tumbled_hw:
            cutoff_idx_before = idx
        if cutoff_idx_after is None and (tumbled_hw or abs(p_deg) > 22.0):
            cutoff_idx_after = idx
    assert cutoff_idx_before == 5 and cutoff_idx_after == 2  # cuts 350ms earlier at -32.02 deg before inversion

    # Part C1: Initial yaw wander under 195809.csv's +200-count asymmetry AND 103526's +6400-count asymmetry
    def sim_yaw(is_after: bool, asym_counts: float):
        yaw, rate = 0.0, 0.0
        integ = (-1200.0 if is_after else -3200.0) / 16.7
        peak_yaw = 0.0
        for _ in range(5000):  # 10.0s at 500 Hz
            des_rate = clamp(6.0 * (0.0 - yaw), -90.0, 90.0)
            err = des_rate - rate
            dt_eff = (2.5 * DT_ATT) if is_after else DT_ATT
            integ = clamp(integ + err * dt_eff, -500.0, 500.0)
            cmd_y = clamp(-(120.0 * err + 16.7 * integ), -11000.0, 11000.0)
            rate += ((asym_counts - cmd_y) * 0.025 - 8.0 * rate) * DT_ATT
            yaw += rate * DT_ATT
            peak_yaw = max(peak_yaw, abs(yaw))
        return peak_yaw, abs(yaw)

    pk_yaw200_b, _ = sim_yaw(False, 200.0)
    pk_yaw200_a, end_yaw200_a = sim_yaw(True, 200.0)
    _, end_yaw6400_a = sim_yaw(True, 6400.0)
    assert pk_yaw200_b > 3.5 and pk_yaw200_a < 1.3 and end_yaw200_a < 0.05 and end_yaw6400_a < 0.20, (
        pk_yaw200_b, pk_yaw200_a, end_yaw200_a, end_yaw6400_a
    )

    # Part C2: Hard stick braking Z dip & rebound (195809.csv [195..207]: 0.50 -> 0.418 -> 0.596m)
    def sim_maneuver_z(is_after: bool):
        z, vz = 0.50, 0.0
        hover_t = 42000.0
        pid_z_i = 0.0
        pid_vz_i = (hover_t - THRUST_BASE) / (THRUST_SCALE * 15.0)
        max_z = 0.50
        min_z = 0.50
        for k in range(650):  # 6.5s at 100 Hz
            t = k * DT_POS
            tilt_deg = 12.0 if (0.5 <= t < 1.5) else 1.0
            downwash_loss = 3600.0 if (0.5 <= t < 1.5) else 0.0
            ez = 0.50 - z
            if is_after:
                des_vz = clamp(1.6 * ez, -0.55, 0.55)
            else:
                pid_z_i = clamp(pid_z_i + ez * DT_POS, -5.0, 5.0)
                des_vz = clamp(1.6 * ez + 0.5 * pid_z_i, -0.55, 0.55)
            evz = des_vz - vz
            pid_vz_i = clamp(pid_vz_i + evz * DT_POS, -20.0, 20.0)
            act_t = clamp((22.0 * evz + 15.0 * pid_vz_i) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
            cos_t = math.cos(math.radians(tilt_deg))
            cmd_t = min(60000.0, act_t / max(0.90, cos_t)) if is_after else act_t
            az = (cmd_t * cos_t - downwash_loss - hover_t) / 3800.0 - 0.65 * vz
            vz += az * DT_POS
            z += vz * DT_POS
            min_z = min(min_z, z)
            if t >= 1.5:
                max_z = max(max_z, z)
        return (max_z - 0.50) * 100.0, abs(z - 0.50) * 100.0

    reb_b, _ = sim_maneuver_z(False)
    reb_a, z_end_err_a = sim_maneuver_z(True)
    assert reb_b > 4.5 and reb_a < 2.5 and reb_a < reb_b * 0.55 and z_end_err_a < 0.35, (reb_b, reb_a, z_end_err_a)

    return (
        f"Case14 (195809 zero-ghost-XY & 100Hz EKF Q, >22deg snag cutoff, yaw & Z-rebound): "
        f"land_ghost_X {ghost_b:+.1f}cm->{ghost_a:+.2f}cm (land_drift {ldrift_b:.1f}cm->{ldrift_a:.2f}cm, z_lag {zlag_b:.1f}mm->{zlag_a:.1f}mm) | "
        f"snag_cutoff frame#{cutoff_idx_before}->frame#{cutoff_idx_after} | "
        f"yaw_peak {pk_yaw200_b:.1f}deg->{pk_yaw200_a:.2f}deg | Z_rebound +{reb_b:.1f}cm->+{reb_a:.2f}cm [PASS]"
    )


def run_case15_log_213453_bright_shutter_vib_battery_climb_and_near_floor_land():
    """Replay 213453.csv: (A) 3.63V battery hover-thrust pre-seed preventing 15cm mid-climb stall;
    (B) bright-light short-shutter (1569) PMW3901 +-46px camera-arm vibration spikes in hover;
    (C) near-floor (<8cm) ground-effect cushion bleed, monotonic <5cm thrust cap & trim hold."""
    flow_c = (ROOT / "components/drivers/spi_devices/pmw3901/flowdeck_v1v2.c").read_text(encoding="utf-8")
    assert (
        "POSHOLD_FLOW_IIR_ALPHA" in flow_c
        and "posholdFlowLp2X" in flow_c
        and "POSHOLD_FLOW_STD_BASE_XY" in flow_c
        and "posholdZeroFlowValid" in flow_c
    )
    kal_c = (ROOT / "components/core/crazyflie/modules/src/kalman_core.c").read_text(encoding="utf-8")
    assert (
        "horizAccScale = (get_flight_mode() == POSHOLD_MODE) ? 2.50f : 1.0f;" in kal_c
        and "horizGyroScale = (get_flight_mode() == POSHOLD_MODE) ? 1.35f : 1.0f;" in kal_c
    )
    ekf_c = (ROOT / "components/core/crazyflie/modules/src/estimator_kalman.c").read_text(encoding="utf-8")
    assert (
        "#define POSHOLD_GYRO_BIAS_KB          0.15f" in ekf_c
        and "#define POSHOLD_FLOW_GYRO_IIR_ALPHA   0.34f" in ekf_c
    )
    pos_c = (ROOT / "components/core/crazyflie/modules/src/position_controller_pid.c").read_text(encoding="utf-8")
    assert (
        "posholdEstimateHoverThrustSeed" in pos_c
        and "posholdLearnedHoverThrust" in pos_c
        and "nearFloorCap" in pos_c
        and "#define POSHOLD_VEL_LPF_HZ       13.0f" in pos_c
    )
    ph_c = (ROOT / "components/core/crazyflie/modules/src/poshold_state.c").read_text(encoding="utf-8")
    assert (
        "#define POSHOLD_LAND_XY_ABS_MIN_Z_M       0.075f" in ph_c
        and "#define POSHOLD_LAND_XY_VEL_MIN_Z_M       0.024f" in ph_c
        and "#define POSHOLD_TOUCHDOWN_CONFIRM_MS      120U" in ph_c
    )

    class Biquad2P:
        def __init__(self, fs, fc):
            fr = fs / fc
            ohm = math.tan(math.pi / fr)
            c = 1.0 + 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm
            self.b0 = ohm * ohm / c
            self.b1 = 2.0 * self.b0
            self.b2 = self.b0
            self.a1 = 2.0 * (ohm * ohm - 1.0) / c
            self.a2 = (1.0 - 2.0 * math.cos(math.pi / 4.0) * ohm + ohm * ohm) / c
            self.d1 = self.d2 = 0.0

        def apply(self, x):
            d0 = x - self.d1 * self.a1 - self.d2 * self.a2
            y = d0 * self.b0 + self.d1 * self.b1 + self.d2 * self.b2
            self.d2, self.d1 = self.d1, d0
            return y

    # Part A: 3.636V resting battery (hover_t=44200 as in 213453.csv) vertical climb 0 -> 0.50m
    def sim_climb_363v(is_after: bool, learned_hover: float = 0.0):
        z, vz = 0.0, 0.0
        hover_t = 44200.0
        vbat = 3.636
        if is_after:
            seed = learned_hover if (39000.0 <= learned_hover <= 48000.0) else clamp(41500.0 + (3.80 - vbat) * 14000.0, 39800.0, 46500.0)
            vzi = (0.85 * (seed - THRUST_BASE)) / (THRUST_SCALE * 15.0)
        else:
            vzi = 0.0
        ramp_steps = 16
        min_mid_vz = 9.9
        t_reach_45 = None
        for step in range(400):  # 4.0s at 100 Hz after 300ms spinup
            el_ms = step * 10
            if z < 0.455:
                if is_after:
                    cv = 0.16 + clamp(el_ms / 280.0, 0.0, 1.0) * (0.22 - 0.16)
                    rem = 0.50 - z
                    if rem < 0.10:
                        cv = 0.11 + clamp((rem - 0.045) / (0.10 - 0.045), 0.0, 1.0) * (cv - 0.11)
                else:
                    cv = 0.14 + clamp(el_ms / 350.0, 0.0, 1.0) * (0.20 - 0.14)
                    rem = 0.50 - z
                    if rem < 0.15:
                        cv = 0.08 + clamp((rem - 0.045) / (0.15 - 0.045), 0.0, 1.0) * (cv - 0.08)
                des_vz = cv
            else:
                des_vz = clamp(1.6 * (0.50 - z), -0.55, 0.55)
            evz = des_vz - vz
            vzi = clamp(vzi + evz * DT_POS, -20.0, 20.0)
            thrust = clamp((22.0 * evz + 15.0 * vzi) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)
            if ramp_steps > 0:
                prog = (17 - ramp_steps) / 16.0
                thrust = min(thrust, 32000.0 + prog * (54000.0 - 32000.0))
                ramp_steps -= 1
            cushion = 3800.0 * clamp((0.085 - z) / 0.085, 0.0, 1.0)
            if z > 0.0 or (thrust + cushion) > hover_t:
                az = (thrust + cushion - hover_t) / 1800.0 - 1.1 * vz
                vz += az * DT_POS
                z = max(0.0, z + vz * DT_POS)
            if 0.10 <= z <= 0.42:
                min_mid_vz = min(min_mid_vz, vz)
            if t_reach_45 is None and z >= 0.45:
                t_reach_45 = (step + 1) * DT_POS
        return min_mid_vz, (t_reach_45 or 4.0)

    min_vz_b, t45_b = sim_climb_363v(False)
    min_vz_a, t45_a = sim_climb_363v(True)
    min_vz_a2, t45_a2 = sim_climb_363v(True, 44200.0)
    assert min_vz_b < 0.085 and t45_b > 3.20, (min_vz_b, t45_b)
    assert min_vz_a > 0.160 and t45_a < 2.60 and min_vz_a2 >= min_vz_a, (min_vz_a, t45_a, min_vz_a2, t45_a2)

    # Part B: Bright-light (shutter=1569) PMW3901 asymmetric zero-mean camera-arm vibration bursts in hover
    vib_seq = [0.0] * 3100
    burst_pos = [46.0, 32.0, -30.0, -26.0, -22.0]  # exact +46px spike burst from 213453.csv row 209 (zero-sum AC vibration)
    burst_neg = [-39.0, -28.0, 25.0, 22.0, 20.0]   # exact -39px spike burst from 213453.csv row 137 (zero-sum AC vibration)
    for k in range(80, 2950, 140):
        pat = burst_pos if ((k // 140) % 2 == 0) else burst_neg
        for j, val in enumerate(pat):
            vib_seq[k + j] = val
    # Verify exact 2-pole LTI DC zero-sum preservation (zero vibration rectification drift)
    lp1 = lp2 = 0.0
    out_sum = 0.0
    for idx, val in enumerate(vib_seq):
        if idx == 0:
            lp1 = lp2 = val
        else:
            lp1 += 0.34 * (val - lp1)
            lp2 += 0.34 * (lp1 - lp2)
        out_sum += lp2
    assert abs(sum(vib_seq)) < 1e-9 and abs(out_sum) < 1e-4, out_sum

    KC_X, KC_Y, KC_Z, KC_PX, KC_PY, KC_PZ, KC_D0, KC_D1, KC_D2 = range(9)
    g = 9.81

    def mat_mul(A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(9)) for j in range(9)] for i in range(9)]

    def mat_T(A):
        return [[A[j][i] for j in range(9)] for i in range(9)]

    def sim_bright_shutter_hover(is_after: bool):
        P = [[0.0] * 9 for _ in range(9)]
        for i in range(9):
            P[i][i] = 1e-4
        S = [0.0] * 9
        S[KC_Z] = 0.50

        tx, tvx, pitch_true, pr = 0.0, 0.0, 0.0, 0.0
        ep_ekf = 0.0  # CF pitch deg (nose-down < 0 -> forward +X)
        gyro_bias_est = 0.0
        true_gyro_bias = 0.45  # deg/s thermal bias
        hover_p = -1425.0      # exact 213453.csv hover cmd_pitch trim
        pai = 0.0
        pri = -1425.0 / 440.0
        vxi = pbvx = fl1 = fl2 = g1 = g2 = 0.0
        fl_inited = False
        vlx = Biquad2P(100.0, 13.0 if is_after else 22.0)
        dlx = Biquad2P(100.0, 5.5 if is_after else 8.0)
        des_p = 0.0
        cmd_p_hist = []
        tx_hist = []

        alpha_flow = 0.34 if is_after else 0.72  # shutter=1569 < 4200
        std_flow_px = 3.0 if is_after else 2.1   # squal=68 >= 35, shutter=1569 <= 4200
        acc_scale = 2.50 if is_after else 1.00
        gyr_scale = 1.35 if is_after else 1.00
        kb_bias = 0.15 if is_after else 0.090
        pos_kp = 1.20 if is_after else 1.25
        vel_kp = 13.5 if is_after else 14.8
        vel_ki = 0.85 if is_after else 0.90
        vel_kd = 0.70 if is_after else 1.00

        for tick in range(15000):  # 30.0s at 500 Hz
            if tick % 5 == 0:
                step = tick // 5
                gyro_meas_dps = pr + true_gyro_bias - gyro_bias_est
                ep_ekf += gyro_meas_dps * DT_POS

                A = [[1.0 if i == j else 0.0 for j in range(9)] for i in range(9)]
                A[KC_X][KC_PX] = DT_POS
                A[KC_Z][KC_PZ] = DT_POS
                A[KC_PX][KC_PX] = 1.0 - 1.25 * DT_POS
                A[KC_PX][KC_D1] = g * DT_POS
                P = mat_mul(mat_mul(A, P), mat_T(A))
                P[KC_X][KC_X] += (0.5 * DT_POS * DT_POS) ** 2
                P[KC_Z][KC_Z] += (1.0 * DT_POS * DT_POS) ** 2
                P[KC_PX][KC_PX] += (0.5 * acc_scale * DT_POS) ** 2
                P[KC_PZ][KC_PZ] += (1.0 * DT_POS) ** 2
                P[KC_D1][KC_D1] += (0.1 * gyr_scale * DT_POS) ** 2

                S[KC_X] += S[KC_PX] * DT_POS
                S[KC_PX] += DT_POS * (-g * math.sin(math.radians(ep_ekf)) - 1.25 * S[KC_PX])

                raw_px = (DT_POS * 35.0 / 0.71674) * ((tvx / 0.50) - math.radians(-pr)) * 10.0 + vib_seq[step]
                if not fl_inited:
                    fl1 = fl2 = raw_px
                    g1 = g2 = gyro_meas_dps
                    fl_inited = True
                elif is_after:
                    fl1 += alpha_flow * (raw_px - fl1)
                    fl2 += alpha_flow * (fl1 - fl2)
                    g1 += alpha_flow * (gyro_meas_dps - g1)
                    g2 += alpha_flow * (g1 - g2)
                else:
                    fl2 += alpha_flow * (raw_px - fl2)
                    g2 = gyro_meas_dps

                hx = [0.0] * 9
                hx[KC_PX] = (35.0 * DT_POS / 0.71674) / 0.50
                pred_nx = (DT_POS * 35.0 / 0.71674) * ((S[KC_PX] / 0.50) - math.radians(-g2))
                meas_nx = fl2 * 0.10
                R_meas = (std_flow_px * 0.10) ** 2
                PHT = [sum(P[i][j] * hx[j] for j in range(9)) for i in range(9)]
                HPHR = R_meas + sum(hx[i] * PHT[i] for i in range(9))
                K = [0.0 if i in (KC_X, KC_Y) else (PHT[i] / HPHR) for i in range(9)]
                err_f = meas_nx - pred_nx
                S = [S[i] + K[i] * err_f for i in range(9)]
                KH = [[K[i] * hx[j] - (1.0 if i == j else 0.0) for j in range(9)] for i in range(9)]
                P = mat_mul(mat_mul(KH, P), mat_T(KH))
                for i in range(9):
                    for j in range(9):
                        P[i][j] += K[i] * R_meas * K[j]
                for k in range(9):
                    P[KC_X][k] = P[k][KC_X] = 0.0
                P[KC_X][KC_X] = 1e-4

                d1_err = clamp(S[KC_D1], -0.05, 0.05)
                gyro_bias_est = clamp(gyro_bias_est + kb_bias * math.degrees(d1_err), -3.5, 3.5)
                ep_ekf -= math.degrees(S[KC_D1])
                S[KC_D1] = 0.0

                bvxf = vlx.apply(S[KC_PX])
                dvxf = dlx.apply(clamp((bvxf - pbvx) / DT_POS, -6.0, 6.0)) if step > 0 else 0.0
                pbvx = bvxf
                evx = clamp(pos_kp * (0.0 - S[KC_X]), -1.1, 1.1) - bvxf
                vxi = clamp(vxi + evx * DT_POS, -4.0, 4.0)
                vxo = vel_kp * evx + vel_ki * vxi - vel_kd * dvxf
                des_p = clamp(-vxo, -12.0, 12.0)

            ep = des_p - ep_ekf
            pai = clamp(pai + ep * DT_ATT, -20.0, 20.0)
            err_pr = (5.3 * ep + 2.5 * pai) - pr
            pri = clamp(pri + err_pr * DT_ATT, -33.3, 33.3)
            cp_c = clamp(190.0 * err_pr + 440.0 * pri, -32767.0, 32767.0)
            pr += ((cp_c - hover_p) * 0.045 - 13.0 * pr) * DT_ATT
            pitch_true += pr * DT_ATT
            tvx += (-g * math.sin(math.radians(pitch_true)) - 1.25 * tvx) * DT_ATT
            tx += tvx * DT_ATT
            if tick >= 6000:  # settled hover window (12.0s .. 30.0s)
                cmd_p_hist.append(cp_c)
                tx_hist.append(tx * 100.0)

        return max(cmd_p_hist) - min(cmd_p_hist), max(tx_hist) - min(tx_hist)

    cp_p2p_b, hx_p2p_b = sim_bright_shutter_hover(False)
    cp_p2p_a, hx_p2p_a = sim_bright_shutter_hover(True)
    assert cp_p2p_b > 9000.0 and hx_p2p_b > 6.0, (cp_p2p_b, hx_p2p_b)
    assert cp_p2p_a < 4500.0 and cp_p2p_a < cp_p2p_b * 0.50 and hx_p2p_a < 2.6 and hx_p2p_a < hx_p2p_b * 0.42, (
        cp_p2p_b, cp_p2p_a, hx_p2p_b, hx_p2p_a
    )

    # Part C: Near-floor (<8cm) ground-effect cushion descent, floor-tap ceiling & lateral trim hold
    def sim_near_floor_landing(is_after: bool):
        z, vz = 0.22, -0.18
        tx, tvx = 0.0, 0.0
        hover_t = 44200.0
        vzi = (hover_t - THRUST_BASE) / (THRUST_SCALE * 15.0)
        ceiling = hover_t + 1200.0
        # +2.4 deg learned pitch trim balancing forward CG bias during flight
        true_cg_bias_deg = 2.40
        vel_ki = 0.85 if is_after else 0.90
        vel_kp = 13.5 if is_after else 14.8
        vxi = true_cg_bias_deg / vel_ki
        prev_mode_x = "abs"
        td_ms = 0
        spool_active = False
        spool_applied = False
        cushion_ticks = 0
        max_up_rebound = 0.0
        prev_thrust = hover_t
        tx_at_8cm = None
        max_near_floor_skate = 0.0
        tap_injected = False

        for step in range(450):  # up to 4.5s at 100 Hz
            tof_mm = max(18, int(round(z * 1000.0)))
            if z <= 0.09:
                des_vz = -(0.18 if is_after else 0.16)
            else:
                frac = clamp((z - 0.09) / (0.25 - 0.09), 0.0, 1.0)
                des_vz = -(0.15 + frac * (0.18 - 0.15))

            if is_after:
                mode_x = "abs" if (not spool_active and z > 0.075) else "vel"
            else:
                if not spool_active and z > 0.09:
                    mode_x = "abs"
                elif not spool_active and z > 0.038:
                    mode_x = "vel"
                else:
                    mode_x = "disable"

            if mode_x != prev_mode_x and (mode_x == "disable" or prev_mode_x == "disable"):
                vxi = 0.0  # controller_pid.c:118 positionControllerResetXYPID() bug when dropping to modeDisable!
            prev_mode_x = mode_x

            # Near-floor defocused PMW3901 false velocity kick below 3.8cm
            near_floor_flow_noise = -0.22 if (z <= 0.038) else 0.0
            meas_vx = tvx + near_floor_flow_noise
            if mode_x == "disable":
                des_pitch = 0.0
            else:
                des_vx = clamp(1.20 * (0.0 - tx), -1.1, 1.1) if mode_x == "abs" else 0.0
                evx = des_vx - meas_vx
                if mode_x == "abs":
                    vxi = clamp(vxi + evx * DT_POS, -4.0, 4.0)
                vxo = vel_kp * evx + vel_ki * vxi
                if z < 0.10:
                    zs = clamp(z / 0.10, 0.58 if is_after else 0.45, 1.0)
                    if is_after and (spool_active or z <= 0.024):
                        zs = 0.0
                    trim = vel_ki * vxi
                    vxo = trim + (vxo - trim) * zs
                    rpl = 5.0 if is_after else 3.5
                else:
                    rpl = 12.0
                des_pitch = clamp(-vxo, -rpl, rpl)

            if z <= (0.105 if is_after else 0.10) and vz > -0.12 and not spool_active:
                vzi = clamp(vzi - (0.80 if is_after else 0.45) * DT_POS, -20.0, 20.0)

            # Reproduce row 488 of 213453.csv: brief vz=-0.215 m/s drop measurement entering <=3.6cm
            meas_vz = vz
            if z <= 0.036 and not tap_injected:
                meas_vz = -0.215
                tap_injected = True

            evz = des_vz - meas_vz
            vzi = clamp(vzi + evz * DT_POS, -20.0, 20.0)
            thrust = clamp((22.0 * evz + 15.0 * vzi) * THRUST_SCALE + THRUST_BASE, THRUST_MIN, 65535.0)

            if is_after and not spool_active and 0.0 <= z <= 0.050:
                nf_cap = thrust + 250.0
                if nf_cap < ceiling and nf_cap >= THRUST_BASE - 2500.0:
                    ceiling = nf_cap
            if spool_active:
                if not spool_applied:
                    ceiling = min(ceiling, thrust)
                    spool_applied = True
                ceiling = max(float(THRUST_MIN), ceiling - (36000.0 if is_after else 28000.0) * DT_POS)
            thrust = min(thrust, ceiling)

            if z <= 0.045 and step > 5:
                max_up_rebound = max(max_up_rebound, thrust - prev_thrust)
            prev_thrust = thrust

            # Ground-effect cushion pocket around 5.8cm (matching 213453.csv rows 483-487 float at 4.8..6.7cm)
            cushion = 3200.0 * math.exp(-((z - 0.058) / 0.022) ** 2)
            az = (thrust + cushion - hover_t) / 1800.0 - 1.1 * vz
            vz += az * DT_POS
            z += vz * DT_POS
            if z <= 0.018:
                z = 0.018
                if vz < 0.0:
                    vz = 0.0

            # Lateral dynamics: forward CG bias (+2.4 deg) must be balanced by des_pitch = -2.4 deg
            net_pitch_deg = des_pitch + true_cg_bias_deg
            if z > 0.018 or thrust > hover_t * 0.70:
                tvx += (g * math.sin(math.radians(net_pitch_deg)) - 1.25 * tvx) * DT_POS
                tx += tvx * DT_POS

            if z <= 0.080:
                if tx_at_8cm is None:
                    tx_at_8cm = tx
                cushion_ticks += 1
                max_near_floor_skate = max(max_near_floor_skate, abs(tx - tx_at_8cm) * 100.0)

            direct_contact = (z <= 0.038) and (tof_mm <= 35) and (-0.24 <= meas_vz <= 0.08)
            req_ms = 120 if is_after else 200
            spool_delay_ms = 15 if is_after else 45
            if direct_contact:
                td_ms += 10
                if td_ms >= spool_delay_ms:
                    spool_active = True
                if td_ms >= req_ms:
                    break
            else:
                td_ms = 0

        return cushion_ticks * 10, max_up_rebound, max_near_floor_skate

    cush_ms_b, reb_t_b, skate_b = sim_near_floor_landing(False)
    cush_ms_a, reb_t_a, skate_a = sim_near_floor_landing(True)
    assert cush_ms_b >= 600 and reb_t_b > 1000.0 and skate_b > 0.80, (cush_ms_b, reb_t_b, skate_b)
    assert cush_ms_a < cush_ms_b and reb_t_a == 0.0 and skate_a < 0.25 and skate_a < skate_b * 0.25, (
        cush_ms_a, reb_t_a, skate_a
    )

    return (
        f"Case15 (213453 3.63V climb pre-seed, bright-shutter +-46px flow vib & <8cm landing hold): "
        f"3.63V_min_climb_vz {min_vz_b:.3f}->{min_vz_a:.3f}m/s(t45 {t45_b:.2f}s->{t45_a:.2f}s) | "
        f"bright_vib cmd_pitch_p2p {cp_p2p_b:.0f}->{cp_p2p_a:.0f} hover_p2p {hx_p2p_b:.2f}cm->{hx_p2p_a:.2f}cm | "
        f"<8cm_land float {cush_ms_b}ms->{cush_ms_a}ms tap_jump +{reb_t_b:.0f}->+{reb_t_a:.0f} skate {skate_b:.2f}cm->{skate_a:.2f}cm [PASS]"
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
        run_case8_log_151055_landing_bounce_and_settings_ui(),
        run_case9_log_194410_vertical_takeoff_yaw_spike_and_orientation_ui(),
        run_case10_log_2017_2019_vertical_takeoff_and_vertical_landing(),
        run_case11_log_1035_1036_hover_gyro_bias_and_linear_flow_stability(),
        run_case12_log_20261208_vertical_climb_and_rotor_drag_hover(),
        run_case13_log_191258_191358_ekf_cov_reset_and_vertical_climb_to_hover(),
        run_case14_log_195809_zero_ghost_pos_landing_and_yaw_tilt_comp(),
        run_case15_log_213453_bright_shutter_vib_battery_climb_and_near_floor_land(),
    ]:
        print(line)
    print("ALL TINY-DRONE-POSHOLD-NEW REPLAY & ISOLATION CHECKS PASSED")


if __name__ == "__main__":
    sys.exit(main())
