use std::path::Path;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::default_config;
use crate::control_loop::{compute_gravity_ff, CommandRefreshLoop};
use crate::dynamics::{GravityCompConfig, GravityCompensator};
use crate::error::{ArxError, Result};
use crate::gripper::{GraspResult, GripperController};
use crate::gripper_motion::GripperMotion;
use crate::hardware::ArxMCanArm;
use crate::trajectory::convergence::{max_abs_joint_delta, StallWatch};
use crate::trajectory::governor::{ReferenceGovernor, DEFAULT_TORQUE_MARGIN};
use crate::trajectory::{build_trajectory_limits_from_vlim, needs_trajectory};
use crate::types::{ArxMCanState, MotorDiagnostic, VlimInput};
use crate::utils::gripper::validate_gripper_value;
use crate::utils::speed_mapping::{
    advance_gripper_close_reference, gripper_close_velocity_rad_s, speed_to_vlim_rad_s,
};

pub const NUM_ARM_JOINTS: usize = 6;
pub const DEFAULT_PORT: &str = "/dev/ttyACM0";
pub const DEFAULT_BAUD: u32 = 1_000_000;
pub const DEFAULT_CONTROL_HZ: f64 = 100.0;
pub const DEFAULT_MIT_CONTROL_HZ: f64 = 400.0;
pub const DEFAULT_ARM_CONTROL_MODE: &str = "mit";
pub const DEFAULT_MAX_JOINT_VEL_RAD_S: f64 = 3.0;
pub const DEFAULT_JOINT_SPEED: f64 = 400.0;
pub const DEFAULT_GRIPPER_SPEED: f64 = 100.0;
pub const DEFAULT_GRIPPER_WAIT_TOLERANCE: f64 = 20.0;
pub const DEFAULT_GRIPPER_WAIT_TIMEOUT_SEC: f64 = 5.0;
pub const DEFAULT_WAIT_TOLERANCE_RAD: f64 = 0.02;
pub const DEFAULT_WAIT_TIMEOUT_SEC: f64 = 7.5;
pub const HOME_JOINTS: [f64; NUM_ARM_JOINTS] = [0.0; NUM_ARM_JOINTS];

/// MIT frames sent immediately after enable, before the refresh thread's first tick.
const STARTUP_BURST_FRAMES: u32 = 8;
const STARTUP_BURST_PERIOD: Duration = Duration::from_millis(2);

fn arm_max_vlim_rad_s(arm: &ArxMCanArm) -> f64 {
    arm.config()
        .arm_joints
        .iter()
        .filter_map(|joint| (joint.pv_vlim > 0.0).then_some(joint.pv_vlim))
        .reduce(f64::min)
        .unwrap_or(DEFAULT_MAX_JOINT_VEL_RAD_S)
}

fn normalize_mode(mode: &str) -> String {
    mode.trim().to_ascii_lowercase().replace('_', "")
}

fn lock_arm(arm: &Arc<Mutex<ArxMCanArm>>) -> Result<std::sync::MutexGuard<'_, ArxMCanArm>> {
    arm.lock()
        .map_err(|_| ArxError::Runtime("arm mutex poisoned".into()))
}

/// Wait without retaining the arm mutex between polls.
///
/// The MIT refresh thread needs this same mutex on every control tick.
/// Wait for both position and velocity to settle. Position alone can enter the
/// tolerance while the arm is still moving, which makes the next target start
/// with residual momentum.
fn wait_until_at_target(
    arm: &Arc<Mutex<ArxMCanArm>>,
    target: &[f64],
    tolerance: f64,
    timeout: f64,
    poll_interval: f64,
) -> Result<bool> {
    let deadline = Instant::now() + Duration::from_secs_f64(timeout.max(0.0));
    let pause = Duration::from_secs_f64(poll_interval.max(0.001));
    let mut stall = StallWatch::arm_blocked();
    let mut prev: Option<(Vec<f64>, Instant)> = None;
    let mut settled_since: Option<Instant> = None;
    while Instant::now() < deadline {
        let now = Instant::now();
        let measured = {
            let guard = lock_arm(arm)?;
            let state = guard.read_state(false)?;
            if state.arm.positions.len() < target.len() || state.arm.velocities.len() < target.len()
            {
                None
            } else {
                Some((
                    state.arm.positions[..target.len()].to_vec(),
                    state.arm.velocities[..target.len()].to_vec(),
                ))
            }
        };
        if let Some((q, velocities)) = measured {
            let err = max_abs_joint_delta(&q, target);
            let speed = velocities.iter().map(|v| v.abs()).fold(0.0, f64::max);
            if err <= tolerance && speed <= 0.02 {
                let start = settled_since.get_or_insert(now);
                if now.duration_since(*start).as_secs_f64() >= 0.05 {
                    return Ok(true);
                }
            } else {
                settled_since = None;
            }
            if let Some((prev_q, prev_t)) = prev.as_ref() {
                let dt = now.saturating_duration_since(*prev_t).as_secs_f64();
                let measured_speed = max_abs_joint_delta(&q, prev_q) / dt.max(1e-3);
                if stall.observe(err, measured_speed, now) {
                    return Ok(false);
                }
            }
            prev = Some((q, now));
        }
        thread::sleep(pause);
    }
    Ok(false)
}

pub struct ArxMCanRobot {
    control_hz: f64,
    wait_tolerance_rad: f64,
    wait_timeout_sec: f64,
    arm_control_mode: String,
    arm: Arc<Mutex<ArxMCanArm>>,
    refresh: Option<CommandRefreshLoop>,
    gravity: Option<Arc<Mutex<GravityCompensator>>>,
    enabled: bool,
    max_joint_vel_rad_s: f64,
    mit_mode: bool,
    commanded_joints: Vec<f64>,
    command_vlim: f64,
    gripper: GripperController,
    gripper_open_motion: Option<GripperMotion>,
}

impl ArxMCanRobot {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        port: &str,
        baud: u32,
        control_hz: f64,
        max_joint_vel_rad_s: Option<f64>,
        wait_tolerance_rad: f64,
        wait_timeout_sec: f64,
        auto_enable: bool,
        preserve_enable_state: bool,
        arm_control_mode: Option<&str>,
        hw_yaml: Option<&Path>,
        gravity_config: Option<GravityCompConfig>,
    ) -> Result<Self> {
        let mode = arm_control_mode.unwrap_or(DEFAULT_ARM_CONTROL_MODE);
        let mut gravity_cfg = gravity_config.unwrap_or_default();
        let mit_mode = normalize_mode(mode) == "mit";
        if gravity_cfg.enabled && !mit_mode {
            return Err(ArxError::InvalidArgument(
                "gravity feedforward requires arm_control_mode='mit'".into(),
            ));
        }
        let effective_hz = control_hz.max(DEFAULT_MIT_CONTROL_HZ);

        let mut arm = ArxMCanArm::new(
            default_config(Some(port), Some(baud), effective_hz, mode, hw_yaml)?,
            true,
        )?;
        arm.connect()?;

        let max_joint_vel_rad_s = max_joint_vel_rad_s
            .filter(|value| *value > 0.0)
            .unwrap_or_else(|| arm_max_vlim_rad_s(&arm));
        let arm = Arc::new(Mutex::new(arm));
        let q0 = read_joint_feedback(&arm)?;
        let control_hz = effective_hz.max(1.0);

        let gravity = if gravity_cfg.enabled {
            gravity_cfg.enabled = true;
            Some(Arc::new(Mutex::new(GravityCompensator::from_config(
                &gravity_cfg,
                NUM_ARM_JOINTS,
            )?)))
        } else {
            None
        };

        let mut robot = Self {
            control_hz,
            wait_tolerance_rad,
            wait_timeout_sec,
            arm_control_mode: mode.to_string(),
            arm: arm.clone(),
            refresh: None,
            gravity,
            enabled: false,
            max_joint_vel_rad_s,
            mit_mode,
            commanded_joints: q0.clone(),
            command_vlim: 0.0,
            gripper: GripperController::default(),
            gripper_open_motion: None,
        };

        if preserve_enable_state || auto_enable {
            let preserve = preserve_enable_state || {
                lock_arm(&robot.arm)?
                    .detect_hardware_preserve(mode)
                    .unwrap_or(false)
            };

            // Adopt software enabled state before MIT sends (prewarm uses require_enabled).
            if lock_arm(&robot.arm)?.hardware_all_enabled()? {
                lock_arm(&robot.arm)?.adopt_enabled(true);
            }

            robot.prewarm_if_enabled()?;

            {
                let mut guard = lock_arm(&robot.arm)?;
                guard.prepare_for_control(Some(mode), preserve)?;
                if !guard.enabled() {
                    guard.enable_if_needed()?;
                }
                robot.enabled = guard.enabled();
            }

            if robot.enabled {
                robot.startup_mit_hold()?;
            }
        } else {
            lock_arm(&robot.arm)?.configure(None)?;
        }
        // auto_enable=false: leave hardware enable/mode unchanged (read-only / external control).

        Ok(robot)
    }

    pub fn arm_control_mode(&self) -> &str {
        &self.arm_control_mode
    }

    pub fn enabled(&self) -> bool {
        self.enabled
    }

    pub fn enable(&mut self) -> Result<()> {
        {
            let mut guard = lock_arm(&self.arm)?;
            guard.enable_if_needed()?;
            self.enabled = guard.enabled();
        }
        if self.enabled {
            self.startup_mit_hold()?;
        }
        Ok(())
    }

    pub fn disable(&mut self) -> Result<()> {
        self.cancel_gripper_open();
        self.pause_refresh_loop();
        lock_arm(&self.arm)?.disable()?;
        self.enabled = false;
        Ok(())
    }

    pub fn set_zero(&mut self) -> Result<()> {
        lock_arm(&self.arm)?.set_zero()
    }

    /// Read feedback and send once (arx_d_can_ref ``hold_current_position``).
    pub fn hold_current_position(&mut self) -> Result<Vec<f64>> {
        let joints = read_joint_feedback(&self.arm)?;
        self.send_joints_direct(&joints, 0.0)?;
        Ok(joints)
    }

    pub fn get_gripper_button_event(&self) -> Result<Option<u8>> {
        lock_arm(&self.arm)?.get_gripper_button_event()
    }

    pub fn get_robot_state_joint(&self) -> Result<Vec<f64>> {
        read_joint_feedback(&self.arm)
    }

    pub fn get_arm_state(&self, request_feedback: bool) -> Result<ArxMCanState> {
        lock_arm(&self.arm)?.read_state(request_feedback)
    }

    /// Gripper opening in user units (0=closed, 1000=open).
    pub fn get_gripper_value(&self, request_feedback: bool) -> Result<Option<f64>> {
        if let Some(motion) = &self.gripper_open_motion {
            motion.check()?;
        }
        lock_arm(&self.arm)?.get_gripper_value(request_feedback)
    }

    /// Guarded close at `speed` on the shared 0–400 scale.
    ///
    /// The position reference walks toward closed at that rate. A fixed target
    /// of 0 with the close gain would ignore the speed and snap shut.
    pub fn close_gripper(&mut self, speed: f64) -> Result<GraspResult> {
        self.cancel_gripper_open();
        self.gripper.validate()?;
        if !speed.is_finite() || speed <= 0.0 {
            return Err(ArxError::InvalidArgument(
                "gripper close speed must be positive".into(),
            ));
        }
        let (closed_motor, open_motor, vlim) = {
            let arm = lock_arm(&self.arm)?;
            let cfg = arm.config();
            let vlim = cfg
                .gripper
                .as_ref()
                .map(|joint| joint.pv_vlim)
                .filter(|value| *value > 0.0)
                .unwrap_or(3.0);
            (cfg.gripper_closed_value, cfg.gripper_open_value, vlim)
        };
        let stroke = (open_motor - closed_motor).abs();
        let mut reference = self
            .get_gripper_value(true)?
            .ok_or_else(|| ArxError::Runtime("gripper feedback unavailable".into()))?;
        let start_position = reference;
        let user_per_s = if stroke < 1e-9 {
            0.0
        } else {
            speed_to_vlim_rad_s(speed, vlim) * 1000.0 / stroke
        };
        let timeout = Duration::from_secs_f64(
            (reference / user_per_s.max(1.0) + 4.0).clamp(15.0, 60.0),
        );
        let velocity = gripper_close_velocity_rad_s(speed, vlim, closed_motor, open_motor);
        let started = Instant::now();
        let mut last = Instant::now();
        let mut peak_temperature = f64::NAN;
        let mut contact_samples = 0_u8;
        while started.elapsed() < timeout {
            let dt = last.elapsed().as_secs_f64();
            last = Instant::now();
            reference = advance_gripper_close_reference(reference, speed, vlim, stroke, dt);
            self.set_gripper_mit(
                reference,
                velocity,
                self.gripper.kp_close,
                self.gripper.kd_close,
                0.0,
            )?;
            thread::sleep(Duration::from_millis(20));
            let diagnostics = self.get_motor_diagnostics(true)?;
            let temperature = GripperController::temperature(&diagnostics);
            peak_temperature = peak_temperature.max(temperature);
            if temperature.is_finite() && temperature >= self.gripper.thermal_limit_c {
                return Ok(GraspResult {
                    success: false,
                    contact_position: 0.0,
                    contact_torque_nm: 0.0,
                    hold_torque_nm: 0.0,
                    peak_temperature_c: peak_temperature,
                    reason: Some("thermal limit".into()),
                });
            }
            let Some(diagnostic) = GripperController::gripper_diagnostic(&diagnostics) else {
                continue;
            };
            let position = self
                .get_gripper_value(true)?
                .ok_or_else(|| ArxError::Runtime("gripper feedback unavailable".into()))?;
            let torque = diagnostic.torque.abs();
            // Motion torque while the fingers are still open is not a grasp.
            // Contact is a stall after the fingers have actually traveled inward.
            let traveled = start_position - position;
            let in_grasp = position > 20.0 && position <= 450.0 && traveled > 80.0;
            if torque >= self.gripper.contact_torque_nm && in_grasp {
                contact_samples += 1;
            } else {
                contact_samples = 0;
            }
            if contact_samples >= 5 {
                self.gripper.begin_hold(position);
                self.hold_gripper()?;
                return Ok(GraspResult {
                    success: true,
                    contact_position: position,
                    contact_torque_nm: torque,
                    hold_torque_nm: self.gripper.hold_torque_nm,
                    peak_temperature_c: peak_temperature,
                    reason: None,
                });
            }
        }
        Ok(GraspResult {
            success: false,
            contact_position: 0.0,
            contact_torque_nm: 0.0,
            hold_torque_nm: self.gripper.hold_torque_nm,
            peak_temperature_c: peak_temperature,
            reason: Some("no torque contact".into()),
        })
    }

    pub fn hold_gripper(&mut self) -> Result<()> {
        self.cancel_gripper_open();
        let position = match self.gripper.contact_position {
            Some(position) => position,
            None => self
                .get_gripper_value(true)?
                .ok_or_else(|| ArxError::Runtime("gripper feedback unavailable for hold".into()))?,
        };
        let diagnostics = self.get_motor_diagnostics(true)?;
        let temperature = GripperController::temperature(&diagnostics);
        if temperature.is_finite() && temperature >= self.gripper.thermal_limit_c {
            return Err(ArxError::Runtime("gripper thermal limit reached".into()));
        }
        let torque = GripperController::gripper_diagnostic(&diagnostics)
            .map_or(0.0, |diagnostic| diagnostic.torque.abs());
        let target = if self.gripper.contact_position.is_some() {
            self.gripper.hold_target(torque)
        } else {
            position
        };
        self.set_gripper_mit(target, 0.0, self.gripper.kp_hold, self.gripper.kd_hold, 0.0)
    }

    pub fn open_gripper(&mut self, target: f64) -> Result<()> {
        self.open_gripper_with_speed(target, DEFAULT_GRIPPER_SPEED, false, None, None)
            .map(|_| ())
    }

    fn cancel_gripper_open(&self) {
        if let Some(motion) = &self.gripper_open_motion {
            motion.cancel();
        }
    }

    /// Rate-limited opening on the same 0–400 scale as guarded closing.
    /// Nonblocking calls retarget a persistent Rust worker; blocking calls
    /// wait for both the reference and measured position to reach the goal.
    pub fn open_gripper_with_speed(
        &mut self,
        target: f64,
        speed: f64,
        wait: bool,
        tolerance: Option<f64>,
        timeout: Option<f64>,
    ) -> Result<bool> {
        if !target.is_finite() || !speed.is_finite() || speed <= 0.0 {
            return Err(ArxError::InvalidArgument(
                "gripper target must be finite and speed positive".into(),
            ));
        }
        if !self.enabled {
            return Err(ArxError::NotEnabled);
        }
        let target = target.clamp(0.0, 1000.0);
        let (initial, stroke, vlim, motor_direction) = {
            let arm = lock_arm(&self.arm)?;
            let cfg = arm.config();
            let span = cfg.gripper_open_value - cfg.gripper_closed_value;
            let initial = arm
                .get_gripper_value(true)?
                .ok_or_else(|| ArxError::Runtime("gripper feedback unavailable".into()))?;
            let vlim = cfg
                .gripper
                .as_ref()
                .map(|joint| joint.pv_vlim)
                .filter(|value| *value > 0.0)
                .unwrap_or(3.0);
            (initial, span.abs(), vlim, span.signum())
        };
        if stroke < 1e-9 {
            return Err(ArxError::InvalidArgument("invalid gripper stroke".into()));
        }
        let velocity = speed_to_vlim_rad_s(speed, vlim);
        let user_per_s = velocity * 1000.0 / stroke;
        let tolerance = tolerance.unwrap_or(DEFAULT_GRIPPER_WAIT_TOLERANCE);
        let timeout = timeout.unwrap_or(
            ((target - initial).abs() / user_per_s + 4.0).max(DEFAULT_GRIPPER_WAIT_TIMEOUT_SEC),
        );
        if !tolerance.is_finite() || tolerance < 0.0 || !timeout.is_finite() || timeout < 0.0 {
            return Err(ArxError::InvalidArgument(
                "invalid gripper wait tolerance or timeout".into(),
            ));
        }
        self.gripper.clear_hold();
        if self.gripper_open_motion.is_none() {
            let arm = self.arm.clone();
            let (kp, kd) = (self.gripper.kp_hold, self.gripper.kd_hold);
            self.gripper_open_motion = Some(GripperMotion::new(move |reference, velocity| {
                lock_arm(&arm)?.set_gripper_mit(reference, velocity, kp, kd, 0.0, true)
            })?);
        }
        self.gripper_open_motion.as_ref().unwrap().start(
            initial,
            target,
            user_per_s,
            velocity * motor_direction,
        );
        if !wait {
            return Ok(true);
        }
        let started = Instant::now();
        while started.elapsed().as_secs_f64() < timeout {
            let motion = self.gripper_open_motion.as_ref().unwrap();
            motion.check()?;
            if motion.reference_reached(target)
                && self
                    .get_gripper_value(true)?
                    .is_some_and(|position| (position - target).abs() <= tolerance)
            {
                return Ok(true);
            }
            thread::sleep(Duration::from_millis(20));
        }
        self.hold_gripper()?;
        Ok(false)
    }

    pub fn release_gripper(&mut self) -> Result<()> {
        self.gripper.clear_hold();
        self.open_gripper(1000.0)
    }

    fn set_gripper_mit(
        &mut self,
        value: f64,
        velocity: f64,
        kp: f64,
        kd: f64,
        tau_ff: f64,
    ) -> Result<()> {
        lock_arm(&self.arm)?.set_gripper_mit(value, velocity, kp, kd, tau_ff, self.enabled)
    }

    pub fn get_motor_diagnostics(&self, request_feedback: bool) -> Result<Vec<MotorDiagnostic>> {
        lock_arm(&self.arm)?.motor_diagnostics(request_feedback)
    }

    pub fn get_control_loop_stats(&self) -> (u64, u64) {
        self.refresh
            .as_ref()
            .map_or((0, 0), CommandRefreshLoop::stats)
    }

    pub fn get_cached_diagnostic_joints(&self) -> Vec<f64> {
        self.refresh.as_ref().map_or_else(Vec::new, CommandRefreshLoop::cached_joints)
    }

    pub fn get_control_diagnostic_stats(&self) -> (bool, Vec<f64>, Vec<f64>, f64, f64) {
        self.refresh.as_ref().map_or((false, vec![], vec![], 0.0, 0.0), CommandRefreshLoop::diagnostic_stats)
    }

    pub fn get_control_loop_timing_stats(&self) -> (u64, u64, u64) {
        self.refresh
            .as_ref()
            .map_or((0, 0, 0), CommandRefreshLoop::timing_stats)
    }

    pub fn get_arm_mit_gains(&self) -> Result<(Vec<f64>, Vec<f64>)> {
        lock_arm(&self.arm)?.get_arm_mit_gains()
    }

    pub fn set_arm_mit_gains(&mut self, kp: Option<Vec<f64>>, kd: Option<Vec<f64>>) -> Result<()> {
        let mut guard = lock_arm(&self.arm)?;
        guard.set_arm_mit_gains(kp.as_deref(), kd.as_deref())
    }

    pub fn get_ik_seed_joints(&self) -> Vec<f64> {
        self.commanded_joints.clone()
    }

    /// MIT freeze at `positions` (`dq = 0`, no walker). Sit-still / enable.
    pub fn hold_arm_joints(&mut self, positions: &[f64], speed: f64) -> Result<()> {
        let target: Vec<f64> = positions.iter().take(NUM_ARM_JOINTS).copied().collect();
        let vlim = self.vlim_from_speed(speed);
        self.send_joints_direct(&target, vlim)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_robot_state(
        &mut self,
        target_joints: Option<&[f64]>,
        gripper_value: Option<f64>,
        speed: f64,
        gripper_speed: f64,
        wait_for_completion: bool,
        joint_tolerance: Option<f64>,
        converge_timeout: Option<f64>,
        max_joint_accel_rad_s2: Option<f64>,
        max_joint_jerk_rad_s3: Option<f64>,
        stream: bool,
        gripper_tolerance: Option<f64>,
        gripper_timeout_sec: Option<f64>,
    ) -> Result<bool> {
        let mut joints_converged = true;
        if let Some(joints) = target_joints {
            let target: Vec<f64> = joints.iter().take(NUM_ARM_JOINTS).copied().collect();
            let vlim = self.vlim_from_speed(speed);
            if vlim > 0.0 {
                joints_converged = self.move_arm_joints(
                    &target,
                    vlim,
                    joint_tolerance.unwrap_or(self.wait_tolerance_rad),
                    converge_timeout.unwrap_or(self.wait_timeout_sec),
                    wait_for_completion,
                    max_joint_accel_rad_s2,
                    max_joint_jerk_rad_s3,
                    stream,
                )?;
            }
        }
        let mut gripper_ok = true;
        if let Some(value) = gripper_value {
            if validate_gripper_value(value) <= 0.0 {
                gripper_ok = self.close_gripper(gripper_speed)?.success;
            } else {
                gripper_ok = self.open_gripper_with_speed(
                    validate_gripper_value(value),
                    gripper_speed,
                    wait_for_completion,
                    gripper_tolerance,
                    gripper_timeout_sec,
                )?;
            }
        }
        Ok(joints_converged && (gripper_ok || !wait_for_completion))
    }

    /// Update the teleop gripper without a feedback query on every frame.
    /// A busy writer is retried by the teleop loop on its next sample.
    pub fn set_teleop_gripper(&mut self, target: f64, speed: f64) -> Result<bool> {
        let target = validate_gripper_value(target);
        if target > 0.0 {
            if let Some(motion) = &self.gripper_open_motion {
                if let Some(updated) = motion.try_retarget(target)? {
                    return Ok(updated);
                }
            }
            self.open_gripper_with_speed(target, speed, false, None, None)
        } else {
            // Preserve guarded close semantics for callers that explicitly allow zero.
            self.set_robot_state(None, Some(target), speed, speed, false, None, None, None, None, false, None, None)
        }
    }

    pub fn go_home(&mut self, speed: f64) -> Result<()> {
        self.set_robot_state(
            Some(&HOME_JOINTS),
            None,
            speed,
            DEFAULT_GRIPPER_SPEED,
            true,
            None,
            None,
            None,
            None,
            false,
            None,
            None,
        )?;
        Ok(())
    }

    pub fn disconnect(&mut self) -> Result<()> {
        self.gripper_open_motion.take();
        if let Some(ref mut refresh) = self.refresh {
            refresh.stop();
        }
        self.refresh = None;
        lock_arm(&self.arm)?.close(false)
    }

    #[allow(clippy::too_many_arguments)]
    fn move_arm_joints(
        &mut self,
        target: &[f64],
        vlim: f64,
        tolerance: f64,
        timeout: f64,
        wait_for_completion: bool,
        max_joint_accel_rad_s2: Option<f64>,
        max_joint_jerk_rad_s3: Option<f64>,
        stream: bool,
    ) -> Result<bool> {
        if stream {
            self.stream_arm_joints(target, vlim)?;
            if wait_for_completion {
                return wait_until_at_target(&self.arm, target, tolerance, timeout, 0.01);
            }
            return Ok(true);
        }

        let state = lock_arm(&self.arm)?.read_state(true)?;
        let q_meas: Vec<f64> = state
            .arm
            .positions
            .iter()
            .take(NUM_ARM_JOINTS)
            .copied()
            .collect();
        let dq_meas: Vec<f64> = state
            .arm
            .velocities
            .iter()
            .take(NUM_ARM_JOINTS)
            .copied()
            .collect();

        // Position tolerance alone is not enough to safely snap to the goal:
        // at high speed the encoder can enter the tolerance band while the
        // joint still has momentum. Keep the Ruckig deceleration profile
        // active until both position and velocity have settled.
        let max_measured_velocity = dq_meas.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
        if !needs_trajectory(&q_meas, target, tolerance) && max_measured_velocity <= 0.02 {
            self.send_joints_direct(target, vlim)?;
            return Ok(true);
        }

        if self.mit_mode && self.refresh.is_some() {
            let joint_cfgs = lock_arm(&self.arm)?.config().arm_joints.clone();
            let limits = build_trajectory_limits_from_vlim(
                NUM_ARM_JOINTS,
                vlim,
                &joint_cfgs,
                max_joint_accel_rad_s2,
                max_joint_jerk_rad_s3,
            );
            let refresh = self.refresh.as_ref().expect("refresh loop");
            refresh.start_trajectory(&q_meas, target, &dq_meas, &limits, vlim)?;
            self.commanded_joints = target.to_vec();
            self.command_vlim = vlim;
            if wait_for_completion {
                return wait_until_at_target(&self.arm, target, tolerance, timeout, 0.01);
            }
            Ok(true)
        } else {
            self.send_joints_direct(target, vlim)?;
            if wait_for_completion {
                wait_until_at_target(&self.arm, target, tolerance, timeout, 0.01)
            } else {
                Ok(true)
            }
        }
    }

    fn start_refresh_loop(&mut self) -> Result<()> {
        if self.refresh.is_some() {
            self.resume_refresh_loop();
            return Ok(());
        }
        let joint_cfgs = lock_arm(&self.arm)?.config().arm_joints.clone();
        let governor = if self.mit_mode {
            Some(ReferenceGovernor::from_joint_configs(
                &joint_cfgs,
                DEFAULT_TORQUE_MARGIN,
            ))
        } else {
            None
        };
        let refresh = CommandRefreshLoop::new(
            self.arm.clone(),
            self.control_hz,
            self.mit_mode,
            self.commanded_joints.clone(),
            self.command_vlim,
            self.gravity.clone(),
            governor,
        );
        refresh.resume();
        self.refresh = Some(refresh);
        Ok(())
    }

    fn pause_refresh_loop(&mut self) {
        if let Some(ref refresh) = self.refresh {
            refresh.pause();
        }
    }

    fn resume_refresh_loop(&mut self) {
        if let Some(ref refresh) = self.refresh {
            refresh.resume();
        }
    }

    fn vlim_from_speed(&self, speed: f64) -> f64 {
        speed_to_vlim_rad_s(speed, self.max_joint_vel_rad_s)
    }

    /// Send a few MIT+gravity frames immediately when hardware is already enabled.
    fn prewarm_if_enabled(&mut self) -> Result<()> {
        if !self.mit_mode || self.gravity.is_none() {
            return Ok(());
        }
        if !lock_arm(&self.arm)?.hardware_all_enabled()? {
            return Ok(());
        }
        let joints = read_joint_feedback(&self.arm)?;
        for _ in 0..3 {
            self.send_joints_direct(&joints, 0.0)?;
            thread::sleep(STARTUP_BURST_PERIOD);
        }
        Ok(())
    }

    /// Hold current pose with gravity FF, then start the refresh loop.
    ///
    /// Sends several MIT frames before the background thread starts so the arm
    /// does not sag after enable (mode switch leaves kp=0/kd=0/tau=0 as the last
    /// command until gravity FF arrives).
    fn startup_mit_hold(&mut self) -> Result<()> {
        let joints = read_joint_feedback(&self.arm)?;
        for _ in 0..STARTUP_BURST_FRAMES {
            self.send_joints_direct(&joints, 0.0)?;
            thread::sleep(STARTUP_BURST_PERIOD);
        }
        self.start_refresh_loop()
    }

    fn gravity_ff_for(&self, joints: &[f64]) -> Option<Vec<f64>> {
        let guard = lock_arm(&self.arm).ok()?;
        let state = guard.read_state(false).ok()?;
        let measured = if state.arm.positions.len() >= NUM_ARM_JOINTS {
            &state.arm.positions
        } else {
            joints
        };
        compute_gravity_ff(
            self.gravity.as_ref(),
            measured,
            state.gripper.map(|g| g.position),
        )
    }

    /// Walk MIT `q_des` to `positions`. `speed` limits the first catch-up only.
    pub fn shape_arm_joints(&mut self, positions: &[f64], speed: f64) -> Result<()> {
        let target: Vec<f64> = positions.iter().take(NUM_ARM_JOINTS).copied().collect();
        if let Some(ref refresh) = self.refresh {
            refresh.set_sync_shape(target.clone(), self.vlim_from_speed(speed));
            self.commanded_joints = target;
            return Ok(());
        }
        self.send_joints_direct(&target, 0.0)
    }

    /// Teleoperation variant that reconstructs each fresh leader sample over
    /// its measured inter-arrival interval.  ``reset_session`` forces a
    /// speed-limited approach after a stale/disconnected leader recovers.
    pub fn shape_arm_joints_timed(
        &mut self,
        positions: &[f64],
        speed: f64,
        frame_dt: f64,
        shape_min_s: f64,
        shape_max_s: f64,
        reset_session: bool,
    ) -> Result<()> {
        let target: Vec<f64> = positions.iter().take(NUM_ARM_JOINTS).copied().collect();
        if let Some(ref refresh) = self.refresh {
            refresh.set_sync_shape_timed(
                target.clone(),
                self.vlim_from_speed(speed),
                frame_dt,
                shape_min_s,
                shape_max_s,
                reset_session,
            );
            self.commanded_joints = target;
            return Ok(());
        }
        self.send_joints_direct(&target, 0.0)
    }

    /// Latch latest `q*` for the 500 Hz FOH walker (coast at sample velocity).
    fn stream_arm_joints(&mut self, target: &[f64], vlim: f64) -> Result<()> {
        if let Some(ref refresh) = self.refresh {
            refresh.set_stream_goal(target.to_vec(), vlim);
            self.commanded_joints = target.to_vec();
            self.command_vlim = vlim;
            return Ok(());
        }
        self.send_joints_direct(target, vlim)
    }

    /// Freeze MIT at `positions` (no walker). Used for enable/startup and already-at-target.
    fn send_joints_direct(&mut self, positions: &[f64], vlim: f64) -> Result<()> {
        if self.mit_mode {
            if let Some(ref refresh) = self.refresh {
                refresh.set_hold(positions.to_vec(), vlim);
            } else {
                let zeros = vec![0.0; positions.len()];
                let tau_ff = self.gravity_ff_for(positions);
                lock_arm(&self.arm)?.send_arm_command(
                    positions,
                    Some(&zeros),
                    Some(VlimInput::Scalar(vlim)),
                    true,
                    tau_ff.as_deref(),
                )?;
            }
        } else {
            lock_arm(&self.arm)?.send_arm_command(
                positions,
                None,
                Some(VlimInput::Scalar(vlim)),
                true,
                None,
            )?;
        }
        self.commanded_joints = positions.to_vec();
        self.command_vlim = vlim;
        Ok(())
    }
}

impl Drop for ArxMCanRobot {
    fn drop(&mut self) {
        let _ = self.disconnect();
    }
}

fn read_joint_feedback(arm: &Arc<Mutex<ArxMCanArm>>) -> Result<Vec<f64>> {
    let guard = lock_arm(arm)?;
    let state = guard.read_state(true)?;
    Ok(state
        .arm
        .positions
        .into_iter()
        .take(NUM_ARM_JOINTS)
        .collect())
}
