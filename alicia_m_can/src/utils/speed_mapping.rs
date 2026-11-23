pub const ALICIA_SPEED_MAX: f64 = 400.0;
const MIN_VLIM_RAD_S: f64 = 0.01;

pub fn speed_to_vlim_rad_s(speed: f64, max_vlim_rad_s: f64) -> f64 {
    let cap = max_vlim_rad_s.max(0.0);
    let s = speed.clamp(0.0, ALICIA_SPEED_MAX);
    if s <= 0.0 || cap <= 0.0 {
        return 0.0;
    }
    (cap * (s / ALICIA_SPEED_MAX)).max(MIN_VLIM_RAD_S)
}

pub fn speed_to_gripper_vlim_rad_s(speed: f64, max_vlim_rad_s: f64) -> f64 {
    speed_to_vlim_rad_s(speed, max_vlim_rad_s)
}

/// Move a 0–1000 gripper reference toward closed.
///
/// `speed` is the shared 0–400 command. `vlim_rad_s` and `stroke_rad` are the
/// gripper joint limit and the closed-to-open motor travel.
pub fn advance_gripper_close_reference(
    reference_user: f64,
    speed: f64,
    vlim_rad_s: f64,
    stroke_rad: f64,
    dt_s: f64,
) -> f64 {
    let stroke = stroke_rad.abs();
    if !reference_user.is_finite() || !dt_s.is_finite() || dt_s <= 0.0 || stroke < 1e-9 {
        return reference_user.clamp(0.0, 1000.0);
    }
    let step = speed_to_gripper_vlim_rad_s(speed, vlim_rad_s) * 1000.0 / stroke * dt_s;
    (reference_user - step).clamp(0.0, 1000.0)
}

/// Motor rad/s for a close. Negative when the closed motor angle is below open.
pub fn gripper_close_velocity_rad_s(
    speed: f64,
    vlim_rad_s: f64,
    closed_motor: f64,
    open_motor: f64,
) -> f64 {
    (closed_motor - open_motor).signum() * speed_to_gripper_vlim_rad_s(speed, vlim_rad_s)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_speed_crosses_the_gripper_in_one_second() {
        let next = advance_gripper_close_reference(1000.0, 400.0, 3.0, 3.0, 1.0);
        assert!((next - 0.0).abs() < 1e-6);
        assert!((gripper_close_velocity_rad_s(400.0, 3.0, 0.0, 3.0) + 3.0).abs() < 1e-9);
    }

    #[test]
    fn slow_speed_moves_a_small_step() {
        // 10/400 of 3 rad/s is 0.075 rad/s, which is 25 user units per second.
        let next = advance_gripper_close_reference(1000.0, 10.0, 3.0, 3.0, 1.0);
        assert!((next - 975.0).abs() < 1e-6);
    }
}
