//! A cancellable, retargetable gripper reference walker independent of Python.
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::error::{ArxError, Result};

struct Goal {
    reference: f64,
    target: f64,
    user_per_s: f64,
    motor_velocity: f64,
}

impl Goal {
    fn step(&mut self, dt: f64) -> (f64, f64) {
        let direction = (self.target - self.reference).signum();
        let remaining = (self.target - self.reference).abs();
        let step = (self.user_per_s * dt.clamp(0.0, 0.05)).min(remaining);
        self.reference += direction * step;
        let velocity = if remaining <= step {
            0.0
        } else {
            direction * self.motor_velocity
        };
        (self.reference, velocity)
    }
}

#[derive(Default)]
struct State {
    goal: Option<Goal>,
    error: Option<String>,
    stopped: bool,
}

pub(crate) struct GripperMotion {
    state: Arc<(Mutex<State>, Condvar)>,
    handle: Option<JoinHandle<()>>,
}

impl GripperMotion {
    pub(crate) fn new(
        mut write: impl FnMut(f64, f64) -> Result<()> + Send + 'static,
    ) -> Result<Self> {
        let state = Arc::new((Mutex::new(State::default()), Condvar::new()));
        let worker = state.clone();
        let handle = thread::Builder::new()
            .name("alicia-gripper-position".into())
            .spawn(move || {
                let (lock, wake) = &*worker;
                let mut state = lock.lock().unwrap();
                let mut previous = Instant::now();
                while !state.stopped {
                    let now = Instant::now();
                    let dt = now.duration_since(previous).as_secs_f64();
                    previous = now;
                    if let Some(goal) = &mut state.goal {
                        let (reference, velocity) = goal.step(dt);
                        // Keep this mutex through the send. cancel() is a barrier:
                        // after it returns, no older opening command can be sent.
                        if let Err(error) = write(reference, velocity) {
                            state.error = Some(error.to_string());
                            state.goal = None;
                        }
                    }
                    state = wake
                        .wait_timeout(state, Duration::from_millis(20))
                        .unwrap()
                        .0;
                }
            })?;
        Ok(Self {
            state,
            handle: Some(handle),
        })
    }

    pub(crate) fn start(&self, initial: f64, target: f64, user_per_s: f64, motor_velocity: f64) {
        let (lock, wake) = &*self.state;
        let mut state = lock.lock().unwrap();
        let reference = state.goal.as_ref().map_or(initial, |goal| goal.reference);
        state.goal = Some(Goal {
            reference,
            target,
            user_per_s,
            motor_velocity,
        });
        state.error = None;
        wake.notify_all();
    }

    /// Retarget an active teleop move without waiting for its CAN write.
    /// None means no active move; Some(false) means retry on the next sample.
    pub(crate) fn try_retarget(&self, target: f64) -> Result<Option<bool>> {
        let (lock, wake) = &*self.state;
        let mut state = match lock.try_lock() {
            Ok(state) => state,
            Err(std::sync::TryLockError::WouldBlock) => return Ok(Some(false)),
            Err(std::sync::TryLockError::Poisoned(_)) => return Err(ArxError::Runtime("gripper motion mutex poisoned".into())),
        };
        if let Some(error) = &state.error {
            return Err(ArxError::Runtime(format!("gripper motion failed: {error}")));
        }
        if let Some(goal) = &mut state.goal {
            goal.target = target;
            wake.notify_one();
            Ok(Some(true))
        } else {
            Ok(None)
        }
    }

    pub(crate) fn cancel(&self) {
        let (lock, wake) = &*self.state;
        let mut state = lock.lock().unwrap();
        state.goal = None;
        state.error = None;
        wake.notify_all();
    }

    pub(crate) fn check(&self) -> Result<()> {
        if let Some(error) = &self.state.0.lock().unwrap().error {
            return Err(ArxError::Runtime(format!(
                "gripper motion failed: {error}"
            )));
        }
        Ok(())
    }

    pub(crate) fn reference_reached(&self, target: f64) -> bool {
        self.state
            .0
            .lock()
            .unwrap()
            .goal
            .as_ref()
            .is_some_and(|goal| {
                (goal.target - target).abs() < 1e-6 && (goal.reference - target).abs() < 1e-6
            })
    }
}

impl Drop for GripperMotion {
    fn drop(&mut self) {
        let (lock, wake) = &*self.state;
        lock.lock().unwrap().stopped = true;
        wake.notify_all();
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wait_until(mut ready: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(1);
        while !ready() && Instant::now() < deadline {
            thread::sleep(Duration::from_millis(5));
        }
        assert!(ready());
    }

    #[test]
    fn speed_limits_reference_and_never_overshoots() {
        let speed10 = crate::utils::speed_mapping::speed_to_vlim_rad_s(10.0, 3.0);
        let speed100 = crate::utils::speed_mapping::speed_to_vlim_rad_s(100.0, 3.0);
        let mut slow = Goal {
            reference: 200.,
            target: 1000.,
            user_per_s: speed10 * 1000.0 / 3.0,
            motor_velocity: speed10,
        };
        let mut fast = Goal {
            reference: 200.,
            target: 1000.,
            user_per_s: speed100 * 1000.0 / 3.0,
            motor_velocity: speed100,
        };
        for _ in 0..50 {
            slow.step(0.02);
            fast.step(0.02);
        }
        assert!((slow.reference - 225.).abs() < 1e-9);
        assert!((fast.reference - 450.).abs() < 1e-9);
        slow.target = 225.1;
        assert_eq!(slow.step(0.02), (225.1, 0.));
    }

    #[test]
    fn cancel_is_a_barrier_and_drop_stops_the_worker() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let output = sent.clone();
        let motion = GripperMotion::new(move |reference, _| {
            output.lock().unwrap().push(reference);
            Ok(())
        })
        .unwrap();
        motion.start(200., 1000., 100., 0.3);
        wait_until(|| !sent.lock().unwrap().is_empty());
        motion.cancel();
        let count = sent.lock().unwrap().len();
        assert!(count > 0);
        thread::sleep(Duration::from_millis(40));
        assert_eq!(sent.lock().unwrap().len(), count);
        motion.start(250., 260., 1000., 3.);
        wait_until(|| motion.reference_reached(260.));
        drop(motion);
        let count = sent.lock().unwrap().len();
        thread::sleep(Duration::from_millis(40));
        assert_eq!(sent.lock().unwrap().len(), count);
    }

    #[test]
    fn teleop_retarget_never_waits_for_a_busy_bus_write() {
        let (started_tx, started_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        let motion = GripperMotion::new(move |_, _| {
            let _ = started_tx.send(());
            let _ = release_rx.recv();
            Ok(())
        }).unwrap();
        assert_eq!(motion.try_retarget(500.).unwrap(), None);
        motion.start(0., 1000., 100., 0.3);
        started_rx.recv_timeout(Duration::from_secs(1)).unwrap();
        let before = Instant::now();
        assert_eq!(motion.try_retarget(500.).unwrap(), Some(false));
        assert!(before.elapsed() < Duration::from_millis(50));
        release_tx.send(()).unwrap();
        wait_until(|| motion.try_retarget(500.).unwrap() == Some(true));
        release_tx.send(()).ok();
    }

    #[test]
    fn zero_target_and_reversal_are_asynchronous_and_bounded() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let output = sent.clone();
        let motion = GripperMotion::new(move |reference, _| {
            output.lock().unwrap().push(reference);
            Ok(())
        }).unwrap();
        let before = Instant::now();
        motion.start(97., 0., 1000., 3.);
        assert!(before.elapsed() < Duration::from_millis(100));
        wait_until(|| motion.reference_reached(0.));
        assert!(sent.lock().unwrap().iter().all(|v| *v >= 0. && *v <= 97.));
        wait_until(|| motion.try_retarget(500.).unwrap() == Some(true));
        wait_until(|| motion.reference_reached(500.));
        assert!(sent.lock().unwrap().iter().all(|v| *v >= 0. && *v <= 500.));
        motion.cancel();
        let count = sent.lock().unwrap().len();
        thread::sleep(Duration::from_millis(40));
        assert_eq!(sent.lock().unwrap().len(), count);
    }

    #[test]
    fn write_errors_are_reported() {
        let motion =
            GripperMotion::new(|_, _| Err(ArxError::Runtime("bus failed".into()))).unwrap();
        motion.start(200., 1000., 100., 0.3);
        wait_until(|| motion.check().is_err());
    }
}
