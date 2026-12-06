//! Low-battery detection: the status display's warning, and the low-voltage
//! shutdown and hard floor the power task acts on (power.rs).
//!
//! The pack voltage is the switched rail on PA0, through the carrier's 100 k /
//! 10 k divider (power.rs), which reads the pack whenever the power is on. The
//! servos' own supply readings were used before: they come in 0.5 V steps, and
//! a servo that loses power keeps its last reply, taken as the rail fell, so
//! the warning came on after every power-off. With the power off there is no
//! reading and no warning. The rail is not counted until it has been live for
//! `SETTLE`, so the soft start's ramp does not start the average low.
//!
//! Servo current sags the pack: a burst of hard movement can pull it a volt or
//! two under its resting value for a second or two. The decisions are therefore
//! made on an exponential average with a 10 s time constant, which a 2 V dip
//! lasting 2 s moves by under 0.4 V, while a pack that sits low on average,
//! dips included, still trips it. Once raised, the warning stays until the
//! average is back above `CLEAR_V`. A LiPo recovers a few tenths of a volt as
//! soon as the load eases, so clearing at the warning threshold itself would let
//! the warning flicker on and off; `CLEAR_V` is a pack that has been charged or
//! swapped.
//!
//! The same average below `LOW_V` asks the head to shut down, as the button
//! does, and below `FLOOR_V` for `FLOOR_DELAY` cuts the power whatever the head
//! is doing (power.rs). Both are armed only once the average has been at or
//! above `PACK_V` since the power came on: a bench supply at 12 V is not an
//! empty 6S pack, and must not switch the robot off a second after power-on.
//! The warning is not armed: it shows on a bench supply below `LOW_V` too.

use embassy_time::{Duration, Instant};

use crate::power::Power;

/// 6S at 3.50 V per cell, empty under load (hardware.md section 10, and
/// `BATTERY_EMPTY_V` for robotd). The warning, and the shutdown request.
pub const LOW_V: f32 = 21.0;
/// 6S at about 3.83 V per cell: a recharged or fresh pack, not a rested empty one.
pub const CLEAR_V: f32 = 23.0;
/// 6S at 3.30 V per cell under load: the power goes off even if the head has not
/// finished shutting down.
pub const FLOOR_V: f32 = 19.8;
/// How long the average must stay under `FLOOR_V` before the power goes off.
pub const FLOOR_DELAY: Duration = Duration::from_secs(5);
/// 6S at 3.0 V per cell. A rail that has never averaged this much since the power
/// came on is a bench supply, not a 6S pack, and the shutdown and floor stay off.
pub const PACK_V: f32 = 18.0;
/// Time constant of the average the decisions are made on.
const TAU_S: f32 = 10.0;

/// How long the rail must have been live before it counts.
const SETTLE: Duration = Duration::from_secs(1);

/// The pack voltage, or `None` while the power is off.
pub fn pack_volts(p: &Power, now: Instant) -> Option<f32> {
    p.live_since.filter(|&since| now - since >= SETTLE).map(|_| p.rail_v)
}

#[derive(Clone, Copy, Default)]
pub struct LowBattery {
    warning: bool,
    /// The averaged voltage and when it was last updated; `None` until the first reading.
    average: Option<(f32, Instant)>,
    /// The average has been at or above `PACK_V` since the power came on.
    armed: bool,
    /// Since when the average has been under `FLOOR_V`, if it is and the floor is armed.
    floor_since: Option<Instant>,
}

impl LowBattery {
    /// Feeds the latest reading. No reading (the power is off) clears the warning,
    /// the average and the arming.
    pub fn update(&mut self, volts: Option<f32>, now: Instant) {
        let Some(v) = volts else {
            *self = Self::default();
            return;
        };
        let average = match self.average {
            None => v,
            Some((avg, at)) => {
                let dt = (now - at).as_micros() as f32 / 1e6;
                avg + (v - avg) * (1.0 - libm::expf(-dt / TAU_S))
            }
        };
        self.average = Some((average, now));
        if self.warning {
            self.warning = average < CLEAR_V;
        } else {
            self.warning = average < LOW_V;
        }
        self.armed |= average >= PACK_V;
        self.floor_since = if self.armed && average < FLOOR_V { self.floor_since.or(Some(now)) } else { None };
    }

    /// Whether to show the warning.
    pub fn warning(&self) -> bool {
        self.warning
    }

    /// The averaged voltage the decisions are made on.
    pub fn average(&self) -> Option<f32> {
        self.average.map(|(v, _)| v)
    }

    /// A 6S pack on the robot whose average is under `LOW_V`: ask the head to shut down.
    pub fn shutdown_due(&self) -> bool {
        self.armed && self.average().is_some_and(|v| v < LOW_V)
    }

    /// The average has been under `FLOOR_V` for `FLOOR_DELAY`: cut the power now.
    pub fn floor_due(&self, now: Instant) -> bool {
        self.floor_since.is_some_and(|since| now - since >= FLOOR_DELAY)
    }

    /// Whether the shutdown and floor are armed: a 6S pack, not a bench supply.
    pub fn armed(&self) -> bool {
        self.armed
    }
}
