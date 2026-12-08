//! The trunk's orientation at full precision: the chip's SFLP quaternion, carried between its
//! samples by the gyro.
//!
//! The chip ships the game rotation vector as x, y and z in half precision, with w implied
//! (`√(1 − x² − y² − z²)`, positive). That is fine for most orientations, but when the sensor is
//! turned close to a half turn from SFLP's start frame, w is near zero and the half floats no longer
//! fix it: x, y and z sit near unit length, where a half float's step is 2⁻¹¹, and w taken from them
//! is only good to about ±0.03. The rotation angle about the quaternion's own axis is then
//! uncertain by up to about 2.8°, and as the chip's estimate wanders across a rounding step the
//! reconstructed orientation flickers by that much with no motion. On Dukki that showed up as
//! 0.9 to 1.5° of roll and yaw flicker over a narrow band of headings, which ratcheted the
//! odometry's foot anchor about 1 mm per flip (dukki docs/mapping-study.md section 3).
//!
//! No decoding of the half floats can bring that back; the information is gone. So the bridge
//! keeps its own quaternion: every gyro sample turns it by the bias-corrected rate (the chip's
//! SFLP bias estimate), and every SFLP sample pulls it toward the chip's, at [`GAIN`]. The pull is
//! split by direction. Perpendicular to the measured quaternion's axis the half floats are
//! precise, so the pull is full there. About that axis it is weakened by how badly the half
//! floats pin the angle ([`angle_bound`]): fully on for almost every orientation, and close to the
//! half turn slow enough to average the flicker out while the gyro carries the motion.
//!
//! Plain `f32` and `libm`, no hardware, so the maths can be tested off the board.

/// Fraction of the error to the chip's quaternion removed per SFLP sample, in the directions the
/// half floats fix. At 120 Hz about a 40 ms time constant: the chip keeps the say on where the
/// trunk points, the gyro only smooths between its samples.
pub const GAIN: f32 = 0.2;

/// Where the half floats pin the rotation angle to better than this, the pull about the axis is
/// full; worse, it falls with the square of the uncertainty. 0.25° keeps a standing robot in the
/// worst band within about 0.3° of the truth in simulation, with 0.02° of step-to-step jitter
/// (from 1.7° and 1.6°), even with 0.1 °/s of gyro bias left over.
pub const WEAK_BELOW_RAD: f32 = 0.25 * core::f32::consts::PI / 180.0;

/// An error larger than this is not drift but a restart of the chip's fusion: take the chip's
/// quaternion as it is.
pub const SNAP_RAD: f32 = 20.0 * core::f32::consts::PI / 180.0;

/// Sensor-to-world orientation, scalar first `[w, x, y, z]`.
pub type Quat = [f32; 4];

pub struct Attitude {
    q: Option<Quat>,
    dt_s: f32,
}

impl Attitude {
    /// `dt_s`: the gyro's sample period.
    pub const fn new(dt_s: f32) -> Self {
        Self { q: None, dt_s }
    }

    /// The orientation, w made non-negative; `None` until the chip's first quaternion.
    pub fn quat(&self) -> Option<Quat> {
        self.q.map(|q| if q[0] < 0.0 { q.map(|c| -c) } else { q })
    }

    /// One gyro sample, rad/s in the sensor frame, bias already removed.
    pub fn propagate(&mut self, rate: [f32; 3]) {
        if let Some(q) = self.q {
            let r = rate.map(|c| c * self.dt_s);
            self.q = Some(normalise(mul(q, exp(r))));
        }
    }

    /// One SFLP sample: the FIFO word's three half floats, x, y, z.
    pub fn correct(&mut self, halves: [u16; 3]) {
        let Some((m, bound)) = sflp_quat(halves) else {
            return;
        };
        let Some(q) = self.q else {
            self.q = Some(m);
            return;
        };
        let r = log(mul(conj(q), m));
        if norm3(r) > SNAP_RAD {
            self.q = Some(m);
            return;
        }
        // Split the error about the measured axis from the rest. Turning about a quaternion's own
        // axis commutes with it, so in the body-frame error the poorly measured direction is that
        // axis itself.
        let v = [m[1], m[2], m[3]];
        let vn = norm3(v);
        let applied = if vn > 1e-6 {
            let n = v.map(|c| c / vn);
            let along = dot(r, n);
            let k_along = if bound > WEAK_BELOW_RAD {
                let s = WEAK_BELOW_RAD / bound;
                GAIN * s * s
            } else {
                GAIN
            };
            [0, 1, 2].map(|i| GAIN * (r[i] - along * n[i]) + k_along * along * n[i])
        } else {
            r.map(|c| GAIN * c)
        };
        self.q = Some(normalise(mul(q, exp(applied))));
    }
}

/// The chip's quaternion from its three half floats, and how far its rotation angle about its own
/// axis could be from the chip's own estimate given the rounding ([`angle_bound`]). `None` for
/// a word that is not a quaternion (non-finite, or far over unit length).
pub fn sflp_quat(halves: [u16; 3]) -> Option<(Quat, f32)> {
    let mut v = halves.map(half_to_f32);
    let mut sumsq = dot(v, v);
    if !sumsq.is_finite() || sumsq > 1.02 {
        return None;
    }
    if sumsq > 1.0 {
        let n = libm::sqrtf(sumsq);
        v = v.map(|c| c / n);
        sumsq = 1.0;
    }
    let w = libm::sqrtf(1.0 - sumsq);
    // Round to nearest: each component is off by at most half its step, so x² + y² + z² by at
    // most the sum of 2|c| times that.
    let ds: f32 = (0..3).map(|i| 2.0 * libm::fabsf(v[i]) * 0.5 * half_step(halves[i])).sum();
    Some(([w, v[0], v[1], v[2]], angle_bound(w, libm::sqrtf(sumsq), ds)))
}

/// How far the rotation angle `2 acos(w)` can move when w² = 1 − |v|² is uncertain by `ds`.
pub fn angle_bound(w: f32, vn: f32, ds: f32) -> f32 {
    let w2 = w * w;
    let lo = libm::sqrtf((w2 - ds).max(0.0));
    let hi = libm::sqrtf((w2 + ds).min(1.0));
    let dw = (w - lo).max(hi - w);
    // dθ/dw = −2/|v|.
    2.0 * dw / vn.max(1e-3)
}

/// The step between adjacent half floats at this one's magnitude.
fn half_step(bits: u16) -> f32 {
    let exp = ((bits >> 10) & 0x1F) as i32;
    // Subnormals share the smallest normal exponent's step.
    libm::exp2f((exp.max(1) - 15 - 10) as f32)
}

/// IEEE 754 binary16 to f32.
pub fn half_to_f32(bits: u16) -> f32 {
    let sign = if bits & 0x8000 != 0 { -1.0 } else { 1.0 };
    let exp = ((bits >> 10) & 0x1F) as i32;
    let frac = (bits & 0x3FF) as f32;
    match exp {
        0 => sign * frac * libm::exp2f(-24.0),
        0x1F if frac == 0.0 => sign * f32::INFINITY,
        0x1F => f32::NAN,
        _ => sign * (1.0 + frac / 1024.0) * libm::exp2f((exp - 15) as f32),
    }
}

/// Hamilton product, scalar first.
pub fn mul(a: Quat, b: Quat) -> Quat {
    let ([aw, ax, ay, az], [bw, bx, by, bz]) = (a, b);
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

pub fn conj(q: Quat) -> Quat {
    [q[0], -q[1], -q[2], -q[3]]
}

/// Rotation vector to quaternion.
pub fn exp(r: [f32; 3]) -> Quat {
    let a = norm3(r);
    if a < 1e-9 {
        return [1.0, r[0] * 0.5, r[1] * 0.5, r[2] * 0.5];
    }
    let s = libm::sinf(a * 0.5) / a;
    [libm::cosf(a * 0.5), r[0] * s, r[1] * s, r[2] * s]
}

/// Quaternion to rotation vector, the short way round.
pub fn log(q: Quat) -> [f32; 3] {
    let q = if q[0] < 0.0 { q.map(|c| -c) } else { q };
    let v = [q[1], q[2], q[3]];
    let vn = norm3(v);
    if vn < 1e-9 {
        return v.map(|c| 2.0 * c);
    }
    let a = 2.0 * libm::atan2f(vn, q[0]);
    v.map(|c| c * a / vn)
}

fn normalise(q: Quat) -> Quat {
    let n = libm::sqrtf(q.iter().map(|c| c * c).sum());
    q.map(|c| c / n)
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm3(a: [f32; 3]) -> f32 {
    libm::sqrtf(dot(a, a))
}

/// The quaternion on the wire: w, x, y, z as `i16` little-endian, `duck_bridge_proto::IMU_QUAT_LSB`
/// per count.
pub fn encode(q: Quat) -> [u8; 8] {
    let mut out = [0u8; 8];
    for (i, c) in q.iter().enumerate() {
        let n = libm::roundf(c / duck_bridge_proto::IMU_QUAT_LSB as f32).clamp(-32767.0, 32767.0) as i16;
        out[2 * i..2 * i + 2].copy_from_slice(&n.to_le_bytes());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 120.0;

    fn to_half(x: f32) -> u16 {
        // Round to nearest by brute force: fine for tests.
        let mut best = 0u16;
        let mut err = f32::INFINITY;
        for bits in 0..=0xFFFFu16 {
            let v = half_to_f32(bits);
            if v.is_finite() && (v - x).abs() < err {
                err = (v - x).abs();
                best = bits;
            }
        }
        best
    }

    /// What the chip would put in the FIFO for orientation `q`.
    fn word(q: Quat) -> [u16; 3] {
        let q = if q[0] < 0.0 { q.map(|c| -c) } else { q };
        [to_half(q[1]), to_half(q[2]), to_half(q[3])]
    }

    fn angle(a: Quat, b: Quat) -> f32 {
        norm3(log(mul(conj(a), b))).to_degrees()
    }

    /// The sensor on Dukki stands 90° over from SFLP's frame; this yaw puts it a half turn out.
    fn half_turn_pose(yaw_off_deg: f32) -> Quat {
        mul(exp([0.0, 0.0, (180.0 + yaw_off_deg).to_radians()]), exp([core::f32::consts::FRAC_PI_2, 0.0, 0.0]))
    }

    /// A small deterministic wobble standing in for the chip's own estimate moving by a few
    /// hundredths of a degree between samples.
    fn wobble(i: u32) -> [f32; 3] {
        let t = i as f32;
        [0.03 * libm::sinf(t * 1.7), 0.03 * libm::sinf(t * 2.3 + 1.0), 0.03 * libm::sinf(t * 3.1 + 2.0)]
            .map(|d: f32| d.to_radians())
    }

    #[test]
    fn half_floats_decode() {
        assert_eq!(half_to_f32(0x3C00), 1.0);
        assert_eq!(half_to_f32(0xBC00), -1.0);
        assert_eq!(half_to_f32(0x3800), 0.5);
        assert_eq!(half_step(0x3BFF), libm::exp2f(-11.0));
        assert_eq!(half_step(0x3800), libm::exp2f(-11.0));
        assert_eq!(half_step(0x3400), libm::exp2f(-12.0));
    }

    /// The bound must cover what rounding actually does, and be small away from the half turn.
    #[test]
    fn angle_bound_covers_the_rounding() {
        for yaw_off in [-20.0, -3.0, -1.0, -0.3, 0.0, 0.4, 2.0, 10.0, 90.0, 179.0] {
            for i in 0..50 {
                let truth = mul(half_turn_pose(yaw_off), exp(wobble(i).map(|c| c * 30.0)));
                let (m, bound) = sflp_quat(word(truth)).unwrap();
                let err = angle(truth, m);
                assert!(err <= bound.to_degrees() * 1.05 + 0.01, "yaw {yaw_off}: error {err} > bound {}", bound.to_degrees());
            }
        }
        let (_, near) = sflp_quat(word(half_turn_pose(0.0))).unwrap();
        let (_, far) = sflp_quat(word(half_turn_pose(90.0))).unwrap();
        assert!(near.to_degrees() > 1.0, "near the half turn the bound is degrees: {}", near.to_degrees());
        assert!(far.to_degrees() < 0.1, "a quarter turn away it is hundredths: {}", far.to_degrees());
    }

    /// Standing still at the worst heading: the chip's word flickers, ours must not, and must stay
    /// as close to the truth as the chip's word. (Closer is not promised: with too little movement
    /// in the chip's estimate to dither the rounding, its word sits off the truth and nothing can
    /// know by how much.)
    #[test]
    fn standing_at_the_half_turn_does_not_flicker() {
        for yaw_off in [0.0, 0.5, 1.5, 3.0] {
            let truth = half_turn_pose(yaw_off);
            let mut a = Attitude::new(DT);
            let (mut raw_jump, mut ours_jump, mut ours_err, mut raw_err) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
            let (mut prev_raw, mut prev_ours): (Option<Quat>, Option<Quat>) = (None, None);
            for i in 0..3600 {
                a.propagate([0.0; 3]);
                let w = word(mul(truth, exp(wobble(i))));
                a.correct(w);
                let raw = sflp_quat(w).unwrap().0;
                let ours = a.quat().unwrap();
                if i > 600 {
                    raw_jump = raw_jump.max(angle(prev_raw.unwrap(), raw));
                    ours_jump = ours_jump.max(angle(prev_ours.unwrap(), ours));
                    ours_err = ours_err.max(angle(truth, ours));
                    raw_err = raw_err.max(angle(truth, raw));
                }
                prev_raw = Some(raw);
                prev_ours = Some(ours);
            }
            assert!(ours_jump < 0.05, "yaw {yaw_off}: ours jumps {ours_jump} deg (raw {raw_jump})");
            assert!(ours_err <= raw_err + 0.05, "yaw {yaw_off}: ours is {ours_err} deg from the truth, the chip's word {raw_err}");
        }
    }

    /// Turning through the half turn at walking rates: the gyro carries it, the chip keeps it honest,
    /// and an error in the assumed sample period (1 %, several of INTERNAL_FREQ_FINE's steps) is
    /// pulled out.
    #[test]
    fn turning_follows_the_chip() {
        let mut truth = half_turn_pose(-40.0);
        let mut a = Attitude::new(DT * 1.01);
        let (mut worst, mut raw_worst) = (0.0f32, 0.0f32);
        for i in 0..2400 {
            let t = i as f32 * DT;
            let rate = [0.6 * libm::sinf(12.6 * t), 0.4 * libm::sinf(25.1 * t + 1.0), 0.5];
            truth = normalise(mul(truth, exp(rate.map(|c| c * DT))));
            a.propagate(rate);
            a.correct(word(truth));
            if i > 120 {
                worst = worst.max(angle(truth, a.quat().unwrap()));
                raw_worst = raw_worst.max(angle(truth, sflp_quat(word(truth)).unwrap().0));
            }
        }
        assert!(worst < 0.3 && worst < raw_worst, "{worst} deg from the truth, the chip's word {raw_worst}");
    }

    #[test]
    fn a_restart_of_the_chip_is_taken_at_once() {
        let mut a = Attitude::new(DT);
        a.correct(word(half_turn_pose(90.0)));
        let other = half_turn_pose(-60.0);
        a.correct(word(other));
        assert!(angle(a.quat().unwrap(), other) < 0.1);
    }

    #[test]
    fn nothing_until_the_first_quaternion() {
        let mut a = Attitude::new(DT);
        a.propagate([1.0, 0.0, 0.0]);
        assert!(a.quat().is_none());
        a.correct([0x7C00, 0, 0]); // infinity: not a quaternion
        assert!(a.quat().is_none());
    }

    #[test]
    fn wire_encoding_round_trips() {
        let q = normalise([0.01, -0.7, 0.5, 0.5]);
        let b = encode(q);
        for i in 0..4 {
            let n = i16::from_le_bytes([b[2 * i], b[2 * i + 1]]) as f32 * duck_bridge_proto::IMU_QUAT_LSB as f32;
            assert!((n - q[i]).abs() < 1e-4);
        }
    }
}
