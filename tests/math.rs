use core::f32::consts::PI;

use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::math::voltage_modulator::VoltageModulator;

fn assert_close(actual: f32, expected: f32, eps: f32) {
	assert!(
		(actual - expected).abs() <= eps,
		"expected {expected}, got {actual} (eps {eps})"
	);
}

#[test]
fn angle_wrapping_works() {
	assert_close(Angle::wrap_to_pi(0.1), 0.1, 1e-6);
	assert_close(Angle::wrap_to_pi(3.0 * PI), -PI, 1e-5);
	assert_close(Angle::wrap_to_pi(-3.0 * PI), -PI, 1e-5);
	assert_close(Angle::diff(0.1, 2.0 * PI - 0.1), 0.2, 1e-5);
	assert_close(Angle::wrap_to_0_to_2pi(-PI / 2.0), 1.5 * PI, 1e-5);
	assert_close(Angle::wrap_to_0_to_2pi(2.0 * PI), 0.0, 1e-5);
}

#[test]
fn transform_roundtrip_matches_input() {
	let (a, b, c) = (0.6, -0.2, -0.4);

	let (alpha, beta) = CoordinateTransform::clarke(a, b, c);
	let (a2, b2, c2) = CoordinateTransform::inverse_clarke(alpha, beta);
	assert_close(a2, a, 1e-6);
	assert_close(b2, b, 1e-6);
	assert_close(c2, c, 1e-6);

	let theta = 0.7;
	let (d, q) = CoordinateTransform::park(alpha, beta, theta);
	let (alpha2, beta2) = CoordinateTransform::inverse_park(d, q, theta);
	assert_close(alpha2, alpha, 1e-6);
	assert_close(beta2, beta, 1e-6);
}

#[test]
fn spwm_applies_vbus_bias_once() {
	let vbus = 24.0;
	let m = VoltageModulator::new(vbus);
	let (ua, ub, uc) = m.spwm(1.0, 0.0, 0.0);

	// centered phase voltages are (1.0, -0.5, -0.5), plus vbus / 2
	assert_close(ua, 13.0, 1e-4);
	assert_close(ub, 11.5, 1e-4);
	assert_close(uc, 11.5, 1e-4);
}

#[test]
fn modulator_set_vbus_updates_bias_and_validates() {
	let mut m = VoltageModulator::new(24.0);
	let (ua, ub, uc) = m.svpwm_with_vbus_bias(0.0, 0.0, 0.0);
	assert_close(ua, 12.0, 1e-4);
	assert_close(ub, 12.0, 1e-4);
	assert_close(uc, 12.0, 1e-4);

	m.set_vbus(12.0);
	let (ua, ub, uc) = m.svpwm_with_vbus_bias(0.0, 0.0, 0.0);
	assert_close(ua, 6.0, 1e-4);
	assert_close(ub, 6.0, 1e-4);
	assert_close(uc, 6.0, 1e-4);

	m.set_vbus(0.0);
	m.set_vbus(f32::NAN);
	assert_close(m.vbus(), 12.0, 1e-6);
}

#[test]
fn svpwm_classic_matches_min_max_and_stays_in_range() {
	let vbus = 24.0;
	let m = VoltageModulator::new(vbus);

	let samples = [
		(0.0, 0.0),
		(5.0, 0.0),
		(0.0, 5.0),
		(5.0, 3.0),
		(-5.0, 1.0),
	];

	for (ud, uq) in samples {
		for theta in [0.0, 0.3, PI / 2.0, 2.0 * PI / 3.0, -1.1] {
			let a = m.svpwm_with_vbus_bias(ud, uq, theta);
			let b = m.svpwm_classic(ud, uq, theta);

			for v in [a.0, a.1, a.2, b.0, b.1, b.2] {
				assert!(v.is_finite());
				assert!((0.0..=vbus).contains(&v), "phase voltage {v} out of range");
			}

			assert_close(a.0, b.0, 1e-3);
			assert_close(a.1, b.1, 1e-3);
			assert_close(a.2, b.2, 1e-3);
		}
	}
}

#[test]
fn svpwm_clamps_reference_magnitude() {
	let vbus = 24.0;
	let m = VoltageModulator::new(vbus);
	let (ua, ub, uc) = m.svpwm(100.0, 0.0, 0.0);

	for v in [ua, ub, uc] {
		assert!(v.is_finite());
		assert!(v.abs() <= vbus * 0.5 + 1e-3);
	}
}
