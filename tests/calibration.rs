mod motor_plant;

use core::f32::consts::PI;

use motor_plant::pmsm_plant::{PmsmPlant, PmsmPlantParam};
use spinphony::calibration::{
	CurrentOffsetCalibrator, EncoderZeroCalibrator, FluxLinkageEstimator, LsEstimator, PhaseOrder,
	PhaseOrderDetector, RsEstimator,
};
use spinphony::core::system::System;
use spinphony::domain::MotorParam;
use spinphony::math::angle::Angle;
use spinphony::math::coordinate_transform::CoordinateTransform;
use spinphony::motor_calibrator::{
	MotorCalibrationStage, MotorCalibrator, MotorCalibratorInput, MotorCalibratorParam,
};

fn assert_close(actual: f32, expected: f32, eps: f32) {
	assert!(
		(actual - expected).abs() <= eps,
		"expected {expected}, got {actual} (eps {eps})"
	);
}

#[test]
fn current_offset_calibrator_averages_and_applies() {
	let mut cal = CurrentOffsetCalibrator::new(3);
	cal.add_sample(f32::NAN, 0.0, 0.0);
	cal.add_sample(0.1, -0.2, 0.3);
	cal.add_sample(0.3, -0.4, 0.5);
	cal.add_sample(0.2, -0.3, 0.4);

	assert!(cal.is_done());
	let (oa, ob, oc) = cal.offset().unwrap();
	assert_close(oa, 0.2, 1e-6);
	assert_close(ob, -0.3, 1e-6);
	assert_close(oc, 0.4, 1e-6);

	let (ia, ib, ic) = cal.apply(0.5, -0.1, 0.7);
	assert_close(ia, 0.3, 1e-6);
	assert_close(ib, 0.2, 1e-6);
	assert_close(ic, 0.3, 1e-6);

	cal.reset();
	assert!(!cal.is_done());
	assert!(cal.offset().is_none());
}

#[test]
fn encoder_zero_calibrator_handles_wrap() {
	let mut cal = EncoderZeroCalibrator::new(3);
	cal.add_sample(0.1);
	cal.add_sample(0.2);
	cal.add_sample(0.3);
	assert!(cal.is_done());
	assert_close(cal.zero_position_angle().unwrap(), 0.2, 1e-5);

	let mut wrap = EncoderZeroCalibrator::new(2);
	wrap.add_sample(3.0);
	wrap.add_sample(-3.0);
	let zero = wrap.zero_position_angle().unwrap();
	assert_close(Angle::diff(zero, PI).abs(), 0.0, 1e-3);
}

#[test]
fn phase_order_detector_distinguishes_normal_and_reversed() {
	let magnitude = 1.0;
	let (ia, ib, ic) = CoordinateTransform::inverse_clarke(0.0, magnitude);

	let mut normal = PhaseOrderDetector::new(3);
	for _ in 0..3 {
		normal.add_sample(ia, ib, ic);
	}
	assert!(normal.is_done());
	assert_eq!(normal.phase_order(), PhaseOrder::Normal);

	let (ra, rb, rc) = CoordinateTransform::inverse_clarke(0.0, -magnitude);
	let mut reversed = PhaseOrderDetector::new(3);
	for _ in 0..3 {
		reversed.add_sample(ra, rb, rc);
	}
	assert_eq!(reversed.phase_order(), PhaseOrder::Reversed);

	let (aa, ab, ac) = CoordinateTransform::inverse_clarke(magnitude, 0.0);
	let mut unknown = PhaseOrderDetector::new(3);
	for _ in 0..3 {
		unknown.add_sample(aa, ab, ac);
	}
	assert_eq!(unknown.phase_order(), PhaseOrder::Unknown);
}

#[test]
fn rs_estimator_recovers_phase_resistance() {
	let mut est = RsEstimator::new(4);
	for _ in 0..4 {
		est.add_sample(1.0, 0.5);
	}
	assert!(est.is_done());
	assert_close(est.resistance().unwrap(), 2.0, 1e-6);
}

#[test]
fn ls_estimator_recovers_phase_inductance() {
	let rs = 0.5;
	let ls = 0.002;
	let dt = 1e-4;
	let mut est = LsEstimator::new(rs, 6);
	let mut current = 0.0;
	est.add_sample(dt, rs * current, current);
	for _ in 0..5 {
		let next = current + 0.1;
		let voltage = rs * next + ls * ((next - current) / dt);
		est.add_sample(dt, voltage, next);
		current = next;
	}
	assert!(est.is_done());
	assert_close(est.inductance().unwrap(), ls, 1e-6);
}

#[test]
fn flux_linkage_estimator_recovers_flux() {
	let rs = 0.5;
	let pole_pairs = 4;
	let flux = 0.02;
	let velocity = 10.0;
	let iq = 0.2;
	let uq = rs * iq + pole_pairs as f32 * velocity * flux;

	let mut est = FluxLinkageEstimator::new(rs, pole_pairs, 4);
	for _ in 0..4 {
		est.add_sample(velocity, iq, uq);
	}
	assert!(est.is_done());
	assert_close(est.flux_linkage().unwrap(), flux, 1e-6);
}

#[test]
fn motor_calibrator_runs_sequence_on_pmsm_plant() {
	let plant_default = PmsmPlantParam::default();
	let motor = MotorParam {
		pole_pairs: plant_default.pole_pairs,
		rs: 0.0,
		ls: 0.0,
		flux_linkage: 0.0,
		rated_current: 2.0,
		max_current: 3.0,
		max_velocity: 300.0,
		max_temperature: 80.0,
		nominal_bus_voltage: 24.0,
		min_bus_voltage: 18.0,
		max_bus_voltage: 30.0,
	};

	let param = MotorCalibratorParam {
		motor,
		current_offset_samples: 4,
		phase_order_samples: 4,
		encoder_zero_samples: 4,
		rs_samples: 20,
		ls_samples: 10,
		flux_linkage_samples: 20,
		align_voltage: 1.0,
		phase_order_voltage: 2.0,
		settle_time: 0.1,
		ls_decay_time: 0.02,
		flux_velocity: 20.0,
		flux_ramp_time: 0.2,
		flux_v_f_ratio: 0.06,
		flux_settle_time: 0.2,
                dead_time_voltage: 0.0,
	};

	let mut calibrator = MotorCalibrator::new(param);
	let mut plant = PmsmPlant::new(plant_default);
	let dt = 1e-4;
	let mut steps = 0;

	while !calibrator.is_done() && steps < 30000 {
		let (ia, ib, ic) = plant.phase_currents();
		calibrator.set_input(MotorCalibratorInput {
			position_meas: plant.position(),
			velocity_meas: plant.velocity(),
			phase_current_a: ia,
			phase_current_b: ib,
			phase_current_c: ic,
			bus_voltage_meas: 24.0,
		});
		calibrator.update(dt);
		let (ua, ub, uc) = calibrator.output();
		plant.step(dt, ua, ub, uc);
		steps += 1;
	}

	assert_eq!(calibrator.stage(), MotorCalibrationStage::Done);
	let result = calibrator.result().unwrap();
	assert_close(result.current_offset.0, 0.0, 1e-2);
	assert_eq!(result.phase_order, Some(PhaseOrder::Normal));
	assert!(
		(result.rs - plant_default.rs).abs() < 0.15,
		"rs = {}",
		result.rs
	);
	assert!(
		(result.ls - plant_default.ls).abs() < 0.15e-3,
		"ls = {}",
		result.ls
	);
	assert!(
		(result.flux_linkage - plant_default.flux).abs() < 0.003,
		"flux = {}",
		result.flux_linkage
	);
	assert!(
		Angle::diff(result.zero_position_angle, 0.0).abs() < 0.2,
		"zero = {}",
		result.zero_position_angle
	);

	let mut updated = motor;
	result.apply_to_motor(&mut updated);
	assert_close(updated.rs, result.rs, 1e-6);
	assert_close(updated.ls, result.ls, 1e-6);
	assert_close(updated.flux_linkage, result.flux_linkage, 1e-6);
}
