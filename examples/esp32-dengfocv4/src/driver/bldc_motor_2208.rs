use defmt::trace;
use esp_hal::ledc::channel::{Channel, ChannelIFace};
use esp_hal::ledc::LowSpeed;
use spinphony::domain::MotorParam;

pub struct BldcMotor2208<'a> {
	pwm_a: Channel<'a, LowSpeed>,
	pwm_b: Channel<'a, LowSpeed>,
	pwm_c: Channel<'a, LowSpeed>,

	pub voltage_limit: f32,

	pub dir: i8,
	pub voltage_power_supply: f32,
	pub pole_pairs: u8,

	/// motor single phase resistor /Ohm
	pub r_s : f32,
	/// motor single phase inductance /H
	pub l_s : f32,
}

impl<'a> BldcMotor2208<'a> {
	pub fn new(
		pwm_a: Channel<'a, LowSpeed>,
		pwm_b: Channel<'a, LowSpeed>,
		pwm_c: Channel<'a, LowSpeed>,
		voltage_limit: f32,
		dir: i8,
	) -> Self {
		Self {
			pwm_a,
			pwm_b,
			pwm_c,
			voltage_limit: voltage_limit.clamp(0.0, 12.0),
			dir,
			voltage_power_supply: 12.0,
			pole_pairs: 7,

			r_s: 8.25,
			l_s: 4.256e-3,
		}
	}

	/// 转化为 `MotorParam`。磁链与额定限值为示例估计值，实际请以实测 / 辨识为准。
	pub fn motor_param(&self) -> MotorParam {
		MotorParam {
			pole_pairs: self.pole_pairs,
			rs: self.r_s,
			ls: self.l_s,
			flux_linkage: 0.004,
			rated_current: 1.5,
			max_current: 3.0,
			max_velocity: 300.0,
			max_temperature: 80.0,
			nominal_bus_voltage: self.voltage_power_supply,
			min_bus_voltage: 9.0,
			max_bus_voltage: 15.0,
		}
	}

	/// transfer voltage to duty \[0, 100\]
	pub fn voltage_to_duty_pct(voltage: f32, supply_voltage: f32) -> u8 {
		((voltage / supply_voltage) * 100.0).clamp(0.0, 100.0) as u8
	}

	/// output three phase PWM
	pub fn set_pwm_output(&mut self, ua: f32, ub: f32, uc: f32) {
		let ua = ua.clamp(0.0, self.voltage_limit);
		let ub = ub.clamp(0.0, self.voltage_limit);
		let uc = uc.clamp(0.0, self.voltage_limit);

		let pwm_a_duty_pct = Self::voltage_to_duty_pct(ua, self.voltage_power_supply);
		let pwm_b_duty_pct = Self::voltage_to_duty_pct(ub, self.voltage_power_supply);
		let pwm_c_duty_pct = Self::voltage_to_duty_pct(uc, self.voltage_power_supply);

		self.pwm_a.set_duty(pwm_a_duty_pct).unwrap();
		self.pwm_b.set_duty(pwm_b_duty_pct).unwrap();
		self.pwm_c.set_duty(pwm_c_duty_pct).unwrap();

		trace!(
            "PWM output - ua ({}v {}%), ub ({}v {}%), uc ({}v {}%)",
            ua,
            pwm_a_duty_pct,
            ub,
            pwm_b_duty_pct,
            uc,
            pwm_c_duty_pct
        );
	}
}
