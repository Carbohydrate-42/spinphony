use embassy_stm32::timer::complementary_pwm::ComplementaryPwm;
use embassy_stm32::timer::Channel;
use spinphony::domain::MotorParam;

pub struct PmsmMotor42JSF840AS10008<'a, TIM: embassy_stm32::timer::AdvancedInstance4Channel> {
	// three couple of complementary pwm
	complementary_pwm: ComplementaryPwm<'a, TIM>,

	/// /V
	pub voltage_limit: f32,

	// +1 or -1
	pub dir: i8,

	/// /V
	pub voltage_power_supply: f32,
	pub pole_pairs: u8,

	/// motor single phase resistor /Ohm
	pub r_s: f32,
	/// motor single phase inductance /H
	pub l_s: f32,
}


impl<'a, TIM: embassy_stm32::timer::AdvancedInstance4Channel> PmsmMotor42JSF840AS10008<'a, TIM> {
	pub fn new(
		complementary_pwm: ComplementaryPwm<'a, TIM>,
		voltage_limit: f32,
		dir: i8,
	) -> Self {
		Self {
			complementary_pwm,
			voltage_limit,
			dir,
			// NOTICE : this motor support 24V DC
			voltage_power_supply: 24.0,

			pole_pairs: 4,

			r_s: 0.59,
			l_s: 0.66e-3,
		}
	}

	/// 转化为 `MotorParam`。磁链与额定限值为示例估计值，实际请以实测 / 辨识为准。
	pub fn motor_param(&self) -> MotorParam {
		MotorParam {
			pole_pairs: self.pole_pairs,
			rs: self.r_s,
			ls: self.l_s,
			flux_linkage: 0.01,
			rated_current: 2.0,
			max_current: 4.0,
			max_velocity: 300.0,
			max_temperature: 80.0,
			nominal_bus_voltage: self.voltage_power_supply,
			min_bus_voltage: 20.0,
			max_bus_voltage: 28.0,
		}
	}

	pub fn voltage_to_duty_pct(voltage: f32, supply_voltage: f32) -> u8 {
		((voltage / supply_voltage) * 100.0).clamp(0.0, 100.0) as u8
	}

	pub fn get_pwm_duty(&self, a: f32, b: f32, c: f32) -> (f32, f32, f32) {
		// 假设 a,b,c 已经是 0~Vbus

		let vbus = self.voltage_power_supply;

		let mut a = a;
		let mut b = b;
		let mut c = c;

		// 防止过调制（归一化）
		let max_v = a.max(b).max(c);
		if max_v > vbus {
			let scale = vbus / max_v;
			a *= scale;
			b *= scale;
			c *= scale;
		}

		let duty_a = (a / vbus).clamp(0.0, 1.0);
		let duty_b = (b / vbus).clamp(0.0, 1.0);
		let duty_c = (c / vbus).clamp(0.0, 1.0);

		(duty_a, duty_b, duty_c)
	}

	pub fn set_pwm_output(&mut self, a: f32, b: f32, c: f32) {
		let max = self.complementary_pwm.get_max_duty();
		let (da, db, dc) = self.get_pwm_duty(a, b, c);
		self.complementary_pwm.set_duty(Channel::Ch1, (da * max as f32) as u32);
		self.complementary_pwm.set_duty(Channel::Ch2, (db * max as f32) as u32);
		self.complementary_pwm.set_duty(Channel::Ch3, (dc * max as f32) as u32);
	}
}
