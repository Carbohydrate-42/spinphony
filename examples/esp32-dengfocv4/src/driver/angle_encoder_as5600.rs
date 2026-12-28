use core::f32::consts::PI;
use esp_hal::i2c::master::I2c;
use esp_hal::Async;

///
/// todo : immigrate 'esp_hal::i2c::master::Error' and 'esp_hal::i2c::master::I2c' platform specified definition to standard embedded-hal-async / embedded-hal interface
///
pub struct AngleEncoderAs5600<'a> {
	i2c: I2c<'a, Async>,
}

impl<'a> AngleEncoderAs5600<'a> {
	pub const AS5600_DEFAULT_ADDR: u8 = 0x36;
	pub const AS5600_ANGLE_HIGH: u8 = 0x0C;
	pub const AS5600_ANGLE_LOW: u8 = 0x0D;
	pub fn new(i2c: I2c<'a, Async>) -> Self {
		Self {
			i2c
		}
	}

	/// Get raw angle value
	///
	/// return \[0, 4096\]
	async fn get_raw_angle(&mut self) -> Result<u16, esp_hal::i2c::master::Error> {
		let mut buf = [0u8; 2];
		self.i2c
			.write_read_async(
				Self::AS5600_DEFAULT_ADDR,
				&[Self::AS5600_ANGLE_HIGH],
				&mut buf)
			.await?;
		Ok(u16::from_be_bytes(buf))
	}

	/// Get angle in radians
	///
	/// return \[0, 2π\]
	pub async fn get_angle(&mut self) -> Result<f32, esp_hal::i2c::master::Error> {
		let raw = self.get_raw_angle().await? as f32;
		Ok(raw * 2.0 * PI / 4096.0)
	}
}
