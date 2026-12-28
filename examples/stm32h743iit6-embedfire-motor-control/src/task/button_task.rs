use defmt::info;
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::mode::Async;
use embassy_time::Timer;

#[embassy_executor::task(pool_size = 5)]
pub async fn button_task(mut btn: ExtiInput<'static, Async>, id: u8) {
	loop {
		btn.wait_for_falling_edge().await;
		Timer::after_millis(20).await;

		if btn.is_low() {
			info!("button {} pressed", id);
		}
	}
}
