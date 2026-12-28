use defmt::info;
use embassy_executor::{task};
use embassy_time::{Duration, Timer};
use esp_hal::rmt::{Channel, ConstChannelAccess, Tx};
use esp_hal::{
    gpio::Level,
    rmt::{PulseCode, TxChannelAsync},
    time::Rate,
    timer::timg::TimerGroup,
    Async,
};

#[task]
pub async fn rmt_ws2812_sample_task(mut channel: Channel<Async, ConstChannelAccess<Tx, 0>>) {
    loop {
        info!("红色");
        send_rgbw(&mut channel, 255, 0, 0, 0).await;
        Timer::after(Duration::from_secs(1)).await;

        info!("绿色");
        send_rgbw(&mut channel, 0, 255, 0, 0).await;
        Timer::after(Duration::from_secs(1)).await;

        info!("蓝色");
        send_rgbw(&mut channel, 0, 0, 255, 0).await;
        Timer::after(Duration::from_secs(1)).await;

        // w 通道好像没用, 这个是rgb三色全开合成出来的
        info!("白色");
        send_rgbw(&mut channel, 255, 255, 255, 255).await;
        Timer::after(Duration::from_secs(1)).await;

        info!("呼吸灯(一个周期)");
        breathing_led_once(&mut channel).await;

        info!("彩虹呼吸灯(一个周期)");
        rainbow_breathing_once(&mut channel).await;
    }
}

async fn send_rgbw(channel: &mut impl TxChannelAsync, r: u8, g: u8, b: u8, w: u8) {
    let mut pulses: [u32; 33] = [PulseCode::empty(); 33];
    let mut idx = 0;

    // WS2812B RGBW 顺序通常是 G R B W
    for &byte in &[g, r, b, w] {
        for bit_pos in (0..8).rev() {
            let bit = (byte >> bit_pos) & 1;
            pulses[idx] = match bit {
                // 高 36ns 低 14ns
                1 => PulseCode::new(Level::High, 36, Level::Low, 14), // T1H + T1L
                // 高 36ns 低 14ns
                _ => PulseCode::new(Level::High, 14, Level::Low, 36), // T0H + T0L
            };
            idx += 1;
        }
    }

    pulses[idx] = PulseCode::empty(); // latch
    idx += 1;

    channel.transmit(&pulses[..idx]).await.unwrap();
}

/// 线性插值函数，方便计算渐变亮度
fn lerp(start: u8, end: u8, t: f32) -> u8 {
    // 不使用 FloatCore::round 方法
    // (start as f32 + (end as f32 - start as f32) * t).round() as u8;

    let val = start as f32 + (end as f32 - start as f32) * t;
    (val + 0.5) as u8
}
async fn breathing_led_once(channel: &mut impl TxChannelAsync) {
    // 亮度从0到最大（255）
    for i in 0..=100 {
        let t = i as f32 / 100.0;
        let brightness = lerp(0, 255, t);
        // 这里用单色蓝色呼吸，你可以改成任何颜色
        send_rgbw(channel, 0, 0, brightness, 0).await;
        Timer::after(Duration::from_millis(20)).await;
    }

    // 亮度从最大（255）到0
    for i in (0..=100).rev() {
        let t = i as f32 / 100.0;
        let brightness = lerp(0, 255, t);
        send_rgbw(channel, 0, 0, brightness, 0).await;
        Timer::after(Duration::from_millis(20)).await;
    }
}

async fn rainbow_breathing_once(channel: &mut impl TxChannelAsync) {
    for hue in 0..360 {
        let (r, g, b) = hsv_to_rgb(hue, 1.0, 1.0);
        send_rgbw(channel, r, g, b, 0).await;
        Timer::after(Duration::from_millis(20)).await;
    }
}

/// 这是一个简单的 HSV 转 RGB 的示范函数
fn hsv_to_rgb(h: u16, s: f32, v: f32) -> (u8, u8, u8) {
    let c = v * s;
    let x = c * (1.0 - (((h as f32 / 60.0) % 2.0) - 1.0).abs());
    let m = v - c;

    let (r1, g1, b1) = match h {
        0..=59 => (c, x, 0.0),
        60..=119 => (x, c, 0.0),
        120..=179 => (0.0, c, x),
        180..=239 => (0.0, x, c),
        240..=299 => (x, 0.0, c),
        _ => (c, 0.0, x),
    };

    (
        ((r1 + m) * 255.0) as u8,
        ((g1 + m) * 255.0) as u8,
        ((b1 + m) * 255.0) as u8,
    )
}
