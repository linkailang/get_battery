use linux_embedded_hal::I2cdev;
use BQ27220::Bq27220;
use log::{info, error, LevelFilter};
use std::env;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    // 初始化日志
    env_logger::Builder::new()
        .filter_level(LevelFilter::Info)
        .init();

    info!("开始监控 BQ27220 电池");

    // 从命令行参数获取 I2C 设备路径，例如 /dev/i2c-1
    let i2c_path = env::args().nth(1).unwrap_or_else(|| "/dev/i2c-1".to_string());
    info!("使用 I2C 设备: {}", i2c_path);

    // 打开 I2C 设备
    let i2c_dev = I2cdev::new(&i2c_path)?;
    info!("I2C 设备打开成功");

    // 创建 BQ27220 驱动实例，I2C 地址是 0x55
    let mut gauge = Bq27220::new(i2c_dev, 0x55);

    // 初始化芯片并检查
    if let Err(e) = gauge.init() {
        return Err(e.into());
    }
    info!("BQ27220 初始化完成");

    // 
    if let Err(e) = gauge.set_design_capacity(2000) {
        error!("设置设计容量失败: {}", e);
    } 

    // 循环读取电池信息
    loop {
        // 读取电量百分比
        let soc = match gauge.get_battery_level() {
            Ok(soc) => soc,
            Err(e) => {
                error!("获取电量百分比失败: {}", e);
                continue;
            }
        };
        // 读取电压 (mV)
        let voltage = match gauge.get_voltage() {
            Ok(v) => v,
            Err(e) => {
                error!("获取电压失败: {}", e);
                continue;
            }
        };
        // 读取电流 (mA)，正值充电，负值放电
        let current = match gauge.get_current() {
            Ok(c) => c,
            Err(e) => {
                error!("获取电流失败: {}", e);
                continue;
            }
        };
        // 读取温度 (°C)
        let temp = match gauge.get_temperature() {
            Ok(t) => t,
            Err(e) => {
                error!("获取温度失败: {}", e);
                continue;
            }
        };
        // 读取剩余容量 (mAh)
        let remaining_cap = match gauge.get_remaining_capacity() {
            Ok(rc) => rc,
            Err(e) => {
                error!("获取剩余容量失败: {}", e);
                continue;
            }
        };
        // 读取设计容量 (mAh)
        let design_cap = match gauge.get_design_capacity() {
            Ok(dc) => dc,
            Err(e) => {
                error!("获取设计容量失败: {}", e);
                continue;
            }
        };
        // 读取充满电时的容量 (mAh)
        let full_cap = match gauge.get_full_capacity() {
            Ok(fc) => fc,
            Err(e) => {
                error!("获取充满容量失败: {}", e);
                continue;
            }
        };
        // 读取预计放电时间 (分钟)
        let time_to_empty = match gauge.get_time_to_empty() {
            Ok(tte) => tte,
            Err(e) => {
                error!("获取预计放电时间失败: {}", e);
                -1
            }
        };
        // 读取预计充满电时间 (分钟)
        let time_to_full = match gauge.get_time_to_full() {
            Ok(ttf) => ttf,
            Err(e) => {
                error!("获取预计充满时间失败: {}", e);
                -1
            }
        };

        // 打印信息
        println!("电量: {}%", soc);
        println!("电压: {} mV", voltage);
        println!("电流: {} mA", current);
        println!("温度: {} °C", temp);
        println!("剩余/设计/充满容量: {}/{}({}) mAh", remaining_cap, full_cap, design_cap);

        if current > 0 {
            println!("状态: 正在充电");
            if time_to_full > 0 {
                println!("预计充满时间: {} 分钟", time_to_full);
            }
        } else if current < 0 {
            println!("状态: 正在放电");
            if time_to_empty > 0 {
                println!("预计放电时间: {} 分钟", time_to_empty);
            }
        } else {
            println!("状态: 静止");
        }

        // 等待 5 秒再读取下一次
        std::thread::sleep(std::time::Duration::from_secs(5));
    }

    // unreachable due to infinite loop
    // Ok(())
}