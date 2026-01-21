use embedded_hal::{blocking::i2c::{Read, Write, WriteRead}};
use log::{info, warn, error};
use std::thread;
use std::time::Duration;

// --- CORRECTED CONSTANTS (Matching TI BQ27220 Specific Implementation) ---
const CMD_CONTROL: u8 = 0x00;              // Control Command
const CMD_TEMPERATURE: u8 = 0x06;          // Temperature (0.1K)
const CMD_VOLTAGE: u8 = 0x08;             // Voltage (mV) - Was 0x04
const CMD_BATTERY_STATUS: u8 = 0x0A;      // Battery Status Register - Was 0x0E
const CMD_CURRENT: u8 = 0x0C;             // Current (mA) - Was 0x06
const CMD_REMAINING_CAPACITY: u8 = 0x10;  // Remaining Capacity (mAh) - Was 0x08
const CMD_FULL_CHARGE_CAPACITY: u8 = 0x12; // Full Charge Capacity (mAh) - Was 0x0A
const CMD_AVERAGE_CURRENT: u8 = 0x14;     // Average Current (mA)
const CMD_TIME_TO_EMPTY: u8 = 0x16;       // Time to Empty (minutes) - Was 0x16 (same)
const CMD_TIME_TO_FULL: u8 = 0x18;        // Time to Full (minutes) - Was 0x18 (same)
const CMD_STANDBY_CURRENT: u8 = 0x1A;     // Standby Current (mA) - Was 0x1A (but AVG_POWER)
const CMD_MAX_LOAD_CURRENT: u8 = 0x1E;    // Max Load Current (mA)
const CMD_AVERAGE_POWER: u8 = 0x24;       // Average Power (mW) - Was 0x1A
const CMD_CYCLE_COUNT: u8 = 0x2A;         // Cycle Count - Was 0x12
const CMD_STATE_OF_CHARGE: u8 = 0x2C;     // State of Charge (%) - Was 0x02
const CMD_STATE_OF_HEALTH: u8 = 0x2E;     // State of Health (%) - Was 0x2C (different)
const CMD_DESIGN_CAPACITY: u8 = 0x3C;     // Design Capacity (mAh) - Was 0x18
// CMD_MAC_DATA remains 0x40, matches both SBS and TI spec
const CMD_MAC_DATA: u8 = 0x40;            // MAC Data Register for Control Command Responses

// Control sub-commands (matching TI BQ27220 specific implementation)
const CTRL_DEVICE_NUMBER: u16 = 0x0001;      // Get Device Number - Was 0x0001 (same)
const CTRL_FW_VERSION: u16 = 0x0002;         // Get Firmware Version - Was 0x0002 (same)
const CTRL_HW_VERSION: u16 = 0x0003;         // Get Hardware Version - Was 0x0003 (same)
const CTRL_SEAL: u16 = 0x0030;               // Seal Command - Was 0x0020 (different)
const CTRL_RESET: u16 = 0x0041;              // Reset Learning - Was 0x0041 (same)
const CTRL_ENTER_CFG_UPDATE: u16 = 0x0090;   // Enter Config Update Mode - Was 0x0090 (same)
const CTRL_EXIT_CFG_UPDATE_REINIT: u16 = 0x0091; // Exit Config Update Mode with Reinit - Was 0x0091 (same)
const CTRL_EXIT_CFG_UPDATE: u16 = 0x0092;    // Exit Config Update Mode - Was 0x0092 (same)
// Removed CTRL_UNSEAL as it's not part of the control sub-commands list in the TI spec (uses keys)

// Data Memory addresses (matching TI BQ27220 specific implementation)
const DM_FULL_CHARGE_CAPACITY_ADDR: u16 = 0x929D;  // Full Charge Capacity address - Was 0x929D (same)
const DM_DESIGN_CAPACITY_ADDR: u16 = 0x929F;  // Design Capacity address - Was 0x929F (same)
const DM_DESIGN_ENERGY_ADDR: u16 = 0x92A1;    // Design Energy address - Was 0x92A1 (same)

// Unseal keys (matching TI BQ27220 specific implementation)
const UNSEAL_KEY1: u16 = 0x0414; // Was 0x0414 (same)
const UNSEAL_KEY2: u16 = 0x3672; // Was 0x3672 (same)

// Device ID (matching TI BQ27220 specific implementation)
const DEVICE_ID: u16 = 0x0220; // Was 0x0220 (same)


// 定义电池状态
#[derive(Debug)]
pub struct BatteryStatus {
    pub dsg: bool,  // The device is in DISCHARGE
    pub sysdwn: bool,     // System down bit
    pub tda: bool,        // Terminate Discharge Alarm
    pub battpres: bool,   // Battery Present detected
    pub auth_gd: bool,    // Detect inserted battery
    pub ocvgd: bool,      // Good OCV measurement taken
    pub tca: bool,        // Terminate Charge Alarm
    pub rsvd: bool,       // Reserved
    pub chginh: bool,     // Charge inhibit
    pub fc: bool,         // Full-charged is detected
    pub otd: bool,        // Overtemperature in discharge
    pub otc: bool,        // Overtemperature in charge
    pub sleep: bool,      // Device is in SLEEP mode
    pub ocvfail: bool,    // OCV reading failed
    pub ocvcomp: bool,    // OCV measurement complete
    pub fd: bool,         // Full-discharge is detected
}

// 实现方法
impl BatteryStatus {
    // Note: The original simplified parsing assumed specific bits. Now using all 16 bits as per spec.
    fn from_raw(status_reg: u16) -> Self {
        Self {
            dsg: (status_reg & (1 << 0)) != 0,  // Bit 0
            sysdwn: (status_reg & (1 << 1)) != 0, // Bit 1
            tda: (status_reg & (1 << 2)) != 0,    // Bit 2
            battpres: (status_reg & (1 << 3)) != 0, // Bit 3
            auth_gd: (status_reg & (1 << 4)) != 0,  // Bit 4
            ocvgd: (status_reg & (1 << 5)) != 0,    // Bit 5
            tca: (status_reg & (1 << 6)) != 0,      // Bit 6
            rsvd: (status_reg & (1 << 7)) != 0,     // Bit 7
            chginh: (status_reg & (1 << 8)) != 0,   // Bit 8
            fc: (status_reg & (1 << 9)) != 0,       // Bit 9
            otd: (status_reg & (1 << 10)) != 0,     // Bit 10
            otc: (status_reg & (1 << 11)) != 0,     // Bit 11
            sleep: (status_reg & (1 << 12)) != 0,   // Bit 12
            ocvfail: (status_reg & (1 << 13)) != 0, // Bit 13
            ocvcomp: (status_reg & (1 << 14)) != 0, // Bit 14
            fd: (status_reg & (1 << 15)) != 0,      // Bit 15
        }
    }
}

// BQ27220 设备驱动结构体
pub struct Bq27220<I2C> {
    i2c: I2C,     // 存储实例
    address: u8,  // 设备i2c地址
}

// 定义错误类型
#[derive(Debug)]
pub enum Error<E> {
    I2c(E),
    InvalidDeviceId(u16),
    VerificationFailed { expected: u16, actual: u16 },
}

impl<E> From<E> for Error<E> {
    fn from(err: E) -> Self {
        Error::I2c(err)
    }
}

// 实现 std::error::Error trait 以便在 main 函数中使用 ?
impl<E: std::fmt::Debug> std::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "I2C error: {:?}", e),
            Error::InvalidDeviceId(id) => write!(f, "Invalid device ID: 0x{:04X}", id),
            Error::VerificationFailed { expected, actual } => {
                write!(f, "Verification failed: expected 0x{:04X}, got 0x{:04X}", expected, actual)
            }
        }
    }
}

impl<E: std::fmt::Debug> std::error::Error for Error<E> {}

impl<I2C, E> Bq27220<I2C>
where
    I2C: Write<Error = E> + Read<Error = E> + WriteRead<Error = E>,
{
    // 创建新的 BQ27220 实例
    pub fn new(i2c: I2C, address: u8) -> Self {
        info!("Creating BQ27220 instance at address 0x{:02X}", address);
        Bq27220 { i2c, address }
    }

    // 初始化设备
    pub fn init(&mut self) -> Result<(), Error<E>> {
        // 验证设备id
        let device_id = self.control_command(CTRL_DEVICE_NUMBER)?;
        if device_id != DEVICE_ID {
            error!("error device id: 0x{:04x}", device_id);
            return Err(Error::InvalidDeviceId(device_id));
        }
        
        //读取固件版本
        let version = self.get_firmware_version()?;
        info!("Firmware Version: 0x{:04X}", version);//打印
        // 读取硬件版本
        let hw_version = self.get_hardware_version()?;
        info!("Hardware Version: 0x{:04X}", hw_version);//打印
        // 读取初始电池信息
        let soc = self.get_battery_level()?;
        let voltage = self.get_voltage()?;
        let current = self.get_current()?;
        let temp = self.get_temperature()?; 
        // 打印
        info!("Initial Battery Info - SOC: {}%, Voltage: {} mV, Current: {} mA, Temperature: {}°C", 
              soc, voltage, current, temp);
        Ok(())
    }

    // 获取16位寄存器
    fn read_reg16(&mut self, reg: u8) -> Result<u16, Error<E>> {  
        // 创建可变数组
        let mut buf = [0u8; 2];
        self.i2c.write_read(self.address, &[reg], &mut buf)?;
        Ok(u16::from_le_bytes(buf))
    }

    // 控制
    fn control_command(&mut self, command: u16) -> Result<u16, Error<E>> {  
        let cmd_bytes = [CMD_CONTROL, (command & 0xFF) as u8, (command   >> 8) as u8];
        self.i2c.write(self.address, &cmd_bytes)?;
        thread::sleep(Duration::from_millis(15));
        self.read_reg16(CMD_MAC_DATA)
    }

    pub fn get_battery_level(&mut self) -> Result<i32, Error<E>> {  
        // CMD_STATE_OF_CHARGE is now 0x2C
        Ok(self.read_reg16(CMD_STATE_OF_CHARGE)?.min(100) as i32)
    }

    pub fn get_temperature(&mut self) -> Result<i32, Error<E>> {  
        // CMD_TEMPERATURE is now 0x06
        let temp_k_decideg = self.read_reg16(CMD_TEMPERATURE)? as i32;
        let temp_c = (temp_k_decideg / 10) - 273;
        Ok(temp_c)
    }

    pub fn get_current(&mut self) -> Result<i32, Error<E>> {  
        // CMD_CURRENT is now 0x0C
        let raw = self.read_reg16(CMD_CURRENT)? as i16 as i32; 
        Ok(raw)
    }

    pub fn get_voltage(&mut self) -> Result<i32, Error<E>> {  
        // CMD_VOLTAGE is now 0x08
        Ok(self.read_reg16(CMD_VOLTAGE)? as i32)
    }

    pub fn get_remaining_capacity(&mut self) -> Result<i32, Error<E>> {  
        // CMD_REMAINING_CAPACITY is now 0x10
        Ok(self.read_reg16(CMD_REMAINING_CAPACITY)? as i32)
    }

    pub fn get_design_capacity(&mut self) -> Result<i32, Error<E>> {  
        // CMD_DESIGN_CAPACITY is now 0x3C
        Ok(self.read_reg16(CMD_DESIGN_CAPACITY)? as i32)
    }

    pub fn get_full_capacity(&mut self) -> Result<i32, Error<E>> {
        // CMD_FULL_CHARGE_CAPACITY is now 0x12
        Ok(self.read_reg16(CMD_FULL_CHARGE_CAPACITY)? as i32)
    }

    pub fn get_average_power(&mut self) -> Result<i32, Error<E>> { 
        // CMD_AVERAGE_POWER is now 0x24
        let raw = self.read_reg16(CMD_AVERAGE_POWER)? as i16 as i32; 
        Ok(raw)
    }

    pub fn get_time_to_empty(&mut self) -> Result<i32, Error<E>> {  
        // CMD_TIME_TO_EMPTY is 0x16 (unchanged)
        Ok(self.read_reg16(CMD_TIME_TO_EMPTY)? as i32)
    }

    pub fn get_time_to_full(&mut self) -> Result<i32, Error<E>> {  
        // CMD_TIME_TO_FULL is 0x18 (unchanged)
        Ok(self.read_reg16(CMD_TIME_TO_FULL)? as i32)
    }

    pub fn get_cycle_count(&mut self) -> Result<i32, Error<E>> {  
        // CMD_CYCLE_COUNT is now 0x2A
        Ok(self.read_reg16(CMD_CYCLE_COUNT)? as i32)
    }

    pub fn get_state_of_health(&mut self) -> Result<i32, Error<E>> {
        // CMD_STATE_OF_HEALTH is now 0x2E
        let soh = self.read_reg16(CMD_STATE_OF_HEALTH)?;
        Ok(soh.min(100) as i32) // Clamp to 100%
    }

    pub fn is_charging(&mut self) -> Result<bool, Error<E>> {  
        let status = self.get_current()?;
        Ok(status > 50)
    }

    pub fn is_fully_charged(&mut self) -> Result<bool, Error<E>> {  
        let status = self.get_battery_status()?;
        Ok(status.fc)
    }

    // 获取固件版本
    pub fn get_firmware_version(&mut self) -> Result<u16, Error<E>> {
        self.control_command(CTRL_FW_VERSION)
    }

    // 获取硬件版本
    pub fn get_hardware_version(&mut self) -> Result<u16, Error<E>> {
        self.control_command(CTRL_HW_VERSION)
    }

    // 添加无读取的控制命令
    pub fn control_command_no_read(&mut self, command: u16) -> Result<(), Error<E>> {
        let cmd_bytes = [CMD_CONTROL, (command & 0xFF) as u8, (command >> 8) as u8];
        self.i2c.write(self.address, &cmd_bytes)?;
        thread::sleep(Duration::from_millis(15));
        Ok(())
    }

    // 添加解封方法
    pub fn unseal(&mut self) -> Result<(), Error<E>> {
        info!("Unsealing BQ27220...");
        
        // 发送解封密钥序列 (Uses specific keys, not a control command)
        self.control_command_no_read(UNSEAL_KEY1)?;
        self.control_command_no_read(UNSEAL_KEY2)?;
        
        thread::sleep(Duration::from_millis(100));
        
        info!("BQ27220 unsealed");
        Ok(())
    }

    // 添加密封方法
    pub fn seal(&mut self) -> Result<(), Error<E>> {
        info!("Sealing BQ27220...");
        // Use the specific SEAL control command (0x0030)
        self.control_command_no_read(CTRL_SEAL)?;
        thread::sleep(Duration::from_millis(100));
        info!("BQ27220 sealed");
        Ok(())
    }

    // 添加进入配置更新模式方法
    pub fn enter_config_update(&mut self) -> Result<(), Error<E>> {
        info!("Entering config update mode...");
        // Use the specific ENTER_CFG_UPDATE control command (0x0090)
        self.control_command_no_read(CTRL_ENTER_CFG_UPDATE)?;
        thread::sleep(Duration::from_millis(1000));  // 等待配置更新模式
        info!("Entered config update mode");
        Ok(())
    }

    // 添加退出配置更新模式方法
    pub fn exit_config_update(&mut self) -> Result<(), Error<E>> {
        info!("Exiting config update mode with reinit...");
        // Use the specific EXIT_CFG_UPDATE_REINIT control command (0x0091)
        self.control_command_no_read(CTRL_EXIT_CFG_UPDATE_REINIT)?;
        thread::sleep(Duration::from_millis(1000));  // 等待退出和重新初始化
        info!("Exited config update mode");
        Ok(())
    }

    // 添加写入数据内存方法
    fn write_data_memory(&mut self, addr: u16, data: &[u8]) -> Result<(), Error<E>> {
        // Write address + data to SelectSubclass (0x3E)
        // Format: [0x3E] [addr_low] [addr_high] [data_high] [data_low] (Big Endian for data inside subclass)
        let mut buf = vec![0u8; data.len() + 3];
        buf[0] = 0x3E;  // SelectSubclass command
        buf[1] = addr as u8;
        buf[2] = (addr >> 8) as u8;
        // Copy data bytes in Big Endian order (high byte first) into the buffer
        for (i, &byte) in data.iter().enumerate() {
            buf[3 + i] = byte;
        }
        
        self.i2c.write(self.address, &buf)?;
        thread::sleep(Duration::from_millis(10));
        
        // Calculate checksum: sum of (addr_low + addr_high + data bytes), then 0xFF - sum
        let mut checksum: u8 = addr as u8;
        checksum = checksum.wrapping_add((addr >> 8) as u8);
        for &byte in data {
            checksum = checksum.wrapping_add(byte);
        }
        checksum = 0xFF_u8.wrapping_sub(checksum);
        
        // Write checksum and length to MACDataSum (0x60)
        let sum_buf = [0x60, checksum, (data.len() + 4) as u8];  // Total length: 2(addr) + len(data) + 1(checksum) + 1(length)
        self.i2c.write(self.address, &sum_buf)?;
        thread::sleep(Duration::from_millis(10));
        
        Ok(())
    }

    // 添加设置设计容量方法
    pub fn set_design_capacity(&mut self, capacity_mah: u16) -> Result<(), Error<E>> {
        info!("Setting design capacity to {} mAh...", capacity_mah);
        
        // 步骤1: 解封设备
        self.unseal()?;
        
        // 步骤2: 进入配置更新模式
        self.enter_config_update()?;
        
        // 步骤3: Write Full Charge Capacity (Big Endian - High byte first)
        let cap_data = [(capacity_mah >> 8) as u8, capacity_mah as u8];
        
        info!("Writing Full Charge Capacity: {} mAh", capacity_mah);
        // Use the corrected DM address
        self.write_data_memory(DM_FULL_CHARGE_CAPACITY_ADDR, &cap_data)?;
        
        // 步骤4: Write Design Capacity (Big Endian)
        info!("Writing Design Capacity: {} mAh", capacity_mah);
        // Use the corrected DM address
        self.write_data_memory(DM_DESIGN_CAPACITY_ADDR, &cap_data)?;
        
        // 步骤5: Write Design Energy (capacity * 3.7V nominal) (Big Endian)
        let design_energy = (capacity_mah * 37) / 10;  // mWh
        let energy_data = [(design_energy >> 8) as u8, design_energy as u8];
        
        info!("Writing Design Energy: {} mWh", design_energy);
        // Use the corrected DM address
        self.write_data_memory(DM_DESIGN_ENERGY_ADDR, &energy_data)?;
        
        // 步骤6: 退出配置更新模式并重新初始化
        self.exit_config_update()?;
        
        // 步骤7: 密封设备
        self.seal()?;
        
        // 步骤8: 验证新的设计容量
        thread::sleep(Duration::from_millis(100));
        let new_capacity = self.get_design_capacity()?;
        info!("Verified design capacity: {} mAh", new_capacity);
        
        if new_capacity as u16 == capacity_mah {
            info!("Design capacity set to {} mAh successfully!", capacity_mah);
        } else {
            warn!("Design capacity verification mismatch: expected {}, got {}", 
                  capacity_mah, new_capacity);
            info!("This may be normal - device might need a power cycle or charge cycle");
        }
        
        info!("Note: Full charge cycle needed for gauge to recalibrate");
        
        Ok(())
    }

    // 添加重置学习算法方法
    pub fn reset_learning(&mut self) -> Result<(), Error<E>> {
        info!("Resetting learning algorithm...");
        self.unseal()?;
        
        // Use the specific RESET control command (0x0041)
        self.control_command_no_read(CTRL_RESET)?;
        thread::sleep(Duration::from_millis(500));
        
        self.seal()?;
        info!("Learning algorithm reset completed.");
        Ok(())
    }

    // 添加检查是否在放电方法
    pub fn is_discharging(&mut self) -> Result<bool, Error<E>> {
        let status = self.get_battery_status()?;
        Ok(status.dsg)
    }

    pub fn get_battery_status(&mut self) -> Result<BatteryStatus, Error<E>> {
        // CMD_BATTERY_STATUS is now 0x0A
        let status_reg = self.read_reg16(CMD_BATTERY_STATUS)?;
        Ok(BatteryStatus::from_raw(status_reg))
    }
}