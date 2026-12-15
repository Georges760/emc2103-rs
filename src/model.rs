//! A model of the EMC2103 for emulators and tests: the device as its SMBus, its pins and its
//! diodes see it.
//!
//! [`Emc2103`] answers the bus through [`I2cTarget`], with the Send Byte, Write Byte, Read Byte and
//! Receive Byte protocols: a read returns the selected register, again at each byte, with no
//! auto-increment. Time goes on with [`Emc2103::advance`]:
//!
//! - the temperature conversions at the configured rate, with the digital averaging of the
//!   external channels, the fault queue, the high, low and critical limits, the hardware shutdown
//!   comparison and the Look-Up Table;
//! - the fan driver: the direct setting (with or without ramp rate control), the RPM-based Fan
//!   Speed Control algorithm, the spin up routine, the stall and drive fail detection and the
//!   power-up watchdog.
//!
//! The board sets what the device measures ([`Emc2103::set_temperature`],
//! [`Emc2103::set_diode_fault`], [`Emc2103::set_fan_rpm`], [`Emc2103::set_gpio_input`]) and reads
//! its outputs ([`Emc2103::pwm_duty`], [`Emc2103::alert`], [`Emc2103::sys_shdn`],
//! [`Emc2103::gpio_level`]).
//!
//! What the model assumes where the datasheet gives no figure:
//!
//! - The RPM-based Fan Speed Control algorithm is a PID controller with the gains, derivative
//!   options, error window, fan step and minimum drive of the registers. It reaches the TACH
//!   Target, but its steps are its own: the device's arithmetic is not published.
//! - In continuous conversion, the channels are converted every 125 ms.
//! - With automatic beta detection, the BETA bits read `111b`.
//! - The TRIP_SET Voltage register keeps its power-up value, `FFh`.
//!
//! Not modelled: the EEPROM loader of the EMC2103-4, the SMBus timeout, and the conversion time
//! of the dynamic averaging (a conversion is instantaneous).
//!
//! ```
//! # #[cfg(feature = "sync")] {
//! use emc2103::model::{Emc2103, Straps};
//! use emc2103::{Channel, Product, DEFAULT_ADDRESS, EMC2103};
//! use i2c_target::Controller;
//!
//! let mut device = Emc2103::new(Product::EMC2103_2_4, Straps::default());
//! device.set_temperature(Channel::External1, 52.5);
//! // The first conversion, 175 ms after power-up.
//! device.advance(200_000_000);
//!
//! let mut emc2103 = EMC2103::new(Controller::new(DEFAULT_ADDRESS, &mut device)).unwrap();
//! assert_eq!(emc2103.temperature(Channel::External1).unwrap(), 52.5);
//! emc2103.set_fan_drive(128).unwrap();
//! drop(emc2103);
//!
//! // The spin up routine: full scale, then 60 %, then the setting.
//! device.advance(100_000_000);
//! assert_eq!(device.fan_drive(), 255);
//! device.advance(500_000_000);
//! assert_eq!(device.fan_drive(), 128);
//! # }
//! ```

use i2c_target::I2cTarget;

use crate::{
    channel_reg, temperature_reg, Channel, Product, DEFAULT_ADDRESS, EMC2103_1_PRODUCT_ID,
    EMC2103_2_4_PRODUCT_ID, MANUFACTURER_ID,
};

const MS: u64 = 1_000_000;
/// Time from power-up to the first conversion of every channel.
const FIRST_CONVERSION_NS: u64 = 175 * MS;
/// Period of the continuous conversion.
const CONTINUOUS_NS: u64 = 125 * MS;
/// Time from power-up after which the watchdog drives the fan at full scale.
const WATCHDOG_NS: u64 = 4_000 * MS;
/// Largest 13-bit TACH count.
const TACH_MAX: u16 = 0x1FFF;

const CRITICAL_TEMPERATURE: u8 = 0x0A;
const PUSHED_TEMPERATURE1: u8 = 0x0C;
const PUSHED_TEMPERATURE2: u8 = 0x0D;
const TRIP_SET_VOLTAGE: u8 = 0x10;
const IDEALITY1: u8 = 0x11;
const IDEALITY2: u8 = 0x12;
const BETA1: u8 = 0x14;
const BETA2: u8 = 0x15;
const REC: u8 = 0x17;
const TCRIT_STATUS: u8 = 0x1F;
const CONFIGURATION: u8 = 0x20;
const CONFIGURATION2: u8 = 0x21;
const INTERRUPT_STATUS: u8 = 0x23;
const HIGH_STATUS: u8 = 0x24;
const LOW_STATUS: u8 = 0x25;
const DIODE_FAULT: u8 = 0x26;
const FAN_STATUS: u8 = 0x27;
const INTERRUPT_ENABLE: u8 = 0x28;
const FAN_INTERRUPT_ENABLE: u8 = 0x29;
const PWM_CONFIG: u8 = 0x2A;
const PWM_BASE_FREQUENCY: u8 = 0x2B;
const FAN_SETTING: u8 = 0x40;
const PWM_DIVIDE: u8 = 0x41;
const FAN_CONFIGURATION1: u8 = 0x42;
const FAN_CONFIGURATION2: u8 = 0x43;
const GAIN: u8 = 0x45;
const FAN_SPIN_UP: u8 = 0x46;
const FAN_STEP: u8 = 0x47;
const FAN_MINIMUM_DRIVE: u8 = 0x48;
const VALID_TACH: u8 = 0x49;
const DRIVE_FAIL_BAND_LOW: u8 = 0x4A;
const DRIVE_FAIL_BAND_HIGH: u8 = 0x4B;
const TACH_TARGET_LOW: u8 = 0x4C;
const TACH_TARGET_HIGH: u8 = 0x4D;
const TACH_READING_HIGH: u8 = 0x4E;
const TACH_READING_LOW: u8 = 0x4F;
const LUT_CONFIGURATION: u8 = 0x50;
const LUT_DRIVE1: u8 = 0x51;
const LUT_HYSTERESIS: u8 = 0x79;
const GPIO_DIRECTION: u8 = 0xE1;
const GPIO_OUTPUT_CONFIG: u8 = 0xE2;
const GPIO_INPUT: u8 = 0xE3;
const GPIO_OUTPUT: u8 = 0xE4;
const GPIO_INTERRUPT_ENABLE: u8 = 0xE5;
const GPIO_STATUS: u8 = 0xE6;
const SOFTWARE_LOCK: u8 = 0xEF;
const PRODUCT_FEATURES: u8 = 0xFC;
const PRODUCT_ID_REGISTER: u8 = 0xFD;
const MANUFACTURER_ID_REGISTER: u8 = 0xFE;
const REVISION: u8 = 0xFF;

/// Configuration[7] MASK.
const MASK: u8 = 0x80;
/// Configuration[0] APD.
const APD: u8 = 0x01;
/// Fan Configuration 1[7] EN_ALGO.
const EN_ALGO: u8 = 0x80;
/// Fan Configuration 2[6] EN_RRC.
const EN_RRC: u8 = 0x40;
/// LUT Configuration[5] LUT_LOCK.
const LUT_LOCK: u8 = 0x20;
/// LUT Configuration[4] RPM/PWM.
const LUT_PWM: u8 = 0x10;
/// Fan Status bits.
const FAN_STALL: u8 = 0x01;
const FAN_SPIN: u8 = 0x02;
const DRIVE_FAIL: u8 = 0x20;
const WATCH: u8 = 0x80;
/// Tcrit Status[7] HWS.
const HWS: u8 = 0x80;

/// The channels, in the order of their status bits.
const CHANNELS: [Channel; 4] = [
    Channel::Internal,
    Channel::External1,
    Channel::External2,
    Channel::External3,
];

/// The pull-up resistor on the SHDN_SEL pin: the hardware shutdown channel and the diode modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ShdnSel {
    /// Below 4.7 kΩ: an AMD CPU diode on External Diode 1, beta compensation and resistance error
    /// correction off.
    AmdExternal1,
    /// 6.8 kΩ: a diode-connected transistor on External Diode 1, beta compensation off.
    DiodeExternal1,
    /// 10 kΩ: an Intel CPU diode on External Diode 1.
    IntelExternal1,
    /// 15 kΩ: the Internal Diode.
    Internal,
    /// 22 kΩ: an Intel CPU diode on External Diode 2. The EMC2103-1 takes it as a
    /// diode-connected transistor on External Diode 1.
    IntelExternal2,
    /// Above 33 kΩ: an Intel CPU diode on External Diode 1. The EMC2103-4 then loads its registers
    /// from an EEPROM, which the model does not do.
    IntelExternal1Eeprom,
}

impl ShdnSel {
    /// SHDN_SEL[2:0] of the Product Features register.
    const fn code(self) -> u8 {
        match self {
            ShdnSel::AmdExternal1 => 0,
            ShdnSel::DiodeExternal1 => 1,
            ShdnSel::IntelExternal1 => 2,
            ShdnSel::Internal => 3,
            ShdnSel::IntelExternal2 => 4,
            ShdnSel::IntelExternal1Eeprom => 5,
        }
    }
}

/// The pins strapped by resistors on the board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Straps {
    /// The SHDN_SEL pin.
    pub shdn_sel: ShdnSel,
    /// The hardware shutdown temperature the TRIP_SET resistor selects, 65 to 127 °C (see
    /// [`trip_set_celsius`]).
    pub trip_celsius: u8,
}

impl Default for Straps {
    /// A diode-connected transistor on External Diode 1, the TRIP_SET pin open (65 °C).
    fn default() -> Self {
        Straps {
            shdn_sel: ShdnSel::DiodeExternal1,
            trip_celsius: 65,
        }
    }
}

/// The 1 % resistors from TRIP_SET to ground for 65 °C to 127 °C, in tenths of an ohm.
const TRIP_SET_RESISTORS: [u32; 63] = [
    0, 287, 487, 698, 909, 1130, 1370, 1580, 1820, 2100, 2370, 2610, 2940, 3240, 3480, 3830, 4120,
    4530, 4870, 5230, 5620, 6040, 6490, 6980, 7500, 7870, 8450, 9090, 9530, 10200, 11000, 11500,
    12400, 13300, 14000, 15000, 15800, 16900, 18200, 19600, 20500, 22100, 23700, 25500, 27400,
    29400, 31600, 34800, 37400, 41200, 45300, 49900, 54900, 60400, 68100, 78700, 90900, 107000,
    127000, 158000, 205000, 294000, 499000,
];

/// The hardware shutdown temperature, in °C, of a resistor from TRIP_SET to ground: the table's
/// nearest resistor. An open pin (`None`) selects 65 °C.
pub fn trip_set_celsius(ohms: Option<f32>) -> u8 {
    let Some(ohms) = ohms else {
        return 65;
    };
    let r = (ohms.max(0.0) * 10.0) as u64;
    for (i, pair) in TRIP_SET_RESISTORS.windows(2).enumerate() {
        let (low, high) = (u64::from(pair[0]), u64::from(pair[1]));
        // Nearest on a ratio scale: below the geometric mean of two neighbours.
        let below = if low == 0 {
            2 * r < high
        } else {
            r * r < low * high
        };
        if below {
            return 65 + i as u8;
        }
    }
    127
}

/// The fault queue conditions of a channel.
#[derive(Debug, Clone, Copy)]
enum Condition {
    High = 0,
    Low = 1,
    Fault = 2,
    Tcrit = 3,
}

/// A spin up routine in progress.
#[derive(Debug, Clone, Copy)]
struct Spin {
    /// End of the full scale kick.
    kick_end: u64,
    /// End of the routine.
    end: u64,
}

/// The modes of the fan driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// The Fan Setting written by the host.
    Pwm,
    /// The RPM-based Fan Speed Control algorithm, toward the TACH Target written by the host.
    Fsc,
    /// The Look-Up Table's PWM settings.
    LutPwm,
    /// The RPM-based Fan Speed Control algorithm, toward the Look-Up Table's TACH Targets.
    LutRpm,
}

/// The power-up watchdog.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Watchdog {
    Armed,
    Triggered,
    Off,
}

/// The EMC2103.
#[derive(Debug, Clone)]
pub struct Emc2103 {
    product: Product,
    straps: Straps,
    regs: [u8; 256],
    /// The register selected by the last Send Byte or Write Byte.
    pointer: u8,
    /// The next byte written selects the register.
    expect_command: bool,
    /// Time since power-up, ns.
    now: u64,

    // What the device measures.
    temperatures: [f32; 4],
    /// Channels whose diode is open or shorted.
    faults: u8,
    fan_rpm: f32,
    fan_poles: u8,
    /// The level the board gives each GPIO pin when the device does not drive it low.
    gpio_external: [bool; 2],

    // Temperature monitoring.
    next_conversion: u64,
    /// The last measurements of each channel, 1/8 °C, for the digital averaging.
    history: [[i16; 4]; 4],
    history_len: [u8; 4],
    /// The last converted temperature of each channel, 1/8 °C; `None` before the first conversion
    /// and while the diode is faulty.
    measured: [Option<i16>; 4],
    /// Consecutive out-of-limit measurements, per condition and channel.
    queues: [[u8; 4]; 4],
    /// Channels whose condition has filled the fault queue, per condition.
    active: [u8; 4],
    hw_queue: u8,
    hw_active: bool,
    /// Channels whose critical limit has been written, linked to SYS_SHDN.
    tcrit_linked: u8,
    /// Look-Up Table thresholds met, per level, one bit per input.
    lut_met: [u8; 8],

    // Fan driver.
    drive: f32,
    /// The last value written to the Fan Setting register.
    written: u8,
    /// The setting the direct modes drive toward.
    direct_target: u8,
    next_update: u64,
    /// The last two errors of the Fan Speed Control algorithm.
    errors: [f32; 2],
    spin: Option<Spin>,
    /// The stall detection of the direct modes is masked until then.
    stall_mask_until: u64,
    drive_fail_updates: u8,
    stall_active: bool,
    spin_failed: bool,
    drive_fail_active: bool,
    watchdog: Watchdog,
}

impl Emc2103 {
    /// The device just powered up, at 25 °C, the fan stopped, the GPIO pins pulled up.
    pub fn new(product: Product, straps: Straps) -> Self {
        let mut m = Emc2103 {
            product,
            straps,
            regs: [0; 256],
            pointer: 0,
            expect_command: false,
            now: 0,
            temperatures: [25.0; 4],
            faults: 0,
            fan_rpm: 0.0,
            fan_poles: 2,
            gpio_external: [true; 2],
            next_conversion: FIRST_CONVERSION_NS,
            history: [[0; 4]; 4],
            history_len: [0; 4],
            measured: [None; 4],
            queues: [[0; 4]; 4],
            active: [0; 4],
            hw_queue: 0,
            hw_active: false,
            tcrit_linked: 0,
            lut_met: [0; 8],
            drive: 0.0,
            written: 0,
            direct_target: 0,
            next_update: 0,
            errors: [0.0; 2],
            spin: None,
            stall_mask_until: 0,
            drive_fail_updates: 0,
            stall_active: false,
            spin_failed: false,
            drive_fail_active: false,
            watchdog: Watchdog::Armed,
        };
        m.power_up_registers();
        m.next_update = m.update_time();
        m.stall_mask_until = m.spin_time();
        m
    }

    /// A power-on reset: the registers back to their power-up values, the conversions and the
    /// fan driver started again. What the device measures is kept.
    pub fn power_on_reset(&mut self) {
        let mut fresh = Emc2103::new(self.product, self.straps);
        fresh.temperatures = self.temperatures;
        fresh.faults = self.faults;
        fresh.fan_rpm = self.fan_rpm;
        fresh.fan_poles = self.fan_poles;
        fresh.gpio_external = self.gpio_external;
        *self = fresh;
    }

    fn power_up_registers(&mut self) {
        let r = &mut self.regs;
        r[usize::from(CRITICAL_TEMPERATURE)] = self.straps.trip_celsius.clamp(65, 127);
        r[usize::from(TRIP_SET_VOLTAGE)] = 0xFF;
        r[usize::from(IDEALITY1)] = 0x12;
        r[usize::from(IDEALITY2)] = 0x12;
        for ch in CHANNELS {
            r[usize::from(channel_reg(ch, 0x1D, 0x19))] = 0x64;
            r[usize::from(channel_reg(ch, 0x34, 0x30))] = 0x55;
        }
        r[usize::from(CONFIGURATION2)] = 0x0E;
        r[usize::from(PWM_BASE_FREQUENCY)] = 0x03;
        r[usize::from(PWM_DIVIDE)] = 0x01;
        r[usize::from(FAN_CONFIGURATION1)] = 0x2B;
        r[usize::from(FAN_CONFIGURATION2)] = 0x38;
        r[usize::from(GAIN)] = 0x2A;
        r[usize::from(FAN_SPIN_UP)] = 0x19;
        r[usize::from(FAN_STEP)] = 0x10;
        r[usize::from(FAN_MINIMUM_DRIVE)] = 0x66;
        r[usize::from(VALID_TACH)] = 0xF5;
        r[usize::from(TACH_TARGET_LOW)] = 0xF8;
        r[usize::from(TACH_TARGET_HIGH)] = 0xFF;
        for (level, drive) in [0xFB, 0xE6, 0xD1, 0xBC, 0xA7, 0x92, 0x92, 0x92]
            .into_iter()
            .enumerate()
        {
            let reg = usize::from(LUT_DRIVE1) + 5 * level;
            r[reg] = drive;
            r[reg + 1..reg + 5].fill(0x7F);
        }
        r[usize::from(LUT_HYSTERESIS)] = 0x0A;
        r[usize::from(PRODUCT_FEATURES)] = self.straps.shdn_sel.code();
        r[usize::from(PRODUCT_ID_REGISTER)] = match self.product {
            Product::EMC2103_1 => EMC2103_1_PRODUCT_ID,
            Product::EMC2103_2_4 => EMC2103_2_4_PRODUCT_ID,
        };
        r[usize::from(MANUFACTURER_ID_REGISTER)] = MANUFACTURER_ID;
        r[usize::from(REVISION)] = 0x00;
        // Beta Configuration: AUTO and the BETA bits read 111b, or 111b alone with beta
        // compensation off; REC Configuration: REC3 on, REC1 and REC2 as the strap gives.
        let (beta1_auto, rec1) = match (self.straps.shdn_sel, self.product) {
            (ShdnSel::AmdExternal1, _) => (false, false),
            (ShdnSel::DiodeExternal1, _) | (ShdnSel::IntelExternal2, _) => (false, true),
            _ => (true, true),
        };
        r[usize::from(BETA1)] = if beta1_auto { 0x17 } else { 0x07 };
        r[usize::from(BETA2)] = 0x17;
        r[usize::from(REC)] = match self.product {
            Product::EMC2103_1 => u8::from(rec1),
            Product::EMC2103_2_4 => 0x06 | u8::from(rec1),
        };
        // The registers the EMC2103-1 lacks read 0.
        if self.product == Product::EMC2103_1 {
            for addr in 0..=255u8 {
                if Self::two_and_four_only(addr) {
                    self.regs[usize::from(addr)] = 0;
                }
            }
        }
    }

    // --- What the board sets and reads.

    /// Time since power-up, ns.
    pub fn now(&self) -> u64 {
        self.now
    }

    /// The product.
    pub fn product(&self) -> Product {
        self.product
    }

    /// Sets the temperature of a channel's diode, °C. The device converts it at its next
    /// conversion, within -64 °C to 127.875 °C.
    pub fn set_temperature(&mut self, channel: Channel, celsius: f32) {
        self.temperatures[channel as usize] = celsius;
    }

    /// The temperature of a channel's diode, °C.
    pub fn temperature(&self, channel: Channel) -> f32 {
        self.temperatures[channel as usize]
    }

    /// Opens (or shorts) an external channel's diode, or connects it again. The Internal Diode
    /// cannot fail.
    pub fn set_diode_fault(&mut self, channel: Channel, fault: bool) {
        if channel != Channel::Internal {
            if fault {
                self.faults |= channel.mask();
            } else {
                self.faults &= !channel.mask();
            }
        }
    }

    /// Sets the fan speed, RPM.
    pub fn set_fan_rpm(&mut self, rpm: f32) {
        self.fan_rpm = rpm.max(0.0);
    }

    /// The fan speed, RPM.
    pub fn fan_rpm(&self) -> f32 {
        self.fan_rpm
    }

    /// Sets the number of poles of the fan (2 at power-up): the TACH pulses per revolution are
    /// twice the poles.
    pub fn set_fan_poles(&mut self, poles: u8) {
        self.fan_poles = poles.max(1);
    }

    /// Sets the level the board gives a GPIO pin (0 or 1) when the device does not drive it low:
    /// what a GPIO input reads. A change of an input's level is recorded in the GPIO Status.
    pub fn set_gpio_input(&mut self, index: usize, high: bool) {
        if index > 1 {
            return;
        }
        let before = self.gpio_level(index);
        self.gpio_external[index] = high;
        let input = self.regs[usize::from(GPIO_DIRECTION)] & (1 << index) == 0;
        if self.product == Product::EMC2103_2_4 && input && self.gpio_level(index) != before {
            self.regs[usize::from(GPIO_STATUS)] |= 1 << index;
        }
    }

    /// The level of a GPIO pin (0 or 1): the device's output, or the board's level.
    pub fn gpio_level(&self, index: usize) -> bool {
        let external = self.gpio_external.get(index).copied().unwrap_or(true);
        if self.product == Product::EMC2103_1 || index > 1 {
            return external;
        }
        let bit = 1 << index;
        if self.regs[usize::from(GPIO_DIRECTION)] & bit == 0 {
            return external;
        }
        let out = self.regs[usize::from(GPIO_OUTPUT)] & bit != 0;
        if self.regs[usize::from(GPIO_OUTPUT_CONFIG)] & bit != 0 {
            out
        } else {
            out && external
        }
    }

    /// The fan driver setting, `0..=255`.
    pub fn fan_drive(&self) -> u8 {
        round_u8(self.drive)
    }

    /// The duty cycle of the PWM pin, 0.0 to 1.0, after its polarity.
    pub fn pwm_duty(&self) -> f32 {
        let duty = f32::from(self.fan_drive()) / 255.0;
        if self.regs[usize::from(PWM_CONFIG)] & 0x01 != 0 {
            1.0 - duty
        } else {
            duty
        }
    }

    /// The frequency of the PWM pin, Hz.
    pub fn pwm_frequency(&self) -> f32 {
        let base = match self.regs[usize::from(PWM_BASE_FREQUENCY)] & 0x03 {
            0 => 26_000.0,
            1 => 19_531.0,
            2 => 4_882.0,
            _ => 2_441.0,
        };
        base / f32::from(self.regs[usize::from(PWM_DIVIDE)].max(1))
    }

    /// The ALERT pin is asserted (low).
    pub fn alert(&self) -> bool {
        if self.reg(CONFIGURATION) & MASK != 0 {
            return false;
        }
        let channels = self.reg(HIGH_STATUS)
            | self.reg(LOW_STATUS)
            | self.reg(DIODE_FAULT)
            | (self.reg(TCRIT_STATUS) & 0x0F);
        let fan = self.reg(FAN_STATUS);
        let fan_enable = self.reg(FAN_INTERRUPT_ENABLE);
        let fan_alert = fan & WATCH != 0
            || (fan & (FAN_STALL | DRIVE_FAIL) != 0 && fan_enable & 0x01 != 0)
            || (fan & FAN_SPIN != 0 && fan_enable & 0x02 != 0);
        let gpio =
            self.reg(GPIO_STATUS) & self.reg(GPIO_INTERRUPT_ENABLE) & !self.reg(GPIO_DIRECTION);
        channels & self.reg(INTERRUPT_ENABLE) != 0 || fan_alert || gpio & 0x03 != 0
    }

    /// The SYS_SHDN pin is asserted: the hardware shutdown channel has reached the TRIP_SET
    /// temperature, a linked channel its critical limit, or a channel whose SYSx bit is set its
    /// high limit.
    pub fn sys_shdn(&self) -> bool {
        let sys = self.reg(CONFIGURATION) & 0x0E;
        self.hw_active
            || self.active[Condition::Tcrit as usize] & self.tcrit_linked != 0
            || self.active[Condition::High as usize] & sys != 0
    }

    /// The Alert Response Address (`0x0C`) read: with ALERT asserted, the device answers with its
    /// address and sets the MASK bit, which releases ALERT; otherwise it does not answer.
    pub fn alert_response(&mut self) -> Option<u8> {
        if self.alert() {
            self.regs[usize::from(CONFIGURATION)] |= MASK;
            Some(DEFAULT_ADDRESS)
        } else {
            None
        }
    }

    /// A register as read, without the side effects of a read.
    pub fn register(&self, addr: u8) -> u8 {
        if !self.exists(addr) {
            return 0;
        }
        match addr {
            INTERRUPT_STATUS => {
                u8::from(self.reg(TCRIT_STATUS) != 0) << 5
                    | u8::from(self.reg(GPIO_STATUS) != 0) << 4
                    | u8::from(self.reg(FAN_STATUS) != 0) << 3
                    | u8::from(self.reg(HIGH_STATUS) != 0) << 2
                    | u8::from(self.reg(LOW_STATUS) != 0) << 1
                    | u8::from(self.reg(DIODE_FAULT) != 0)
            }
            FAN_SETTING => self.fan_drive(),
            TACH_READING_HIGH => (self.tach_count() >> 5) as u8,
            TACH_READING_LOW => ((self.tach_count() & 0x1F) << 3) as u8,
            GPIO_INPUT => u8::from(self.gpio_level(1)) << 1 | u8::from(self.gpio_level(0)),
            _ => self.reg(addr),
        }
    }

    // --- Time.

    /// Lets `ns` nanoseconds go by.
    pub fn advance(&mut self, ns: u64) {
        let end = self.now.saturating_add(ns);
        loop {
            let next = self.next_event();
            if next > end {
                break;
            }
            self.now = next;
            if self.now >= self.next_conversion {
                self.convert();
                self.next_conversion = self.now + self.conversion_period();
            }
            if self.watchdog == Watchdog::Armed && self.now >= WATCHDOG_NS {
                self.watchdog = Watchdog::Triggered;
                self.regs[usize::from(FAN_STATUS)] |= WATCH;
                self.drive = 255.0;
            }
            if let Some(spin) = self.spin {
                if self.now >= spin.end {
                    self.end_spin();
                } else if self.now >= spin.kick_end {
                    self.drive = f32::from(self.spin_level());
                }
            }
            if self.now >= self.next_update {
                self.fan_update();
                self.next_update = self.now + self.update_time();
            }
            self.check_direct_stall();
        }
        self.now = end;
        self.check_direct_stall();
    }

    fn next_event(&self) -> u64 {
        let mut next = self.next_conversion.min(self.next_update);
        if self.watchdog == Watchdog::Armed {
            next = next.min(WATCHDOG_NS);
        }
        if let Some(spin) = self.spin {
            next = next.min(if self.now < spin.kick_end {
                spin.kick_end
            } else {
                spin.end
            });
        }
        next.max(self.now)
    }

    fn conversion_period(&self) -> u64 {
        match self.reg(CONFIGURATION2) & 0x03 {
            0 => 1_000 * MS,
            1 => 500 * MS,
            2 => 250 * MS,
            _ => CONTINUOUS_NS,
        }
    }

    // --- Registers.

    fn reg(&self, addr: u8) -> u8 {
        self.regs[usize::from(addr)]
    }

    /// The registers of the EMC2103-2 and EMC2103-4 only.
    fn two_and_four_only(addr: u8) -> bool {
        matches!(
            addr,
            0x04..=0x07 | 0x12 | 0x15 | 0x1A | 0x1B | 0x31 | 0x32 | 0x39 | 0x3A | 0xE1..=0xE6
        )
    }

    /// A register exists at `addr` on this product.
    fn exists(&self, addr: u8) -> bool {
        let defined = matches!(
            addr,
            0x00..=0x07
                | 0x0A
                | 0x0C
                | 0x0D
                | 0x10..=0x12
                | 0x14
                | 0x15
                | 0x17
                | 0x19..=0x1B
                | 0x1D
                | 0x1F
                | 0x20
                | 0x21
                | 0x23..=0x2B
                | 0x30..=0x32
                | 0x34
                | 0x38..=0x3A
                | 0x3C
                | 0x40..=0x43
                | 0x45..=0x79
                | 0xE1..=0xE6
                | 0xEF
                | 0xFC..=0xFF
        );
        defined && !(self.product == Product::EMC2103_1 && Self::two_and_four_only(addr))
    }

    /// The software locked registers.
    fn software_locked(addr: u8) -> bool {
        matches!(
            addr,
            0x11 | 0x12
                | 0x14
                | 0x15
                | 0x17
                | 0x20
                | 0x21
                | 0x30..=0x3C
                | 0x43
                | 0x45..=0x4B
                | SOFTWARE_LOCK
        )
    }

    /// The external diode whose beta and resistance error correction settings the SHDN_SEL pin
    /// sets and locks.
    fn locked_diode(&self) -> Channel {
        match (self.straps.shdn_sel, self.product) {
            (ShdnSel::IntelExternal2, Product::EMC2103_2_4) => Channel::External2,
            _ => Channel::External1,
        }
    }

    /// The channel of the hardware shutdown comparison.
    fn shutdown_channel(&self) -> Channel {
        match (self.straps.shdn_sel, self.product) {
            (ShdnSel::Internal, _) => Channel::Internal,
            (ShdnSel::IntelExternal2, Product::EMC2103_2_4) => Channel::External2,
            _ => Channel::External1,
        }
    }

    /// A read from the bus: a register's value, and the clearing of the status registers read.
    fn read_register(&mut self, addr: u8) -> u8 {
        let value = self.register(addr);
        if !self.exists(addr) {
            return value;
        }
        let r = &mut self.regs;
        match addr {
            TCRIT_STATUS => {
                let keep = self.active[Condition::Tcrit as usize] & self.tcrit_linked
                    | if self.hw_active { HWS } else { 0 };
                r[usize::from(addr)] &= keep;
            }
            HIGH_STATUS => r[usize::from(addr)] &= self.active[Condition::High as usize],
            LOW_STATUS => r[usize::from(addr)] &= self.active[Condition::Low as usize],
            DIODE_FAULT => r[usize::from(addr)] &= self.active[Condition::Fault as usize],
            FAN_STATUS => {
                let keep = if self.stall_active { FAN_STALL } else { 0 }
                    | if self.spin_failed { FAN_SPIN } else { 0 }
                    | if self.drive_fail_active {
                        DRIVE_FAIL
                    } else {
                        0
                    };
                r[usize::from(addr)] &= keep;
            }
            GPIO_STATUS => r[usize::from(addr)] = 0,
            _ => {}
        }
        value
    }

    /// A write from the bus.
    fn write_register(&mut self, addr: u8, value: u8) {
        if !self.exists(addr) {
            return;
        }
        if Self::software_locked(addr) && self.reg(SOFTWARE_LOCK) & 0x01 != 0 {
            return;
        }
        let i = usize::from(addr);
        match addr {
            PUSHED_TEMPERATURE1 | PUSHED_TEMPERATURE2 | PWM_DIVIDE | FAN_SPIN_UP
            | FAN_MINIMUM_DRIVE | VALID_TACH | DRIVE_FAIL_BAND_HIGH => self.regs[i] = value,
            0x30..=0x3C => self.regs[i] = value,
            IDEALITY1 | IDEALITY2 => self.regs[i] = 0x10 | (value & 0x07),
            BETA1 | BETA2 => {
                let diode = if addr == BETA1 {
                    Channel::External1
                } else {
                    Channel::External2
                };
                if self.locked_diode() != diode {
                    self.regs[i] = value & 0x17;
                }
            }
            REC => {
                let locked = match self.locked_diode() {
                    Channel::External2 => 0x02,
                    _ => 0x01,
                };
                let mask = match self.product {
                    Product::EMC2103_1 => 0x01,
                    Product::EMC2103_2_4 => 0x07,
                } & !locked;
                self.regs[i] = (self.regs[i] & !mask) | (value & mask);
            }
            0x19..=0x1B | 0x1D => {
                let channel = match addr {
                    0x19 => Channel::External1,
                    0x1A => Channel::External2,
                    0x1B => Channel::External3,
                    _ => Channel::Internal,
                };
                if self.tcrit_linked & channel.mask() == 0 {
                    self.regs[i] = value;
                    self.tcrit_linked |= channel.mask();
                }
            }
            CONFIGURATION => {
                self.regs[i] = value
                    & match self.product {
                        Product::EMC2103_1 => 0x82,
                        Product::EMC2103_2_4 => 0x8F,
                    };
            }
            CONFIGURATION2 => self.regs[i] = value & 0x7F,
            INTERRUPT_ENABLE => {
                self.regs[i] = value
                    & match self.product {
                        Product::EMC2103_1 => 0x03,
                        Product::EMC2103_2_4 => 0x0F,
                    };
            }
            FAN_INTERRUPT_ENABLE | PWM_BASE_FREQUENCY => self.regs[i] = value & 0x03,
            PWM_CONFIG => self.regs[i] = value & 0x11,
            FAN_SETTING => {
                self.watchdog_off();
                if self.mode() == Mode::Pwm {
                    self.written = value;
                    self.set_direct_target(value);
                }
            }
            FAN_CONFIGURATION1 => {
                let before = self.mode();
                self.regs[i] = value;
                if value & EN_ALGO != 0 {
                    self.watchdog_off();
                }
                self.mode_changed(before);
            }
            FAN_CONFIGURATION2 => self.regs[i] = value & 0x7E,
            GAIN | FAN_STEP => self.regs[i] = value & 0x3F,
            DRIVE_FAIL_BAND_LOW => self.regs[i] = value & 0xF8,
            TACH_TARGET_LOW | TACH_TARGET_HIGH => {
                if self.mode() != Mode::LutRpm {
                    let before = self.reg(TACH_TARGET_HIGH);
                    self.regs[i] = if addr == TACH_TARGET_LOW {
                        value & 0xF8
                    } else {
                        value
                    };
                    self.tach_target_changed(before);
                }
            }
            LUT_CONFIGURATION => {
                let before = self.mode();
                let was_locked = self.reg(LUT_CONFIGURATION) & LUT_LOCK != 0;
                self.regs[i] = value & 0xF5;
                if value & LUT_LOCK != 0 {
                    self.watchdog_off();
                    if !was_locked {
                        self.lut_met = [0; 8];
                    }
                }
                self.mode_changed(before);
            }
            0x51..=LUT_HYSTERESIS => {
                if self.reg(LUT_CONFIGURATION) & LUT_LOCK == 0 {
                    self.regs[i] = if addr == LUT_HYSTERESIS {
                        value & 0x1F
                    } else if (addr - LUT_DRIVE1).is_multiple_of(5) {
                        value
                    } else {
                        value & 0x7F
                    };
                }
            }
            GPIO_DIRECTION | GPIO_OUTPUT_CONFIG | GPIO_OUTPUT | GPIO_INTERRUPT_ENABLE => {
                self.regs[i] = value & 0x03;
            }
            SOFTWARE_LOCK => self.regs[i] |= value & 0x01,
            // Read only.
            _ => {}
        }
    }

    // --- Temperature monitoring.

    /// The channels converted: the External Diode 2 and 3 channels on the EMC2103-2 and
    /// EMC2103-4 only, External Diode 3 in anti-parallel diode mode only.
    fn converted(&self, channel: Channel) -> bool {
        match channel {
            Channel::Internal | Channel::External1 => true,
            Channel::External2 => self.product == Product::EMC2103_2_4,
            Channel::External3 => {
                self.product == Product::EMC2103_2_4 && self.reg(CONFIGURATION) & APD != 0
            }
        }
    }

    fn convert(&mut self) {
        let queue = ((self.reg(CONFIGURATION2) >> 2) & 0x03) + 1;
        let averaging = self.reg(CONFIGURATION2) & 0x10 == 0;
        for channel in CHANNELS {
            let c = channel as usize;
            if !self.converted(channel) {
                self.measured[c] = None;
                continue;
            }
            let reg = usize::from(temperature_reg(channel));
            let fault = self.faults & channel.mask() != 0;
            let value = if fault {
                self.history_len[c] = 0;
                None
            } else {
                let sample = to_eighths(self.temperatures[c]);
                if channel != Channel::Internal && averaging {
                    if self.history_len[c] == 0 {
                        self.history[c] = [sample; 4];
                    } else {
                        self.history[c].rotate_right(1);
                        self.history[c][0] = sample;
                    }
                    self.history_len[c] = 4;
                    let sum: i32 = self.history[c].iter().map(|&v| i32::from(v)).sum();
                    Some(sum.div_euclid(4) as i16)
                } else {
                    Some(sample)
                }
            };
            self.measured[c] = value;
            let word = match value {
                Some(v) => (v << 5) as u16,
                None => 0x8000,
            };
            self.regs[reg..reg + 2].copy_from_slice(&word.to_be_bytes());

            let limit = |addr: u8| i16::from(self.reg(addr) as i8) * 8;
            let high = limit(channel_reg(channel, 0x34, 0x30));
            let low = limit(channel_reg(channel, 0x3C, 0x38));
            let tcrit = limit(channel_reg(channel, 0x1D, 0x19));
            let linked = self.tcrit_linked & channel.mask() != 0;
            self.qualify(Condition::Fault, channel, fault, queue);
            self.qualify(
                Condition::High,
                channel,
                value.is_some_and(|t| t >= high),
                queue,
            );
            self.qualify(
                Condition::Low,
                channel,
                value.is_some_and(|t| t < low),
                queue,
            );
            self.qualify(
                Condition::Tcrit,
                channel,
                linked && value.is_some_and(|t| t >= tcrit),
                queue,
            );
        }
        // The hardware shutdown comparison, skipped while the channel's diode is faulty.
        let trip = i16::from(self.reg(CRITICAL_TEMPERATURE)) * 8;
        let hw = self.measured[self.shutdown_channel() as usize].is_some_and(|t| t >= trip);
        if hw {
            self.hw_queue = (self.hw_queue + 1).min(queue);
            if self.hw_queue >= queue {
                self.hw_active = true;
                self.regs[usize::from(TCRIT_STATUS)] |= HWS;
            }
        } else {
            self.hw_queue = 0;
            self.hw_active = false;
        }
        self.update_lut();
    }

    /// Counts a measurement of `channel` that meets `condition` or not; a full fault queue sets
    /// the channel's status bit.
    fn qualify(&mut self, condition: Condition, channel: Channel, met: bool, queue: u8) {
        let (k, c, bit) = (condition as usize, channel as usize, channel.mask());
        if met {
            self.queues[k][c] = (self.queues[k][c] + 1).min(queue);
            if self.queues[k][c] >= queue {
                self.active[k] |= bit;
                let status = match condition {
                    Condition::High => HIGH_STATUS,
                    Condition::Low => LOW_STATUS,
                    Condition::Fault => DIODE_FAULT,
                    Condition::Tcrit => TCRIT_STATUS,
                };
                self.regs[usize::from(status)] |= bit;
            }
        } else {
            self.queues[k][c] = 0;
            self.active[k] &= !bit;
        }
    }

    /// The four temperature inputs of the Look-Up Table, 1/8 °C.
    fn lut_inputs(&self) -> [Option<i16>; 4] {
        let lut = self.reg(LUT_CONFIGURATION);
        let pushed = |addr: u8, dts: bool| {
            let value = i16::from(self.reg(addr) as i8);
            Some(if dts { 100 - value } else { value } * 8)
        };
        [
            self.measured[Channel::External1 as usize],
            self.measured[Channel::External2 as usize],
            if lut & 0x04 != 0 {
                pushed(PUSHED_TEMPERATURE1, lut & 0x80 != 0)
            } else {
                self.measured[Channel::External3 as usize]
            },
            if lut & 0x01 != 0 {
                pushed(PUSHED_TEMPERATURE2, lut & 0x40 != 0)
            } else {
                self.measured[Channel::Internal as usize]
            },
        ]
    }

    /// Applies the Look-Up Table after a conversion: the highest PWM setting, or the lowest
    /// TACH Target, among the levels whose threshold an input meets.
    fn update_lut(&mut self) {
        let lut = self.reg(LUT_CONFIGURATION);
        if lut & LUT_LOCK == 0 {
            return;
        }
        let inputs = self.lut_inputs();
        let hysteresis = i16::from(self.reg(LUT_HYSTERESIS) & 0x1F) * 8;
        let mut setting: Option<u8> = None;
        for level in 0..8 {
            let reg = LUT_DRIVE1 + 5 * level as u8;
            for (input, value) in inputs.iter().enumerate() {
                let threshold = i16::from(self.reg(reg + 1 + input as u8) & 0x7F) * 8;
                let bit = 1 << input;
                match value {
                    Some(t) if *t >= threshold => self.lut_met[level] |= bit,
                    Some(t) if *t >= threshold - hysteresis => {}
                    _ => self.lut_met[level] &= !bit,
                }
            }
            if self.lut_met[level] != 0 {
                let drive = self.reg(reg);
                setting = Some(match (setting, lut & LUT_PWM != 0) {
                    (None, _) => drive,
                    (Some(s), true) => s.max(drive),
                    (Some(s), false) => s.min(drive),
                });
            }
        }
        if lut & LUT_PWM != 0 {
            self.set_direct_target(setting.unwrap_or(0));
        } else {
            let before = self.reg(TACH_TARGET_HIGH);
            let (high, low) = match setting {
                Some(high) if high != 0xFF => (high, 0x00),
                _ => (0xFF, 0xF8),
            };
            self.regs[usize::from(TACH_TARGET_HIGH)] = high;
            self.regs[usize::from(TACH_TARGET_LOW)] = low;
            self.tach_target_changed(before);
        }
    }

    // --- Fan driver.

    /// The mode of the fan driver.
    fn mode(&self) -> Mode {
        let lut = self.reg(LUT_CONFIGURATION);
        if lut & LUT_LOCK != 0 {
            if lut & LUT_PWM != 0 {
                Mode::LutPwm
            } else {
                Mode::LutRpm
            }
        } else if self.reg(FAN_CONFIGURATION1) & EN_ALGO != 0 {
            Mode::Fsc
        } else {
            Mode::Pwm
        }
    }

    /// The RPM-based Fan Speed Control algorithm drives the fan.
    fn fsc(&self) -> bool {
        matches!(self.mode(), Mode::Fsc | Mode::LutRpm)
    }

    /// The fan driver went from mode `before` to its current one.
    fn mode_changed(&mut self, before: Mode) {
        let mode = self.mode();
        if mode == before {
            return;
        }
        match mode {
            Mode::Pwm => {
                self.stall_mask_until = self.now + self.spin_time();
                if before == Mode::Fsc {
                    // The drive goes back to the Fan Setting last written.
                    self.set_direct_target(self.written);
                } else {
                    // Out of the Look-Up Table, the drive stays at the value last used.
                    self.written = self.fan_drive();
                    self.direct_target = self.written;
                }
            }
            Mode::LutPwm => {
                self.stall_mask_until = self.now + self.spin_time();
                self.direct_target = self.fan_drive();
            }
            Mode::Fsc | Mode::LutRpm => {
                if !matches!(before, Mode::Fsc | Mode::LutRpm) {
                    self.enter_fsc();
                }
            }
        }
    }

    fn watchdog_off(&mut self) {
        self.watchdog = Watchdog::Off;
    }

    fn update_time(&self) -> u64 {
        const TIMES: [u64; 8] = [100, 200, 300, 400, 500, 800, 1200, 1600];
        TIMES[usize::from(self.reg(FAN_CONFIGURATION1) & 0x07)] * MS
    }

    fn spin_time(&self) -> u64 {
        const TIMES: [u64; 4] = [250, 500, 1000, 2000];
        TIMES[usize::from(self.reg(FAN_SPIN_UP) & 0x03)] * MS
    }

    /// The drive of the spin up routine after its kick, 30 % to 65 %.
    fn spin_level(&self) -> u8 {
        let percent = 30 + 5 * u32::from((self.reg(FAN_SPIN_UP) >> 2) & 0x07);
        ((percent * 255 + 50) / 100) as u8
    }

    /// The TACH count multiplier of the RANGE bits.
    fn multiplier(&self) -> u32 {
        1 << ((self.reg(FAN_CONFIGURATION1) >> 5) & 0x03)
    }

    /// The TACH Reading count: 32.768 kHz periods between the edges measured.
    pub fn tach_count(&self) -> u16 {
        let edges = 3 + 2 * u32::from((self.reg(FAN_CONFIGURATION1) >> 3) & 0x03);
        if self.fan_rpm <= 0.0 {
            return TACH_MAX;
        }
        let count = (edges - 1) as f32 * self.multiplier() as f32 * 1_966_080.0
            / (f32::from(self.fan_poles) * self.fan_rpm);
        count.clamp(1.0, f32::from(TACH_MAX)) as u16
    }

    fn tach_target(&self) -> u16 {
        u16::from(self.reg(TACH_TARGET_HIGH)) << 5 | u16::from(self.reg(TACH_TARGET_LOW) >> 3)
    }

    fn valid_count(&self) -> u16 {
        u16::from(self.reg(VALID_TACH)) << 5
    }

    /// RPM of a TACH count, for a fan whose poles match the edges measured.
    fn rpm_of(&self, count: u16) -> f32 {
        3_932_160.0 * self.multiplier() as f32 / f32::from(count.max(1))
    }

    /// The direct modes drive toward `value`: from a stopped fan through the spin up routine,
    /// then at once, or by the fan step at each update with ramp rate control.
    fn set_direct_target(&mut self, value: u8) {
        self.direct_target = value;
        if self.spin.is_some() || self.watchdog == Watchdog::Triggered {
            return;
        }
        if self.fan_drive() == 0 && value != 0 {
            self.start_spin();
        } else if self.reg(FAN_CONFIGURATION2) & EN_RRC == 0 || value == 0 {
            self.drive = f32::from(value);
        }
    }

    fn enter_fsc(&mut self) {
        self.errors = [0.0; 2];
        self.drive_fail_updates = 0;
        if self.reg(TACH_TARGET_HIGH) == 0xFF {
            self.spin = None;
            self.drive = 0.0;
            return;
        }
        let target = self.tach_target();
        if self.spin.is_none()
            && self.reg(TACH_TARGET_HIGH) != 0xFF
            && target <= self.valid_count()
            && self.tach_count() > self.valid_count()
        {
            self.start_spin();
        }
    }

    /// The TACH Target changed from `before` (its high byte): from `FFh` to a valid target, the
    /// algorithm starts the fan through the spin up routine.
    fn tach_target_changed(&mut self, before: u8) {
        if !self.fsc() {
            return;
        }
        if self.reg(TACH_TARGET_HIGH) == 0xFF {
            // The fan driver is off.
            self.spin = None;
            self.drive = 0.0;
        } else if before == 0xFF
            && self.reg(TACH_TARGET_HIGH) != 0xFF
            && self.tach_target() <= self.valid_count()
            && self.spin.is_none()
        {
            self.errors = [0.0; 2];
            self.start_spin();
        }
    }

    fn start_spin(&mut self) {
        let time = self.spin_time();
        let kick = if self.reg(FAN_SPIN_UP) & 0x20 != 0 {
            0
        } else {
            time / 4
        };
        self.spin = Some(Spin {
            kick_end: self.now + kick,
            end: self.now + time,
        });
        self.drive = if kick > 0 {
            255.0
        } else {
            f32::from(self.spin_level())
        };
        self.stall_mask_until = self.now + time;
    }

    fn end_spin(&mut self) {
        self.spin = None;
        let spinning = self.tach_count() <= self.valid_count();
        if spinning {
            self.spin_failed = false;
        } else {
            self.spin_failed = true;
            self.regs[usize::from(FAN_STATUS)] |= FAN_SPIN;
        }
        if self.fsc() {
            if spinning {
                self.drive = f32::from(self.spin_level());
                self.errors = [0.0; 2];
            } else {
                self.start_spin();
            }
        } else {
            self.drive = f32::from(self.direct_target);
        }
    }

    /// The stall detection of the direct modes, outside the spin up time.
    fn check_direct_stall(&mut self) {
        if self.fsc() || self.now < self.stall_mask_until || self.spin.is_some() {
            return;
        }
        self.stall_active = self.tach_count() > self.valid_count();
        if self.stall_active {
            self.regs[usize::from(FAN_STATUS)] |= FAN_STALL;
        }
    }

    /// A fan driver update, every Update Time.
    fn fan_update(&mut self) {
        if self.spin.is_some() || self.watchdog == Watchdog::Triggered {
            return;
        }
        if !self.fsc() {
            if self.reg(FAN_CONFIGURATION2) & EN_RRC != 0 {
                let step = f32::from(self.reg(FAN_STEP) & 0x3F);
                let target = f32::from(self.direct_target);
                self.drive += (target - self.drive).clamp(-step, step);
            }
            return;
        }
        if self.reg(TACH_TARGET_HIGH) == 0xFF {
            self.drive = 0.0;
            self.errors = [0.0; 2];
            self.drive_fail_updates = 0;
            self.drive_fail_active = false;
            return;
        }
        let target = self.tach_target();
        let valid = self.valid_count();
        if target > valid {
            // A target slower than the Valid TACH Count is ignored.
            return;
        }
        let reading = self.tach_count();
        if reading > valid {
            self.stall_active = true;
            self.regs[usize::from(FAN_STATUS)] |= FAN_STALL;
            self.start_spin();
            return;
        }
        self.stall_active = false;
        self.pid(reading, target);
        self.detect_drive_fail(reading, target);
    }

    /// One step of the RPM-based Fan Speed Control algorithm.
    fn pid(&mut self, reading: u16, target: u16) {
        let config2 = self.reg(FAN_CONFIGURATION2);
        let gain = self.reg(GAIN);
        let gain_p = f32::from(1u8 << (gain & 0x03));
        let gain_i = f32::from(1u8 << ((gain >> 2) & 0x03));
        let gain_d = f32::from(1u8 << ((gain >> 4) & 0x03));
        let derivative = (config2 >> 3) & 0x03;
        // Positive while the fan is slower than its target.
        let error = (f32::from(reading) - f32::from(target)) / f32::from(target.max(1));
        let [e1, e2] = self.errors;
        self.errors = [error, e1];
        let window = match (config2 >> 1) & 0x03 {
            0 => 0.0,
            1 => 50.0,
            2 => 100.0,
            _ => 200.0,
        };
        let rpm_error = self.rpm_of(reading) - self.rpm_of(target);
        if -window <= rpm_error && rpm_error <= window {
            return;
        }
        let d_factor = match derivative {
            0 => 0.0,
            3 => 2.0,
            _ => 1.0,
        };
        let mut delta = 4.0 * gain_i * error
            + 4.0 * gain_p * (error - e1)
            + d_factor * gain_d * (error - 2.0 * e1 + e2);
        if derivative < 2 {
            let step = f32::from(self.reg(FAN_STEP) & 0x3F);
            delta = delta.clamp(-step, step);
        }
        let min = f32::from(self.reg(FAN_MINIMUM_DRIVE));
        self.drive = (self.drive + delta).clamp(min, 255.0);
    }

    /// The Drive Fail detection: at full drive, the fan slower than its target by more than the
    /// band for the configured number of updates.
    fn detect_drive_fail(&mut self, reading: u16, target: u16) {
        let updates = match self.reg(FAN_SPIN_UP) >> 6 {
            0 => return,
            1 => 16,
            2 => 32,
            _ => 64,
        };
        let band = u16::from(self.reg(DRIVE_FAIL_BAND_HIGH)) << 5
            | u16::from(self.reg(DRIVE_FAIL_BAND_LOW) >> 3);
        if self.fan_drive() == 255 && reading > target.saturating_add(band) {
            self.drive_fail_updates = self.drive_fail_updates.saturating_add(1);
            if self.drive_fail_updates >= updates {
                self.drive_fail_active = true;
                self.regs[usize::from(FAN_STATUS)] |= DRIVE_FAIL;
            }
        } else {
            self.drive_fail_updates = 0;
            self.drive_fail_active = false;
        }
    }
}

impl I2cTarget for Emc2103 {
    fn start(&mut self, read: bool) -> bool {
        self.expect_command = !read;
        true
    }

    fn write(&mut self, byte: u8) -> bool {
        if self.expect_command {
            self.pointer = byte;
            self.expect_command = false;
        } else {
            self.write_register(self.pointer, byte);
        }
        true
    }

    fn read(&mut self, _ack: bool) -> u8 {
        self.read_register(self.pointer)
    }

    fn stop(&mut self) {
        self.expect_command = false;
    }
}

/// A temperature in 1/8 °C, rounded, within the measurement range.
fn to_eighths(celsius: f32) -> i16 {
    let v = celsius * 8.0;
    let rounded = if v >= 0.0 { v + 0.5 } else { v - 0.5 } as i32;
    rounded.clamp(-64 * 8, 127 * 8 + 7) as i16
}

/// A drive setting, rounded.
fn round_u8(value: f32) -> u8 {
    (value + 0.5).clamp(0.0, 255.0) as u8
}

#[cfg(test)]
mod tests;
