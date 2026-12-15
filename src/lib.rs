//! A platform agnostic Rust driver for the EMC2103 RPM-based fan controller with hardware thermal
//! shutdown, based on the [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) traits.
//!
//! The EMC2103 measures an internal diode and up to three external diodes (one on the EMC2103-1,
//! three on the EMC2103-2 and EMC2103-4), and drives one fan through a PWM output, either directly,
//! through its RPM-based Fan Speed Control algorithm, or through its temperature Look-Up Table.
//!
//! With the `model` feature, [`model::Emc2103`] is the device itself, for emulators and tests: it
//! answers the bus as an [`i2c_target::I2cTarget`] and runs its conversions and fan driver as time
//! goes on.

#![no_std]
pub(crate) mod fmt;

mod error;
use bounded_integer::BoundedU8;
pub use error::{Error, Result};

#[cfg(not(any(feature = "sync", feature = "async", feature = "model")))]
compile_error!("You should probably choose at least one of `sync`, `async` and `model` features.");

#[cfg(feature = "model")]
pub mod model;

#[cfg(feature = "sync")]
use embedded_hal::i2c::ErrorType;
#[cfg(feature = "sync")]
use embedded_hal::i2c::I2c;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::ErrorType as AsyncErrorType;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::I2c as AsyncI2c;

use fugit::HertzU32;

/// EMC2103 SMBus address (fixed by the device).
pub const DEFAULT_ADDRESS: u8 = 0b0101110; // This is I2C address 0x2E

const MANUFACTURER_ID: u8 = 0x5D;
const EMC2103_1_PRODUCT_ID: u8 = 0x24;
const EMC2103_2_4_PRODUCT_ID: u8 = 0x26;
/// `RPM = TACH_RPM_FACTOR × multiplier / count` for a fan whose poles match the edges measured.
const TACH_RPM_FACTOR: u32 = 3_932_160;
/// Largest 13-bit TACH count: a stopped fan, or a TACH Target that stops the fan.
const TACH_COUNT_MAX: u32 = 0x1FFF;
/// Number of Look-Up Table levels.
pub const LUT_LEVELS: usize = 8;

/// EMC2103 Product.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Product {
    /// One external diode channel.
    EMC2103_1,
    /// Three external diode channels and two GPIOs (EMC2103-2 and EMC2103-4).
    EMC2103_2_4,
}

/// Temperature channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Channel {
    Internal,
    External1,
    /// EMC2103-2 and EMC2103-4 only.
    External2,
    /// EMC2103-2 and EMC2103-4 only. Uses the ideality and beta settings of External Diode 2.
    External3,
}

impl Channel {
    /// Bit of the channel in the status, interrupt enable and shutdown registers.
    const fn mask(self) -> u8 {
        match self {
            Channel::Internal => 0b0001,
            Channel::External1 => 0b0010,
            Channel::External2 => 0b0100,
            Channel::External3 => 0b1000,
        }
    }
}

/// External Diode setting register set (External Diode 3 uses the External Diode 2 settings).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExternalDiode {
    External1,
    /// EMC2103-2 and EMC2103-4 only.
    External2,
}

/// Beta Compensation of an External Diode channel.
///
/// The fixed settings are named after the minimum beta of the transistor connected to the channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum BetaCompensation {
    Min0_08 = 0,
    Min0_111 = 1,
    Min0_176 = 2,
    Min0_29 = 3,
    Min0_48 = 4,
    Min0_9 = 5,
    Min2_33 = 6,
    /// For a diode-connected transistor (such as the 2N3904) or a two-terminal diode.
    Disabled = 7,
    /// The transistor type and beta are detected at every conversion.
    Auto = 0x10,
}

/// Temperature conversion rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ConversionRate {
    Rate1Hz = 0,
    Rate2Hz = 1,
    /// Power-on default.
    Rate4Hz = 2,
    Continuous = 3,
}

/// Consecutive out-of-limit measurements needed to raise an alert.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum FaultQueue {
    One = 0,
    Two = 1,
    Three = 2,
    /// Power-on default.
    Four = 3,
}

/// Base frequency of the PWM driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum PwmBase {
    Base26kHz = 0,
    Base19531Hz = 1,
    Base4882Hz = 2,
    /// Power-on default.
    Base2441Hz = 3,
}

impl PwmBase {
    /// ## Base frequency
    ///
    /// ### Example
    /// ```
    /// use emc2103::PwmBase;
    /// use fugit::HertzU32;
    ///
    /// assert_eq!(PwmBase::Base26kHz.frequency(), HertzU32::kHz(26));
    /// ```
    pub const fn frequency(self) -> HertzU32 {
        match self {
            PwmBase::Base26kHz => HertzU32::from_raw(26_000),
            PwmBase::Base19531Hz => HertzU32::from_raw(19_531),
            PwmBase::Base4882Hz => HertzU32::from_raw(4_882),
            PwmBase::Base2441Hz => HertzU32::from_raw(2_441),
        }
    }
}

/// Range of the TACH counts: the lowest RPM reported, and the multiplier of all TACH values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum TachRange {
    /// 500 RPM at least, multiplier 1.
    Rpm500 = 0,
    /// 1000 RPM at least, multiplier 2 (power-on default).
    Rpm1000 = 1,
    /// 2000 RPM at least, multiplier 4.
    Rpm2000 = 2,
    /// 4000 RPM at least, multiplier 8.
    Rpm4000 = 3,
}

impl TachRange {
    const fn multiplier(self) -> u32 {
        1 << self as u32
    }
}

/// TACH edges measured per fan revolution, to match the number of poles of the fan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum TachEdges {
    /// 1-pole fan.
    Edges3 = 0,
    /// 2-pole fan (power-on default).
    Edges5 = 1,
    /// 3-pole fan.
    Edges7 = 2,
    /// 4-pole fan.
    Edges9 = 3,
}

/// Time between two fan driver updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum UpdateTime {
    Ms100 = 0,
    Ms200 = 1,
    Ms300 = 2,
    /// Power-on default.
    Ms400 = 3,
    Ms500 = 4,
    Ms800 = 5,
    Ms1200 = 6,
    Ms1600 = 7,
}

/// TACH measurement and fan driver update settings (Fan Configuration 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FanConfig {
    pub range: TachRange,
    pub edges: TachEdges,
    pub update_time: UpdateTime,
}

impl Default for FanConfig {
    /// The power-on settings: 1000 RPM range, 5 edges, 400 ms.
    fn default() -> Self {
        Self {
            range: TachRange::Rpm1000,
            edges: TachEdges::Edges5,
            update_time: UpdateTime::Ms400,
        }
    }
}

/// Gain of a term of the RPM-based Fan Speed Control algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Gain {
    X1 = 0,
    X2 = 1,
    /// Power-on default.
    X4 = 2,
    X8 = 3,
}

/// Derivative terms of the RPM-based Fan Speed Control algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Derivative {
    None = 0,
    Basic = 1,
    /// Not capped by the fan step.
    Step = 2,
    /// Basic and step (power-on default).
    Both = 3,
}

/// Error window of the RPM-based Fan Speed Control algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum ErrorRange {
    /// Power-on default.
    Rpm0 = 0,
    Rpm50 = 1,
    Rpm100 = 2,
    Rpm200 = 3,
}

/// Advanced settings of the RPM-based Fan Speed Control algorithm (Fan Configuration 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FanAlgorithm {
    /// Apply the fan step and update time to direct settings too.
    pub ramp_rate_control: bool,
    /// Low pass filter on the TACH pin.
    pub glitch_filter: bool,
    pub derivative: Derivative,
    pub error_range: ErrorRange,
}

impl Default for FanAlgorithm {
    /// The power-on settings.
    fn default() -> Self {
        Self {
            ramp_rate_control: false,
            glitch_filter: true,
            derivative: Derivative::Both,
            error_range: ErrorRange::Rpm0,
        }
    }
}

/// Update periods of the Drive Fail detection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum DriveFailCount {
    /// Power-on default.
    Disabled = 0,
    Updates16 = 1,
    Updates32 = 2,
    Updates64 = 3,
}

/// Drive level of the spin up routine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SpinLevel {
    Percent30 = 0,
    Percent35 = 1,
    Percent40 = 2,
    Percent45 = 3,
    Percent50 = 4,
    Percent55 = 5,
    /// Power-on default.
    Percent60 = 6,
    Percent65 = 7,
}

/// Longest time of the spin up routine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SpinUpTime {
    Ms250 = 0,
    /// Power-on default.
    Ms500 = 1,
    Ms1000 = 2,
    Ms2000 = 3,
}

/// Spin up routine settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SpinUp {
    pub drive_fail_count: DriveFailCount,
    /// Skip the 100 % kick during the first quarter of the spin up time.
    pub no_kick: bool,
    pub level: SpinLevel,
    pub time: SpinUpTime,
}

impl Default for SpinUp {
    /// The power-on settings.
    fn default() -> Self {
        Self {
            drive_fail_count: DriveFailCount::Disabled,
            no_kick: false,
            level: SpinLevel::Percent60,
            time: SpinUpTime::Ms500,
        }
    }
}

/// Data format of the Look-Up Table drive settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LutMode {
    /// Drive settings are TACH Target high bytes for the RPM-based Fan Speed Control algorithm,
    /// loaded highest to lowest (see [`tach_target_high_byte`]).
    Rpm,
    /// Drive settings are PWM duty cycles (`0..=255`), loaded lowest to highest.
    Pwm,
}

/// One level of the Look-Up Table.
///
/// The drive setting applies when any temperature input meets or exceeds its threshold (°C, no
/// sign). A threshold of 127 °C keeps an input out of the level.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LutLevel {
    pub drive: u8,
    pub external1: BoundedU8<0, 127>,
    pub external2: BoundedU8<0, 127>,
    /// External Diode 3, or Pushed Temperature 1.
    pub external3: BoundedU8<0, 127>,
    /// Internal Diode, or Pushed Temperature 2.
    pub internal: BoundedU8<0, 127>,
}

/// Manual implementation of defmt 'Format' trait, since BoundedU8 does not implement it.
#[cfg(feature = "defmt")]
impl defmt::Format for LutLevel {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(
            fmt,
            "LutLevel {{ drive: {=u8}, external1: {=u8}, external2: {=u8}, external3: {=u8}, internal: {=u8} }}",
            self.drive,
            self.external1.get(),
            self.external2.get(),
            self.external3.get(),
            self.internal.get(),
        )
    }
}

/// Interrupt Status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    /// The EEPROM loader failed (EMC2103-4 only).
    pub eeprom: bool,
    /// A Tcrit Status bit is set.
    pub tcrit: bool,
    /// A GPIO Status bit is set (EMC2103-2 and EMC2103-4 only).
    pub gpio: bool,
    /// A Fan Status bit is set.
    pub fan: bool,
    /// A High Limit Status bit is set.
    pub high: bool,
    /// A Low Limit Status bit is set.
    pub low: bool,
    /// A Diode Fault bit is set.
    pub diode_fault: bool,
}

/// One flag per temperature channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ChannelFlags {
    pub internal: bool,
    pub external1: bool,
    pub external2: bool,
    pub external3: bool,
}

impl ChannelFlags {
    #[cfg(any(feature = "sync", feature = "async"))]
    const fn from_bits(bits: u8) -> Self {
        Self {
            internal: bits & Channel::Internal.mask() != 0,
            external1: bits & Channel::External1.mask() != 0,
            external2: bits & Channel::External2.mask() != 0,
            external3: bits & Channel::External3.mask() != 0,
        }
    }
}

/// Tcrit Status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TcritStatus {
    /// The hardware shutdown temperature was reached.
    pub hardware_shutdown: bool,
    /// The channels that reached their critical limit.
    pub channels: ChannelFlags,
}

/// Fan Status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FanStatus {
    /// The fan driver was not programmed within 4 s after power up.
    pub watchdog: bool,
    /// The fan cannot reach its TACH Target at full drive.
    pub drive_fail: bool,
    /// The spin up routine found no valid TACH reading.
    pub spin_up_failed: bool,
    /// The fan is stalled.
    pub stalled: bool,
}

/// TACH count for `rpm` in a TACH range, for a fan whose poles match the edges measured.
const fn tach_count(rpm: u16, range: TachRange) -> u32 {
    if rpm == 0 {
        return TACH_COUNT_MAX;
    }
    let count = TACH_RPM_FACTOR * range.multiplier() / rpm as u32;
    if count > TACH_COUNT_MAX {
        TACH_COUNT_MAX
    } else if count == 0 {
        1
    } else {
        count
    }
}

/// ## TACH Target high byte for `rpm`
///
/// The Valid TACH Count and the Look-Up Table drive settings in RPM mode hold this byte (TACH count
/// bits 12:5). 0 RPM gives `0xFF`, which stops the fan.
///
/// ### Example
/// ```
/// use emc2103::{tach_target_high_byte, TachRange};
///
/// // 3000 RPM in the 1000 RPM range: 3 932 160 × 2 / 3000 = 2621 counts
/// assert_eq!(tach_target_high_byte(3000, TachRange::Rpm1000), (2621 >> 5) as u8);
/// assert_eq!(tach_target_high_byte(0, TachRange::Rpm1000), 0xFF);
/// ```
pub const fn tach_target_high_byte(rpm: u16, range: TachRange) -> u8 {
    (tach_count(rpm, range) >> 5) as u8
}

/// Registers of the EMC2103.
#[cfg(any(feature = "async", feature = "sync"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Register {
    CriticalTemperature = 0x0A,
    PushedTemperature1 = 0x0C,
    PushedTemperature2 = 0x0D,
    TripSetVoltage = 0x10,
    External1Ideality = 0x11,
    External2Ideality = 0x12,
    External1Beta = 0x14,
    External2Beta = 0x15,
    RecConfiguration = 0x17,
    TcritStatus = 0x1F,
    Configuration = 0x20,
    Configuration2 = 0x21,
    InterruptStatus = 0x23,
    HighStatus = 0x24,
    LowStatus = 0x25,
    DiodeFault = 0x26,
    FanStatus = 0x27,
    InterruptEnable = 0x28,
    FanInterruptEnable = 0x29,
    PwmConfig = 0x2A,
    PwmBaseFrequency = 0x2B,
    FanSetting = 0x40,
    PwmDivide = 0x41,
    FanConfiguration1 = 0x42,
    FanConfiguration2 = 0x43,
    Gain = 0x45,
    FanSpinUp = 0x46,
    FanStep = 0x47,
    FanMinimumDrive = 0x48,
    FanValidTach = 0x49,
    TachTargetLow = 0x4C,
    TachTargetHigh = 0x4D,
    TachReadingHigh = 0x4E,
    TachReadingLow = 0x4F,
    LutConfiguration = 0x50,
    LutDrive1 = 0x51,
    LutHysteresis = 0x79,
    SoftwareLock = 0xEF,
    ProductFeatures = 0xFC,
    ProductId = 0xFD,
    ManufacturerId = 0xFE,
    Revision = 0xFF,
}

#[cfg(any(feature = "async", feature = "sync"))]
impl From<Register> for u8 {
    fn from(r: Register) -> u8 {
        r as u8
    }
}

/// High byte register of the temperature of a channel (the low byte follows it).
const fn temperature_reg(channel: Channel) -> u8 {
    match channel {
        Channel::Internal => 0x00,
        Channel::External1 => 0x02,
        Channel::External2 => 0x04,
        Channel::External3 => 0x06,
    }
}

/// Limit register of a channel (high, low or Tcrit): one register per channel, External Diode 1
/// to 3 in a row.
const fn channel_reg(channel: Channel, internal: u8, external1: u8) -> u8 {
    match channel {
        Channel::Internal => internal,
        Channel::External1 => external1,
        Channel::External2 => external1 + 1,
        Channel::External3 => external1 + 2,
    }
}

/// An EMC2103 on the I2C bus `I`.
#[maybe_async_cfg2::maybe(
    sync(feature = "sync", self = "EMC2103"),
    async(feature = "async", keep_self)
)]
pub struct AsyncEMC2103<I> {
    i2c: I,
    address: u8,
    product: Product,
    /// TACH range of Fan Configuration 1, for the RPM conversions.
    tach_range: TachRange,
}

#[maybe_async_cfg2::maybe(
    sync(
        feature = "sync",
        self = "EMC2103",
        idents(AsyncI2c(sync = "I2c"), AsyncErrorType(sync = "ErrorType"))
    ),
    async(feature = "async", keep_self)
)]
impl<I: AsyncI2c + AsyncErrorType> AsyncEMC2103<I> {
    /// Initializes the EMC2103 driver.
    ///
    /// This consumes the I2C bus `I`. Checks the Manufacturer ID and Product ID, and reads the TACH
    /// range of Fan Configuration 1. The rest of the configuration is left as the device holds
    /// it: the EMC2103 keeps its registers across a reset of the host only.
    ///
    /// Unless the fan driver is programmed within 4 s after power up (`set_fan_drive` or
    /// `set_fan_rpm`), the device drives the fan at full scale and sets `FanStatus::watchdog`.
    pub async fn with_address(i2c: I, address: u8) -> Result<Self, I::Error> {
        let mut emc2103 = AsyncEMC2103 {
            i2c,
            address,
            product: Product::EMC2103_1,
            tach_range: TachRange::Rpm1000,
        };
        trace!("new");
        if emc2103.read_reg(Register::ManufacturerId).await? != MANUFACTURER_ID {
            return Err(Error::InvalidID);
        }
        emc2103.product = match emc2103.read_reg(Register::ProductId).await? {
            EMC2103_1_PRODUCT_ID => Product::EMC2103_1,
            EMC2103_2_4_PRODUCT_ID => Product::EMC2103_2_4,
            _ => return Err(Error::InvalidID),
        };
        let fan_config1 = emc2103.read_reg(Register::FanConfiguration1).await?;
        emc2103.tach_range = match (fan_config1 >> 5) & 0b11 {
            0 => TachRange::Rpm500,
            1 => TachRange::Rpm1000,
            2 => TachRange::Rpm2000,
            _ => TachRange::Rpm4000,
        };
        Ok(emc2103)
    }

    /// Initializes the EMC2103 driver at `DEFAULT_ADDRESS`, see `with_address`.
    pub async fn new(i2c: I) -> Result<Self, I::Error> {
        AsyncEMC2103::with_address(i2c, DEFAULT_ADDRESS).await
    }

    /// The product found by `new`.
    pub fn product(&self) -> Product {
        self.product
    }

    /// Fails for the channels the product does not have.
    fn check_channel(&self, channel: Channel) -> Result<(), I::Error> {
        match (self.product, channel) {
            (Product::EMC2103_1, Channel::External2 | Channel::External3) => {
                Err(Error::NotSupported)
            }
            _ => Ok(()),
        }
    }

    /// Fails for the External Diode 2 settings on the EMC2103-1.
    fn check_diode(&self, diode: ExternalDiode) -> Result<(), I::Error> {
        match (self.product, diode) {
            (Product::EMC2103_1, ExternalDiode::External2) => Err(Error::NotSupported),
            _ => Ok(()),
        }
    }

    /// temperature reads a channel in °C, with a resolution of 0.125 °C, from -64 °C to
    /// 127.875 °C. An external channel with an open or shorted diode gives `Error::DiodeFault`.
    pub async fn temperature(&mut self, channel: Channel) -> Result<f32, I::Error> {
        trace!("temperature");
        self.check_channel(channel)?;
        let reg = temperature_reg(channel);
        let high = self.read_reg(reg).await?;
        let low = self.read_reg(reg + 1).await?;
        let raw = u16::from_be_bytes([high, low]);
        if raw == 0x8000 && channel != Channel::Internal {
            return Err(Error::DiodeFault);
        }
        // the 11 most significant bits hold the signed temperature in 1/8 °C
        Ok(f32::from((raw as i16) >> 5) / 8.0)
    }

    /// critical_temperature reads the hardware shutdown temperature in °C, set by the TRIP_SET pin.
    pub async fn critical_temperature(&mut self) -> Result<u8, I::Error> {
        trace!("critical_temperature");
        self.read_reg(Register::CriticalTemperature).await
    }

    /// trip_set_voltage reads the voltage on the TRIP_SET pin, in mV.
    pub async fn trip_set_voltage(&mut self) -> Result<f32, I::Error> {
        trace!("trip_set_voltage");
        let raw = self.read_reg(Register::TripSetVoltage).await?;
        // TRIP_SET Voltage bit weights: 750 mV for bit 7 down to 5.86 mV for bit 0
        Ok(f32::from(raw) * 1500.0 / 256.0)
    }

    /// set_pushed_temperature writes a Pushed Temperature (1 or 2, see `set_lut_inputs`), in °C.
    pub async fn set_pushed_temperature(
        &mut self,
        pushed2: bool,
        celsius: i8,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_pushed_temperature");
        let reg = if pushed2 {
            Register::PushedTemperature2
        } else {
            Register::PushedTemperature1
        };
        self.write_reg(reg, celsius as u8).await?;
        Ok(self)
    }

    /// set_ideality_factor writes the ideality factor of an External Diode channel, from `0x10`
    /// (1.0053) to `0x17` (1.0146), power-on default `0x12` (1.0080). External Diode 3 uses the
    /// External Diode 2 setting.
    pub async fn set_ideality_factor(
        &mut self,
        diode: ExternalDiode,
        factor: BoundedU8<0x10, 0x17>,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_ideality_factor");
        self.check_diode(diode)?;
        let reg = match diode {
            ExternalDiode::External1 => Register::External1Ideality,
            ExternalDiode::External2 => Register::External2Ideality,
        };
        self.write_reg(reg, factor.get()).await?;
        Ok(self)
    }

    /// set_beta_compensation writes the beta compensation of an External Diode channel. External
    /// Diode 3 always uses `BetaCompensation::Disabled`.
    pub async fn set_beta_compensation(
        &mut self,
        diode: ExternalDiode,
        beta: BetaCompensation,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_beta_compensation");
        self.check_diode(diode)?;
        let reg = match diode {
            ExternalDiode::External1 => Register::External1Beta,
            ExternalDiode::External2 => Register::External2Beta,
        };
        // Beta Configuration[4] AUTO and [2:0] BETA
        self.write_reg(reg, beta as u8).await?;
        Ok(self)
    }

    /// set_resistance_error_correction enables or disables the Resistance Error Correction of an
    /// external channel.
    pub async fn set_resistance_error_correction(
        &mut self,
        channel: Channel,
        enable: bool,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_resistance_error_correction");
        self.check_channel(channel)?;
        // REC Configuration[2] REC3, [1] REC2, [0] REC1
        let mask = match channel {
            Channel::Internal => return Err(Error::InvalidValue),
            channel => channel.mask() >> 1,
        };
        self.update_field(Register::RecConfiguration, mask, enable)
            .await?;
        Ok(self)
    }

    /// set_anti_parallel_diode enables or disables External Diode 3, a diode wired anti-parallel on
    /// the External Diode 2 pins (DP3 = DN2, DN3 = DP2). Enabled, External Diode 2 and 3 both
    /// measure a diode or diode-connected transistor (EMC2103-2 and EMC2103-4 only).
    pub async fn set_anti_parallel_diode(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        trace!("set_anti_parallel_diode");
        self.check_channel(Channel::External3)?;
        // Configuration[0] APD
        self.update_field(Register::Configuration, 0b0000_0001, enable)
            .await?;
        Ok(self)
    }

    /// set_alert_masked blocks or unblocks the ALERT pin.
    pub async fn set_alert_masked(&mut self, masked: bool) -> Result<&mut Self, I::Error> {
        trace!("set_alert_masked");
        // Configuration[7] MASK
        self.update_field(Register::Configuration, 0b1000_0000, masked)
            .await?;
        Ok(self)
    }

    /// set_high_limit_shutdown links or unlinks the high limit of an external channel to the
    /// SYS_SHDN pin.
    pub async fn set_high_limit_shutdown(
        &mut self,
        channel: Channel,
        enable: bool,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_high_limit_shutdown");
        self.check_channel(channel)?;
        // Configuration[3] SYS3, [2] SYS2, [1] SYS1
        if channel == Channel::Internal {
            return Err(Error::InvalidValue);
        }
        self.update_field(Register::Configuration, channel.mask(), enable)
            .await?;
        Ok(self)
    }

    /// set_conversion_rate sets the temperature conversion rate.
    pub async fn set_conversion_rate(
        &mut self,
        rate: ConversionRate,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_conversion_rate");
        // Configuration 2[1:0] CONV
        self.update_bits(Register::Configuration2, 0b0000_0011, rate as u8)
            .await?;
        Ok(self)
    }

    /// set_fault_queue sets the consecutive out-of-limit measurements needed to raise an alert.
    pub async fn set_fault_queue(&mut self, queue: FaultQueue) -> Result<&mut Self, I::Error> {
        trace!("set_fault_queue");
        // Configuration 2[3:2] QUEUE
        self.update_bits(Register::Configuration2, 0b0000_1100, (queue as u8) << 2)
            .await?;
        Ok(self)
    }

    /// set_digital_averaging enables or disables the average of the last four measurements of the
    /// external channels (power-on: enabled).
    pub async fn set_digital_averaging(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        trace!("set_digital_averaging");
        // Configuration 2[4] DIS_AVG
        self.update_field(Register::Configuration2, 0b0001_0000, !enable)
            .await?;
        Ok(self)
    }

    /// set_dynamic_averaging enables or disables the conversion time scaling with the conversion
    /// rate (power-on: enabled).
    pub async fn set_dynamic_averaging(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        trace!("set_dynamic_averaging");
        // Configuration 2[6] DIS_DYN
        self.update_field(Register::Configuration2, 0b0100_0000, !enable)
            .await?;
        Ok(self)
    }

    /// set_smbus_timeout enables or disables the SMBus time out (power-on: enabled). Disabled, the
    /// device is fully I2C compliant.
    pub async fn set_smbus_timeout(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        trace!("set_smbus_timeout");
        // Configuration 2[5] DIS_TO
        self.update_field(Register::Configuration2, 0b0010_0000, !enable)
            .await?;
        Ok(self)
    }

    /// set_high_limit sets the high limit of a channel, in °C (power-on: 85 °C).
    pub async fn set_high_limit(
        &mut self,
        channel: Channel,
        celsius: i8,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_high_limit");
        self.check_channel(channel)?;
        self.write_reg(channel_reg(channel, 0x34, 0x30), celsius as u8)
            .await?;
        Ok(self)
    }

    /// set_low_limit sets the low limit of a channel, in °C (power-on: 0 °C).
    pub async fn set_low_limit(
        &mut self,
        channel: Channel,
        celsius: i8,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_low_limit");
        self.check_channel(channel)?;
        self.write_reg(channel_reg(channel, 0x3C, 0x38), celsius as u8)
            .await?;
        Ok(self)
    }

    /// set_critical_limit sets the critical limit of a channel, in °C, and links the channel to the
    /// SYS_SHDN pin. The register can be written once only until the next power on reset.
    pub async fn set_critical_limit(
        &mut self,
        channel: Channel,
        celsius: i8,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_critical_limit");
        self.check_channel(channel)?;
        self.write_reg(channel_reg(channel, 0x1D, 0x19), celsius as u8)
            .await?;
        Ok(self)
    }

    /// set_channel_alert lets a channel assert the ALERT pin, or not (power-on: none).
    pub async fn set_channel_alert(
        &mut self,
        channel: Channel,
        enable: bool,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_channel_alert");
        self.check_channel(channel)?;
        // Interrupt Enable[3] EXT3, [2] EXT2, [1] EXT1, [0] INT
        self.update_field(Register::InterruptEnable, channel.mask(), enable)
            .await?;
        Ok(self)
    }

    /// set_fan_alerts lets the spin up failure and the stall or drive failure assert the ALERT pin,
    /// or not (power-on: none).
    pub async fn set_fan_alerts(&mut self, spin: bool, stall: bool) -> Result<&mut Self, I::Error> {
        trace!("set_fan_alerts");
        // Fan Interrupt Enable[1] SPIN_INT_EN, [0] STALL_INT_EN
        self.write_reg(
            Register::FanInterruptEnable,
            (u8::from(spin) << 1) | u8::from(stall),
        )
        .await?;
        Ok(self)
    }

    /// status reads the Interrupt Status: which status registers have bits set. Each bit clears
    /// once its status register is read and the condition is gone, the EEPROM bit by this read.
    pub async fn status(&mut self) -> Result<Status, I::Error> {
        trace!("status");
        let bits = self.read_reg(Register::InterruptStatus).await?;
        Ok(Status {
            eeprom: bits & 0b1000_0000 != 0,
            tcrit: bits & 0b0010_0000 != 0,
            gpio: bits & 0b0001_0000 != 0,
            fan: bits & 0b0000_1000 != 0,
            high: bits & 0b0000_0100 != 0,
            low: bits & 0b0000_0010 != 0,
            diode_fault: bits & 0b0000_0001 != 0,
        })
    }

    /// high_limit_status reads the channels at or above their high limit (cleared by the read once
    /// the condition is gone).
    pub async fn high_limit_status(&mut self) -> Result<ChannelFlags, I::Error> {
        trace!("high_limit_status");
        Ok(ChannelFlags::from_bits(
            self.read_reg(Register::HighStatus).await?,
        ))
    }

    /// low_limit_status reads the channels below their low limit (cleared by the read once the
    /// condition is gone).
    pub async fn low_limit_status(&mut self) -> Result<ChannelFlags, I::Error> {
        trace!("low_limit_status");
        Ok(ChannelFlags::from_bits(
            self.read_reg(Register::LowStatus).await?,
        ))
    }

    /// diode_fault_status reads the external channels with an open or shorted diode (cleared by the
    /// read once the condition is gone).
    pub async fn diode_fault_status(&mut self) -> Result<ChannelFlags, I::Error> {
        trace!("diode_fault_status");
        let bits = self.read_reg(Register::DiodeFault).await?;
        Ok(ChannelFlags::from_bits(bits & !Channel::Internal.mask()))
    }

    /// tcrit_status reads the channels that reached their critical limit and whether the hardware
    /// shutdown temperature was reached (cleared by the read).
    pub async fn tcrit_status(&mut self) -> Result<TcritStatus, I::Error> {
        trace!("tcrit_status");
        let bits = self.read_reg(Register::TcritStatus).await?;
        Ok(TcritStatus {
            hardware_shutdown: bits & 0b1000_0000 != 0,
            channels: ChannelFlags::from_bits(bits),
        })
    }

    /// fan_status reads the Fan Status (cleared by the read once the condition is gone).
    pub async fn fan_status(&mut self) -> Result<FanStatus, I::Error> {
        trace!("fan_status");
        let bits = self.read_reg(Register::FanStatus).await?;
        Ok(FanStatus {
            watchdog: bits & 0b1000_0000 != 0,
            drive_fail: bits & 0b0010_0000 != 0,
            spin_up_failed: bits & 0b0000_0010 != 0,
            stalled: bits & 0b0000_0001 != 0,
        })
    }

    /// set_pwm_output sets the PWM pin as push-pull or open drain (power-on), and its polarity.
    pub async fn set_pwm_output(
        &mut self,
        push_pull: bool,
        inverted: bool,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_pwm_output");
        // PWM Config[4] PWM_OT, [0] POLARITY
        self.write_reg(
            Register::PwmConfig,
            (u8::from(push_pull) << 4) | u8::from(inverted),
        )
        .await?;
        Ok(self)
    }

    /// set_pwm_frequency sets the PWM frequency: the base frequency divided by `divide`. Returns
    /// the frequency.
    pub async fn set_pwm_frequency(
        &mut self,
        base: PwmBase,
        divide: BoundedU8<1, 255>,
    ) -> Result<HertzU32, I::Error> {
        trace!("set_pwm_frequency");
        self.write_reg(Register::PwmBaseFrequency, base as u8)
            .await?;
        self.write_reg(Register::PwmDivide, divide.get()).await?;
        Ok(base.frequency() / u32::from(divide.get()))
    }

    /// set_fan_drive sets the PWM duty cycle, `duty / 255`. Only applies while the RPM-based Fan
    /// Speed Control algorithm and the Look-Up Table are both disabled.
    pub async fn set_fan_drive(&mut self, duty: u8) -> Result<&mut Self, I::Error> {
        trace!("set_fan_drive");
        self.write_reg(Register::FanSetting, duty).await?;
        Ok(self)
    }

    /// set_fan_percent sets the PWM duty cycle in percent, see `set_fan_drive`.
    pub async fn set_fan_percent(
        &mut self,
        percent: BoundedU8<0, 100>,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_fan_percent");
        let duty = (u16::from(percent.get()) * 255 + 50) / 100;
        self.set_fan_drive(duty as u8).await
    }

    /// fan_drive reads the current PWM duty cycle (`/ 255`), whatever drives the fan.
    pub async fn fan_drive(&mut self) -> Result<u8, I::Error> {
        trace!("fan_drive");
        self.read_reg(Register::FanSetting).await
    }

    /// configure_fan sets the TACH range, the edges measured per revolution and the fan driver
    /// update time, keeping the algorithm enable bit.
    pub async fn configure_fan(&mut self, config: FanConfig) -> Result<&mut Self, I::Error> {
        trace!("configure_fan");
        // Fan Configuration 1[6:5] RANGE, [4:3] EDGES, [2:0] UPDATE
        let bits =
            ((config.range as u8) << 5) | ((config.edges as u8) << 3) | config.update_time as u8;
        self.update_bits(Register::FanConfiguration1, 0b0111_1111, bits)
            .await?;
        self.tach_range = config.range;
        Ok(self)
    }

    /// set_fan_rpm sets the TACH Target for `rpm` and enables the RPM-based Fan Speed Control
    /// algorithm. 0 RPM stops the fan. A target slower than the Valid TACH Count is ignored by the
    /// device.
    pub async fn set_fan_rpm(&mut self, rpm: u16) -> Result<&mut Self, I::Error> {
        trace!("set_fan_rpm");
        let count = tach_count(rpm, self.tach_range);
        // TACH Target Low[7:3] count bits 4:0, TACH Target High count bits 12:5
        self.write_reg(Register::TachTargetLow, ((count & 0x1F) << 3) as u8)
            .await?;
        self.write_reg(Register::TachTargetHigh, (count >> 5) as u8)
            .await?;
        // Set Fan Configuration 1[7] EN_ALGO
        self.update_field(Register::FanConfiguration1, 0b1000_0000, true)
            .await?;
        Ok(self)
    }

    /// set_fan_direct disables the RPM-based Fan Speed Control algorithm: the fan follows
    /// `set_fan_drive` (with the Look-Up Table disabled).
    pub async fn set_fan_direct(&mut self) -> Result<&mut Self, I::Error> {
        trace!("set_fan_direct");
        // Clear Fan Configuration 1[7] EN_ALGO
        self.update_field(Register::FanConfiguration1, 0b1000_0000, false)
            .await?;
        Ok(self)
    }

    /// fan_rpm reads the fan speed, for a fan whose poles match the edges measured. A stalled or
    /// stopped fan gives 0.
    pub async fn fan_rpm(&mut self) -> Result<u16, I::Error> {
        trace!("fan_rpm");
        let high = self.read_reg(Register::TachReadingHigh).await?;
        let low = self.read_reg(Register::TachReadingLow).await?;
        // TACH Reading High count bits 12:5, TACH Reading Low[7:3] count bits 4:0
        let count = (u32::from(high) << 5) | u32::from(low >> 3);
        if count == 0 || count >= TACH_COUNT_MAX {
            return Ok(0);
        }
        let rpm = TACH_RPM_FACTOR * self.tach_range.multiplier() / count;
        Ok(u16::try_from(rpm).unwrap_or(u16::MAX))
    }

    /// set_fan_min_drive sets the lowest PWM duty cycle (`/ 255`) of the RPM-based Fan Speed
    /// Control algorithm (power-on: `0x66`, 40 %).
    pub async fn set_fan_min_drive(&mut self, duty: u8) -> Result<&mut Self, I::Error> {
        trace!("set_fan_min_drive");
        self.write_reg(Register::FanMinimumDrive, duty).await?;
        Ok(self)
    }

    /// set_fan_valid_rpm sets the lowest speed at which the fan is spinning properly: below it the
    /// fan is stalled and the spin up routine starts.
    pub async fn set_fan_valid_rpm(&mut self, rpm: u16) -> Result<&mut Self, I::Error> {
        trace!("set_fan_valid_rpm");
        if rpm == 0 {
            return Err(Error::InvalidValue);
        }
        self.write_reg(
            Register::FanValidTach,
            tach_target_high_byte(rpm, self.tach_range),
        )
        .await?;
        Ok(self)
    }

    /// set_fan_step sets the largest drive change per update (power-on: 16).
    pub async fn set_fan_step(&mut self, step: BoundedU8<0, 63>) -> Result<&mut Self, I::Error> {
        trace!("set_fan_step");
        self.write_reg(Register::FanStep, step.get()).await?;
        Ok(self)
    }

    /// set_fan_gains sets the proportional, integral and derivative gains of the RPM-based Fan
    /// Speed Control algorithm (power-on: 4x each).
    pub async fn set_fan_gains(
        &mut self,
        proportional: Gain,
        integral: Gain,
        derivative: Gain,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_fan_gains");
        // Gain[5:4] GAIND, [3:2] GAINI, [1:0] GAINP
        self.write_reg(
            Register::Gain,
            ((derivative as u8) << 4) | ((integral as u8) << 2) | proportional as u8,
        )
        .await?;
        Ok(self)
    }

    /// set_fan_spin_up sets the spin up routine.
    pub async fn set_fan_spin_up(&mut self, spin_up: SpinUp) -> Result<&mut Self, I::Error> {
        trace!("set_fan_spin_up");
        // Fan Spin Up Configuration[7:6] DRIVE_FAIL_CNT, [5] NOKICK, [4:2] SPIN_LVL, [1:0] SPINUP_TIME
        self.write_reg(
            Register::FanSpinUp,
            ((spin_up.drive_fail_count as u8) << 6)
                | (u8::from(spin_up.no_kick) << 5)
                | ((spin_up.level as u8) << 2)
                | spin_up.time as u8,
        )
        .await?;
        Ok(self)
    }

    /// set_fan_algorithm sets the advanced settings of the RPM-based Fan Speed Control algorithm.
    pub async fn set_fan_algorithm(
        &mut self,
        algorithm: FanAlgorithm,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_fan_algorithm");
        // Fan Configuration 2[6] EN_RRC, [5] GLITCH_EN, [4:3] DER_OPT, [2:1] ERR_RNG
        self.write_reg(
            Register::FanConfiguration2,
            (u8::from(algorithm.ramp_rate_control) << 6)
                | (u8::from(algorithm.glitch_filter) << 5)
                | ((algorithm.derivative as u8) << 3)
                | ((algorithm.error_range as u8) << 1),
        )
        .await?;
        Ok(self)
    }

    /// set_lut_inputs chooses the temperature inputs 3 and 4 of the Look-Up Table: External Diode 3
    /// or Pushed Temperature 1, the Internal Diode or Pushed Temperature 2.
    pub async fn set_lut_inputs(
        &mut self,
        pushed1: bool,
        pushed2: bool,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_lut_inputs");
        // LUT Configuration[2] TEMP3_CFG, [0] TEMP4_CFG
        self.update_bits(
            Register::LutConfiguration,
            0b0000_0101,
            (u8::from(pushed1) << 2) | u8::from(pushed2),
        )
        .await?;
        Ok(self)
    }

    /// set_lut loads the Look-Up Table (1 to 8 levels, the unused ones never reached), its
    /// hysteresis in °C (power-on: 10 °C) and its drive format, then enables it.
    pub async fn set_lut(
        &mut self,
        levels: &[LutLevel],
        hysteresis: BoundedU8<0, 31>,
        mode: LutMode,
    ) -> Result<&mut Self, I::Error> {
        trace!("set_lut");
        let Some(last) = levels.last() else {
            return Err(Error::InvalidSize);
        };
        if levels.len() > LUT_LEVELS {
            return Err(Error::InvalidSize);
        }
        // Clear LUT Configuration[5] LUT_LOCK: the entries can be updated
        self.update_field(Register::LutConfiguration, 0b0010_0000, false)
            .await?;
        for i in 0..LUT_LEVELS {
            let reg = u8::from(Register::LutDrive1) + 5 * i as u8;
            match levels.get(i) {
                Some(level) => {
                    self.write_reg(reg, level.drive).await?;
                    self.write_reg(reg + 1, level.external1.get()).await?;
                    self.write_reg(reg + 2, level.external2.get()).await?;
                    self.write_reg(reg + 3, level.external3.get()).await?;
                    self.write_reg(reg + 4, level.internal.get()).await?;
                }
                None => {
                    self.write_reg(reg, last.drive).await?;
                    for t in 1..=4 {
                        self.write_reg(reg + t, 127).await?;
                    }
                }
            }
        }
        self.write_reg(Register::LutHysteresis, hysteresis.get())
            .await?;
        // LUT Configuration[4] RPM/PWM, then set [5] LUT_LOCK: the table is used
        self.update_field(
            Register::LutConfiguration,
            0b0001_0000,
            mode == LutMode::Pwm,
        )
        .await?;
        self.update_field(Register::LutConfiguration, 0b0010_0000, true)
            .await?;
        Ok(self)
    }

    /// disable_lut stops using the Look-Up Table: the drive stays at its last value.
    pub async fn disable_lut(&mut self) -> Result<&mut Self, I::Error> {
        trace!("disable_lut");
        // Clear LUT Configuration[5] LUT_LOCK
        self.update_field(Register::LutConfiguration, 0b0010_0000, false)
            .await?;
        Ok(self)
    }

    /// lock makes the software locked registers (diode, configuration, limit and most fan
    /// settings) read only until the next power on reset.
    pub async fn lock(&mut self) -> Result<&mut Self, I::Error> {
        trace!("lock");
        // Software Lock[0] LOCK
        self.write_reg(Register::SoftwareLock, 0b0000_0001).await?;
        Ok(self)
    }

    /// shutdown_channel_selection reads `SHDN_SEL[2:0]`: the diode mode and hardware shutdown
    /// channel selected by the SHDN_SEL pin.
    pub async fn shutdown_channel_selection(&mut self) -> Result<u8, I::Error> {
        trace!("shutdown_channel_selection");
        Ok(self.read_reg(Register::ProductFeatures).await? & 0b0000_0111)
    }

    /// revision reads the device revision.
    pub async fn revision(&mut self) -> Result<u8, I::Error> {
        trace!("revision");
        self.read_reg(Register::Revision).await
    }

    /// read_reg read a register value.
    async fn read_reg<R: Into<u8>>(&mut self, reg: R) -> Result<u8, I::Error> {
        let mut buf = [0x00];
        let reg = reg.into();
        self.i2c
            .write_read(self.address, &[reg], &mut buf)
            .await
            .map_err(Error::I2c)?;
        debug!("R @0x{:x}={:x}", reg, buf[0]);
        Ok(buf[0])
    }

    /// write_reg blindly write a single register with a fixed value.
    async fn write_reg<R: Into<u8>>(&mut self, reg: R, value: u8) -> Result<(), I::Error> {
        let reg = reg.into();
        debug!("W @0x{:x}={:x}", reg, value);
        self.i2c
            .write(self.address, &[reg, value])
            .await
            .map_err(Error::I2c)
    }

    /// update_bits replaces the bits of `mask` with those of `value`, writing only if the register
    /// changes.
    async fn update_bits<R: Into<u8> + Copy>(
        &mut self,
        reg: R,
        mask: u8,
        value: u8,
    ) -> Result<(), I::Error> {
        let current = self.read_reg(reg).await?;
        let updated = (current & !mask) | (value & mask);
        if current != updated {
            self.write_reg(reg, updated).await?;
        }
        Ok(())
    }

    /// update_field sets or clears the bits of `mask`.
    async fn update_field<R: Into<u8> + Copy>(
        &mut self,
        reg: R,
        mask: u8,
        set: bool,
    ) -> Result<(), I::Error> {
        self.update_bits(reg, mask, if set { mask } else { 0 })
            .await
    }

    /// Return the underlying I2C device
    pub fn release(self) -> I {
        self.i2c
    }
}

#[cfg(all(test, feature = "sync"))]
mod test {
    extern crate std;

    use super::*;
    use embedded_hal_mock::eh1::i2c;
    use std::vec;
    use std::vec::Vec;

    const A: u8 = DEFAULT_ADDRESS;

    /// The reads of `new` for a product and a Fan Configuration 1 value.
    fn new_expectations(product_id: u8, fan_config1: u8) -> Vec<i2c::Transaction> {
        vec![
            i2c::Transaction::write_read(A, vec![0xFE], vec![MANUFACTURER_ID]),
            i2c::Transaction::write_read(A, vec![0xFD], vec![product_id]),
            i2c::Transaction::write_read(A, vec![0x42], vec![fan_config1]),
        ]
    }

    #[test]
    fn new_reads_the_ids_and_the_tach_range() {
        let mock = i2c::Mock::new(&new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B));
        let emc2103 = EMC2103::new(mock).unwrap();
        assert_eq!(emc2103.product(), Product::EMC2103_2_4);
        assert_eq!(emc2103.tach_range, TachRange::Rpm1000);
        emc2103.release().done();
    }

    #[test]
    fn new_rejects_another_device() {
        let expectations = [i2c::Transaction::write_read(A, vec![0xFE], vec![0x5C])];
        let mut mock = i2c::Mock::new(&expectations);
        assert!(matches!(EMC2103::new(mock.clone()), Err(Error::InvalidID)));
        mock.done();
    }

    #[test]
    fn temperature_follows_the_data_format() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        for (high, low) in [(0x7F, 0xE0), (0xC0, 0x20), (0x00, 0x20)] {
            e.push(i2c::Transaction::write_read(A, vec![0x02], vec![high]));
            e.push(i2c::Transaction::write_read(A, vec![0x03], vec![low]));
        }
        e.push(i2c::Transaction::write_read(A, vec![0x04], vec![0x80]));
        e.push(i2c::Transaction::write_read(A, vec![0x05], vec![0x00]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        assert_eq!(emc2103.temperature(Channel::External1).unwrap(), 127.875);
        assert_eq!(emc2103.temperature(Channel::External1).unwrap(), -63.875);
        assert_eq!(emc2103.temperature(Channel::External1).unwrap(), 0.125);
        assert!(matches!(
            emc2103.temperature(Channel::External2),
            Err(Error::DiodeFault)
        ));
        emc2103.release().done();
    }

    #[test]
    fn emc2103_1_has_one_external_channel() {
        let mock = i2c::Mock::new(&new_expectations(EMC2103_1_PRODUCT_ID, 0x2B));
        let mut emc2103 = EMC2103::new(mock).unwrap();
        assert!(matches!(
            emc2103.temperature(Channel::External3),
            Err(Error::NotSupported)
        ));
        assert!(matches!(
            emc2103.set_ideality_factor(ExternalDiode::External2, BoundedU8::new(0x12).unwrap()),
            Err(Error::NotSupported)
        ));
        emc2103.release().done();
    }

    #[test]
    fn diode_settings() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write(A, vec![0x11, 0x17]));
        e.push(i2c::Transaction::write(A, vec![0x15, 0x10]));
        e.push(i2c::Transaction::write_read(A, vec![0x17], vec![0x07]));
        e.push(i2c::Transaction::write(A, vec![0x17, 0x05]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103
            .set_ideality_factor(ExternalDiode::External1, BoundedU8::new(0x17).unwrap())
            .unwrap()
            .set_beta_compensation(ExternalDiode::External2, BetaCompensation::Auto)
            .unwrap()
            .set_resistance_error_correction(Channel::External2, false)
            .unwrap();
        emc2103.release().done();
    }

    #[test]
    fn conversion_rate_keeps_the_other_bits() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write_read(A, vec![0x21], vec![0x0E]));
        e.push(i2c::Transaction::write(A, vec![0x21, 0x0F]));
        // already set: no write
        e.push(i2c::Transaction::write_read(A, vec![0x21], vec![0x0F]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103
            .set_conversion_rate(ConversionRate::Continuous)
            .unwrap()
            .set_conversion_rate(ConversionRate::Continuous)
            .unwrap();
        emc2103.release().done();
    }

    #[test]
    fn direct_pwm_at_26_khz() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write(A, vec![0x2A, 0x10]));
        e.push(i2c::Transaction::write(A, vec![0x2B, 0x00]));
        e.push(i2c::Transaction::write(A, vec![0x41, 0x01]));
        e.push(i2c::Transaction::write(A, vec![0x40, 0x80]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103.set_pwm_output(true, false).unwrap();
        let f = emc2103
            .set_pwm_frequency(PwmBase::Base26kHz, BoundedU8::new(1).unwrap())
            .unwrap();
        assert_eq!(f, HertzU32::kHz(26));
        emc2103
            .set_fan_percent(BoundedU8::new(50).unwrap())
            .unwrap();
        emc2103.release().done();
    }

    #[test]
    fn fan_rpm_from_the_tach_count() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        // count 2621 = 0b1010_0011_1101: high 0x51, low 0b1110_1000
        e.push(i2c::Transaction::write_read(A, vec![0x4E], vec![0x51]));
        e.push(i2c::Transaction::write_read(A, vec![0x4F], vec![0xE8]));
        // stopped fan
        e.push(i2c::Transaction::write_read(A, vec![0x4E], vec![0xFF]));
        e.push(i2c::Transaction::write_read(A, vec![0x4F], vec![0xF8]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        // 3 932 160 × 2 / 2621 = 3000
        assert_eq!(emc2103.fan_rpm().unwrap(), 3000);
        assert_eq!(emc2103.fan_rpm().unwrap(), 0);
        emc2103.release().done();
    }

    #[test]
    fn set_fan_rpm_writes_the_target_and_enables_the_algorithm() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write(A, vec![0x4C, 0xE8]));
        e.push(i2c::Transaction::write(A, vec![0x4D, 0x51]));
        e.push(i2c::Transaction::write_read(A, vec![0x42], vec![0x2B]));
        e.push(i2c::Transaction::write(A, vec![0x42, 0xAB]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103.set_fan_rpm(3000).unwrap();
        emc2103.release().done();
    }

    #[test]
    fn configure_fan_changes_the_rpm_scale() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write_read(A, vec![0x42], vec![0xAB]));
        // keeps EN_ALGO, range 4000 RPM, 5 edges, 400 ms
        e.push(i2c::Transaction::write(A, vec![0x42, 0xEB]));
        e.push(i2c::Transaction::write_read(A, vec![0x4E], vec![0x51]));
        e.push(i2c::Transaction::write_read(A, vec![0x4F], vec![0xE8]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103
            .configure_fan(FanConfig {
                range: TachRange::Rpm4000,
                ..FanConfig::default()
            })
            .unwrap();
        // 3 932 160 × 8 / 2621 = 12002
        assert_eq!(emc2103.fan_rpm().unwrap(), 12002);
        emc2103.release().done();
    }

    #[test]
    fn set_lut_fills_the_unused_levels_and_locks() {
        let level = |drive, t| LutLevel {
            drive,
            external1: BoundedU8::new(t).unwrap(),
            external2: BoundedU8::new(127).unwrap(),
            external3: BoundedU8::new(127).unwrap(),
            internal: BoundedU8::new(127).unwrap(),
        };
        let levels = [level(0x40, 40), level(0xC0, 60)];
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write_read(A, vec![0x50], vec![0x00]));
        for (i, l) in levels.iter().enumerate() {
            let reg = 0x51 + 5 * i as u8;
            e.push(i2c::Transaction::write(A, vec![reg, l.drive]));
            e.push(i2c::Transaction::write(A, vec![reg + 1, l.external1.get()]));
            for t in 2..=4 {
                e.push(i2c::Transaction::write(A, vec![reg + t, 127]));
            }
        }
        for i in 2..LUT_LEVELS {
            let reg = 0x51 + 5 * i as u8;
            e.push(i2c::Transaction::write(A, vec![reg, 0xC0]));
            for t in 1..=4 {
                e.push(i2c::Transaction::write(A, vec![reg + t, 127]));
            }
        }
        e.push(i2c::Transaction::write(A, vec![0x79, 5]));
        e.push(i2c::Transaction::write_read(A, vec![0x50], vec![0x00]));
        e.push(i2c::Transaction::write(A, vec![0x50, 0x10]));
        e.push(i2c::Transaction::write_read(A, vec![0x50], vec![0x10]));
        e.push(i2c::Transaction::write(A, vec![0x50, 0x30]));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        emc2103
            .set_lut(&levels, BoundedU8::new(5).unwrap(), LutMode::Pwm)
            .unwrap();
        assert!(matches!(
            emc2103.set_lut(&[], BoundedU8::new(5).unwrap(), LutMode::Pwm),
            Err(Error::InvalidSize)
        ));
        emc2103.release().done();
    }

    #[test]
    fn statuses_decode_their_bits() {
        let mut e = new_expectations(EMC2103_2_4_PRODUCT_ID, 0x2B);
        e.push(i2c::Transaction::write_read(
            A,
            vec![0x23],
            vec![0b0010_1001],
        ));
        e.push(i2c::Transaction::write_read(
            A,
            vec![0x26],
            vec![0b0000_0101],
        ));
        e.push(i2c::Transaction::write_read(
            A,
            vec![0x27],
            vec![0b1000_0001],
        ));
        e.push(i2c::Transaction::write_read(
            A,
            vec![0x1F],
            vec![0b1000_0010],
        ));
        let mock = i2c::Mock::new(&e);
        let mut emc2103 = EMC2103::new(mock).unwrap();
        let status = emc2103.status().unwrap();
        assert!(status.tcrit && status.fan && status.diode_fault && !status.high);
        let fault = emc2103.diode_fault_status().unwrap();
        assert!(!fault.internal && fault.external2 && !fault.external1);
        let fan = emc2103.fan_status().unwrap();
        assert!(fan.watchdog && fan.stalled && !fan.drive_fail);
        let tcrit = emc2103.tcrit_status().unwrap();
        assert!(tcrit.hardware_shutdown && tcrit.channels.external1);
        emc2103.release().done();
    }
}
