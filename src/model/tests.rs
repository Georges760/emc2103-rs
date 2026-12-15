extern crate std;

#[cfg(feature = "sync")]
use std::sync::{Arc, Mutex};

use i2c_target::I2cTarget;

use super::*;

const A: u8 = DEFAULT_ADDRESS;

/// The model shared between the bus and the test, which sets what it measures and lets time go by.
#[cfg(feature = "sync")]
#[derive(Clone)]
struct Shared(Arc<Mutex<Emc2103>>);

#[cfg(feature = "sync")]
impl Shared {
    fn new(product: Product, straps: Straps) -> Self {
        Shared(Arc::new(Mutex::new(Emc2103::new(product, straps))))
    }

    fn with<R>(&self, f: impl FnOnce(&mut Emc2103) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }

    fn advance_ms(&self, ms: u64) {
        self.with(|m| m.advance(ms * MS));
    }

    /// Lets `ms` go by with a fan that turns at `full_rpm` at full drive, linearly from 20 % duty,
    /// reaching its speed with a time constant of 300 ms.
    fn run_fan(&self, ms: u64, full_rpm: f32) {
        for _ in 0..ms / 10 {
            self.with(|m| {
                let goal = ((m.pwm_duty() - 0.2) / 0.8).max(0.0) * full_rpm;
                let rpm = m.fan_rpm();
                m.set_fan_rpm(rpm + (goal - rpm) / 30.0);
                m.advance(10 * MS);
            });
        }
    }
}

#[cfg(feature = "sync")]
impl I2cTarget for Shared {
    fn start(&mut self, read: bool) -> bool {
        self.with(|m| m.start(read))
    }

    fn write(&mut self, byte: u8) -> bool {
        self.with(|m| m.write(byte))
    }

    fn read(&mut self, ack: bool) -> u8 {
        self.with(|m| m.read(ack))
    }

    fn stop(&mut self) {
        self.with(|m| m.stop())
    }
}

/// Reads a register with a Send Byte then a Receive Byte, as the bus does.
fn read_byte(m: &mut Emc2103, addr: u8) -> u8 {
    m.start(false);
    m.write(addr);
    m.stop();
    m.start(true);
    let value = m.read(false);
    m.stop();
    value
}

/// Writes a register with a Write Byte.
fn write_byte(m: &mut Emc2103, addr: u8, value: u8) {
    m.start(false);
    m.write(addr);
    m.write(value);
    m.stop();
}

#[test]
fn power_up_registers() {
    let m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    for (addr, value) in [
        (0x0A, 65),
        (0x10, 0xFF),
        (0x11, 0x12),
        (0x12, 0x12),
        (0x14, 0x07),
        (0x15, 0x17),
        (0x17, 0x07),
        (0x19, 0x64),
        (0x1D, 0x64),
        (0x20, 0x00),
        (0x21, 0x0E),
        (0x2B, 0x03),
        (0x30, 0x55),
        (0x34, 0x55),
        (0x38, 0x00),
        (0x40, 0x00),
        (0x41, 0x01),
        (0x42, 0x2B),
        (0x43, 0x38),
        (0x45, 0x2A),
        (0x46, 0x19),
        (0x47, 0x10),
        (0x48, 0x66),
        (0x49, 0xF5),
        (0x4C, 0xF8),
        (0x4D, 0xFF),
        (0x4E, 0xFF),
        (0x4F, 0xF8),
        (0x50, 0x00),
        (0x51, 0xFB),
        (0x52, 0x7F),
        (0x74, 0x92),
        (0x78, 0x7F),
        (0x79, 0x0A),
        (0xFC, 0x01),
        (0xFD, 0x26),
        (0xFE, 0x5D),
        (0xFF, 0x00),
    ] {
        assert!(m.register(addr) == value, "register {addr:#04x}");
    }

    let m = Emc2103::new(
        Product::EMC2103_1,
        Straps {
            shdn_sel: ShdnSel::AmdExternal1,
            trip_celsius: 90,
        },
    );
    for (addr, value) in [
        (0x0A, 90),
        (0x12, 0x00),
        (0x14, 0x07),
        (0x15, 0x00),
        (0x17, 0x00),
        (0x1A, 0x00),
        (0xFC, 0x00),
        (0xFD, 0x24),
    ] {
        assert!(m.register(addr) == value, "register {addr:#04x}");
    }
}

#[test]
fn reads_repeat_the_selected_register() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    m.start(false);
    m.write(0xFE);
    m.start(true);
    assert!(m.read(true) == 0x5D);
    assert!(m.read(true) == 0x5D);
    assert!(m.read(false) == 0x5D);
    m.stop();
    // Receive Byte: the register selected last.
    m.start(true);
    assert!(m.read(false) == 0x5D);
    m.stop();
}

#[test]
fn undefined_and_missing_registers() {
    let mut m = Emc2103::new(Product::EMC2103_1, Straps::default());
    write_byte(&mut m, 0x08, 0x12);
    assert!(read_byte(&mut m, 0x08) == 0);
    // The second and third external diodes and the GPIOs are the EMC2103-2 and -4's.
    write_byte(&mut m, 0x31, 0x40);
    assert!(read_byte(&mut m, 0x31) == 0);
    write_byte(&mut m, 0xE1, 0x03);
    assert!(read_byte(&mut m, 0xE1) == 0);
    // Read only registers.
    write_byte(&mut m, 0xFE, 0);
    assert!(read_byte(&mut m, 0xFE) == 0x5D);
}

#[test]
fn write_masks() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    write_byte(&mut m, 0x11, 0xFF);
    assert!(read_byte(&mut m, 0x11) == 0x17);
    write_byte(&mut m, 0x4C, 0xFF);
    assert!(read_byte(&mut m, 0x4C) == 0xF8);
    write_byte(&mut m, 0x52, 0xFF);
    assert!(read_byte(&mut m, 0x52) == 0x7F);
    write_byte(&mut m, 0x79, 0xFF);
    assert!(read_byte(&mut m, 0x79) == 0x1F);
}

#[test]
fn trip_set_resistors() {
    assert!(trip_set_celsius(None) == 65);
    assert!(trip_set_celsius(Some(0.0)) == 65);
    assert!(trip_set_celsius(Some(28.7)) == 66);
    assert!(trip_set_celsius(Some(562.0)) == 85);
    assert!(trip_set_celsius(Some(570.0)) == 85);
    assert!(trip_set_celsius(Some(1150.0)) == 96);
    assert!(trip_set_celsius(Some(49_900.0)) == 127);
    assert!(trip_set_celsius(Some(1.0e6)) == 127);
    for (i, ohms) in TRIP_SET_RESISTORS.iter().enumerate() {
        assert!(trip_set_celsius(Some(*ohms as f32 / 10.0)) == 65 + i as u8);
    }
}

#[test]
fn trip_set_strap_reaches_sys_shdn() {
    let mut m = Emc2103::new(
        Product::EMC2103_2_4,
        Straps {
            shdn_sel: ShdnSel::Internal,
            trip_celsius: 85,
        },
    );
    m.set_temperature(Channel::Internal, 86.0);
    // The fault queue holds four conversions.
    m.advance(700 * MS);
    assert!(!m.sys_shdn());
    m.advance(300 * MS);
    assert!(m.sys_shdn());
    assert!(m.register(0x1F) & 0x80 != 0);
    m.set_temperature(Channel::Internal, 84.0);
    m.advance(250 * MS);
    assert!(!m.sys_shdn());
    // The status bit stays until read.
    assert!(read_byte(&mut m, 0x1F) & 0x80 != 0);
    assert!(read_byte(&mut m, 0x1F) == 0);
}

#[test]
fn faulty_shutdown_diode_is_not_compared() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    m.set_temperature(Channel::External1, 100.0);
    m.set_diode_fault(Channel::External1, true);
    m.advance(2_000 * MS);
    assert!(!m.sys_shdn());
    assert!(m.register(0x02) == 0x80 && m.register(0x03) == 0x00);
    m.set_diode_fault(Channel::External1, false);
    m.advance(2_000 * MS);
    assert!(m.sys_shdn());
}

#[test]
fn third_diode_needs_anti_parallel_mode() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    m.set_temperature(Channel::External3, 50.0);
    m.advance(500 * MS);
    assert!(m.register(0x06) == 0);
    write_byte(&mut m, 0x20, 0x01);
    m.advance(250 * MS);
    assert!(m.register(0x06) == 50);
}

#[test]
fn alert_response_masks_alert() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    assert!(m.alert_response().is_none());
    m.advance(4_000 * MS);
    // The watchdog sets WATCH, which asserts ALERT.
    assert!(m.alert());
    assert!(m.alert_response() == Some(A));
    assert!(!m.alert());
    assert!(m.register(0x20) & 0x80 != 0);
}

#[test]
fn gpio() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    assert!(m.gpio_level(0) && m.gpio_level(1));
    // GPIO1 a push-pull output.
    write_byte(&mut m, 0xE1, 0x01);
    write_byte(&mut m, 0xE2, 0x01);
    assert!(!m.gpio_level(0));
    write_byte(&mut m, 0xE4, 0x01);
    assert!(m.gpio_level(0));
    // Open drain: the board's level wins when it is low.
    write_byte(&mut m, 0xE2, 0x00);
    m.set_gpio_input(0, false);
    assert!(!m.gpio_level(0));
    // GPIO2 an input with its interrupt.
    write_byte(&mut m, 0xE5, 0x02);
    assert!(!m.alert());
    m.set_gpio_input(1, false);
    assert!(read_byte(&mut m, 0xE3) == 0x00);
    assert!(m.alert());
    assert!(read_byte(&mut m, 0x23) & 0x10 != 0);
    assert!(read_byte(&mut m, 0xE6) == 0x02);
    assert!(read_byte(&mut m, 0xE6) == 0x00);
    assert!(!m.alert());
}

#[test]
fn power_on_reset_keeps_the_measurements() {
    let mut m = Emc2103::new(Product::EMC2103_2_4, Straps::default());
    m.set_temperature(Channel::External1, 42.0);
    write_byte(&mut m, 0x19, 70);
    write_byte(&mut m, 0x19, 90);
    assert!(m.register(0x19) == 70);
    m.advance(1_000 * MS);
    m.power_on_reset();
    assert!(m.now() == 0);
    assert!(m.register(0x19) == 0x64);
    assert!(m.temperature(Channel::External1) == 42.0);
    write_byte(&mut m, 0x19, 90);
    assert!(m.register(0x19) == 90);
}

#[cfg(feature = "sync")]
mod driver {
    use bounded_integer::BoundedU8;
    use embedded_hal::i2c::I2c;
    use i2c_target::Controller;

    use super::*;
    use crate::{
        tach_target_high_byte, BetaCompensation, DriveFailCount, Error, ExternalDiode,
        FanAlgorithm, FaultQueue, LutLevel, LutMode, SpinUp, TachRange, EMC2103,
    };

    type Driver = EMC2103<Controller<Shared>>;

    fn device(product: Product, straps: Straps) -> (Shared, Driver) {
        let shared = Shared::new(product, straps);
        let emc = EMC2103::new(Controller::new(A, shared.clone())).unwrap();
        (shared, emc)
    }

    fn default_device() -> (Shared, Driver) {
        device(
            Product::EMC2103_2_4,
            Straps {
                trip_celsius: 127,
                ..Straps::default()
            },
        )
    }

    /// A threshold of the Look-Up Table.
    fn t(celsius: u8) -> BoundedU8<0, 127> {
        BoundedU8::new(celsius).unwrap()
    }

    /// A Look-Up Table level on External Diode 1 alone.
    fn level(drive: u8, external1: u8) -> LutLevel {
        LutLevel {
            drive,
            external1: t(external1),
            external2: t(127),
            external3: t(127),
            internal: t(127),
        }
    }

    #[test]
    fn driver_identifies_both_products() {
        for product in [Product::EMC2103_1, Product::EMC2103_2_4] {
            let (_, emc) = device(product, Straps::default());
            assert!(emc.product() == product);
        }
    }

    #[test]
    fn temperatures_are_converted_and_averaged() {
        let (dev, mut emc) = default_device();
        dev.with(|m| {
            m.set_temperature(Channel::Internal, 30.0);
            m.set_temperature(Channel::External1, 47.3);
            m.set_temperature(Channel::External2, -10.5);
        });
        dev.advance_ms(200);
        assert!(emc.temperature(Channel::Internal).unwrap() == 30.0);
        assert!(emc.temperature(Channel::External1).unwrap() == 47.25);
        assert!(emc.temperature(Channel::External2).unwrap() == -10.5);

        // The external channels average their last four measurements.
        dev.with(|m| m.set_temperature(Channel::External1, 40.0));
        dev.advance_ms(1_000);
        assert!(emc.temperature(Channel::External1).unwrap() == 40.0);
        dev.with(|m| m.set_temperature(Channel::External1, 48.0));
        dev.advance_ms(250);
        assert!(emc.temperature(Channel::External1).unwrap() == 42.0);
        dev.advance_ms(250);
        assert!(emc.temperature(Channel::External1).unwrap() == 44.0);
        emc.set_digital_averaging(false).unwrap();
        dev.advance_ms(250);
        assert!(emc.temperature(Channel::External1).unwrap() == 48.0);

        // Out of range.
        dev.with(|m| m.set_temperature(Channel::Internal, 200.0));
        dev.advance_ms(250);
        assert!(emc.temperature(Channel::Internal).unwrap() == 127.875);
    }

    #[test]
    fn diode_fault() {
        let (dev, mut emc) = default_device();
        dev.with(|m| m.set_diode_fault(Channel::External2, true));
        dev.advance_ms(800);
        assert!(matches!(
            emc.temperature(Channel::External2),
            Err(Error::DiodeFault)
        ));
        // The fault queue: four faulty conversions.
        assert!(!emc.diode_fault_status().unwrap().external2);
        dev.advance_ms(200);
        assert!(emc.status().unwrap().diode_fault);
        assert!(emc.diode_fault_status().unwrap().external2);
        // Still faulty: the bit stays.
        assert!(emc.diode_fault_status().unwrap().external2);
        dev.with(|m| m.set_diode_fault(Channel::External2, false));
        dev.advance_ms(250);
        assert!(emc.temperature(Channel::External2).unwrap() == 25.0);
        // Cleared by the read once the condition is gone.
        assert!(emc.diode_fault_status().unwrap().external2);
        assert!(!emc.diode_fault_status().unwrap().external2);
        assert!(!emc.status().unwrap().diode_fault);
    }

    #[test]
    fn high_limit_asserts_alert_until_read() {
        let (dev, mut emc) = default_device();
        // Program the fan driver: no watchdog.
        emc.set_fan_drive(0).unwrap();
        emc.set_fault_queue(FaultQueue::One).unwrap();
        emc.set_digital_averaging(false).unwrap();
        emc.set_high_limit(Channel::External1, 50).unwrap();
        emc.set_low_limit(Channel::Internal, 10).unwrap();
        emc.set_channel_alert(Channel::External1, true).unwrap();
        dev.advance_ms(300);
        assert!(!dev.with(|m| m.alert()));

        dev.with(|m| m.set_temperature(Channel::External1, 55.0));
        dev.advance_ms(250);
        assert!(dev.with(|m| m.alert()));
        assert!(emc.status().unwrap().high);
        assert!(emc.high_limit_status().unwrap().external1);
        dev.with(|m| m.set_temperature(Channel::External1, 40.0));
        dev.advance_ms(250);
        assert!(dev.with(|m| m.alert()));
        assert!(emc.high_limit_status().unwrap().external1);
        assert!(!dev.with(|m| m.alert()));
        assert!(!emc.high_limit_status().unwrap().external1);

        // A channel without its interrupt enable sets its status bit alone.
        dev.with(|m| m.set_temperature(Channel::Internal, 5.0));
        dev.advance_ms(250);
        assert!(emc.low_limit_status().unwrap().internal);
        assert!(!dev.with(|m| m.alert()));
        emc.set_alert_masked(true).unwrap();
        emc.set_channel_alert(Channel::Internal, true).unwrap();
        assert!(!dev.with(|m| m.alert()));
        emc.set_alert_masked(false).unwrap();
        assert!(dev.with(|m| m.alert()));
    }

    #[test]
    fn critical_limit_is_written_once_and_drives_sys_shdn() {
        let (dev, mut emc) = default_device();
        emc.set_fault_queue(FaultQueue::One).unwrap();
        emc.set_digital_averaging(false).unwrap();
        dev.with(|m| m.set_temperature(Channel::External1, 75.0));
        dev.advance_ms(300);
        // Not linked yet.
        assert!(!dev.with(|m| m.sys_shdn()));
        emc.set_critical_limit(Channel::External1, 70).unwrap();
        emc.set_critical_limit(Channel::External1, 90).unwrap();
        assert!(dev.with(|m| m.register(0x19)) == 70);
        dev.advance_ms(250);
        assert!(dev.with(|m| m.sys_shdn()));
        let status = emc.tcrit_status().unwrap();
        assert!(status.channels.external1 && !status.hardware_shutdown);
        assert!(emc.status().unwrap().tcrit);

        dev.with(|m| m.set_temperature(Channel::External1, 60.0));
        dev.advance_ms(250);
        assert!(!dev.with(|m| m.sys_shdn()));
        assert!(emc.tcrit_status().unwrap().channels.external1);
        assert!(!emc.tcrit_status().unwrap().channels.external1);

        // A high limit linked to SYS_SHDN.
        emc.set_high_limit_shutdown(Channel::External1, true)
            .unwrap();
        emc.set_high_limit(Channel::External1, 55).unwrap();
        dev.advance_ms(250);
        assert!(dev.with(|m| m.sys_shdn()));
    }

    #[test]
    fn software_lock() {
        let (dev, mut emc) = default_device();
        emc.lock().unwrap();
        emc.set_high_limit(Channel::External1, 30).unwrap();
        assert!(dev.with(|m| m.register(0x30)) == 0x55);
        emc.set_fault_queue(FaultQueue::One).unwrap();
        assert!(dev.with(|m| m.register(0x21)) == 0x0E);
        // Not software locked.
        emc.set_pwm_output(true, true).unwrap();
        assert!(dev.with(|m| m.register(0x2A)) == 0x11);
        assert!(dev.with(|m| m.pwm_duty()) == 1.0);
    }

    #[test]
    fn shutdown_diode_settings_are_locked() {
        let (dev, mut emc) = device(
            Product::EMC2103_2_4,
            Straps {
                shdn_sel: ShdnSel::IntelExternal1,
                trip_celsius: 100,
            },
        );
        assert!(dev.with(|m| m.register(0x14)) == 0x17);
        emc.set_beta_compensation(ExternalDiode::External1, BetaCompensation::Disabled)
            .unwrap();
        assert!(dev.with(|m| m.register(0x14)) == 0x17);
        emc.set_beta_compensation(ExternalDiode::External2, BetaCompensation::Min0_29)
            .unwrap();
        assert!(dev.with(|m| m.register(0x15)) == 0x03);
        emc.set_resistance_error_correction(Channel::External1, false)
            .unwrap();
        emc.set_resistance_error_correction(Channel::External2, false)
            .unwrap();
        assert!(dev.with(|m| m.register(0x17)) == 0x05);
    }

    #[test]
    fn watchdog_drives_full_scale_after_4_s() {
        let (dev, mut emc) = default_device();
        dev.advance_ms(3_900);
        assert!(emc.fan_drive().unwrap() == 0);
        dev.advance_ms(200);
        assert!(emc.fan_drive().unwrap() == 255);
        assert!(dev.with(|m| m.alert()));
        assert!(emc.fan_status().unwrap().watchdog);
        assert!(!emc.fan_status().unwrap().watchdog);
        // Full scale until the fan driver is programmed.
        dev.advance_ms(1_000);
        assert!(emc.fan_drive().unwrap() == 255);
        emc.set_fan_drive(100).unwrap();
        assert!(emc.fan_drive().unwrap() == 100);
    }

    #[test]
    fn direct_drive_spins_up_then_holds() {
        let (dev, mut emc) = default_device();
        emc.set_fan_drive(128).unwrap();
        // A kick at full scale for a quarter of the spin up time (500 ms) ...
        dev.run_fan(100, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 255);
        // ... then the spin up level (60 %).
        dev.run_fan(100, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 153);
        dev.run_fan(400, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 128);
        dev.run_fan(2_000, 5_000.0);
        let rpm = emc.fan_rpm().unwrap();
        assert!((1_850..=1_920).contains(&rpm), "{rpm} RPM");
        assert!(!emc.fan_status().unwrap().spin_up_failed);

        // Stopping the fan is immediate; the stall detection flags it.
        emc.set_fan_drive(0).unwrap();
        assert!(emc.fan_drive().unwrap() == 0);
        dev.run_fan(2_000, 5_000.0);
        assert!(emc.fan_rpm().unwrap() == 0);
        assert!(emc.fan_status().unwrap().stalled);
    }

    #[test]
    fn ramp_rate_control() {
        let (dev, mut emc) = default_device();
        emc.set_fan_algorithm(FanAlgorithm {
            ramp_rate_control: true,
            ..FanAlgorithm::default()
        })
        .unwrap();
        emc.set_fan_drive(100).unwrap();
        dev.run_fan(600, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 100);
        emc.set_fan_drive(200).unwrap();
        assert!(emc.fan_drive().unwrap() == 100);
        dev.run_fan(1_000, 5_000.0);
        let drive = emc.fan_drive().unwrap();
        assert!(
            drive > 100 && drive < 200 && (drive - 100).is_multiple_of(16),
            "{drive}"
        );
        dev.run_fan(4_000, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 200);
    }

    #[test]
    fn fsc_reaches_its_target() {
        let (dev, mut emc) = default_device();
        emc.set_fan_drive(90).unwrap();
        dev.run_fan(1_000, 5_000.0);
        emc.set_fan_rpm(3_000).unwrap();
        dev.run_fan(30_000, 5_000.0);
        let rpm = emc.fan_rpm().unwrap();
        assert!((2_940..=3_060).contains(&rpm), "{rpm} RPM");
        let status = emc.fan_status().unwrap();
        assert!(!status.stalled && !status.spin_up_failed && !status.drive_fail);
        // The Fan Setting is read only.
        let drive = emc.fan_drive().unwrap();
        emc.set_fan_drive(10).unwrap();
        assert!(emc.fan_drive().unwrap() == drive);

        emc.set_fan_rpm(4_000).unwrap();
        dev.run_fan(30_000, 5_000.0);
        let rpm = emc.fan_rpm().unwrap();
        assert!((3_920..=4_080).contains(&rpm), "{rpm} RPM");

        // A target of 0 RPM stops the fan driver.
        emc.set_fan_rpm(0).unwrap();
        assert!(emc.fan_drive().unwrap() == 0);

        // Back to the direct setting: the Fan Setting last written.
        emc.set_fan_rpm(3_000).unwrap();
        dev.run_fan(10_000, 5_000.0);
        emc.set_fan_direct().unwrap();
        assert!(emc.fan_drive().unwrap() == 90);
    }

    #[test]
    fn fsc_restarts_a_stalled_fan() {
        let (dev, mut emc) = default_device();
        emc.set_fan_rpm(3_000).unwrap();
        // A seized fan: the spin up routine fails and starts again.
        dev.advance_ms(2_000);
        assert!(emc.fan_status().unwrap().spin_up_failed);
        assert!(emc.fan_drive().unwrap() >= 153);
        dev.run_fan(15_000, 5_000.0);
        let rpm = emc.fan_rpm().unwrap();
        assert!((2_940..=3_060).contains(&rpm), "{rpm} RPM");
        // Latched, then cleared by the read.
        emc.fan_status().unwrap();
        assert!(!emc.fan_status().unwrap().spin_up_failed);

        // The fan stops.
        emc.set_fan_alerts(false, true).unwrap();
        dev.with(|m| m.set_fan_rpm(0.0));
        dev.advance_ms(500);
        assert!(dev.with(|m| m.alert()));
        assert!(emc.fan_status().unwrap().stalled);
    }

    #[test]
    fn drive_fail() {
        let (dev, mut emc) = default_device();
        emc.set_fan_spin_up(SpinUp {
            drive_fail_count: DriveFailCount::Updates16,
            ..SpinUp::default()
        })
        .unwrap();
        emc.set_fan_alerts(false, true).unwrap();
        emc.set_fan_rpm(6_000).unwrap();
        dev.run_fan(5_000, 4_000.0);
        assert!(!emc.fan_status().unwrap().drive_fail);
        dev.run_fan(10_000, 4_000.0);
        assert!(emc.fan_drive().unwrap() == 255);
        assert!(dev.with(|m| m.alert()));
        assert!(emc.fan_status().unwrap().drive_fail);
    }

    #[test]
    fn look_up_table_with_pwm_settings() {
        let (dev, mut emc) = default_device();
        emc.set_digital_averaging(false).unwrap();
        emc.set_lut(
            &[level(0x40, 40), level(0x80, 50), level(0xC0, 60)],
            BoundedU8::new(5).unwrap(),
            LutMode::Pwm,
        )
        .unwrap();
        dev.with(|m| m.set_temperature(Channel::External1, 55.0));
        dev.run_fan(1_000, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x80);
        // Locked: the table and the Fan Setting are read only.
        let mut bus = Controller::new(A, dev.clone());
        bus.write(A, &[0x51, 0x00]).unwrap();
        assert!(dev.with(|m| m.register(0x51)) == 0x40);
        emc.set_fan_drive(0xFF).unwrap();
        assert!(emc.fan_drive().unwrap() == 0x80);
        // The hysteresis.
        dev.with(|m| m.set_temperature(Channel::External1, 47.0));
        dev.run_fan(300, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x80);
        dev.with(|m| m.set_temperature(Channel::External1, 44.0));
        dev.run_fan(300, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x40);
        dev.with(|m| m.set_temperature(Channel::External1, 61.0));
        dev.run_fan(300, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0xC0);
        dev.with(|m| m.set_temperature(Channel::External1, 30.0));
        dev.run_fan(300, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x00);

        // A pushed temperature as the fourth input, in DTS form: 100 - 30 = 70 °C.
        emc.disable_lut().unwrap();
        emc.set_lut_inputs(false, true).unwrap();
        let mut bus = Controller::new(A, dev.clone());
        bus.write(A, &[0x50, 0x41]).unwrap();
        emc.set_lut(
            &[LutLevel {
                internal: t(65),
                ..level(0x90, 127)
            }],
            BoundedU8::new(5).unwrap(),
            LutMode::Pwm,
        )
        .unwrap();
        emc.set_pushed_temperature(true, 30).unwrap();
        dev.run_fan(1_000, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x90);
        // Unlocked, the drive stays at its last value.
        emc.disable_lut().unwrap();
        emc.set_pushed_temperature(true, 90).unwrap();
        dev.run_fan(1_000, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0x90);
    }

    #[test]
    fn look_up_table_with_rpm_targets() {
        let (dev, mut emc) = default_device();
        emc.set_digital_averaging(false).unwrap();
        let slow = tach_target_high_byte(2_000, TachRange::Rpm1000);
        let fast = tach_target_high_byte(4_000, TachRange::Rpm1000);
        emc.set_lut(
            &[level(slow, 40), level(fast, 60)],
            BoundedU8::new(5).unwrap(),
            LutMode::Rpm,
        )
        .unwrap();
        dev.run_fan(1_000, 5_000.0);
        assert!(emc.fan_drive().unwrap() == 0);
        assert!(dev.with(|m| m.register(0x4D)) == 0xFF);

        dev.with(|m| m.set_temperature(Channel::External1, 65.0));
        dev.run_fan(30_000, 5_000.0);
        assert!(dev.with(|m| m.register(0x4D)) == fast);
        let rpm = f32::from(emc.fan_rpm().unwrap());
        let target = 3_932_160.0 * 2.0 / f32::from(u16::from(fast) << 5);
        assert!((rpm - target).abs() < target * 0.02, "{rpm} RPM");
        // The TACH Target is read only.
        emc.set_fan_rpm(1_000).unwrap();
        assert!(dev.with(|m| m.register(0x4D)) == fast);

        dev.with(|m| m.set_temperature(Channel::External1, 30.0));
        dev.run_fan(500, 5_000.0);
        assert!(dev.with(|m| m.register(0x4D)) == 0xFF);
        assert!(emc.fan_drive().unwrap() == 0);
    }
}
