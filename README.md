# `emc2103`

[![Crate][crate-image]][crate-link]
[![Docs][docs-image]][docs-link]
![MIT licensed][license-image]

Platform-agnostic Rust driver for the Microchip EMC2103 RPM-Based Fan Controller with Hardware Thermal Shutdown, based on the [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) traits.

- Internal diode and up to three external diodes (one on the EMC2103-1, three on the EMC2103-2 and EMC2103-4), with ideality factor, beta compensation and resistance error correction settings.
- Fan driven by direct PWM setting, by the RPM-based Fan Speed Control algorithm (TACH target), or by the temperature Look-Up Table.
- Limits, critical limits, alerts and status registers.
- Blocking (`sync`, default) and `async` APIs from one implementation; `defmt` or `log` logging.
- With the `model` feature, a model of the device for emulators and tests (see below).

```rust
use bounded_integer::BoundedU8;
use emc2103::{Channel, PwmBase, EMC2103};

let mut emc2103 = EMC2103::new(i2c)?;
emc2103.set_pwm_output(true, false)?;
emc2103.set_pwm_frequency(PwmBase::Base26kHz, BoundedU8::new(1).unwrap())?;
emc2103.set_fan_percent(BoundedU8::new(60).unwrap())?;
let celsius = emc2103.temperature(Channel::External1)?;
let rpm = emc2103.fan_rpm()?;
```

## Device model

The `model` feature adds `model::Emc2103`, the EMC2103 as its bus, its pins and its diodes see it, on the [`i2c-target`](https://crates.io/crates/i2c-target) trait: an emulator puts it on its I2C bus, and a test drives it with this driver through `i2c_target::Controller`. Time goes on with `advance`: conversions at the configured rate, digital averaging, fault queue, limits, ALERT and SYS_SHDN (critical limits written once, the TRIP_SET hardware shutdown), the Look-Up Table, and the fan driver in its four modes with the spin up routine, ramp rate control, stall and drive fail detection and the power-up watchdog. The RPM-based Fan Speed Control algorithm is a PID controller of its own on the device's registers: the device's arithmetic is not published.

```rust
use emc2103::model::{Emc2103, Straps};
use emc2103::{Channel, Product, DEFAULT_ADDRESS, EMC2103};
use i2c_target::Controller;

let mut device = Emc2103::new(Product::EMC2103_2_4, Straps::default());
device.set_temperature(Channel::External1, 52.5);
device.advance(200_000_000);
let mut emc2103 = EMC2103::new(Controller::new(DEFAULT_ADDRESS, &mut device))?;
assert_eq!(emc2103.temperature(Channel::External1)?, 52.5);
```

## Resources

- EMC2103 product pages: [EMC2103-1][product-page-1], [EMC2103-2][product-page-2], [EMC2103-4][product-page-4]
- [EMC2103 datasheet][datasheet]

## License

Dual licensed under your choice of either of:

 - Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
   http://www.apache.org/licenses/LICENSE-2.0)
 - MIT license ([LICENSE-MIT](LICENSE-MIT) or
   http://opensource.org/licenses/MIT)

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.

[crate-image]: https://img.shields.io/crates/v/emc2103.svg
[crate-link]: https://crates.io/crates/emc2103
[docs-image]: https://docs.rs/emc2103/badge.svg
[docs-link]: https://docs.rs/emc2103/
[license-image]: https://img.shields.io/badge/license-Apache2.0/MIT-blue.svg
[product-page-1]: https://www.microchip.com/en-us/product/EMC2103-1
[product-page-2]: https://www.microchip.com/en-us/product/EMC2103-2
[product-page-4]: https://www.microchip.com/en-us/product/EMC2103-4
[datasheet]: https://ww1.microchip.com/downloads/en/DeviceDoc/20005250.pdf
