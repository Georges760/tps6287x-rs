# `tps6287x`

[![Crate][crate-image]][crate-link]
[![Docs][docs-image]][docs-link]
![MIT licensed][license-image]

Platform-agnostic Rust driver for the Texas Instruments TPS6287x family of 2.7 V to 6 V input
synchronous step-down converters with I2C interface: TPS62870 (6 A), TPS62871 (9 A), TPS62872
(12 A) and TPS62873 (15 A). It is `no_std` and built on the
[`embedded-hal`](https://github.com/rust-embedded/embedded-hal) 1.0 traits, blocking or async.

The devices without I2C interface have no registers and need no driver.

## Features

The whole register map (VSET, CONTROL1, CONTROL2, CONTROL3, STATUS), field by field:

- Output voltage: setpoint in millivolts or microvolts within the selected range, refused outside
  it; the four output voltage ranges (0.4 V to 0.71875 V in 1.25 mV steps, 0.4 V to 1.0375 V in
  2.5 mV steps, 0.4 V to 1.675 V in 5 mV steps, 0.8 V to 3.35 V in 10 mV steps), with a range
  change that keeps the output voltage; the raw VSET code.
- Control: software enable, register reset, spread spectrum clocking, forced PWM or power save,
  output discharge, hiccup or current limit on overcurrent, dynamic voltage scaling slew rate,
  soft-start time, single operation (EN pulldown and SYNC_OUT), power-good blanking during DVS.
- Status: hiccup, current limit, thermal warning, thermal shutdown, power-bad undervoltage and
  overvoltage flags (cleared by a read once their condition is gone).
- The four I2C addresses selected by the VSEL pin strap, and the start-up voltage of each factory
  variant (`Z0`, `Z1`, `Z2`, `Z4`, `Z5`, `Z6`).

Cargo features:

- `sync` (default): `TPS6287x` over `embedded_hal::i2c::I2c`.
- `async`: `AsyncTPS6287x` over `embedded_hal_async::i2c::I2c`. Both can be enabled together.
- `defmt`, `log`: optional logging, and `defmt::Format` on every public type with `defmt`.

## Usage

```rust
use embedded_hal::i2c::I2c;
use tps6287x::{Address, Error, OperatingMode, TPS6287x, VoltageRamp, VoltageRange};

fn power_up<I: I2c>(i2c: I) -> Result<TPS6287x<I>, Error<I::Error>> {
    // VSEL shorted to GND: address 0x41, 750 mV at start-up.
    let mut vreg = TPS6287x::new(i2c, Address::VselGnd);

    vreg.set_operating_mode(OperatingMode::ForcedPwm)?
        .set_voltage_ramp(VoltageRamp::Mv1_25PerUs)?
        .set_voltage(800)?;

    // 800 mV is also a setpoint of the 0.8 V to 3.35 V range: change range, then go higher.
    vreg.set_voltage_range(VoltageRange::V0_8To3_35)?
        .set_voltage(1800)?;

    let status = vreg.status()?;
    if status.thermal_warning || status.thermal_shutdown {
        vreg.disable()?;
    }
    Ok(vreg)
}
```

## Resources

- [TPS62873 product page][product-page]
- [TPS6287x datasheet][datasheet]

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

[crate-image]: https://img.shields.io/crates/v/tps6287x.svg
[crate-link]: https://crates.io/crates/tps6287x
[docs-image]: https://docs.rs/tps6287x/badge.svg
[docs-link]: https://docs.rs/tps6287x/
[license-image]: https://img.shields.io/badge/license-Apache2.0/MIT-blue.svg
[product-page]: https://www.ti.com/product/TPS62873
[datasheet]: https://www.ti.com/lit/ds/symlink/tps62873.pdf
