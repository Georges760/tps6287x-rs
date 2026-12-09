//! A platform agnostic Rust driver for the TPS6287x family of synchronous step-down converters
//! with I2C interface (TPS62870 6 A, TPS62871 9 A, TPS62872 12 A, TPS62873 15 A), based on the
//! [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) traits.
//!
//! The devices have five registers: the output voltage setpoint (VSET), three control registers
//! (CONTROL1 to CONTROL3) and a status register (STATUS). [`TPS6287x`] (blocking, feature `sync`)
//! and [`AsyncTPS6287x`] (feature `async`) give typed access to every field of them.
//!
//! The VSEL pin strap selects both the I2C target address ([`Address`]) and the start-up output
//! voltage ([`Variant::default_vset`]). The output voltage is the VSET code within one of four
//! ranges ([`VoltageRange`]).
//!
//! ```
//! # #[cfg(feature = "sync")]
//! # mod example {
//! use embedded_hal::i2c::I2c;
//! use tps6287x::{Address, Error, OperatingMode, TPS6287x, VoltageRamp, VoltageRange};
//!
//! fn power_up<I: I2c>(i2c: I) -> Result<TPS6287x<I>, Error<I::Error>> {
//!     // VSEL shorted to GND: address 0x41, 750 mV at start-up.
//!     let mut vreg = TPS6287x::new(i2c, Address::VselGnd);
//!
//!     vreg.set_operating_mode(OperatingMode::ForcedPwm)?
//!         .set_voltage_ramp(VoltageRamp::Mv1_25PerUs)?
//!         .set_voltage(800)?;
//!
//!     // 800 mV is also a setpoint of the 0.8 V to 3.35 V range: change range, then go higher.
//!     vreg.set_voltage_range(VoltageRange::V0_8To3_35)?
//!         .set_voltage(1800)?;
//!
//!     let status = vreg.status()?;
//!     if status.thermal_warning || status.thermal_shutdown {
//!         vreg.disable()?;
//!     }
//!     Ok(vreg)
//! }
//! # }
//! ```

#![no_std]
pub(crate) mod fmt;

mod error;
pub use error::{Error, Result};

#[cfg(not(any(feature = "sync", feature = "async")))]
compile_error!("You should probably choose at least one of `sync` and `async` features.");

#[cfg(feature = "sync")]
use embedded_hal::i2c::I2c;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::I2c as AsyncI2c;

/// Time after a register reset (CONTROL1:RESET) before the registers can be programmed again, in
/// microseconds.
pub const RESET_DELAY_US: u32 = 100;

/// Lowest output voltage setpoint of all ranges, in microvolts.
pub const MIN_VOLTAGE_UV: u32 = 400_000;

/// Highest output voltage setpoint of all ranges, in microvolts. The input voltage must also stay
/// at least 1.4 V above the output voltage.
pub const MAX_VOLTAGE_UV: u32 = 3_350_000;

/// I2C target address, selected by the VSEL pin strap read at power up.
///
/// The same strap also selects the start-up output voltage (see [`Variant::default_vset`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Address {
    /// 0x40: 6.2 kΩ from VSEL to GND.
    Vsel6k2Gnd = 0x40,
    /// 0x41: VSEL shorted to GND.
    VselGnd = 0x41,
    /// 0x42: VSEL shorted to VIN.
    VselVin = 0x42,
    /// 0x43: 47 kΩ from VSEL to VIN.
    Vsel47kVin = 0x43,
}

impl From<Address> for u8 {
    fn from(address: Address) -> u8 {
        address as u8
    }
}

/// Factory start-up voltage option, the `Zn` suffix of the device number (TPS6287x**Zn**WRXSR).
///
/// It sets the VSET reset value for the 6.2 kΩ to GND and 47 kΩ to VIN straps of the VSEL pin,
/// listed below in that order for each variant; the VSEL shorted to GND (750 mV) and shorted to
/// VIN (875 mV) straps are the same for all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Variant {
    /// TPS62870Z0, TPS62871Z0, TPS62872Z0, TPS62873Z0: 800 mV / 800 mV.
    Z0,
    /// TPS62873Z1: 600 mV / 900 mV.
    Z1,
    /// TPS62871Z2, TPS62872Z2, TPS62873Z2: 500 mV / 1050 mV.
    Z2,
    /// TPS62870Z4, TPS62871Z4, TPS62872Z4, TPS62873Z4: 850 mV / 1000 mV.
    Z4,
    /// TPS62873Z5: 400 mV / 400 mV.
    Z5,
    /// TPS62873Z6: 500 mV / 500 mV.
    Z6,
}

impl Variant {
    /// VSET reset value (in the default range, [`VoltageRange::V0_4To1_675`]) of a device of this
    /// variant strapped for `address`.
    pub const fn default_vset(self, address: Address) -> u8 {
        match (self, address) {
            (_, Address::VselGnd) => 0x46,
            (_, Address::VselVin) => 0x5F,
            (Self::Z0, _) => 0x50,
            (Self::Z1, Address::Vsel6k2Gnd) => 0x28,
            (Self::Z1, Address::Vsel47kVin) => 0x64,
            (Self::Z2, Address::Vsel6k2Gnd) => 0x14,
            (Self::Z2, Address::Vsel47kVin) => 0x82,
            (Self::Z4, Address::Vsel6k2Gnd) => 0x5A,
            (Self::Z4, Address::Vsel47kVin) => 0x78,
            (Self::Z5, _) => 0x00,
            (Self::Z6, _) => 0x14,
        }
    }

    /// Start-up output voltage, in millivolts, of a device of this variant strapped for `address`.
    pub const fn default_voltage_mv(self, address: Address) -> u16 {
        (VoltageRange::V0_4To1_675.uv(self.default_vset(address)) / 1000) as u16
    }
}

/// Registers of the TPS6287x.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
enum Register {
    /// Output voltage setpoint.
    Vset = 0x00,
    /// Reset, spread spectrum, software enable, forced PWM, discharge, hiccup, DVS ramp.
    Control1 = 0x01,
    /// Output voltage range, soft-start time.
    Control2 = 0x02,
    /// Single operation, power-good blanking during DVS.
    Control3 = 0x03,
    /// Event flags.
    Status = 0x04,
}

impl Register {
    /// Bits a read-modify-write may set: the reserved bits are programmed to 0, and CONTROL1:RESET
    /// is only set by `reset`.
    const fn writable(self) -> u8 {
        match self {
            Self::Vset => 0xFF,
            Self::Control1 => 0x7F,
            Self::Control2 => 0x0F,
            Self::Control3 => 0x03,
            Self::Status => 0x00,
        }
    }
}

impl From<Register> for u8 {
    fn from(r: Register) -> u8 {
        r as u8
    }
}

// CONTROL1 fields.
const CONTROL1_RESET: u8 = 1 << 7;
const CONTROL1_SSCEN: u8 = 1 << 6;
const CONTROL1_SWEN: u8 = 1 << 5;
const CONTROL1_FPWMEN: u8 = 1 << 4;
const CONTROL1_DISCHEN: u8 = 1 << 3;
const CONTROL1_HICCUPEN: u8 = 1 << 2;
const CONTROL1_VRAMP: u8 = 0b11;

// CONTROL2 fields.
const CONTROL2_VRANGE_SHIFT: u8 = 2;
const CONTROL2_VRANGE: u8 = 0b11 << CONTROL2_VRANGE_SHIFT;
const CONTROL2_SSTIME: u8 = 0b11;

// CONTROL3 fields.
const CONTROL3_SINGLE: u8 = 1 << 1;
const CONTROL3_PGBLNKDVS: u8 = 1 << 0;

// STATUS fields.
const STATUS_HICCUP: u8 = 1 << 5;
const STATUS_ILIM: u8 = 1 << 4;
const STATUS_TWARN: u8 = 1 << 3;
const STATUS_TSHUT: u8 = 1 << 2;
const STATUS_PBUV: u8 = 1 << 1;
const STATUS_PBOV: u8 = 1 << 0;

/// Output voltage range (CONTROL2:VRANGE).
///
/// The setpoint is `min + VSET × step`, VSET from 0 to 255.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum VoltageRange {
    /// 0.4 V to 0.71875 V in 1.25 mV steps.
    V0_4To0_71875 = 0b00,
    /// 0.4 V to 1.0375 V in 2.5 mV steps.
    V0_4To1_0375 = 0b01,
    /// 0.4 V to 1.675 V in 5 mV steps (reset value).
    #[default]
    V0_4To1_675 = 0b10,
    /// 0.8 V to 3.35 V in 10 mV steps.
    V0_8To3_35 = 0b11,
}

impl VoltageRange {
    const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Self::V0_4To0_71875,
            0b01 => Self::V0_4To1_0375,
            0b10 => Self::V0_4To1_675,
            _ => Self::V0_8To3_35,
        }
    }

    /// Setpoint of VSET = 0, in microvolts.
    pub const fn min_uv(self) -> u32 {
        match self {
            Self::V0_8To3_35 => 800_000,
            _ => 400_000,
        }
    }

    /// Step between two setpoints, in microvolts.
    pub const fn step_uv(self) -> u32 {
        match self {
            Self::V0_4To0_71875 => 1_250,
            Self::V0_4To1_0375 => 2_500,
            Self::V0_4To1_675 => 5_000,
            Self::V0_8To3_35 => 10_000,
        }
    }

    /// Setpoint of VSET = 255, in microvolts.
    pub const fn max_uv(self) -> u32 {
        self.uv(u8::MAX)
    }

    /// Setpoint of a VSET code, in microvolts.
    pub const fn uv(self, vset: u8) -> u32 {
        self.min_uv() + vset as u32 * self.step_uv()
    }

    /// VSET code of the highest setpoint that does not exceed `uv`, or `None` if `uv` is below
    /// the minimum or above the maximum of the range.
    pub const fn vset(self, uv: u32) -> Option<u8> {
        if uv < self.min_uv() || uv > self.max_uv() {
            None
        } else {
            Some(((uv - self.min_uv()) / self.step_uv()) as u8)
        }
    }

    /// VSET code of the setpoint equal to `uv`, or `None` if `uv` is not a setpoint of the range.
    pub const fn exact_vset(self, uv: u32) -> Option<u8> {
        match self.vset(uv) {
            Some(vset) if self.uv(vset) == uv => Some(vset),
            _ => None,
        }
    }
}

/// Output voltage slew rate of dynamic voltage scaling (CONTROL1:VRAMP), when the setpoint
/// changes while the converter runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum VoltageRamp {
    /// 10 mV/µs.
    Mv10PerUs = 0b00,
    /// 5 mV/µs.
    Mv5PerUs = 0b01,
    /// 1.25 mV/µs (reset value).
    #[default]
    Mv1_25PerUs = 0b10,
    /// 0.5 mV/µs.
    Mv0_5PerUs = 0b11,
}

impl VoltageRamp {
    const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Self::Mv10PerUs,
            0b01 => Self::Mv5PerUs,
            0b10 => Self::Mv1_25PerUs,
            _ => Self::Mv0_5PerUs,
        }
    }
}

/// Soft-start ramp time (CONTROL2:SSTIME), from the start of switching to the rising edge of PG.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum SoftStartTime {
    /// 0.5 ms.
    Ms0_5 = 0b00,
    /// 1 ms (reset value).
    #[default]
    Ms1 = 0b01,
    /// 2 ms.
    Ms2 = 0b10,
    /// 4 ms.
    Ms4 = 0b11,
}

impl SoftStartTime {
    const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Self::Ms0_5,
            0b01 => Self::Ms1,
            0b10 => Self::Ms2,
            _ => Self::Ms4,
        }
    }
}

/// Operating mode at light load (CONTROL1:FPWMEN).
///
/// The bit is ORed with the MODE/SYNC pin: a high level or a synchronization clock on the pin
/// forces PWM whatever the bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OperatingMode {
    /// Power save (reset value): PWM in continuous conduction at medium and high loads, PWM in
    /// discontinuous conduction at low loads, PFM with pulse skipping at very low loads. Not for a
    /// stacked configuration.
    #[default]
    PowerSave,
    /// Forced PWM: PWM in continuous conduction at all loads.
    ForcedPwm,
}

/// Behaviour on overcurrent (CONTROL1:HICCUPEN).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OvercurrentMode {
    /// Current limit mode (reset value): the high-side switch current is limited cycle by cycle
    /// for as long as the overload lasts. STATUS:ILIM is set after 4 consecutive limited cycles.
    #[default]
    CurrentLimit,
    /// Hiccup mode: after 32 consecutive cycles in current limit the converter stops switching
    /// for 128 µs, then restarts with a new soft start. STATUS:HICCUP is set and PG pulled low.
    /// Not for a stacked configuration.
    Hiccup,
}

/// CONTROL1 register, without its RESET bit (see `reset`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Control1 {
    /// SSCEN: spread spectrum clocking, the switching frequency modulated by about ±10 % with a
    /// triangle of period 2048 switching cycles. Not available while synchronized to an external
    /// clock.
    pub spread_spectrum: bool,
    /// SWEN: software enable. The converter switches when both the EN pin is high and this bit is
    /// set; register values are kept while it is clear.
    pub software_enable: bool,
    /// FPWMEN: operating mode.
    pub operating_mode: OperatingMode,
    /// DISCHEN: output discharge when the converter is disabled (EN low, SWEN clear, thermal
    /// shutdown, UVLO or OVLO). It works only once the device has been enabled after power up.
    pub output_discharge: bool,
    /// HICCUPEN: behaviour on overcurrent.
    pub overcurrent_mode: OvercurrentMode,
    /// VRAMP: dynamic voltage scaling slew rate.
    pub voltage_ramp: VoltageRamp,
}

/// Reset value 0x2A.
impl Default for Control1 {
    fn default() -> Self {
        Self {
            spread_spectrum: false,
            software_enable: true,
            operating_mode: OperatingMode::PowerSave,
            output_discharge: true,
            overcurrent_mode: OvercurrentMode::CurrentLimit,
            voltage_ramp: VoltageRamp::Mv1_25PerUs,
        }
    }
}

impl From<u8> for Control1 {
    fn from(c: u8) -> Self {
        Self {
            spread_spectrum: c & CONTROL1_SSCEN != 0,
            software_enable: c & CONTROL1_SWEN != 0,
            operating_mode: if c & CONTROL1_FPWMEN != 0 {
                OperatingMode::ForcedPwm
            } else {
                OperatingMode::PowerSave
            },
            output_discharge: c & CONTROL1_DISCHEN != 0,
            overcurrent_mode: if c & CONTROL1_HICCUPEN != 0 {
                OvercurrentMode::Hiccup
            } else {
                OvercurrentMode::CurrentLimit
            },
            voltage_ramp: VoltageRamp::from_bits(c),
        }
    }
}

impl From<Control1> for u8 {
    fn from(c: Control1) -> u8 {
        let mut v = c.voltage_ramp as u8;
        if c.spread_spectrum {
            v |= CONTROL1_SSCEN;
        }
        if c.software_enable {
            v |= CONTROL1_SWEN;
        }
        if c.operating_mode == OperatingMode::ForcedPwm {
            v |= CONTROL1_FPWMEN;
        }
        if c.output_discharge {
            v |= CONTROL1_DISCHEN;
        }
        if c.overcurrent_mode == OvercurrentMode::Hiccup {
            v |= CONTROL1_HICCUPEN;
        }
        v
    }
}

/// CONTROL2 register (reset value 0x09).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Control2 {
    /// VRANGE: output voltage range.
    pub voltage_range: VoltageRange,
    /// SSTIME: soft-start ramp time.
    pub soft_start_time: SoftStartTime,
}

impl From<u8> for Control2 {
    fn from(c: u8) -> Self {
        Self {
            voltage_range: VoltageRange::from_bits(c >> CONTROL2_VRANGE_SHIFT),
            soft_start_time: SoftStartTime::from_bits(c),
        }
    }
}

impl From<Control2> for u8 {
    fn from(c: Control2) -> u8 {
        ((c.voltage_range as u8) << CONTROL2_VRANGE_SHIFT) | c.soft_start_time as u8
    }
}

/// CONTROL3 register (reset value 0x00).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Control3 {
    /// SINGLE: the internal EN pin pulldown and the SYNC_OUT output are disabled, so faults no
    /// longer pull EN low (EN is still pulled low during initialization). Not for a stacked
    /// configuration.
    pub single_operation: bool,
    /// PGBLNKDVS: the PG pin stays high impedance while a dynamic voltage scaling ramp runs,
    /// instead of following the window comparator.
    pub pg_blanking_during_dvs: bool,
}

impl From<u8> for Control3 {
    fn from(c: u8) -> Self {
        Self {
            single_operation: c & CONTROL3_SINGLE != 0,
            pg_blanking_during_dvs: c & CONTROL3_PGBLNKDVS != 0,
        }
    }
}

impl From<Control3> for u8 {
    fn from(c: Control3) -> u8 {
        let mut v = 0;
        if c.single_operation {
            v |= CONTROL3_SINGLE;
        }
        if c.pg_blanking_during_dvs {
            v |= CONTROL3_PGBLNKDVS;
        }
        v
    }
}

/// STATUS register (reset value 0x02).
///
/// Each flag reports whether its event occurred since the last read of the register. A read
/// clears every flag whose condition is gone; a flag whose condition persists stays set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    /// HICCUP: a hiccup event occurred (hiccup mode).
    pub hiccup: bool,
    /// ILIM: the high-side switch current was limited on 4 or more consecutive cycles (current
    /// limit mode).
    pub current_limit: bool,
    /// TWARN: the junction temperature rose above the thermal warning threshold (150 °C typical;
    /// cleared below 130 °C).
    pub thermal_warning: bool,
    /// TSHUT: the junction temperature rose above the thermal shutdown threshold (170 °C typical;
    /// cleared below 150 °C, when the converter restarts).
    pub thermal_shutdown: bool,
    /// PBUV: power-bad undervoltage, the output fell below the power-good window (94 % of the
    /// setpoint typical). Set at reset.
    pub power_bad_undervoltage: bool,
    /// PBOV: power-bad overvoltage, the output rose above the power-good window (106 % of the
    /// setpoint typical).
    pub power_bad_overvoltage: bool,
}

impl From<u8> for Status {
    fn from(s: u8) -> Self {
        Self {
            hiccup: s & STATUS_HICCUP != 0,
            current_limit: s & STATUS_ILIM != 0,
            thermal_warning: s & STATUS_TWARN != 0,
            thermal_shutdown: s & STATUS_TSHUT != 0,
            power_bad_undervoltage: s & STATUS_PBUV != 0,
            power_bad_overvoltage: s & STATUS_PBOV != 0,
        }
    }
}

impl Status {
    /// True if any flag is set.
    pub const fn any(&self) -> bool {
        self.hiccup
            || self.current_limit
            || self.thermal_warning
            || self.thermal_shutdown
            || self.power_bad_undervoltage
            || self.power_bad_overvoltage
    }
}

/// A TPS6287x on the I2C bus `I`.
///
/// The registers are readable and writable as soon as the device has initialized after power up,
/// whatever the state of the EN pin. They keep their values while the input voltage stays above
/// 1.4 V. A secondary device of a stack has no I2C interface: only the primary device is
/// programmed. Once the SDA and SCL pull-up voltages are up, a STOP condition on the bus makes sure
/// the I2C engine of the device is reset.
#[maybe_async_cfg2::maybe(
    sync(feature = "sync", self = "TPS6287x"),
    async(feature = "async", keep_self)
)]
#[derive(Debug)]
pub struct AsyncTPS6287x<I> {
    i2c: I,
    address: Address,
}

#[maybe_async_cfg2::maybe(
    sync(feature = "sync", self = "TPS6287x", idents(AsyncI2c(sync = "I2c"))),
    async(feature = "async", keep_self)
)]
impl<I: AsyncI2c> AsyncTPS6287x<I> {
    /// Create a driver for the device at `address`. No bus access is made: the device has no
    /// identification register.
    pub fn new(i2c: I, address: Address) -> Self {
        Self { i2c, address }
    }

    /// I2C target address of the device.
    pub fn address(&self) -> Address {
        self.address
    }

    /// Destroy this driver and release the I2C bus `I`.
    pub fn release(self) -> I {
        self.i2c
    }

    // VSET

    /// Read the raw output voltage setpoint code (VSET).
    pub async fn vset(&mut self) -> Result<u8, I::Error> {
        trace!("vset");
        self.read_reg(Register::Vset).await
    }

    /// Write the raw output voltage setpoint code (VSET), interpreted in the present range.
    ///
    /// While the converter runs, the output ramps to the new setpoint at the VRAMP slew rate. A
    /// value written during soft start is applied once the soft start completes; one written while
    /// the converter is off is used at the next start.
    pub async fn set_vset(&mut self, vset: u8) -> Result<&mut Self, I::Error> {
        debug!("set_vset={}", vset);
        self.write_reg(Register::Vset, vset).await?;
        Ok(self)
    }

    /// Read the output voltage setpoint, in microvolts.
    pub async fn voltage_uv(&mut self) -> Result<u32, I::Error> {
        trace!("voltage_uv");
        let range = self.voltage_range().await?;
        Ok(range.uv(self.read_reg(Register::Vset).await?))
    }

    /// Read the output voltage setpoint, in millivolts, rounded down to a whole millivolt (the
    /// 0.4 V to 0.71875 V range has 1.25 mV steps).
    pub async fn voltage(&mut self) -> Result<u16, I::Error> {
        trace!("voltage");
        Ok((self.voltage_uv().await? / 1000) as u16)
    }

    /// Set the output voltage setpoint in the present range, in microvolts.
    ///
    /// The highest setpoint of the range that does not exceed `uv` is used. A value below the
    /// minimum or above the maximum of the range is refused with [`Error::VoltageOutOfRange`]. The
    /// input voltage must stay at least 1.4 V above the output voltage.
    pub async fn set_voltage_uv(&mut self, uv: u32) -> Result<&mut Self, I::Error> {
        debug!("set_voltage_uv={}", uv);
        let range = self.voltage_range().await?;
        let vset = range.vset(uv).ok_or(Error::VoltageOutOfRange)?;
        self.write_reg(Register::Vset, vset).await?;
        Ok(self)
    }

    /// Set the output voltage setpoint in the present range, in millivolts.
    ///
    /// See [`set_voltage_uv`](Self::set_voltage_uv).
    pub async fn set_voltage(&mut self, mv: u16) -> Result<&mut Self, I::Error> {
        debug!("set_voltage={}", mv);
        self.set_voltage_uv(u32::from(mv) * 1000).await
    }

    /// Read the output voltage range (CONTROL2:VRANGE).
    pub async fn voltage_range(&mut self) -> Result<VoltageRange, I::Error> {
        trace!("voltage_range");
        let control2 = self.read_reg(Register::Control2).await?;
        Ok(VoltageRange::from_bits(control2 >> CONTROL2_VRANGE_SHIFT))
    }

    /// Change the output voltage range while keeping the output voltage.
    ///
    /// The present setpoint must also be a setpoint of the new range, otherwise the change is
    /// refused with [`Error::SetpointNotInRange`] and nothing is written. CONTROL2:VRANGE is
    /// written, then VSET with the code of the same voltage in the new range (a range change takes
    /// effect at the next VSET write). This is the way to change to or from the 0.8 V to 3.35 V
    /// range while the converter runs, since the internal reference changes then.
    pub async fn set_voltage_range(&mut self, range: VoltageRange) -> Result<&mut Self, I::Error> {
        debug!("set_voltage_range={:?}", range);
        let control2 = self.read_reg(Register::Control2).await?;
        let present = VoltageRange::from_bits(control2 >> CONTROL2_VRANGE_SHIFT);
        if present == range {
            return Ok(self);
        }
        let uv = present.uv(self.read_reg(Register::Vset).await?);
        let vset = range.exact_vset(uv).ok_or(Error::SetpointNotInRange)?;
        let control2 = (control2 & Register::Control2.writable() & !CONTROL2_VRANGE)
            | ((range as u8) << CONTROL2_VRANGE_SHIFT);
        self.write_reg(Register::Control2, control2).await?;
        self.write_reg(Register::Vset, vset).await?;
        Ok(self)
    }

    /// Select an output voltage range and a setpoint in it, in microvolts.
    ///
    /// The highest setpoint of `range` that does not exceed `uv` is used; a value outside `range`
    /// is refused with [`Error::VoltageOutOfRange`] before any write. CONTROL2:VRANGE is written
    /// if it changes, then VSET. To change to or from the 0.8 V to 3.35 V range, do it while the
    /// converter is off, or use [`set_voltage_range`](Self::set_voltage_range).
    pub async fn set_range_and_voltage_uv(
        &mut self,
        range: VoltageRange,
        uv: u32,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_range_and_voltage_uv={:?},{}", range, uv);
        let vset = range.vset(uv).ok_or(Error::VoltageOutOfRange)?;
        self.modify_reg(
            Register::Control2,
            CONTROL2_VRANGE,
            (range as u8) << CONTROL2_VRANGE_SHIFT,
        )
        .await?;
        self.write_reg(Register::Vset, vset).await?;
        Ok(self)
    }

    /// Select an output voltage range and a setpoint in it, in millivolts.
    ///
    /// See [`set_range_and_voltage_uv`](Self::set_range_and_voltage_uv).
    pub async fn set_range_and_voltage(
        &mut self,
        range: VoltageRange,
        mv: u16,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_range_and_voltage={:?},{}", range, mv);
        self.set_range_and_voltage_uv(range, u32::from(mv) * 1000)
            .await
    }

    // CONTROL1

    /// Read the CONTROL1 register.
    pub async fn control1(&mut self) -> Result<Control1, I::Error> {
        trace!("control1");
        Ok(self.read_reg(Register::Control1).await?.into())
    }

    /// Write the whole CONTROL1 register (its RESET bit cleared).
    pub async fn set_control1(&mut self, control1: Control1) -> Result<&mut Self, I::Error> {
        debug!("set_control1={:?}", control1);
        self.write_reg(Register::Control1, control1.into()).await?;
        Ok(self)
    }

    /// Reset all registers to their reset values (CONTROL1:RESET) and start a new start-up.
    ///
    /// The registers can be programmed again [`RESET_DELAY_US`] after the reset.
    pub async fn reset(&mut self) -> Result<(), I::Error> {
        debug!("reset");
        let control1 = self.read_reg(Register::Control1).await?;
        self.write_reg(Register::Control1, control1 | CONTROL1_RESET)
            .await
    }

    /// Enable switching (set CONTROL1:SWEN, its reset value). The converter starts, without the
    /// enable delay, if the EN pin is high.
    pub async fn enable(&mut self) -> Result<&mut Self, I::Error> {
        debug!("enable");
        self.modify_reg(Register::Control1, CONTROL1_SWEN, CONTROL1_SWEN)
            .await?;
        Ok(self)
    }

    /// Disable switching (clear CONTROL1:SWEN), keeping the register values. The output is
    /// discharged if the output discharge is enabled.
    pub async fn disable(&mut self) -> Result<&mut Self, I::Error> {
        debug!("disable");
        self.modify_reg(Register::Control1, CONTROL1_SWEN, 0)
            .await?;
        Ok(self)
    }

    /// Whether switching is enabled by software (CONTROL1:SWEN). The converter also needs the EN
    /// pin high.
    pub async fn is_enabled(&mut self) -> Result<bool, I::Error> {
        trace!("is_enabled");
        Ok(self.control1().await?.software_enable)
    }

    /// Enable or disable spread spectrum clocking (CONTROL1:SSCEN).
    pub async fn set_spread_spectrum(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        debug!("set_spread_spectrum={}", enable);
        self.modify_reg(
            Register::Control1,
            CONTROL1_SSCEN,
            if enable { CONTROL1_SSCEN } else { 0 },
        )
        .await?;
        Ok(self)
    }

    /// Whether spread spectrum clocking is enabled (CONTROL1:SSCEN).
    pub async fn spread_spectrum(&mut self) -> Result<bool, I::Error> {
        trace!("spread_spectrum");
        Ok(self.control1().await?.spread_spectrum)
    }

    /// Set the operating mode (CONTROL1:FPWMEN).
    pub async fn set_operating_mode(&mut self, mode: OperatingMode) -> Result<&mut Self, I::Error> {
        debug!("set_operating_mode={:?}", mode);
        let bits = match mode {
            OperatingMode::PowerSave => 0,
            OperatingMode::ForcedPwm => CONTROL1_FPWMEN,
        };
        self.modify_reg(Register::Control1, CONTROL1_FPWMEN, bits)
            .await?;
        Ok(self)
    }

    /// Read the operating mode bit (CONTROL1:FPWMEN). The MODE/SYNC pin may force PWM anyway.
    pub async fn operating_mode(&mut self) -> Result<OperatingMode, I::Error> {
        trace!("operating_mode");
        Ok(self.control1().await?.operating_mode)
    }

    /// Enable or disable the output discharge (CONTROL1:DISCHEN).
    pub async fn set_output_discharge(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        debug!("set_output_discharge={}", enable);
        self.modify_reg(
            Register::Control1,
            CONTROL1_DISCHEN,
            if enable { CONTROL1_DISCHEN } else { 0 },
        )
        .await?;
        Ok(self)
    }

    /// Whether the output discharge is enabled (CONTROL1:DISCHEN).
    pub async fn output_discharge(&mut self) -> Result<bool, I::Error> {
        trace!("output_discharge");
        Ok(self.control1().await?.output_discharge)
    }

    /// Set the behaviour on overcurrent (CONTROL1:HICCUPEN).
    pub async fn set_overcurrent_mode(
        &mut self,
        mode: OvercurrentMode,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_overcurrent_mode={:?}", mode);
        let bits = match mode {
            OvercurrentMode::CurrentLimit => 0,
            OvercurrentMode::Hiccup => CONTROL1_HICCUPEN,
        };
        self.modify_reg(Register::Control1, CONTROL1_HICCUPEN, bits)
            .await?;
        Ok(self)
    }

    /// Read the behaviour on overcurrent (CONTROL1:HICCUPEN).
    pub async fn overcurrent_mode(&mut self) -> Result<OvercurrentMode, I::Error> {
        trace!("overcurrent_mode");
        Ok(self.control1().await?.overcurrent_mode)
    }

    /// Set the dynamic voltage scaling slew rate (CONTROL1:VRAMP).
    ///
    /// Ramping up takes an extra output current of `COUT × dV/dt`, which with the load must stay
    /// below the current limit.
    pub async fn set_voltage_ramp(&mut self, ramp: VoltageRamp) -> Result<&mut Self, I::Error> {
        debug!("set_voltage_ramp={:?}", ramp);
        self.modify_reg(Register::Control1, CONTROL1_VRAMP, ramp as u8)
            .await?;
        Ok(self)
    }

    /// Read the dynamic voltage scaling slew rate (CONTROL1:VRAMP).
    pub async fn voltage_ramp(&mut self) -> Result<VoltageRamp, I::Error> {
        trace!("voltage_ramp");
        Ok(self.control1().await?.voltage_ramp)
    }

    // CONTROL2

    /// Read the CONTROL2 register.
    ///
    /// It is written through [`set_voltage_range`](Self::set_voltage_range),
    /// [`set_range_and_voltage`](Self::set_range_and_voltage) and
    /// [`set_soft_start_time`](Self::set_soft_start_time), since a range change must be followed
    /// by a VSET write.
    pub async fn control2(&mut self) -> Result<Control2, I::Error> {
        trace!("control2");
        Ok(self.read_reg(Register::Control2).await?.into())
    }

    /// Set the soft-start ramp time (CONTROL2:SSTIME). A value written during soft start is
    /// applied once the soft start completes.
    pub async fn set_soft_start_time(
        &mut self,
        time: SoftStartTime,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_soft_start_time={:?}", time);
        self.modify_reg(Register::Control2, CONTROL2_SSTIME, time as u8)
            .await?;
        Ok(self)
    }

    /// Read the soft-start ramp time (CONTROL2:SSTIME).
    pub async fn soft_start_time(&mut self) -> Result<SoftStartTime, I::Error> {
        trace!("soft_start_time");
        Ok(self.control2().await?.soft_start_time)
    }

    // CONTROL3

    /// Read the CONTROL3 register.
    pub async fn control3(&mut self) -> Result<Control3, I::Error> {
        trace!("control3");
        Ok(self.read_reg(Register::Control3).await?.into())
    }

    /// Write the whole CONTROL3 register.
    pub async fn set_control3(&mut self, control3: Control3) -> Result<&mut Self, I::Error> {
        debug!("set_control3={:?}", control3);
        self.write_reg(Register::Control3, control3.into()).await?;
        Ok(self)
    }

    /// Enable or disable single operation (CONTROL3:SINGLE). Keep it disabled in a stack.
    pub async fn set_single_operation(&mut self, enable: bool) -> Result<&mut Self, I::Error> {
        debug!("set_single_operation={}", enable);
        self.modify_reg(
            Register::Control3,
            CONTROL3_SINGLE,
            if enable { CONTROL3_SINGLE } else { 0 },
        )
        .await?;
        Ok(self)
    }

    /// Whether single operation is enabled (CONTROL3:SINGLE).
    pub async fn single_operation(&mut self) -> Result<bool, I::Error> {
        trace!("single_operation");
        Ok(self.control3().await?.single_operation)
    }

    /// Enable or disable the power-good blanking during dynamic voltage scaling
    /// (CONTROL3:PGBLNKDVS).
    pub async fn set_pg_blanking_during_dvs(
        &mut self,
        enable: bool,
    ) -> Result<&mut Self, I::Error> {
        debug!("set_pg_blanking_during_dvs={}", enable);
        self.modify_reg(
            Register::Control3,
            CONTROL3_PGBLNKDVS,
            if enable { CONTROL3_PGBLNKDVS } else { 0 },
        )
        .await?;
        Ok(self)
    }

    /// Whether the power-good blanking during dynamic voltage scaling is enabled
    /// (CONTROL3:PGBLNKDVS).
    pub async fn pg_blanking_during_dvs(&mut self) -> Result<bool, I::Error> {
        trace!("pg_blanking_during_dvs");
        Ok(self.control3().await?.pg_blanking_during_dvs)
    }

    // STATUS

    /// Read the STATUS register. The read clears every flag whose condition is gone.
    pub async fn status(&mut self) -> Result<Status, I::Error> {
        trace!("status");
        Ok(self.read_reg(Register::Status).await?.into())
    }

    /// Read a register.
    async fn read_reg(&mut self, reg: Register) -> Result<u8, I::Error> {
        let mut buf = [0x00];
        self.i2c
            .write_read(self.address.into(), &[reg.into()], &mut buf)
            .await
            .map_err(Error::I2c)?;
        debug!("R @0x{:x}={:x}", u8::from(reg), buf[0]);
        Ok(buf[0])
    }

    /// Write a register.
    async fn write_reg(&mut self, reg: Register, value: u8) -> Result<(), I::Error> {
        debug!("W @0x{:x}={:x}", u8::from(reg), value);
        self.i2c
            .write(self.address.into(), &[reg.into(), value])
            .await
            .map_err(Error::I2c)
    }

    /// Read a register, replace the bits of `mask` with those of `value`, clear the bits that
    /// must be programmed to 0, and write the result only if it differs from the value read.
    async fn modify_reg(&mut self, reg: Register, mask: u8, value: u8) -> Result<(), I::Error> {
        let current = self.read_reg(reg).await?;
        let updated = ((current & !mask) | (value & mask)) & reg.writable();
        if updated != current {
            self.write_reg(reg, updated).await?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod test {
    extern crate std;

    use super::*;
    use std::string::ToString;

    #[test]
    fn voltage_ranges() {
        let ranges = [
            (VoltageRange::V0_4To0_71875, 400_000, 1_250, 718_750),
            (VoltageRange::V0_4To1_0375, 400_000, 2_500, 1_037_500),
            (VoltageRange::V0_4To1_675, 400_000, 5_000, 1_675_000),
            (VoltageRange::V0_8To3_35, 800_000, 10_000, 3_350_000),
        ];
        for (range, min, step, max) in ranges {
            assert_eq!(range.min_uv(), min);
            assert_eq!(range.step_uv(), step);
            assert_eq!(range.max_uv(), max);
            assert_eq!(range.uv(0), min);
            assert_eq!(range.uv(255), max);
            assert_eq!(range.vset(min), Some(0));
            assert_eq!(range.vset(max), Some(255));
            assert_eq!(range.vset(min - 1), None);
            assert_eq!(range.vset(max + 1), None);
            assert_eq!(range.exact_vset(min + step), Some(1));
            assert_eq!(range.exact_vset(min + step + 1), None);
            assert_eq!(VoltageRange::from_bits(range as u8), range);
        }
        assert_eq!(VoltageRange::default(), VoltageRange::V0_4To1_675);
        assert_eq!(MIN_VOLTAGE_UV, VoltageRange::V0_4To0_71875.min_uv());
        assert_eq!(MAX_VOLTAGE_UV, VoltageRange::V0_8To3_35.max_uv());
        // Rounded down to the setpoint below.
        assert_eq!(VoltageRange::V0_4To0_71875.vset(401_249), Some(0));
        assert_eq!(VoltageRange::V0_4To0_71875.vset(401_250), Some(1));
        assert_eq!(VoltageRange::V0_8To3_35.vset(1_809_999), Some(100));
        assert_eq!(VoltageRange::V0_4To1_675.uv(0x50), 800_000);
    }

    #[test]
    fn addresses() {
        assert_eq!(u8::from(Address::Vsel6k2Gnd), 0x40);
        assert_eq!(u8::from(Address::VselGnd), 0x41);
        assert_eq!(u8::from(Address::VselVin), 0x42);
        assert_eq!(u8::from(Address::Vsel47kVin), 0x43);
    }

    #[test]
    fn variants() {
        use Address::*;
        let table = [
            (Variant::Z0, [0x50, 0x46, 0x5F, 0x50], [800, 750, 875, 800]),
            (Variant::Z1, [0x28, 0x46, 0x5F, 0x64], [600, 750, 875, 900]),
            (Variant::Z2, [0x14, 0x46, 0x5F, 0x82], [500, 750, 875, 1050]),
            (Variant::Z4, [0x5A, 0x46, 0x5F, 0x78], [850, 750, 875, 1000]),
            (Variant::Z5, [0x00, 0x46, 0x5F, 0x00], [400, 750, 875, 400]),
            (Variant::Z6, [0x14, 0x46, 0x5F, 0x14], [500, 750, 875, 500]),
        ];
        for (variant, vset, mv) in table {
            for (i, address) in [Vsel6k2Gnd, VselGnd, VselVin, Vsel47kVin]
                .into_iter()
                .enumerate()
            {
                assert_eq!(variant.default_vset(address), vset[i]);
                assert_eq!(variant.default_voltage_mv(address), mv[i]);
            }
        }
    }

    #[test]
    fn control1() {
        assert_eq!(u8::from(Control1::default()), 0x2A);
        assert_eq!(Control1::from(0x2A), Control1::default());
        let c = Control1 {
            spread_spectrum: true,
            software_enable: false,
            operating_mode: OperatingMode::ForcedPwm,
            output_discharge: false,
            overcurrent_mode: OvercurrentMode::Hiccup,
            voltage_ramp: VoltageRamp::Mv0_5PerUs,
        };
        assert_eq!(u8::from(c), 0b0101_0111);
        assert_eq!(Control1::from(0b0101_0111), c);
        // RESET always reads 0 and is never written by a Control1.
        assert_eq!(Control1::from(0xFF), Control1::from(0x7F));
        assert_eq!(u8::from(Control1::from(0xFF)), 0x7F);
        for ramp in [
            VoltageRamp::Mv10PerUs,
            VoltageRamp::Mv5PerUs,
            VoltageRamp::Mv1_25PerUs,
            VoltageRamp::Mv0_5PerUs,
        ] {
            assert_eq!(VoltageRamp::from_bits(ramp as u8), ramp);
        }
        assert_eq!(VoltageRamp::default(), VoltageRamp::Mv1_25PerUs);
        assert_eq!(OperatingMode::default(), OperatingMode::PowerSave);
        assert_eq!(OvercurrentMode::default(), OvercurrentMode::CurrentLimit);
    }

    #[test]
    fn control2() {
        assert_eq!(u8::from(Control2::default()), 0x09);
        assert_eq!(Control2::from(0x09), Control2::default());
        let c = Control2 {
            voltage_range: VoltageRange::V0_8To3_35,
            soft_start_time: SoftStartTime::Ms0_5,
        };
        assert_eq!(u8::from(c), 0b1100);
        // Reserved bits are ignored.
        assert_eq!(Control2::from(0xFC), c);
        for time in [
            SoftStartTime::Ms0_5,
            SoftStartTime::Ms1,
            SoftStartTime::Ms2,
            SoftStartTime::Ms4,
        ] {
            assert_eq!(SoftStartTime::from_bits(time as u8), time);
        }
    }

    #[test]
    fn control3() {
        assert_eq!(u8::from(Control3::default()), 0x00);
        let c = Control3 {
            single_operation: true,
            pg_blanking_during_dvs: true,
        };
        assert_eq!(u8::from(c), 0x03);
        assert_eq!(Control3::from(0xFF), c);
        assert!(Control3::from(0x02).single_operation);
        assert!(!Control3::from(0x02).pg_blanking_during_dvs);
    }

    #[test]
    fn status() {
        let reset = Status::from(0x02);
        assert!(reset.power_bad_undervoltage);
        assert!(reset.any());
        // Reserved bits are ignored.
        assert!(!Status::from(0xC0).any());
        let none = Status::from(0x00);
        let flags = [
            (
                0x20,
                Status {
                    hiccup: true,
                    ..none
                },
            ),
            (
                0x10,
                Status {
                    current_limit: true,
                    ..none
                },
            ),
            (
                0x08,
                Status {
                    thermal_warning: true,
                    ..none
                },
            ),
            (
                0x04,
                Status {
                    thermal_shutdown: true,
                    ..none
                },
            ),
            (
                0x02,
                Status {
                    power_bad_undervoltage: true,
                    ..none
                },
            ),
            (
                0x01,
                Status {
                    power_bad_overvoltage: true,
                    ..none
                },
            ),
        ];
        for (bits, status) in flags {
            assert_eq!(Status::from(bits), status);
            assert!(status.any());
        }
    }

    #[test]
    fn error_display() {
        assert_eq!(
            Error::<()>::VoltageOutOfRange.to_string(),
            "VoltageOutOfRange"
        );
        assert_eq!(Error::I2c(5u8).to_string(), "I2c(5)");
    }
}

#[cfg(test)]
#[maybe_async_cfg2::maybe(
    sync(feature = "sync", idents(AsyncTPS6287x(sync = "TPS6287x"))),
    async(feature = "async")
)]
#[allow(clippy::unit_arg)]
mod bus {
    extern crate std;

    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
    use std::vec;

    #[maybe_async_cfg2::only_if(sync)]
    use embedded_hal::i2c::ErrorKind;
    #[maybe_async_cfg2::only_if(async)]
    use embedded_hal_async::i2c::ErrorKind;

    const ADDR: u8 = 0x41;

    fn device(expectations: &[Transaction]) -> AsyncTPS6287x<Mock> {
        AsyncTPS6287x::new(Mock::new(expectations), Address::VselGnd)
    }

    fn r(reg: u8, value: u8) -> Transaction {
        Transaction::write_read(ADDR, vec![reg], vec![value])
    }

    fn w(reg: u8, value: u8) -> Transaction {
        Transaction::write(ADDR, vec![reg, value])
    }

    #[maybe_async_cfg2::only_if(sync)]
    fn block_on<T>(value: T) -> T {
        value
    }

    #[maybe_async_cfg2::only_if(async)]
    fn block_on<F: core::future::Future>(future: F) -> F::Output {
        use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

        fn raw_waker() -> RawWaker {
            fn clone(_: *const ()) -> RawWaker {
                raw_waker()
            }
            fn noop(_: *const ()) {}
            static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
            RawWaker::new(core::ptr::null(), &VTABLE)
        }

        // SAFETY: the vtable functions do nothing and never use the data pointer.
        let waker = unsafe { Waker::from_raw(raw_waker()) };
        let mut cx = Context::from_waker(&waker);
        let mut future = core::pin::pin!(future);
        loop {
            if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
                return output;
            }
        }
    }

    #[test]
    fn new_address_release() {
        block_on(async {
            let dev = device(&[]);
            assert_eq!(dev.address(), Address::VselGnd);
            dev.release().done();
        })
    }

    #[test]
    fn i2c_error() {
        block_on(async {
            let mut dev = device(&[r(0x04, 0x00).with_error(ErrorKind::Other)]);
            assert_eq!(
                dev.status().await.unwrap_err(),
                Error::I2c(ErrorKind::Other)
            );
            dev.release().done();
        })
    }

    #[test]
    fn vset() {
        block_on(async {
            let mut dev = device(&[r(0x00, 0x46), w(0x00, 0x5F)]);
            assert_eq!(dev.vset().await.unwrap(), 0x46);
            dev.set_vset(0x5F).await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn voltage() {
        block_on(async {
            let mut dev = device(&[
                // Default range, VSET 0x50.
                r(0x02, 0x09),
                r(0x00, 0x50),
                r(0x02, 0x09),
                r(0x00, 0x50),
                // 0.4 V to 0.71875 V range, VSET 1: 401.25 mV.
                r(0x02, 0x01),
                r(0x00, 0x01),
                r(0x02, 0x01),
                r(0x00, 0x01),
                // 0.8 V to 3.35 V range, VSET 0xFF.
                r(0x02, 0x0D),
                r(0x00, 0xFF),
            ]);
            assert_eq!(dev.voltage_uv().await.unwrap(), 800_000);
            assert_eq!(dev.voltage().await.unwrap(), 800);
            assert_eq!(dev.voltage_uv().await.unwrap(), 401_250);
            assert_eq!(dev.voltage().await.unwrap(), 401);
            assert_eq!(dev.voltage().await.unwrap(), 3350);
            dev.release().done();
        })
    }

    #[test]
    fn set_voltage() {
        block_on(async {
            let mut dev = device(&[
                r(0x02, 0x09),
                w(0x00, 0x50),
                // Rounded down to 0.8 V.
                r(0x02, 0x09),
                w(0x00, 0x50),
                r(0x02, 0x09),
                w(0x00, 0xFF),
                // Below and above the default range.
                r(0x02, 0x09),
                r(0x02, 0x09),
                // 0.8 V to 3.35 V range.
                r(0x02, 0x0D),
                w(0x00, 170),
                r(0x02, 0x0D),
                // 0.4 V to 0.71875 V range, 1.25 mV steps.
                r(0x02, 0x01),
                w(0x00, 1),
            ]);
            dev.set_voltage(800).await.unwrap();
            dev.set_voltage_uv(804_999).await.unwrap();
            dev.set_voltage(1675).await.unwrap();
            assert_eq!(
                dev.set_voltage(399).await.unwrap_err(),
                Error::VoltageOutOfRange
            );
            assert_eq!(
                dev.set_voltage(1676).await.unwrap_err(),
                Error::VoltageOutOfRange
            );
            dev.set_voltage(2500).await.unwrap();
            assert_eq!(
                dev.set_voltage(790).await.unwrap_err(),
                Error::VoltageOutOfRange
            );
            dev.set_voltage_uv(401_250).await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn voltage_range() {
        block_on(async {
            let mut dev = device(&[r(0x02, 0x01), r(0x02, 0x05), r(0x02, 0x09), r(0x02, 0x0D)]);
            assert_eq!(
                dev.voltage_range().await.unwrap(),
                VoltageRange::V0_4To0_71875
            );
            assert_eq!(
                dev.voltage_range().await.unwrap(),
                VoltageRange::V0_4To1_0375
            );
            assert_eq!(
                dev.voltage_range().await.unwrap(),
                VoltageRange::V0_4To1_675
            );
            assert_eq!(dev.voltage_range().await.unwrap(), VoltageRange::V0_8To3_35);
            dev.release().done();
        })
    }

    #[test]
    fn set_voltage_range() {
        block_on(async {
            let mut dev = device(&[
                // Same range: nothing written.
                r(0x02, 0x09),
                // 800 mV (0x50 at 5 mV) is 0x00 at 10 mV from 0.8 V; SSTIME kept.
                r(0x02, 0x09),
                r(0x00, 0x50),
                w(0x02, 0x0D),
                w(0x00, 0x00),
                // 750 mV is not in the 0.8 V to 3.35 V range.
                r(0x02, 0x09),
                r(0x00, 0x46),
                // 1.675 V (5 mV steps) is above the 0.4 V to 1.0375 V range.
                r(0x02, 0x09),
                r(0x00, 0xFF),
                // 800 mV (0.8 V to 3.35 V range, SSTIME 2 ms) is above the 0.4 V to 0.71875 V
                // range, but is 0xA0 in the 0.4 V to 1.0375 V range.
                r(0x02, 0x0E),
                r(0x00, 0x00),
                r(0x02, 0x0E),
                r(0x00, 0x00),
                w(0x02, 0x06),
                w(0x00, 0xA0),
            ]);
            dev.set_voltage_range(VoltageRange::V0_4To1_675)
                .await
                .unwrap();
            dev.set_voltage_range(VoltageRange::V0_8To3_35)
                .await
                .unwrap();
            assert_eq!(
                dev.set_voltage_range(VoltageRange::V0_8To3_35)
                    .await
                    .unwrap_err(),
                Error::SetpointNotInRange
            );
            assert_eq!(
                dev.set_voltage_range(VoltageRange::V0_4To1_0375)
                    .await
                    .unwrap_err(),
                Error::SetpointNotInRange
            );
            assert_eq!(
                dev.set_voltage_range(VoltageRange::V0_4To0_71875)
                    .await
                    .unwrap_err(),
                Error::SetpointNotInRange
            );
            dev.set_voltage_range(VoltageRange::V0_4To1_0375)
                .await
                .unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn set_range_and_voltage() {
        block_on(async {
            let mut dev = device(&[
                // Range unchanged: only VSET written.
                r(0x02, 0x09),
                w(0x00, 0x50),
                // New range, reserved bits cleared, SSTIME kept.
                r(0x02, 0xF9),
                w(0x02, 0x0D),
                w(0x00, 170),
            ]);
            dev.set_range_and_voltage(VoltageRange::V0_4To1_675, 800)
                .await
                .unwrap();
            dev.set_range_and_voltage_uv(VoltageRange::V0_8To3_35, 2_500_000)
                .await
                .unwrap();
            // Refused before any bus access.
            assert_eq!(
                dev.set_range_and_voltage(VoltageRange::V0_8To3_35, 750)
                    .await
                    .unwrap_err(),
                Error::VoltageOutOfRange
            );
            assert_eq!(
                dev.set_range_and_voltage_uv(VoltageRange::V0_4To0_71875, 718_751)
                    .await
                    .unwrap_err(),
                Error::VoltageOutOfRange
            );
            dev.release().done();
        })
    }

    #[test]
    fn control1() {
        block_on(async {
            let c = Control1 {
                spread_spectrum: true,
                software_enable: true,
                operating_mode: OperatingMode::ForcedPwm,
                output_discharge: true,
                overcurrent_mode: OvercurrentMode::CurrentLimit,
                voltage_ramp: VoltageRamp::Mv10PerUs,
            };
            let mut dev = device(&[r(0x01, 0x2A), w(0x01, 0x78)]);
            assert_eq!(dev.control1().await.unwrap(), Control1::default());
            dev.set_control1(c).await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn reset() {
        block_on(async {
            let mut dev = device(&[r(0x01, 0x2A), w(0x01, 0xAA)]);
            dev.reset().await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn enable_disable() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x0A),
                w(0x01, 0x2A),
                // Already enabled: no write.
                r(0x01, 0x2A),
                r(0x01, 0x2A),
                w(0x01, 0x0A),
                r(0x01, 0x0A),
                r(0x01, 0x2A),
            ]);
            dev.enable().await.unwrap();
            dev.enable().await.unwrap();
            dev.disable().await.unwrap();
            assert!(!dev.is_enabled().await.unwrap());
            assert!(dev.is_enabled().await.unwrap());
            dev.release().done();
        })
    }

    #[test]
    fn spread_spectrum() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x2A),
                w(0x01, 0x6A),
                r(0x01, 0x6A),
                r(0x01, 0x6A),
                w(0x01, 0x2A),
                r(0x01, 0x2A),
            ]);
            dev.set_spread_spectrum(true).await.unwrap();
            assert!(dev.spread_spectrum().await.unwrap());
            dev.set_spread_spectrum(false).await.unwrap();
            assert!(!dev.spread_spectrum().await.unwrap());
            dev.release().done();
        })
    }

    #[test]
    fn operating_mode() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x2A),
                w(0x01, 0x3A),
                r(0x01, 0x3A),
                r(0x01, 0x3A),
                w(0x01, 0x2A),
                r(0x01, 0x2A),
            ]);
            dev.set_operating_mode(OperatingMode::ForcedPwm)
                .await
                .unwrap();
            assert_eq!(
                dev.operating_mode().await.unwrap(),
                OperatingMode::ForcedPwm
            );
            dev.set_operating_mode(OperatingMode::PowerSave)
                .await
                .unwrap();
            assert_eq!(
                dev.operating_mode().await.unwrap(),
                OperatingMode::PowerSave
            );
            dev.release().done();
        })
    }

    #[test]
    fn output_discharge() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x2A),
                w(0x01, 0x22),
                r(0x01, 0x22),
                r(0x01, 0x22),
                w(0x01, 0x2A),
                r(0x01, 0x2A),
            ]);
            dev.set_output_discharge(false).await.unwrap();
            assert!(!dev.output_discharge().await.unwrap());
            dev.set_output_discharge(true).await.unwrap();
            assert!(dev.output_discharge().await.unwrap());
            dev.release().done();
        })
    }

    #[test]
    fn overcurrent_mode() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x2A),
                w(0x01, 0x2E),
                r(0x01, 0x2E),
                r(0x01, 0x2E),
                w(0x01, 0x2A),
                r(0x01, 0x2A),
            ]);
            dev.set_overcurrent_mode(OvercurrentMode::Hiccup)
                .await
                .unwrap();
            assert_eq!(
                dev.overcurrent_mode().await.unwrap(),
                OvercurrentMode::Hiccup
            );
            dev.set_overcurrent_mode(OvercurrentMode::CurrentLimit)
                .await
                .unwrap();
            assert_eq!(
                dev.overcurrent_mode().await.unwrap(),
                OvercurrentMode::CurrentLimit
            );
            dev.release().done();
        })
    }

    #[test]
    fn voltage_ramp() {
        block_on(async {
            let mut dev = device(&[
                r(0x01, 0x2A),
                w(0x01, 0x28),
                r(0x01, 0x28),
                r(0x01, 0x28),
                w(0x01, 0x2B),
                r(0x01, 0x2B),
                r(0x01, 0x2B),
                w(0x01, 0x29),
                r(0x01, 0x29),
                // Unchanged: no write.
                r(0x01, 0x29),
            ]);
            dev.set_voltage_ramp(VoltageRamp::Mv10PerUs).await.unwrap();
            assert_eq!(dev.voltage_ramp().await.unwrap(), VoltageRamp::Mv10PerUs);
            dev.set_voltage_ramp(VoltageRamp::Mv0_5PerUs).await.unwrap();
            assert_eq!(dev.voltage_ramp().await.unwrap(), VoltageRamp::Mv0_5PerUs);
            dev.set_voltage_ramp(VoltageRamp::Mv5PerUs).await.unwrap();
            assert_eq!(dev.voltage_ramp().await.unwrap(), VoltageRamp::Mv5PerUs);
            dev.set_voltage_ramp(VoltageRamp::Mv5PerUs).await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn control2() {
        block_on(async {
            let mut dev = device(&[r(0x02, 0x09), r(0x02, 0x0E)]);
            assert_eq!(dev.control2().await.unwrap(), Control2::default());
            assert_eq!(
                dev.control2().await.unwrap(),
                Control2 {
                    voltage_range: VoltageRange::V0_8To3_35,
                    soft_start_time: SoftStartTime::Ms2,
                }
            );
            dev.release().done();
        })
    }

    #[test]
    fn soft_start_time() {
        block_on(async {
            let mut dev = device(&[
                r(0x02, 0x09),
                w(0x02, 0x0B),
                r(0x02, 0x0B),
                // Reserved bits read as 1 are written back as 0.
                r(0x02, 0xF9),
                w(0x02, 0x08),
                r(0x02, 0x08),
            ]);
            dev.set_soft_start_time(SoftStartTime::Ms4).await.unwrap();
            assert_eq!(dev.soft_start_time().await.unwrap(), SoftStartTime::Ms4);
            dev.set_soft_start_time(SoftStartTime::Ms0_5).await.unwrap();
            assert_eq!(dev.soft_start_time().await.unwrap(), SoftStartTime::Ms0_5);
            dev.release().done();
        })
    }

    #[test]
    fn control3() {
        block_on(async {
            let c = Control3 {
                single_operation: true,
                pg_blanking_during_dvs: false,
            };
            let mut dev = device(&[r(0x03, 0x00), w(0x03, 0x02)]);
            assert_eq!(dev.control3().await.unwrap(), Control3::default());
            dev.set_control3(c).await.unwrap();
            dev.release().done();
        })
    }

    #[test]
    fn single_operation() {
        block_on(async {
            let mut dev = device(&[
                r(0x03, 0x01),
                w(0x03, 0x03),
                r(0x03, 0x03),
                r(0x03, 0x03),
                w(0x03, 0x01),
                r(0x03, 0x01),
            ]);
            dev.set_single_operation(true).await.unwrap();
            assert!(dev.single_operation().await.unwrap());
            dev.set_single_operation(false).await.unwrap();
            assert!(!dev.single_operation().await.unwrap());
            dev.release().done();
        })
    }

    #[test]
    fn pg_blanking_during_dvs() {
        block_on(async {
            let mut dev = device(&[
                r(0x03, 0x02),
                w(0x03, 0x03),
                r(0x03, 0x03),
                r(0x03, 0x03),
                w(0x03, 0x02),
                r(0x03, 0x02),
            ]);
            dev.set_pg_blanking_during_dvs(true).await.unwrap();
            assert!(dev.pg_blanking_during_dvs().await.unwrap());
            dev.set_pg_blanking_during_dvs(false).await.unwrap();
            assert!(!dev.pg_blanking_during_dvs().await.unwrap());
            dev.release().done();
        })
    }

    #[test]
    fn status() {
        block_on(async {
            let mut dev = device(&[r(0x04, 0x02), r(0x04, 0x3F), r(0x04, 0x00)]);
            assert_eq!(
                dev.status().await.unwrap(),
                Status {
                    hiccup: false,
                    current_limit: false,
                    thermal_warning: false,
                    thermal_shutdown: false,
                    power_bad_undervoltage: true,
                    power_bad_overvoltage: false,
                }
            );
            assert_eq!(
                dev.status().await.unwrap(),
                Status {
                    hiccup: true,
                    current_limit: true,
                    thermal_warning: true,
                    thermal_shutdown: true,
                    power_bad_undervoltage: true,
                    power_bad_overvoltage: true,
                }
            );
            assert!(!dev.status().await.unwrap().any());
            dev.release().done();
        })
    }
}
