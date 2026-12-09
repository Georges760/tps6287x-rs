pub type Result<T, E> = core::result::Result<T, Error<E>>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// I2C bus error.
    I2c(E),
    /// The requested output voltage is below the minimum or above the maximum of the output
    /// voltage range.
    VoltageOutOfRange,
    /// The present output voltage setpoint is not one of the setpoints of the requested output
    /// voltage range, so the range cannot change without changing the output voltage.
    SetpointNotInRange,
}

impl<E: core::fmt::Debug> core::error::Error for Error<E> {}

impl<E: core::fmt::Debug> core::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
