pub type Result<T, E> = core::result::Result<T, Error<E>>;

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    /// I2C bus error.
    I2c(E),
    /// The device Manufacturer ID or Product ID is not supported.
    InvalidID,
    /// The given value is not valid.
    InvalidValue,
    /// The given array has an invalid size.
    InvalidSize,
    /// The external diode of the channel is open or shorted.
    DiodeFault,
    /// The channel or feature does not exist on this product (EMC2103-1).
    NotSupported,
}

#[rustversion::since(1.81)]
impl<E: core::fmt::Debug> core::error::Error for Error<E> {}

#[rustversion::since(1.81)]
impl<E: core::fmt::Debug> core::fmt::Display for Error<E> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}
