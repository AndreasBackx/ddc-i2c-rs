#![deny(missing_docs)]
#![doc(html_root_url = "https://docs.rs/ddc-i2c/0.2.1/")]

//! Implementation of DDC/CI traits over I2C.
//!
//! # Example
//!
//! ```rust,no_run
//! # fn main() {
//! use ddc::Ddc;
//!
//! # #[cfg(all(target_os = "linux", feature = "i2c-linux"))] fn ddc() {
//! let mut ddc = ddc_i2c::from_i2c_device("/dev/i2c-4").unwrap();
//! let mccs_version = ddc.get_vcp_feature(0xdf).unwrap();
//! println!("MCCS version: {:04x}", mccs_version.maximum());
//! # }
//! # }
//! ```

use {
    ddc::{DdcCommand, DdcCommandMarker, DdcCommandRaw, DdcCommandRawMarker, DdcHost, Delay, Eddc, Edid, ErrorCode},
    log::{debug, trace},
    resize_slice::ResizeSlice,
    std::{cmp, error, fmt, io, iter, thread::sleep, time::Duration},
};

#[cfg(all(target_os = "linux", feature = "with-linux-enumerate"))]
mod enumerate;
#[cfg(all(target_os = "linux", feature = "i2c-linux"))]
mod linux_drm;
#[cfg(all(target_os = "linux", feature = "with-linux-enumerate"))]
pub use enumerate::Enumerator as I2cDeviceEnumerator;

/// A handle to provide DDC/CI operations on an I2C device.
#[derive(Clone, Debug)]
pub struct I2cDdc<I> {
    inner: I,
    delay: Delay,
    edid_read_chunk_len: Option<usize>,
}

/// DDC/CI on Linux i2c-dev
#[cfg(all(target_os = "linux", feature = "i2c-linux"))]
pub type I2cDeviceDdc = I2cDdc<::i2c_linux::I2c<::std::fs::File>>;

/// Open a new DDC/CI handle with the specified I2C device node path
#[cfg(all(target_os = "linux", feature = "i2c-linux"))]
pub fn from_i2c_device<P: AsRef<::std::path::Path>>(p: P) -> ::std::io::Result<I2cDeviceDdc> {
    Ok(I2cDdc::new(::i2c_linux::I2c::from_path(p)?))
}

/// Returns the Linux i2c device node path used by this handle.
#[cfg(all(target_os = "linux", feature = "i2c-linux"))]
pub fn i2c_device_path(ddc: &I2cDeviceDdc) -> ::std::io::Result<::std::path::PathBuf> {
    use std::os::unix::io::AsRawFd;

    std::fs::read_link(format!("/proc/self/fd/{}", ddc.inner_ref().inner_ref().as_raw_fd()))
}

impl<I> I2cDdc<I> {
    /// Create a new DDC/CI handle with an existing open device.
    pub fn new(i2c: I) -> Self {
        I2cDdc {
            inner: i2c,
            delay: Default::default(),
            edid_read_chunk_len: None,
        }
    }

    /// Consume the handle to return the inner device.
    pub fn into_inner(self) -> I {
        self.inner
    }

    /// Borrow the inner device.
    pub fn inner_ref(&self) -> &I {
        &self.inner
    }

    /// Mutably borrow the inner device.
    pub fn inner_mut(&mut self) -> &mut I {
        &mut self.inner
    }
}

impl<I: i2c::Address + i2c::BlockTransfer> I2cDdc<I> {
    fn read_edid_with_chunk(
        &mut self,
        mut offset: u8,
        mut data: &mut [u8],
        chunk_len: usize,
    ) -> Result<usize, I::Error> {
        self.inner.set_slave_address(ddc::I2C_ADDRESS_EDID, false)?;

        let mut len = 0;
        while !data.is_empty() {
            let datalen = cmp::min(chunk_len, data.len());
            let read = self.inner.i2c_read_block_data(offset, &mut data[..datalen])?;
            if read == 0 {
                break;
            }
            len += read;
            offset = if let Some(offset) = offset.checked_add(read as u8) {
                offset
            } else {
                break;
            };
            data.resize_from(read);
        }

        Ok(len)
    }

    fn read_edid_raw_with_fallback(&mut self, offset: u8, data: &mut [u8]) -> Result<usize, I::Error> {
        const EDID_READ_CHUNK_LADDER: [usize; 5] = [0x10, 0x08, 0x04, 0x02, 0x01];

        let start_index = self
            .edid_read_chunk_len
            .and_then(|chunk_len| {
                EDID_READ_CHUNK_LADDER
                    .iter()
                    .position(|&candidate| candidate == chunk_len)
            })
            .unwrap_or(0);

        let mut last_err = None;
        for &chunk_len in &EDID_READ_CHUNK_LADDER[start_index..] {
            match self.read_edid_with_chunk(offset, data, chunk_len) {
                Ok(len) => {
                    self.edid_read_chunk_len = Some(chunk_len);
                    return Ok(len);
                },
                Err(err) => last_err = Some(err),
            }
        }

        Err(last_err.expect("EDID read chunk ladder must not be empty"))
    }
}

// TODO: impl with BulkTransfer?
impl<I: i2c::Address + i2c::BlockTransfer> Edid for I2cDdc<I> {
    type EdidError = I::Error;

    fn read_edid(&mut self, offset: u8, data: &mut [u8]) -> Result<usize, I::Error> {
        self.read_edid_raw_with_fallback(offset, data)
    }
}

#[cfg(all(target_os = "linux", feature = "i2c-linux"))]
impl I2cDeviceDdc {
    #[doc(hidden)]
    pub fn read_edid_with_drm_fallback(&mut self, offset: u8, data: &mut [u8]) -> Result<usize, io::Error> {
        if let Ok(device_path) = i2c_device_path(self) {
            trace!("resolved ddc-i2c handle to device path {}", device_path.display());

            if let Ok(i2c_sysfs_path) = linux_drm::canonical_i2c_sysfs_path(&device_path) {
                if let Ok(connectors) = linux_drm::scan_connector_edids() {
                    if let Some(connector) = linux_drm::match_connector(&connectors, &i2c_sysfs_path) {
                        let offset = offset as usize;
                        let available = connector.edid.len().saturating_sub(offset);
                        let copy_len = available.min(data.len());
                        data[..copy_len].copy_from_slice(&connector.edid[offset..offset + copy_len]);
                        debug!(
                            "using drm edid for device {} from connector '{}' ({})",
                            device_path.display(),
                            connector.connector_name,
                            connector.connector_path.display()
                        );
                        return Ok(copy_len);
                    }

                    debug!(
                        "no drm connector mapping found for device {} at {}; falling back to raw ddc edid",
                        device_path.display(),
                        i2c_sysfs_path.display()
                    );
                }
            }
        }

        trace!("reading EDID directly over DDC");
        self.read_edid_raw_with_fallback(offset, data).map_err(Into::into)
    }
}

// TODO: these address/block bounds shouldn't be necessary, but might need
// specialization to impl Edid with BulkTransfer :<
impl<I: i2c::Address + i2c::BlockTransfer + i2c::BulkTransfer> Eddc for I2cDdc<I> {
    fn read_eddc_edid(&mut self, segment: u8, offset: u8, data: &mut [u8]) -> Result<usize, I::Error> {
        let len = {
            let mut msgs = [
                i2c::Message::Write {
                    address: ddc::I2C_ADDRESS_EDID_SEGMENT,
                    data: &[segment],
                    flags: Default::default(),
                },
                i2c::Message::Write {
                    address: ddc::I2C_ADDRESS_EDID,
                    data: &[offset],
                    flags: Default::default(),
                },
                i2c::Message::Read {
                    address: ddc::I2C_ADDRESS_EDID,
                    data,
                    flags: Default::default(),
                },
            ];
            self.inner.i2c_transfer(&mut msgs)?;
            msgs[2].len()
        };

        Ok(len)
    }
}

impl<I: i2c::Master> DdcHost for I2cDdc<I> {
    type Error = Error<I::Error>;

    fn sleep(&mut self) {
        self.delay.sleep()
    }
}

impl<I: i2c::Address + i2c::ReadWrite> DdcCommandRaw for I2cDdc<I> {
    fn execute_raw<'a>(
        &mut self,
        data: &[u8],
        out: &'a mut [u8],
        response_delay: Duration,
    ) -> Result<&'a mut [u8], Error<I::Error>> {
        assert!(data.len() <= 36);

        let mut packet = [0u8; 36 + 3];
        let packet = Self::encode_command(data, &mut packet);
        self.inner
            .set_slave_address(ddc::I2C_ADDRESS_DDC_CI, false)
            .map_err(Error::I2c)?;

        let full_len = {
            self.sleep();
            self.inner.i2c_write(packet).map_err(Error::I2c)?;
            if !out.is_empty() {
                sleep(response_delay);
                self.inner.i2c_read(out).map_err(Error::I2c)?
            } else {
                return Ok(out);
            }
        };

        if full_len < 2 {
            return Err(Error::Ddc(ErrorCode::InvalidLength));
        }

        let len = (out[1] & 0x7f) as usize;

        if out[1] & 0x80 == 0 {
            // TODO: the meaning of this bit is unclear?
            return Err(Error::Ddc(ErrorCode::Invalid("Expected DDC/CI length bit".into())));
        }

        if full_len < len + 2 {
            return Err(Error::Ddc(ErrorCode::InvalidLength));
        }

        let checksum = Self::checksum(
            iter::once(((ddc::I2C_ADDRESS_DDC_CI as u8) << 1) | 1)
                .chain(iter::once(ddc::SUB_ADDRESS_DDC_CI))
                .chain(out[1..2 + len].iter().cloned()),
        );

        if out[2 + len] != checksum {
            return Err(Error::Ddc(ErrorCode::InvalidChecksum));
        }

        Ok(&mut out[2..2 + len])
    }
}

impl<I: i2c::Address + i2c::ReadWrite> DdcCommandMarker for I2cDdc<I> {}

impl<I: i2c::Address + i2c::ReadWrite> DdcCommandRawMarker for I2cDdc<I> {
    fn set_sleep_delay(&mut self, delay: Delay) {
        self.delay = delay;
    }
}

/// An error that can occur during DDC/CI communication.
///
/// This error is generic over the underlying I2C communication.
#[derive(Debug, Clone)]
pub enum Error<I> {
    /// Internal I2C communication error
    I2c(I),
    /// DDC/CI protocol error or transmission corruption
    Ddc(ErrorCode),
}

impl<I> From<ErrorCode> for Error<I> {
    fn from(e: ErrorCode) -> Self {
        Error::Ddc(e)
    }
}

impl<I: error::Error + Send + Sync + 'static> From<Error<I>> for io::Error {
    fn from(e: Error<I>) -> io::Error {
        match e {
            Error::I2c(e) => io::Error::new(io::ErrorKind::Other, e),
            Error::Ddc(e) => io::Error::new(io::ErrorKind::InvalidData, e),
        }
    }
}

impl<I: error::Error> error::Error for Error<I> {}

impl<I: fmt::Display> fmt::Display for Error<I> {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match *self {
            Error::I2c(ref e) => write!(f, "DDC/CI I2C error: {}", e),
            Error::Ddc(ref e) => write!(f, "DDC/CI error: {}", e),
        }
    }
}
