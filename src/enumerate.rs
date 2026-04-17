use {
    crate::{i2c_device_path, linux_drm, I2cDdc, I2cDeviceDdc},
    ddc::Edid,
    i2c_linux,
    log::{debug, trace},
    std::{
        collections::{HashMap, HashSet},
        io,
        os::unix::ffi::OsStrExt,
        path::PathBuf,
    },
};

/// Enumerate all currently attached displays on the system.
///
/// The current detection approach only checks that a monitor is on the I2C bus
/// with a reachable EDID/EEPROM. DDC/CI communication may not be available if
/// the display does not support it, or if the active input is controlled by
/// another host device.
///
/// # Example
///
/// ```rust,no_run
/// use ddc::Ddc;
/// use ddc_i2c::I2cDeviceEnumerator;
///
/// # fn main() {
/// let displays = I2cDeviceEnumerator::new().unwrap();
/// for mut ddc in displays {
///     let mccs_version = ddc.get_vcp_feature(0xdf).unwrap();
///     println!("MCCS version: {:04x}", mccs_version.maximum());
/// }
/// # }
/// ```
///
/// # Dependency
///
/// Requires the `with-linux-enumerate` feature enabled to use.
pub struct Enumerator {
    inner: i2c_linux::Enumerator,
    drm_connectors: HashMap<PathBuf, linux_drm::ConnectorEdid>,
    yielded_drm_connectors: HashSet<PathBuf>,
}

impl Enumerator {
    /// Create a new enumerator for available displays.
    pub fn new() -> io::Result<Self> {
        Ok(Enumerator {
            inner: i2c_linux::Enumerator::new()?,
            drm_connectors: linux_drm::scan_connector_edids().unwrap_or_default(),
            yielded_drm_connectors: HashSet::new(),
        })
    }
}

impl Iterator for Enumerator {
    type Item = I2cDeviceDdc;

    fn next(&mut self) -> Option<Self::Item> {
        while let Some((i2c, dev)) = self.inner.next() {
            let name = match dev.attribute_value("name") {
                Some(v) => v,
                None => continue,
            };

            // list stolen from ddcutil's ignorable_i2c_device_sysfs_name
            let skip_prefix = ["SMBus", "soc:i2cdsi", "smu", "mac-io", "u4"];

            if skip_prefix.iter().any(|p| name.as_bytes().starts_with(p.as_bytes())) {
                continue;
            }

            let mut i2c = I2cDdc::new(i2c);

            if let Ok(device_path) = i2c_device_path(&i2c) {
                trace!("resolved enumerated i2c device path {}", device_path.display());

                if let Ok(i2c_sysfs_path) = linux_drm::canonical_i2c_sysfs_path(&device_path) {
                    if let Some(connector) = linux_drm::match_connector(&self.drm_connectors, &i2c_sysfs_path) {
                        let connector_key = connector.connector_path.clone();
                        if self.yielded_drm_connectors.contains(&connector_key) {
                            debug!(
                                "skipping duplicate i2c device {} for drm connector '{}' ({})",
                                device_path.display(),
                                connector.connector_name,
                                connector.connector_path.display()
                            );
                            continue;
                        }

                        self.yielded_drm_connectors.insert(connector_key);
                        debug!(
                            "accepting i2c device {} via drm connector '{}' ({}) without raw edid probe",
                            device_path.display(),
                            connector.connector_name,
                            connector.connector_path.display()
                        );
                        return Some(i2c);
                    }

                    debug!(
                        "no drm connector mapping found for {} at {}; falling back to raw edid probe",
                        device_path.display(),
                        i2c_sysfs_path.display()
                    );
                }
            }

            if i2c.read_edid(0, &mut [0u8; 0x80]).is_err() {
                continue;
            }

            return Some(i2c);
        }

        None
    }
}
