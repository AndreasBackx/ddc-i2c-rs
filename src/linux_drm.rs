use std::collections::HashMap;
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use log::{debug, trace, warn};

const DRM_CLASS_PATH: &str = "/sys/class/drm";

#[derive(Clone, Debug)]
pub(crate) struct ConnectorEdid {
    pub(crate) connector_name: String,
    pub(crate) connector_path: PathBuf,
    pub(crate) edid: Vec<u8>,
}

pub(crate) fn scan_connector_edids() -> io::Result<HashMap<PathBuf, ConnectorEdid>> {
    trace!("scanning {} for drm connector EDIDs", DRM_CLASS_PATH);

    let mut connectors = HashMap::new();
    for entry in fs::read_dir(DRM_CLASS_PATH)? {
        let entry = match entry {
            Ok(entry) => entry,
            Err(err) => {
                debug!("failed to read drm class entry: {}", err);
                continue;
            },
        };

        let connector_name = entry.file_name().to_string_lossy().into_owned();
        if !connector_name.starts_with("card") || !connector_name.contains('-') {
            continue;
        }

        let connector_path = match fs::canonicalize(entry.path()) {
            Ok(path) => path,
            Err(err) => {
                debug!(
                    "failed to canonicalize drm connector '{}' at {}: {}",
                    connector_name,
                    entry.path().display(),
                    err
                );
                continue;
            },
        };

        let ddc_target = connector_path.join("ddc");
        if !ddc_target.exists() {
            trace!("skipping drm connector '{}' without ddc symlink", connector_name);
            continue;
        }

        let edid_path = connector_path.join("edid");
        let edid = match fs::read(&edid_path) {
            Ok(edid) if !edid.is_empty() => edid,
            Ok(_) => {
                debug!(
                    "drm connector '{}' has empty EDID at {}",
                    connector_name,
                    edid_path.display()
                );
                continue;
            },
            Err(err) => {
                debug!(
                    "failed to read drm EDID for connector '{}' at {}: {}",
                    connector_name,
                    edid_path.display(),
                    err
                );
                continue;
            },
        };

        let direct_ddc_path = match fs::canonicalize(&ddc_target) {
            Ok(path) => path,
            Err(err) => {
                debug!(
                    "failed to resolve ddc symlink for drm connector '{}' at {}: {}",
                    connector_name,
                    ddc_target.display(),
                    err
                );
                continue;
            },
        };

        trace!(
            "mapped drm connector '{}' ({}) to direct ddc path {}",
            connector_name,
            connector_path.display(),
            direct_ddc_path.display()
        );

        if connectors
            .insert(
                direct_ddc_path.clone(),
                ConnectorEdid {
                    connector_name,
                    connector_path,
                    edid,
                },
            )
            .is_some()
        {
            warn!(
                "multiple drm connectors mapped to the same i2c path {}; using the last one discovered",
                direct_ddc_path.display()
            );
        }
    }

    Ok(connectors)
}

pub(crate) fn canonical_i2c_sysfs_path(device_path: &Path) -> io::Result<PathBuf> {
    let device_name = device_path
        .file_name()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "i2c device path has no file name"))?;
    let sysfs_path = Path::new("/sys/class/i2c-dev").join(device_name).join("device");
    fs::canonicalize(sysfs_path)
}

pub(crate) fn match_connector<'a>(
    connectors: &'a HashMap<PathBuf, ConnectorEdid>,
    i2c_sysfs_path: &Path,
) -> Option<&'a ConnectorEdid> {
    if let Some(connector) = connectors.get(i2c_sysfs_path) {
        return Some(connector);
    }

    connectors
        .values()
        .find(|connector| i2c_sysfs_path.starts_with(&connector.connector_path))
}
