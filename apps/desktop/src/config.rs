//! Local, non-secret application settings and strict command-line parsing.
use crate::{Error, Result};
use mocap_calibration::profile::CameraConfiguration;
pub use mocap_calibration::profile::VrSource;
use mocap_privacy_policy::{AddressClass, classify};
use mocap_transport_mistlib::MistlibConfig;
use serde::{Deserialize, Serialize};
use std::{net::SocketAddr, path::PathBuf};
static SAVE_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Persisted configuration contains settings only; pairing keys are server-owned.
#[derive(Clone, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    /// Process-only synthetic input mode, never restored from configuration.
    #[serde(skip)]
    pub demo: bool,
    /// Process-only demo without generated VR input.
    #[serde(skip)]
    pub demo_no_vr: bool,
    /// Last height supplied for experimental body calibration.
    pub body_height_m: Option<f64>,
    pub data_dir: PathBuf,
    pub pwa_url: String,
    pub mistlib: MistlibConfig,
    pub admin_port: u16,
    pub osc_receive_port: u16,
    pub oscquery_port: u16,
    pub admin_ui_dir: Option<PathBuf>,
    pub output_rate_hz: u16,
    pub osc_mode: OscMode,
    pub vr_source: VrSource,
    pub steamvr_driver_port: u16,
    pub steamvr_app_port: u16,
    pub vmc_enabled: bool,
    pub vmc_target: SocketAddr,
    pub vmc_idle_unseen: bool,
    pub manual_target: Option<SocketAddr>,
    pub ort_dylib: Option<PathBuf>,
    pub model_manifest: Option<PathBuf>,
    /// Fetch pinned setup assets on a separate worker when USB inference is unavailable.
    pub auto_download_models: bool,
    /// Explicit geometry metadata missing from the capture/wire contracts.
    pub camera_configurations: Vec<CameraConfiguration>,
}

/// Standalone destinations require an explicit, private address approval.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum OscMode {
    #[default]
    Pcvr,
    Standalone {
        approved_address: SocketAddr,
    },
}

impl Default for Config {
    fn default() -> Self {
        Self {
            demo: false,
            demo_no_vr: false,
            body_height_m: None,
            data_dir: default_data_dir(),
            pwa_url: "https://tik-choco.github.io/tc-mocap/".into(),
            mistlib: MistlibConfig::default(),
            admin_port: 8787,
            osc_receive_port: 0,
            oscquery_port: 0,
            admin_ui_dir: None,
            output_rate_hz: 60,
            osc_mode: OscMode::Pcvr,
            vr_source: VrSource::default(),
            steamvr_driver_port: mocap_steamvr_link::DEFAULT_DRIVER_PORT,
            steamvr_app_port: mocap_steamvr_link::DEFAULT_APP_PORT,
            vmc_enabled: false,
            vmc_target: SocketAddr::from(([127, 0, 0, 1], 39539)),
            vmc_idle_unseen: false,
            manual_target: None,
            ort_dylib: None,
            model_manifest: None,
            auto_download_models: true,
            camera_configurations: Vec::new(),
        }
    }
}
fn default_data_dir() -> PathBuf {
    std::env::var_os("LOCALAPPDATA")
        .map_or_else(|| PathBuf::from("data"), PathBuf::from)
        .join("tc-mocap")
}
impl Config {
    /// Validate scopes before creating sockets or local private stores.
    pub fn validate(&self) -> Result<()> {
        if self.demo_no_vr && !self.demo {
            return Err(Error::Config("--demo-no-vr requires --demo"));
        }
        if self
            .body_height_m
            .is_some_and(|h| !h.is_finite() || !(0.9..=2.3).contains(&h))
        {
            return Err(Error::Config("invalid body height"));
        }
        let public = mocap_link::PcIdentity::generate()
            .map_err(|_| Error::Config("identity validation failed"))?
            .0
            .public_key();
        mocap_link::Invite::new(
            mocap_link::SignalingSecret::from_bytes([0; 32]),
            "validate".into(),
            public,
            1,
        )
        .and_then(|invite| invite.to_url(&self.pwa_url))
        .map_err(|_| Error::Config("invalid PWA HTTPS URL"))?;
        self.mistlib
            .validate_policy()
            .map_err(|_| Error::Config("invalid mistlib policy"))?;
        if ![60, 90].contains(&self.output_rate_hz) {
            return Err(Error::Config("invalid output rate"));
        }
        if self.steamvr_driver_port == 0 || self.steamvr_driver_port == self.steamvr_app_port {
            return Err(Error::Config("invalid SteamVR UDP ports"));
        }
        crate::vmc::Settings::from(self).validate()?;
        match self.osc_mode {
            OscMode::Pcvr => {
                if self
                    .manual_target
                    .is_some_and(|a| !a.ip().is_loopback() || a.port() == 0)
                {
                    return Err(Error::Config("PCVR target must be loopback"));
                }
            }
            OscMode::Standalone { approved_address } => {
                if !matches!(
                    classify(approved_address.ip()),
                    AddressClass::PrivateLan | AddressClass::UniqueLocalV6
                ) || approved_address.port() == 0
                {
                    return Err(Error::Config("Quest approval must be private LAN"));
                }
                if self.manual_target.is_some_and(|a| a != approved_address) {
                    return Err(Error::Config("manual target differs from approved Quest"));
                }
            }
        }
        if self.ort_dylib.is_some() != self.model_manifest.is_some() {
            return Err(Error::Config(
                "ORT library and manifest must be supplied together",
            ));
        }
        Ok(())
    }
    /// Save a non-secret configuration file in the chosen data directory.
    pub fn save(&self) -> Result<()> {
        let _guard = SAVE_LOCK.lock().map_err(|_| Error::Stopped)?;
        self.save_inner()
    }
    /// Preserve output controls when an older admin snapshot saves another setting.
    pub(crate) fn save_preserving_output(&self) -> Result<()> {
        let _guard = SAVE_LOCK.lock().map_err(|_| Error::Stopped)?;
        let mut next = self.clone();
        let path = self.data_dir.join("config.json");
        if !self.demo && path.exists() {
            let saved = migrate_config(&std::fs::read(path)?)?;
            next.vmc_enabled = saved.vmc_enabled;
            next.vmc_target = saved.vmc_target;
            next.vmc_idle_unseen = saved.vmc_idle_unseen;
            next.vr_source = saved.vr_source;
        }
        next.save_inner()
    }
    pub(crate) fn save_vr_source(&self, source: VrSource) -> Result<()> {
        let _guard = SAVE_LOCK.lock().map_err(|_| Error::Stopped)?;
        let path = self.data_dir.join("config.json");
        let mut next = match std::fs::read(&path) {
            Ok(bytes) => migrate_config(&bytes)?,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => self.clone(),
            Err(e) => return Err(e.into()),
        };
        next.data_dir.clone_from(&self.data_dir);
        next.vr_source = source;
        // In demo this path is already isolated from the normal configuration.
        std::fs::create_dir_all(&self.data_dir)?;
        let bytes = serde_json::to_vec_pretty(&next)?;
        let temporary = path.with_extension("json.tmp");
        let result =
            std::fs::write(&temporary, bytes).and_then(|()| std::fs::rename(&temporary, path));
        if result.is_err() {
            let _ = std::fs::remove_file(temporary);
        }
        result.map_err(Error::from)
    }
    fn save_inner(&self) -> Result<()> {
        if self.demo {
            return Ok(());
        }
        std::fs::create_dir_all(&self.data_dir)?;
        std::fs::write(
            self.data_dir.join("config.json"),
            serde_json::to_vec_pretty(self)?,
        )?;
        Ok(())
    }
}

/// Parsed CLI action; help does not require a LAN interface.
pub enum Cli {
    Help,
    Run {
        config: Box<Config>,
        print_config: bool,
        open: Option<bool>,
    },
}
/// Parse overrides over the JSON file; test overrides are never accepted here.
pub fn parse_cli(args: impl IntoIterator<Item = String>) -> Result<Cli> {
    let args: Vec<_> = args.into_iter().collect();
    if args.iter().any(|s| s == "--help" || s == "-h") {
        return Ok(Cli::Help);
    }
    let mut data = default_data_dir();
    for (i, arg) in args.iter().enumerate() {
        if arg == "--data-dir" {
            data = args
                .get(i + 1)
                .ok_or(Error::Config("missing data directory"))?
                .into();
        }
    }
    let demo = args.iter().any(|s| s == "--demo");
    let file = if demo {
        data.join("demo")
    } else {
        data.clone()
    }
    .join("config.json");
    let mut config: Config = if file.exists() {
        migrate_config(&std::fs::read(file)?)?
    } else {
        Config::default()
    };
    config.data_dir = data;
    config.demo = demo;
    config.demo_no_vr = false;
    let mut iter = args.into_iter();
    let mut print_config = false;
    let mut open = None;
    while let Some(arg) = iter.next() {
        if arg == "--demo-no-vr" {
            config.demo_no_vr = true;
            continue;
        }
        // Cargo forwards the extra separator in `cargo demo -- <options>`.
        if arg == "--demo" || (demo && arg == "--") {
            continue;
        }
        if arg == "--print-config" {
            print_config = true;
            continue;
        }
        if arg == "--vmc" || arg == "--vmc-idle-unseen" {
            if arg == "--vmc" {
                config.vmc_enabled = true;
            } else {
                config.vmc_idle_unseen = true;
            }
            continue;
        }
        if arg == "--no-vmc" {
            config.vmc_enabled = false;
            continue;
        }
        if arg == "--no-download" {
            config.auto_download_models = false;
            continue;
        }
        if arg == "--open" || arg == "--no-open" {
            open = Some(arg == "--open");
            continue;
        }
        let value = iter.next().ok_or(Error::Config("missing option value"))?;
        match arg.as_str() {
            "--data-dir" => {}
            "--admin-port" => {
                config.admin_port = value.parse().map_err(|_| Error::Config("invalid port"))?
            }
            "--osc-receive-port" => {
                config.osc_receive_port =
                    value.parse().map_err(|_| Error::Config("invalid port"))?
            }
            "--oscquery-port" => {
                config.oscquery_port = value.parse().map_err(|_| Error::Config("invalid port"))?
            }
            "--pwa-url" => config.pwa_url = value,
            "--admin-ui-dir" => config.admin_ui_dir = Some(value.into()),
            "--output-rate" => {
                config.output_rate_hz = value.parse().map_err(|_| Error::Config("invalid rate"))?
            }
            "--vmc-target" => {
                config.vmc_target = value
                    .parse()
                    .map_err(|_| Error::Config("invalid numeric VMC target"))?;
            }
            "--manual-target" => {
                config.manual_target = Some(
                    value
                        .parse()
                        .map_err(|_| Error::Config("invalid numeric target"))?,
                )
            }
            "--quest-address" => {
                config.osc_mode = OscMode::Standalone {
                    approved_address: value
                        .parse()
                        .map_err(|_| Error::Config("invalid Quest address"))?,
                }
            }
            "--ort-dylib" => config.ort_dylib = Some(value.into()),
            "--model-manifest" => config.model_manifest = Some(value.into()),
            _ => return Err(Error::Config("unknown option")),
        }
    }
    config.validate()?;
    Ok(Cli::Run {
        config: Box::new(config),
        print_config,
        open,
    })
}
/// Read legacy settings without accepting genuinely unknown keys.
fn migrate_config(bytes: &[u8]) -> Result<Config> {
    let mut value: serde_json::Value = serde_json::from_slice(bytes)?;
    if let Some(object) = value.as_object_mut() {
        for key in [
            "lan_ip",
            "https_port",
            "ca_port",
            "pwa_dist",
            "allow_loopback_lan_for_tests",
        ] {
            if object.remove(key).is_some() {
                tracing::warn!(setting = key, "retired LAN setting ignored");
            }
        }
    }
    Ok(serde_json::from_value(value)?)
}
/// CLI usage.
pub const HELP: &str = "tc-mocap [options]\n--data-dir <dir>\n--admin-port <port>\n--open / --no-open\n--no-download\n--demo\n--demo-no-vr\n--pwa-url <https-url>\n--admin-ui-dir <dir>\n--output-rate <60|90>\n--osc-receive-port <port>\n--oscquery-port <port>\n--manual-target <IP:port>\n--quest-address <IP:port>\n--vmc / --no-vmc\n--vmc-target <IP:port>\n--vmc-idle-unseen\n--ort-dylib <path>\n--model-manifest <path>\n--print-config\n--help\n";
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn downloads_default_on_and_offline_cli_disables_without_a_value() {
        let config: Config = serde_json::from_str("{}").unwrap();
        assert!(config.auto_download_models);
        let directory = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test-autodl/cli-missing-data");
        let Cli::Run {
            config,
            print_config,
            ..
        } = parse_cli([
            "--data-dir".into(),
            directory.to_string_lossy().into_owned(),
            "--no-download".into(),
            "--vmc".into(),
            "--vmc-idle-unseen".into(),
            "--vmc-target".into(),
            "127.0.0.1:39540".into(),
            "--print-config".into(),
        ])
        .unwrap()
        else {
            panic!("run expected");
        };
        assert!(!config.auto_download_models);
        assert!(config.vmc_enabled && config.vmc_idle_unseen);
        assert_eq!(config.vmc_target.port(), 39540);
        assert!(print_config);
    }
    #[test]
    fn defaults_upgrade_unknown_keys_and_urls() {
        Config::default().validate().unwrap();
        assert!(
            migrate_config(br#"{"lan_ip":"192.0.2.1","https_port":8443,"pwa_dist":"old"}"#).is_ok()
        );
        assert!(migrate_config(br#"{"typo":true}"#).is_err());
        for url in [
            "http://example.com/",
            "https://example.com/?x=1",
            "https://user@example.com/",
            "https://example.com/#x",
        ] {
            assert!(
                Config {
                    pwa_url: url.into(),
                    ..Default::default()
                }
                .validate()
                .is_err()
            );
        }
    }

    #[test]
    fn vmc_defaults_and_destination_scope_are_fail_closed() {
        let defaults: Config = serde_json::from_str("{}").unwrap();
        assert!(!defaults.vmc_enabled);
        assert!(!defaults.vmc_idle_unseen);
        assert_eq!(defaults.vmc_target.to_string(), "127.0.0.1:39539");
        for target in [
            "192.0.2.1:39539",
            "169.254.0.1:39539",
            "127.0.0.1:0",
            "[2001:db8::1]:39539",
        ] {
            let config = Config {
                vmc_target: target.parse().unwrap(),
                ..Default::default()
            };
            assert!(crate::vmc::Settings::from(&config).validate().is_err());
        }
    }

    #[test]
    fn steamvr_ports_and_source_default_for_existing_configs() {
        let mut config = migrate_config(br#"{"output_rate_hz":90}"#).unwrap();
        assert_eq!(config.vr_source, VrSource::VrchatOsc);
        assert_eq!(config.steamvr_driver_port, 39570);
        assert_eq!(config.steamvr_app_port, 39571);
        config.steamvr_app_port = config.steamvr_driver_port;
        assert!(config.validate().is_err());
        config.steamvr_app_port = 0;
        assert!(config.validate().is_ok());
        config.steamvr_driver_port = 0;
        assert!(config.validate().is_err());
    }

    #[test]
    fn saving_height_preserves_vmc_output_controls() {
        let directory =
            std::env::temp_dir().join(format!("mocap-vmc-config-test-{}", std::process::id()));
        let mut latest = Config {
            data_dir: directory.clone(),
            vmc_enabled: true,
            vmc_idle_unseen: true,
            vmc_target: "127.0.0.1:39540".parse().unwrap(),
            ..Default::default()
        };
        latest.save().unwrap();
        let stale = Config {
            data_dir: directory.clone(),
            body_height_m: Some(1.8),
            ..Default::default()
        };
        stale.save_preserving_output().unwrap();
        latest = migrate_config(&std::fs::read(directory.join("config.json")).unwrap()).unwrap();
        assert!(latest.vmc_enabled && latest.vmc_idle_unseen);
        assert_eq!(latest.vmc_target.port(), 39540);
        assert_eq!(latest.body_height_m, Some(1.8));
        std::fs::remove_dir_all(directory).unwrap();
    }
}
