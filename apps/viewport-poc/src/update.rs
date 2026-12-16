//! Update check (release round D3): prompt-only, never downloads.
//!
//! On startup (throttled to once a day, toggleable) and on manual
//! request the app asks the GitHub releases API for the latest
//! release of `yandongqiang/section-properties` and, if it is newer
//! than the running version, shows a non-modal banner linking to the
//! release page.  Nothing is downloaded or installed automatically
//! (yan decision for D3); the user decides on the download page.
//!
//! Privacy: the only network traffic is that one GET to
//! `api.github.com` with a plain `User-Agent: Apus/<version>` header.
//! No telemetry, no identifiers, no project data.
//!
//! The HTTP client is `ureq` with rustls only (no gzip / cookies /
//! JSON features — the body is parsed with the already-present
//! `serde_json`), chosen over reqwest because it is blocking (no
//! async runtime) and small.  The fetch runs on a background thread
//! with a 5 s global timeout and fails silently for automatic checks.

use std::cmp::Ordering;
use std::time::Duration;

use serde::{Deserialize, Serialize};

/// GitHub API endpoint for the latest published release.
pub const LATEST_RELEASE_URL: &str =
    "https://api.github.com/repos/yandongqiang/section-properties/releases/latest";

/// Automatic checks run at most once per this many seconds (24 h).
pub const AUTO_CHECK_INTERVAL_SECS: i64 = 24 * 60 * 60;

/// Global timeout for the release fetch (DNS + TLS + body).
pub const FETCH_TIMEOUT: Duration = Duration::from_secs(5);

/// A parsed semantic version (`v` prefix and build metadata dropped).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Version {
    pub major: u64,
    pub minor: u64,
    pub patch: u64,
    /// Dot-separated pre-release identifiers, empty for a release.
    pub pre: Vec<String>,
}

impl Version {
    /// Parse `v1.2.3`, `1.2.3`, `1.2`, `1.2.3-beta.1`, `1.2.3+build`.
    /// Returns `None` for anything else (empty, non-numeric core, …).
    pub fn parse(raw: &str) -> Option<Self> {
        let s = raw.trim().strip_prefix(['v', 'V']).unwrap_or(raw.trim());
        let s = s.split('+').next()?;
        let (core, pre) = match s.split_once('-') {
            Some((core, pre)) => (core, Some(pre)),
            None => (s, None),
        };
        let mut parts = core.split('.');
        let major: u64 = parts.next()?.parse().ok()?;
        let minor: u64 = parts.next().unwrap_or("0").parse().ok()?;
        let patch: u64 = parts.next().unwrap_or("0").parse().ok()?;
        if parts.next().is_some() {
            return None;
        }
        let pre: Vec<String> = match pre {
            None => Vec::new(),
            Some("") => return None,
            Some(pre) => pre.split('.').map(str::to_string).collect(),
        };
        if pre.iter().any(|p| p.is_empty()) {
            return None;
        }
        Some(Self {
            major,
            minor,
            patch,
            pre,
        })
    }

    /// The version of the running binary (workspace version).
    pub fn current() -> Self {
        Self::parse(env!("CARGO_PKG_VERSION")).expect("workspace version is semver")
    }

    /// `1.2.3` / `1.2.3-beta.1` (no `v` prefix).
    pub fn to_string_plain(&self) -> String {
        let core = format!("{}.{}.{}", self.major, self.minor, self.patch);
        if self.pre.is_empty() {
            core
        } else {
            format!("{core}-{}", self.pre.join("."))
        }
    }
}

impl Ord for Version {
    fn cmp(&self, other: &Self) -> Ordering {
        let core =
            (self.major, self.minor, self.patch).cmp(&(other.major, other.minor, other.patch));
        if core != Ordering::Equal {
            return core;
        }
        // A release outranks any of its pre-releases (semver §11).
        match (self.pre.is_empty(), other.pre.is_empty()) {
            (true, true) => Ordering::Equal,
            (true, false) => Ordering::Greater,
            (false, true) => Ordering::Less,
            (false, false) => {
                for (a, b) in self.pre.iter().zip(other.pre.iter()) {
                    let ord = match (a.parse::<u64>(), b.parse::<u64>()) {
                        (Ok(x), Ok(y)) => x.cmp(&y),
                        // Numeric identifiers rank below alphanumeric.
                        (Ok(_), Err(_)) => Ordering::Less,
                        (Err(_), Ok(_)) => Ordering::Greater,
                        (Err(_), Err(_)) => a.cmp(b),
                    };
                    if ord != Ordering::Equal {
                        return ord;
                    }
                }
                self.pre.len().cmp(&other.pre.len())
            }
        }
    }
}

impl PartialOrd for Version {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// The latest published release, as far as the prompt needs it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReleaseInfo {
    pub version: Version,
    /// Raw tag, e.g. `v0.5.0`.
    pub tag: String,
    /// Release title, e.g. `雨燕 Apus v0.5.0` (may be empty).
    pub name: String,
    /// Release page to open in the browser.
    pub url: String,
}

/// Parse a GitHub `releases/latest` payload.  Only `tag_name`,
/// `name` and `html_url` are read; everything else is ignored, so
/// API additions never break the check.
pub fn parse_release_json(body: &str) -> Result<ReleaseInfo, String> {
    let value: serde_json::Value =
        serde_json::from_str(body).map_err(|e| format!("invalid release JSON: {e}"))?;
    let tag = value
        .get("tag_name")
        .and_then(|v| v.as_str())
        .ok_or("release payload has no tag_name")?
        .to_string();
    let version = Version::parse(&tag).ok_or_else(|| format!("unparseable release tag: {tag}"))?;
    let url = value
        .get("html_url")
        .and_then(|v| v.as_str())
        .filter(|u| u.starts_with("https://"))
        .ok_or("release payload has no https html_url")?
        .to_string();
    let name = value
        .get("name")
        .and_then(|v| v.as_str())
        .unwrap_or_default()
        .to_string();
    Ok(ReleaseInfo {
        version,
        tag,
        name,
        url,
    })
}

/// Fetch the latest release from GitHub (blocking; call off-thread).
pub fn fetch_latest() -> Result<ReleaseInfo, String> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(FETCH_TIMEOUT))
        .build()
        .into();
    let mut response = agent
        .get(LATEST_RELEASE_URL)
        .header(
            "User-Agent",
            &format!("Apus/{} (update check)", env!("CARGO_PKG_VERSION")),
        )
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| e.to_string())?;
    let body = response
        .body_mut()
        .read_to_string()
        .map_err(|e| e.to_string())?;
    parse_release_json(&body)
}

/// Persisted update-check preferences (additive settings field).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UpdatePrefs {
    /// Automatic check on startup (default on).
    #[serde(default = "default_enabled")]
    pub enabled: bool,
    /// Unix time of the last completed check attempt (auto or manual).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_check_unix: Option<i64>,
    /// Version the user chose to skip (`1.2.3`, no `v`); that exact
    /// version no longer prompts automatically.  Manual checks still
    /// report it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skipped_version: Option<String>,
}

fn default_enabled() -> bool {
    true
}

impl Default for UpdatePrefs {
    fn default() -> Self {
        Self {
            enabled: true,
            last_check_unix: None,
            skipped_version: None,
        }
    }
}

impl UpdatePrefs {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// Whether an automatic check may run now: enabled and the daily
/// throttle has elapsed (a future timestamp — clock moved back —
/// also waits, rather than checking every launch).
pub fn should_auto_check(prefs: &UpdatePrefs, now_unix: i64) -> bool {
    if !prefs.enabled {
        return false;
    }
    match prefs.last_check_unix {
        None => true,
        Some(last) => now_unix.saturating_sub(last) >= AUTO_CHECK_INTERVAL_SECS,
    }
}

/// Whether `info` should raise the automatic prompt: strictly newer
/// than the running version and not the skipped one.
pub fn should_prompt(info: &ReleaseInfo, current: &Version, prefs: &UpdatePrefs) -> bool {
    info.version > *current
        && prefs.skipped_version.as_deref() != Some(info.version.to_string_plain().as_str())
}

/// Current Unix time in seconds (0 if the clock is before the epoch).
pub fn now_unix() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(s: &str) -> Version {
        Version::parse(s).unwrap()
    }

    #[test]
    fn version_parse_and_compare() {
        assert_eq!(v("v0.5.0"), v("0.5.0"));
        assert_eq!(v("1.2"), v("1.2.0"));
        assert_eq!(v("1.2.3+build.9"), v("1.2.3"));
        assert!(v("0.5.1") > v("0.5.0"));
        assert!(v("0.6.0") > v("0.5.9"));
        assert!(v("1.0.0") > v("0.99.99"));
        assert!(v("1.0.0") > v("1.0.0-rc.1"));
        assert!(v("1.0.0-rc.2") > v("1.0.0-rc.1"));
        assert!(v("1.0.0-rc.10") > v("1.0.0-rc.2"));
        assert!(v("1.0.0-alpha") < v("1.0.0-alpha.1"));
        assert!(v("1.0.0-1") < v("1.0.0-alpha"));
        assert_eq!(v("v0.5.0").to_string_plain(), "0.5.0");
        assert_eq!(v("1.0.0-rc.1").to_string_plain(), "1.0.0-rc.1");
        for bad in ["", "v", "x.y.z", "1.2.3.4", "1..2", "-1.2.3", "1.2.3-"] {
            assert!(Version::parse(bad).is_none(), "{bad}");
        }
        // The running version parses and matches the workspace bump.
        assert_eq!(
            Version::current().to_string_plain(),
            env!("CARGO_PKG_VERSION")
        );
    }

    #[test]
    fn release_payload_fixture() {
        // Shape of the real v0.5.0 payload (trimmed to relevant keys,
        // plus representative extras the parser must ignore).
        let body = r#"{
            "tag_name": "v0.5.0",
            "name": "雨燕 Apus v0.5.0",
            "html_url": "https://github.com/yandongqiang/section-properties/releases/tag/v0.5.0",
            "draft": false,
            "prerelease": false,
            "published_at": "2026-12-16T01:07:44Z",
            "assets": [{"name": "Apus-v0.5.0-windows-x64.zip", "size": 13621647}]
        }"#;
        let info = parse_release_json(body).unwrap();
        assert_eq!(info.version, v("0.5.0"));
        assert_eq!(info.tag, "v0.5.0");
        assert_eq!(info.name, "雨燕 Apus v0.5.0");
        assert!(info.url.ends_with("/releases/tag/v0.5.0"));
        // Not newer than itself → no prompt.
        assert!(!should_prompt(&info, &v("0.5.0"), &UpdatePrefs::default()));
        assert!(should_prompt(&info, &v("0.4.9"), &UpdatePrefs::default()));

        for bad in [
            "not json",
            "{}",
            r#"{"tag_name": "nightly", "html_url": "https://example.com"}"#,
            r#"{"tag_name": "v9.9.9", "html_url": "http://example.com"}"#,
            r#"{"tag_name": "v9.9.9"}"#,
        ] {
            assert!(parse_release_json(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn throttle_and_skip_logic() {
        let now = 1_800_000_000;
        let mut prefs = UpdatePrefs::default();
        assert!(should_auto_check(&prefs, now));
        prefs.last_check_unix = Some(now - AUTO_CHECK_INTERVAL_SECS + 1);
        assert!(!should_auto_check(&prefs, now));
        prefs.last_check_unix = Some(now - AUTO_CHECK_INTERVAL_SECS);
        assert!(should_auto_check(&prefs, now));
        // Clock moved backwards: wait rather than check every launch.
        prefs.last_check_unix = Some(now + 3600);
        assert!(!should_auto_check(&prefs, now));
        prefs.enabled = false;
        prefs.last_check_unix = None;
        assert!(!should_auto_check(&prefs, now));

        let info = ReleaseInfo {
            version: v("0.6.0"),
            tag: "v0.6.0".into(),
            name: String::new(),
            url: "https://example.com".into(),
        };
        let mut prefs = UpdatePrefs::default();
        assert!(should_prompt(&info, &v("0.5.0"), &prefs));
        prefs.skipped_version = Some("0.6.0".into());
        assert!(!should_prompt(&info, &v("0.5.0"), &prefs));
        // A later release prompts again despite the skip.
        let later = ReleaseInfo {
            version: v("0.6.1"),
            ..info.clone()
        };
        assert!(should_prompt(&later, &v("0.5.0"), &prefs));
    }

    #[test]
    fn prefs_default_and_roundtrip() {
        let prefs = UpdatePrefs::default();
        assert!(prefs.enabled && prefs.is_default());
        // Default prefs serialise to just the enabled flag, and an
        // empty object (older settings) deserialises to defaults.
        let back: UpdatePrefs = serde_json::from_str("{}").unwrap();
        assert_eq!(back, prefs);
        let custom = UpdatePrefs {
            enabled: false,
            last_check_unix: Some(42),
            skipped_version: Some("0.6.0".into()),
        };
        let text = serde_json::to_string(&custom).unwrap();
        assert_eq!(serde_json::from_str::<UpdatePrefs>(&text).unwrap(), custom);
    }
}
