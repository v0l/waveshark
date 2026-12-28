//! What the newest published release is, and whether this build is behind it.
//!
//! The releases the build workflow publishes are the only statement of what
//! the current version is: the crate version in a running binary says what it
//! was built from, not what is available. GitHub answers that in one request
//! (`/releases/latest`, which skips drafts and pre-releases), so the check is
//! a single unauthenticated GET and a version comparison.
//!
//! The check itself replaces nothing. What it can do is fetch the installer
//! this platform uses and hand it to the system: an installer knows how to
//! replace a running program and a program does not know how to replace
//! itself, least of all on Windows, where the file is locked while it runs.

use common::time::Duration;
use parking_lot::RwLock;
use serde::Deserialize;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};

const LATEST: &str = "https://api.github.com/repos/v0l/waveshark/releases/latest";

/// What this binary was built as.
pub fn running() -> &'static str {
    env!("CARGO_PKG_VERSION")
}

pub fn features() -> Vec<&'static str> {
    crate::build::Feature::built_all().map(|f| f.name()).collect()
}

/// A published release, reduced to what an operator has to decide with.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Release {
    /// The tag with any leading `v` removed, so it compares with [`running`].
    pub version: String,
    pub tag: String,
    /// The release page, which is where a person goes.
    pub page: String,
    /// What this platform installs from, when the release carries it. Absent
    /// for a platform the workflow does not build, and for a release whose
    /// assets are still uploading.
    pub asset: Option<Asset>,
    /// ISO 8601, as GitHub gives it. Shown, not parsed.
    pub published: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Asset {
    pub name: String,
    pub url: String,
    pub bytes: u64,
    pub kind: Kind,
}

/// Whether the system can install the asset or the operator has to unpack it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A .msi, .dmg, .deb or .rpm: handing it to the desktop starts an
    /// install.
    Installer,
    /// The binary itself, or the zip the Windows one is published in with
    /// the libraries it will not start without. Saved, not installed.
    Binary,
}

/// Where the check has got to. `Newer` is the only state that asks anything
/// of the operator.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub enum State {
    /// Not asked yet.
    #[default]
    Unchecked,
    Checking,
    /// The newest release is this one, or older than it.
    Current(Release),
    Newer(Release),
    Failed(String),
}

static STATE: RwLock<State> = RwLock::new(State::Unchecked);
static BUSY: AtomicBool = AtomicBool::new(false);
static ASKED: AtomicBool = AtomicBool::new(false);

pub fn state() -> State {
    STATE.read().clone()
}

/// Ask once per run. Called at startup; repeated calls do nothing, so a pane
/// may call it while drawing.
pub fn check() {
    if ASKED.swap(true, Ordering::AcqRel) {
        return;
    }
    check_now();
}

/// Ask again whatever the last answer was. This is the button.
pub fn check_now() {
    if BUSY.swap(true, Ordering::AcqRel) {
        return;
    }
    ASKED.store(true, Ordering::Release);
    *STATE.write() = State::Checking;
    crate::task::spawner().spawn(async {
        let outcome = fetch().await;
        *STATE.write() = match outcome {
            Ok(r) if is_newer(&r.version, running()) => {
                tracing::info!(latest = %r.version, running = running(), "a newer release exists");
                State::Newer(r)
            }
            Ok(r) => State::Current(r),
            Err(e) => {
                tracing::warn!("release check failed: {e}");
                State::Failed(e)
            }
        };
        BUSY.store(false, Ordering::Release);
    });
}

/// How far the download of an installer has got. Separate from [`State`],
/// which says what the release is: an operator can ask for the installer and
/// then press check again while it comes down.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
#[cfg_attr(not(feature = "update"), allow(dead_code))]
pub enum Install {
    #[default]
    Idle,
    /// Bytes so far, and the size the release said, which is what draws a bar.
    Fetching {
        got: u64,
        total: u64,
    },
    /// Downloaded and handed to the desktop. WaveShark has to close for the
    /// installer to replace it, so the pane that sees this closes the window.
    Launched(PathBuf),
    Failed(String),
}

static INSTALL: RwLock<Install> = RwLock::new(Install::Idle);

#[cfg(feature = "update")]
mod install;
#[cfg(not(feature = "update"))]
#[path = "update/install_off.rs"]
mod install;

pub use install::install;

pub fn install_state() -> Install {
    INSTALL.read().clone()
}

async fn fetch() -> Result<Release, String> {
    // GitHub rejects a request with no agent, which is one of the reasons
    // every client here is built the same way.
    let http = httpc::client(Duration::from_secs(10)).map_err(|e| e.to_string())?;
    let body = http
        .get(LATEST)
        .header("Accept", "application/vnd.github+json")
        .send()
        .await
        .map_err(|e| e.to_string())?
        .error_for_status()
        .map_err(|e| e.to_string())?
        .text()
        .await
        .map_err(|e| e.to_string())?;
    parse(&body)
}

#[derive(Deserialize)]
struct Json {
    tag_name: String,
    #[serde(default)]
    html_url: String,
    #[serde(default)]
    published_at: String,
    #[serde(default)]
    assets: Vec<JsonAsset>,
}

#[derive(Deserialize)]
struct JsonAsset {
    name: String,
    browser_download_url: String,
    #[serde(default)]
    size: u64,
}

fn parse(body: &str) -> Result<Release, String> {
    let j: Json = serde_json::from_str(body).map_err(|e| e.to_string())?;
    let version = j.tag_name.trim_start_matches('v').to_string();
    if version.is_empty() {
        return Err("the release has no tag".into());
    }
    let asset = pick(&j.assets, &version);
    Ok(Release { version, tag: j.tag_name, page: j.html_url, asset, published: j.published_at })
}

/// The one asset of a release this build installs from.
///
/// Every name is `waveshark-<version>-<platform><suffix>`, the version being
/// the release's own tag without its `v`, and the whole name is matched
/// rather than its start, because `waveshark-0.3.0-linux-x86_64` is a prefix
/// of `waveshark-0.3.0-linux-arm64`'s neighbours in the list and of every
/// package built from it.
///
/// The first suffix this platform can use wins, so an installer is preferred
/// to the bare binary.
fn pick(assets: &[JsonAsset], version: &str) -> Option<Asset> {
    let stem = format!("waveshark-{version}-{}", platform());
    wanted().into_iter().find_map(|(suffix, kind)| {
        let name = format!("{stem}{suffix}");
        let a = assets.iter().find(|a| a.name == name)?;
        Some(Asset {
            name: a.name.clone(),
            url: a.browser_download_url.clone(),
            bytes: a.size,
            kind,
        })
    })
}

/// The suffixes this platform can install from, best first. The last is
/// always the bare binary, which every release carries; on Windows that is
/// the zip, because the `.exe` alone will not start without the two DLLs
/// published inside it.
fn wanted() -> Vec<(&'static str, Kind)> {
    if cfg!(target_os = "windows") {
        vec![(".msi", Kind::Installer), (".zip", Kind::Binary)]
    } else if cfg!(target_os = "macos") {
        vec![(".dmg", Kind::Installer), ("", Kind::Binary)]
    } else {
        let mut v = Vec::new();
        // Which package a Linux machine can install is not a compile-time
        // answer: one binary runs on both families, so ask the machine.
        match family() {
            Family::Debian => v.push((".deb", Kind::Installer)),
            Family::Redhat => v.push((".rpm", Kind::Installer)),
            Family::Other => {}
        }
        v.push(("", Kind::Binary));
        v
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Family {
    Debian,
    Redhat,
    Other,
}

/// Which packaging family this machine uses, read from `/etc/os-release`.
///
/// `ID_LIKE` as well as `ID`, because a derivative names its parent there and
/// there are far more derivatives than parents. Anything else is `Other`,
/// which offers the archive rather than a package that would not install.
fn family() -> Family {
    let Ok(text) = std::fs::read_to_string("/etc/os-release") else {
        return Family::Other;
    };
    let ids = text
        .lines()
        .filter_map(|l| l.split_once('='))
        .filter(|(k, _)| *k == "ID" || *k == "ID_LIKE")
        .flat_map(|(_, v)| v.trim_matches('"').split_whitespace())
        .collect::<Vec<_>>();
    if ids.iter().any(|id| matches!(*id, "debian" | "ubuntu" | "raspbian")) {
        Family::Debian
    } else if ids.iter().any(|id| matches!(*id, "rhel" | "fedora" | "centos" | "suse" | "opensuse"))
    {
        Family::Redhat
    } else {
        Family::Other
    }
}

/// The name the build workflow gives this platform's assets, which is what
/// picks them out of the release.
pub fn platform() -> &'static str {
    const OS: &str = if cfg!(target_arch = "wasm32") {
        "web"
    } else if cfg!(target_os = "windows") {
        "windows"
    } else if cfg!(target_os = "macos") {
        "macos"
    } else {
        "linux"
    };
    const ARCH: &str = if cfg!(target_arch = "aarch64") { "arm64" } else { "x86_64" };
    // Two consts rather than a format!: the answer is fixed at compile time
    // and callers want a &'static str.
    match (OS, ARCH) {
        ("web", _) => "web",
        ("windows", "arm64") => "windows-arm64",
        ("windows", _) => "windows-x86_64",
        ("macos", "arm64") => "macos-arm64",
        ("macos", _) => "macos-x86_64",
        (_, "arm64") => "linux-arm64",
        _ => "linux-x86_64",
    }
}

/// Whether `latest` is a later version than `current`.
///
/// Dotted numbers compared left to right, with a missing component read as
/// zero so `0.2` and `0.2.0` are the same release. A suffix after `-` marks a
/// pre-release, which sorts below the plain version it names: `0.2.0-rc1` is
/// not an upgrade from `0.2.0`. Anything that will not parse is treated as
/// not newer, because offering an upgrade to a version that cannot be read is
/// worse than saying nothing.
fn is_newer(latest: &str, current: &str) -> bool {
    let (l, lpre) = split(latest);
    let (c, cpre) = split(current);
    for i in 0..l.len().max(c.len()) {
        let a = l.get(i).copied().unwrap_or(0);
        let b = c.get(i).copied().unwrap_or(0);
        if a != b {
            return a > b;
        }
    }
    // Same numbers: a release beats the pre-releases that led to it.
    cpre.is_some() && lpre.is_none()
}

fn split(v: &str) -> (Vec<u64>, Option<&str>) {
    let v = v.trim().trim_start_matches('v');
    let (nums, pre) = match v.split_once(['-', '+']) {
        Some((n, p)) => (n, Some(p)),
        None => (v, None),
    };
    let nums = nums.split('.').map(|p| p.trim().parse::<u64>().unwrap_or(0)).collect();
    (nums, pre)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_feature_list_names_ffmpeg_only_when_it_is_built_in() {
        assert_eq!(features().contains(&"ffmpeg"), cfg!(feature = "ffmpeg"));
        assert_eq!(features().contains(&"mcp"), cfg!(feature = "mcp"));
    }

    #[test]
    fn a_later_version_is_newer() {
        assert!(is_newer("0.2.0", "0.1.0"));
        assert!(is_newer("1.0.0", "0.9.9"));
        assert!(is_newer("0.1.1", "0.1.0"));
        assert!(is_newer("v0.2.0", "0.1.0"));
    }

    #[test]
    fn the_same_version_is_not_an_upgrade() {
        assert!(!is_newer("0.1.0", "0.1.0"));
        assert!(!is_newer("0.1", "0.1.0"));
        assert!(!is_newer("0.1.0", "0.2.0"));
    }

    #[test]
    fn a_pre_release_sorts_below_the_version_it_names() {
        assert!(!is_newer("0.2.0-rc1", "0.2.0"));
        assert!(is_newer("0.2.0", "0.2.0-rc1"));
        assert!(is_newer("0.2.0-rc1", "0.1.0"));
    }

    #[test]
    fn nonsense_is_not_an_upgrade() {
        // A tag that is not a version must not offer itself as one.
        assert!(!is_newer("nightly", "0.1.0"));
    }

    /// The version every fixture in these tests is named for.
    const V: &str = "0.3.1";

    /// Every asset a release carries, so the test runs the same on whichever
    /// platform and feature set built it.
    fn every_asset() -> Vec<JsonAsset> {
        [
            "waveshark-0.3.1-linux-x86_64",
            "waveshark-0.3.1-linux-x86_64.deb",
            "waveshark-0.3.1-linux-x86_64.rpm",
            "waveshark-0.3.1-linux-arm64",
            "waveshark-0.3.1-windows-x86_64.zip",
            "waveshark-0.3.1-windows-x86_64.msi",
            "waveshark-0.3.1-macos-arm64",
            "waveshark-0.3.1-macos-arm64.dmg",
            "waveshark-0.3.1-macos-x86_64",
            "waveshark-0.3.1-macos-x86_64.dmg",
        ]
        .iter()
        .enumerate()
        .map(|(i, name)| JsonAsset {
            name: (*name).to_string(),
            browser_download_url: format!("https://example.invalid/{name}"),
            size: 100 + i as u64,
        })
        .collect()
    }

    #[test]
    fn every_platform_the_release_builds_has_an_asset_to_offer() {
        let workflow = include_str!("../../../.github/workflows/build.yml");
        let lines: Vec<&str> = workflow.lines().map(str::trim).collect();
        let built: Vec<&str> = lines
            .windows(2)
            .filter(|w| w[1].starts_with("os: "))
            .filter_map(|w| w[0].strip_prefix("- name: "))
            .collect();
        assert_eq!(built.len(), 5, "{built:?}");
        let assets = every_asset();
        for platform in built {
            let name = format!("waveshark-{V}-{platform}");
            assert!(
                assets.iter().any(|a| a.name == name || a.name.starts_with(&format!("{name}."))),
                "no asset for {platform}"
            );
        }
    }

    #[test]
    fn a_release_reads_its_tag_page_and_asset() {
        let body = r#"{
            "tag_name": "v0.3.1",
            "html_url": "https://github.com/v0l/waveshark/releases/tag/v0.3.1",
            "published_at": "2025-01-02T03:04:05Z",
            "assets": [
                {"name": "waveshark-0.3.1-linux-x86_64",
                 "browser_download_url": "https://example.invalid/l", "size": 12},
                {"name": "waveshark-0.3.1-windows-x86_64.zip",
                 "browser_download_url": "https://example.invalid/w.zip", "size": 34},
                {"name": "waveshark-0.3.1-macos-arm64",
                 "browser_download_url": "https://example.invalid/m", "size": 56},
                {"name": "waveshark-0.3.1-macos-x86_64",
                 "browser_download_url": "https://example.invalid/i", "size": 78}
            ]
        }"#;
        let r = parse(body).expect("parses");
        assert_eq!(r.version, "0.3.1");
        assert_eq!(r.tag, "v0.3.1");
        assert!(r.page.ends_with("v0.3.1"));
        let a = r.asset.expect("an asset for the platform this test runs on");
        // A release with no installers still offers the binary.
        assert_eq!(a.kind, Kind::Binary, "{}", a.name);
        assert_eq!(a.name, format!("waveshark-{V}-{}{}", platform(), binary_suffix()));
        assert!(a.bytes > 0);
    }

    fn binary_suffix() -> &'static str {
        if cfg!(target_os = "windows") { ".zip" } else { "" }
    }

    /// An asset of the release before this one must not be offered, which is
    /// what a match on the platform alone would do with two releases' files
    /// in one list.
    #[test]
    fn only_this_releases_assets_are_offered() {
        let mut assets = every_asset();
        for a in &mut assets {
            a.name = a.name.replace("0.3.1", "0.3.0");
        }
        assert!(pick(&assets, V).is_none());
    }

    #[test]
    fn an_installer_is_preferred_to_the_binary() {
        let a = pick(&every_asset(), V).expect("an asset for this platform");
        // Every platform the workflow builds an installer for gets it; a
        // Linux machine of neither packaging family gets the binary.
        let installed = cfg!(target_os = "windows")
            || cfg!(target_os = "macos")
            || (cfg!(target_os = "linux") && family() != Family::Other);
        let expected = if installed { Kind::Installer } else { Kind::Binary };
        assert_eq!(a.kind, expected, "{}", a.name);
        assert!(a.name.starts_with(&format!("waveshark-{V}-{}", platform())), "{}", a.name);
    }

    #[test]
    fn another_platforms_asset_is_never_offered() {
        // The names share a prefix, so a match on the start of the name would
        // pick whichever GitHub listed first.
        let chosen = pick(&every_asset(), V).expect("an asset");
        let rest = chosen.name.trim_start_matches(&format!("waveshark-{V}-{}", platform()));
        assert!(rest.is_empty() || rest.starts_with('.'), "{}", chosen.name);
    }

    #[test]
    fn a_release_carrying_only_the_other_platforms_offers_nothing() {
        let assets = vec![JsonAsset {
            name: "waveshark-0.3.1-solaris-sparc".into(),
            browser_download_url: "https://example.invalid/s".into(),
            size: 1,
        }];
        assert!(pick(&assets, V).is_none());
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn the_packaging_family_is_read_from_os_release() {
        // Whatever this machine is, the answer has to be one of the three and
        // has to agree with what is offered.
        let f = family();
        let wants_deb = wanted().iter().any(|(s, _)| *s == ".deb");
        let wants_rpm = wanted().iter().any(|(s, _)| *s == ".rpm");
        match f {
            Family::Debian => assert!(wants_deb && !wants_rpm),
            Family::Redhat => assert!(wants_rpm && !wants_deb),
            Family::Other => assert!(!wants_deb && !wants_rpm),
        }
        // The binary is always the last resort.
        assert_eq!(wanted().last().map(|(s, _)| *s), Some(""));
    }

    #[test]
    fn a_release_without_this_platform_still_reads() {
        let body = r#"{"tag_name": "v9.0.0", "html_url": "", "published_at": "",
                       "assets": [{"name": "waveshark-9.0.0-solaris-sparc",
                                   "browser_download_url": "https://example.invalid/s", "size": 1}]}"#;
        let r = parse(body).expect("parses");
        assert_eq!(r.version, "9.0.0");
        assert!(r.asset.is_none());
    }

    #[test]
    fn a_body_that_is_not_a_release_is_an_error() {
        // A rate-limited API answers 403 with a message object, and that must
        // not read as a version.
        assert!(parse(r#"{"message": "API rate limit exceeded"}"#).is_err());
        assert!(parse("not json").is_err());
    }
}
