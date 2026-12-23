mod link;

use std::path::{Path, PathBuf};
use std::time::Duration;

use crate::share_args::{Action, Kind};

impl Kind {
    pub const ALL: [Kind; 4] = [Kind::Configs, Kind::Packets, Kind::Devices, Kind::Captures];

    pub fn name(self) -> &'static str {
        match self {
            Kind::Configs => "configs",
            Kind::Packets => "packets",
            Kind::Devices => "devices",
            Kind::Captures => "captures",
        }
    }
}

const CONFIGS: [&str; 6] = ["session", "patch", "edits", "scanners", "channels", "agent"];

pub struct Roots {
    pub config: PathBuf,
    pub packets: PathBuf,
    pub captures: PathBuf,
    pub survey: PathBuf,
}

impl Roots {
    fn current() -> anyhow::Result<Roots> {
        let session = crate::session::Session::load();
        let none = || anyhow::anyhow!("no home folder to read from");
        let chosen = |set: &str, default: Option<PathBuf>| match set.trim() {
            "" => default,
            path => Some(PathBuf::from(path)),
        };
        Ok(Roots {
            config: common::platform::config_dir().ok_or_else(none)?,
            packets: chosen(&session.log_dir, crate::wspkt::PacketLog::default_dir())
                .ok_or_else(none)?,
            captures: crate::chain::default_capture_dir(),
            survey: chosen(&session.survey_path, crate::wspkt::PacketLog::default_survey_path())
                .ok_or_else(none)?,
        })
    }
}

#[derive(Debug)]
pub enum Content {
    File(PathBuf, u64),
    Text(String),
    Database(PathBuf, u64),
}

#[derive(Debug)]
pub struct Entry {
    pub kind: Kind,
    pub name: String,
    pub content: Content,
}

impl Entry {
    pub fn size(&self) -> u64 {
        match &self.content {
            Content::File(_, size) | Content::Database(_, size) => *size,
            Content::Text(text) => text.len() as u64,
        }
    }

    pub fn path(&self) -> Option<&Path> {
        match &self.content {
            Content::File(path, _) | Content::Database(path, _) => Some(path),
            Content::Text(_) => None,
        }
    }
}

fn is_secret(key: &str) -> bool {
    let key = key.to_ascii_lowercase();
    ["password", "token", "nsec", "psk", "secret"].iter().any(|word| key.contains(word))
        || key == "key"
        || key.ends_with("_key")
}

fn setting_name(line: &str) -> Option<&str> {
    let mut words = line.split_whitespace();
    match words.next()? {
        "set" => words.nth(1),
        _ => line.split_once('=').map(|(key, _)| key.trim().trim_start_matches('#').trim()),
    }
}

fn without_secrets(text: &str) -> String {
    text.lines()
        .filter(|line| !setting_name(line).is_some_and(is_secret))
        .map(|line| format!("{line}\n"))
        .collect()
}

fn files(dir: &Path, prefix: &str, out: &mut Vec<(String, PathBuf, u64)>) -> std::io::Result<()> {
    let entries = match std::fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e),
    };
    for entry in entries {
        let entry = entry?;
        let name = format!("{prefix}{}", entry.file_name().to_string_lossy());
        let kind = entry.file_type()?;
        if kind.is_dir() {
            files(&entry.path(), &format!("{name}/"), out)?;
        } else if kind.is_file() {
            out.push((name, entry.path(), entry.metadata()?.len()));
        }
    }
    Ok(())
}

fn folder(kind: Kind, dir: &Path, wanted: impl Fn(&str) -> bool) -> std::io::Result<Vec<Entry>> {
    let mut found = Vec::new();
    files(dir, "", &mut found)?;
    found.sort();
    Ok(found
        .into_iter()
        .filter(|(name, _, _)| wanted(name))
        .map(|(name, path, size)| Entry { kind, name, content: Content::File(path, size) })
        .collect())
}

pub fn inventory(roots: &Roots, kinds: &[Kind]) -> std::io::Result<Vec<Entry>> {
    let mut entries = Vec::new();
    for kind in Kind::ALL.into_iter().filter(|k| kinds.is_empty() || kinds.contains(k)) {
        match kind {
            Kind::Configs => {
                for name in CONFIGS {
                    let text = match std::fs::read_to_string(roots.config.join(name)) {
                        Ok(text) => without_secrets(&text),
                        Err(e) if e.kind() == std::io::ErrorKind::NotFound => continue,
                        Err(e) => return Err(e),
                    };
                    entries.push(Entry { kind, name: name.into(), content: Content::Text(text) });
                }
            }
            Kind::Packets => {
                entries.extend(folder(kind, &roots.packets, |name| name.ends_with(".wspkt"))?);
            }
            Kind::Devices => {
                let survey = &roots.survey;
                if let (Ok(meta), Some(name)) = (std::fs::metadata(survey), survey.file_name()) {
                    entries.push(Entry {
                        kind,
                        name: name.to_string_lossy().into_owned(),
                        content: Content::Database(survey.clone(), meta.len()),
                    });
                }
            }
            Kind::Captures => entries.extend(folder(kind, &roots.captures, |_| true)?),
        }
    }
    Ok(entries)
}

fn size_text(bytes: u64) -> String {
    const UNITS: [&str; 4] = ["B", "kB", "MB", "GB"];
    let mut value = bytes as f64;
    let mut unit = 0;
    while value >= 1000.0 && unit + 1 < UNITS.len() {
        value /= 1000.0;
        unit += 1;
    }
    match unit {
        0 => format!("{bytes} B"),
        _ => format!("{value:.1} {}", UNITS[unit]),
    }
}

fn listing(entries: &[Entry], json: bool) -> Vec<String> {
    if json {
        return entries
            .iter()
            .map(|e| {
                serde_json::json!({
                    "kind": e.kind.name(),
                    "name": e.name,
                    "bytes": e.size(),
                    "path": e.path(),
                })
                .to_string()
            })
            .collect();
    }
    let mut lines = Vec::new();
    for kind in Kind::ALL {
        let of_kind: Vec<&Entry> = entries.iter().filter(|e| e.kind == kind).collect();
        if of_kind.is_empty() {
            continue;
        }
        let total = of_kind.iter().map(|e| e.size()).sum();
        lines.push(format!("{}: {} files, {}", kind.name(), of_kind.len(), size_text(total)));
        lines.extend(of_kind.iter().map(|e| format!("  {:>10}  {}", size_text(e.size()), e.name)));
    }
    lines
}

pub fn run(action: Action, json: bool) -> anyhow::Result<()> {
    let _ = tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "warn,waveshark=info,sharebench=info".into()),
        )
        .with_writer(std::io::stderr)
        .try_init();
    let roots = Roots::current()?;
    let output = link::Output { json };
    let data = common::platform::data_dir()
        .ok_or_else(|| anyhow::anyhow!("no home folder to keep the pairing in"))?;
    let state = data.join("share");
    let node = |into: Option<PathBuf>| {
        let asker = link::Asker {
            output,
            inbox: into.unwrap_or_else(|| data.join("received")),
            answer: Box::new(link::stdin_says_yes),
        };
        link::open(&state, asker)
    };
    let runtime = tokio::runtime::Runtime::new()?;
    match action {
        Action::List { kinds } => {
            use std::io::Write;
            let mut out = std::io::stdout().lock();
            for line in listing(&inventory(&roots, &kinds)?, json) {
                if writeln!(out, "{line}").is_err() {
                    break;
                }
            }
        }
        Action::Peers { wait } => {
            runtime.block_on(link::peers(&node(None)?, Duration::from_secs(wait), output))?;
        }
        Action::Pair { addr } => {
            let paired = runtime.block_on(node(None)?.pair(&[addr]))?;
            output.emit(
                "paired",
                serde_json::json!({"peer": paired}),
                format!("Paired with {:?}", paired.name),
            );
        }
        Action::Unpair { id } => node(None)?.unpair(&id)?,
        Action::Send { addr, kinds } => {
            let node = node(None)?;
            let entries = inventory(&roots, &kinds)?;
            let mut sent = 0;
            for kind in Kind::ALL {
                if let Some(bundle) = link::bundle(kind, &entries, &state)? {
                    runtime.block_on(link::send(&node, addr, &bundle, output))?;
                    sent += 1;
                }
            }
            anyhow::ensure!(sent > 0, "nothing to send");
        }
        Action::Receive { into, listen } => {
            runtime.block_on(link::receive(&node(into)?, listen, output))?;
        }
    }
    runtime.shutdown_background();
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn secret_fields(source: &str) -> Vec<String> {
        source
            .lines()
            .filter_map(|line| line.trim().strip_prefix("pub ")?.strip_suffix(": String,"))
            .filter(|name| {
                ["password", "token", "nsec", "key", "psk", "secret"]
                    .iter()
                    .any(|w| name.ends_with(w))
            })
            .map(str::to_string)
            .collect()
    }

    fn sandbox() -> (tempfile::TempDir, Roots) {
        let dir = tempfile::tempdir().unwrap();
        let roots = Roots {
            config: dir.path().join("config"),
            packets: dir.path().join("packets"),
            captures: dir.path().join("captures"),
            survey: dir.path().join("survey.sqlite"),
        };
        for d in [&roots.config, &roots.packets, &roots.captures] {
            std::fs::create_dir_all(d).unwrap();
        }
        (dir, roots)
    }

    #[test]
    fn no_secret_setting_leaves_in_a_shared_config() {
        let session = secret_fields(include_str!("session.rs"));
        let agent = secret_fields(include_str!("agent/config.rs"));
        assert_eq!(session.len(), 5, "{session:?}");
        assert_eq!(agent.len(), 3, "{agent:?}");
        let (_dir, roots) = sandbox();
        let text = |keys: &[String]| {
            keys.iter().map(|k| format!("{k} = canary\n# {k} = canary\n")).collect::<String>()
        };
        std::fs::write(roots.config.join("session"), format!("rate = 2\n{}", text(&session)))
            .unwrap();
        std::fs::write(roots.config.join("agent"), format!("url = u\n{}", text(&agent))).unwrap();
        std::fs::write(roots.config.join("edits"), "set 7 token text canary\nset 7 gain float 3\n")
            .unwrap();
        std::fs::write(roots.config.join("keys"), "[meshtastic:a]\npsk = canary\n").unwrap();
        let entries = inventory(&roots, &[Kind::Configs]).unwrap();
        let shared: Vec<(&str, &str)> = entries
            .iter()
            .map(|e| match &e.content {
                Content::Text(t) => (e.name.as_str(), t.as_str()),
                _ => panic!("a config is sent as filtered text"),
            })
            .collect();
        assert_eq!(
            shared,
            [("session", "rate = 2\n"), ("edits", "set 7 gain float 3\n"), ("agent", "url = u\n")]
        );
    }

    #[test]
    fn logs_and_captures_are_listed_with_their_sizes() {
        let (_dir, roots) = sandbox();
        std::fs::create_dir_all(roots.packets.join("voice")).unwrap();
        std::fs::write(roots.packets.join("2026-01-01.000.wspkt"), [0; 1500]).unwrap();
        std::fs::write(roots.packets.join("voice/a.wav"), [0; 9]).unwrap();
        std::fs::write(roots.captures.join("a_433M_2400k.cu8"), [0; 2000]).unwrap();
        std::fs::write(&roots.survey, [0; 10]).unwrap();
        let entries = inventory(&roots, &[]).unwrap();
        let got: Vec<(Kind, &str, u64)> =
            entries.iter().map(|e| (e.kind, e.name.as_str(), e.size())).collect();
        assert_eq!(
            got,
            [
                (Kind::Packets, "2026-01-01.000.wspkt", 1500),
                (Kind::Devices, "survey.sqlite", 10),
                (Kind::Captures, "a_433M_2400k.cu8", 2000),
            ]
        );
        assert_eq!(
            listing(&entries, false)[..2],
            ["packets: 1 files, 1.5 kB", "      1.5 kB  2026-01-01.000.wspkt"]
        );
        assert_eq!(listing(&entries, true).len(), 3);
    }
}
