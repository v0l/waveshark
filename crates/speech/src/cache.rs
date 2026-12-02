use crate::catalogue::Model;
use common::{Error, Result};
use std::path::PathBuf;

pub fn hub_dir() -> PathBuf {
    if let Some(h) = std::env::var_os("HF_HUB_CACHE") {
        return PathBuf::from(h);
    }
    if let Some(h) = std::env::var_os("HF_HOME") {
        return PathBuf::from(h).join("hub");
    }
    std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .map(PathBuf::from)
        .unwrap_or_default()
        .join(".cache")
        .join("huggingface")
        .join("hub")
}

fn repo_dir(repo: &str) -> PathBuf {
    hub_dir().join(format!("models--{}", repo.replace('/', "--")))
}

fn snapshot_holding(model: &Model) -> Option<PathBuf> {
    std::fs::read_dir(repo_dir(model.repo).join("snapshots"))
        .ok()?
        .flatten()
        .map(|e| e.path())
        .find(|p| model.files.iter().all(|f| p.join(f).exists()))
}

pub fn installed(model: &Model) -> bool {
    crate::engine::external() || snapshot_holding(model).is_some()
}

pub fn bytes_on_disc(model: &Model) -> u64 {
    snapshot_holding(model)
        .map(|p| {
            let files: Vec<PathBuf> = model.files.iter().map(|f| p.join(f)).collect();
            hfmodel::bytes_of(&files)
        })
        .unwrap_or(0)
}

pub fn fetch(model: &Model, on: hfmodel::OnProgress<'_>) -> Result<()> {
    if installed(model) {
        return Ok(());
    }
    let dir = repo_dir(model.repo).join("snapshots").join("main");
    let fetch = hfmodel::Fetch::new(model.repo, "main", &dir, on)?;
    for file in model.files {
        fetch.get(file).map_err(|e| Error::other(format!("{}: {e}", model.label)))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_snapshot_with_every_file_is_installed_and_one_without_is_not() {
        let _lock = crate::engine::test_lock();
        crate::engine::point_at(None);
        let root = std::env::temp_dir().join(format!("speech-cache-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let m = crate::catalogue::model("whisper-tiny.en").unwrap();
        let snap = root.join("models--openai--whisper-tiny.en/snapshots/abc");
        std::fs::create_dir_all(&snap).unwrap();
        unsafe { std::env::set_var("HF_HUB_CACHE", &root) };
        std::fs::write(snap.join("config.json"), "{}").unwrap();
        assert!(!installed(m), "a fetch that stopped after the config is not a model");
        for f in m.files {
            std::fs::write(snap.join(f), "xx").unwrap();
        }
        assert!(installed(m));
        assert_eq!(bytes_on_disc(m), 2 * m.files.len() as u64);
        let _ = std::fs::remove_dir_all(&root);
    }
}
