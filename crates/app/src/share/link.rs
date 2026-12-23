use std::io;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{Value, json};
use sharebench::{Arrival, Handler, Item, Node, Offer, Part, Peer, discovery, save_into};

use super::{Content, Entry, size_text};
use crate::share_args::Kind;

#[derive(Clone, Copy)]
pub struct Output {
    pub json: bool,
}

impl Output {
    pub fn emit(self, event: &str, mut value: Value, text: String) {
        use std::io::Write;
        let line = match self.json {
            true => {
                value["event"] = event.into();
                value.to_string()
            }
            false => text,
        };
        let mut out = io::stdout().lock();
        if let Err(e) = writeln!(out, "{line}").and_then(|()| out.flush()) {
            tracing::debug!("cannot write output: {e}");
        }
    }
}

pub fn stdin_says_yes() -> bool {
    let mut answer = String::new();
    match io::stdin().read_line(&mut answer) {
        Ok(_) => matches!(answer.trim().to_lowercase().as_str(), "y" | "yes"),
        Err(e) => {
            tracing::error!("cannot read the answer: {e}");
            false
        }
    }
}

pub struct Asker {
    pub output: Output,
    pub inbox: PathBuf,
    pub answer: Box<dyn Fn() -> bool + Send + Sync>,
}

impl Asker {
    fn ask(&self, event: &str, value: Value, question: String) -> bool {
        self.output.emit(event, value, format!("{question} [y/N]"));
        (self.answer)()
    }
}

impl Handler for Asker {
    fn confirm_pair(&self, peer: &Peer, code: &str) -> bool {
        self.ask(
            "confirm_pair",
            json!({"peer": peer, "code": code}),
            format!("Pair with {:?}? Both sides must show {code}.", peer.name),
        )
    }

    fn accept(&self, peer: &Peer, offer: &Offer) -> bool {
        let mut question = format!(
            "Take {:?} from {:?}: {} files, {}?",
            offer.name,
            peer.name,
            offer.files.len(),
            size_text(offer.size())
        );
        for file in &offer.files {
            question.push_str(&format!("\n  {:>10}  {}", size_text(file.size), file.path));
        }
        let files: Vec<Value> =
            offer.files.iter().map(|f| json!({"path": f.path, "bytes": f.size})).collect();
        self.ask(
            "confirm_offer",
            json!({"peer": peer, "name": offer.name, "bytes": offer.size(), "files": files}),
            question,
        )
    }

    fn receive(&self, arrival: Arrival) -> io::Result<()> {
        let saved = save_into(&self.inbox, &arrival)?;
        tracing::info!("saved {} files under {:?}", saved.len(), self.inbox);
        self.output.emit(
            "received",
            json!({"name": arrival.offer.name, "paths": saved}),
            format!("Saved {} files under {}", saved.len(), self.inbox.display()),
        );
        Ok(())
    }
}

pub struct Bundle {
    pub item: Item,
    _snapshot: Option<tempfile::TempDir>,
}

fn part(path: String, item: Item) -> io::Result<Part> {
    let mut part = item
        .parts
        .into_iter()
        .next()
        .ok_or_else(|| io::Error::other(format!("{path} is not a file")))?;
    part.path = path;
    Ok(part)
}

pub fn bundle(kind: Kind, entries: &[Entry], scratch: &Path) -> anyhow::Result<Option<Bundle>> {
    let name = format!("waveshark-{}", kind.name());
    let mut parts = Vec::new();
    let mut snapshot = None;
    for entry in entries.iter().filter(|e| e.kind == kind) {
        let path = format!("{name}/{}", entry.name);
        let item = match &entry.content {
            Content::Text(text) => Item::bytes(&entry.name, kind.name(), text.clone().into_bytes()),
            Content::File(file, _) => Item::from_path(file, kind.name())?,
            Content::Database(file, _) => {
                std::fs::create_dir_all(scratch)?;
                let dir = tempfile::tempdir_in(scratch)?;
                let copy = dir.path().join(&entry.name);
                survey::Db::open_read(file)?.snapshot(&copy)?;
                snapshot = Some(dir);
                Item::from_path(&copy, kind.name())?
            }
        };
        parts.push(part(path, item)?);
    }
    Ok((!parts.is_empty()).then(|| Bundle {
        item: Item { name, kind: kind.name().into(), parts },
        _snapshot: snapshot,
    }))
}

pub fn open(dir: &Path, handler: Asker) -> anyhow::Result<Node> {
    let name = gethostname::gethostname().to_string_lossy().into_owned();
    Ok(Node::open(dir, &name, Arc::new(handler))?)
}

pub async fn send(
    node: &Node,
    addr: SocketAddr,
    bundle: &Bundle,
    output: Output,
) -> anyhow::Result<()> {
    let item = &bundle.item;
    output.emit(
        "offering",
        json!({"name": item.name, "files": item.parts.len(), "bytes": item.size()}),
        format!("Offering {:?}: {} files, {}", item.name, item.parts.len(), size_text(item.size())),
    );
    let started = Instant::now();
    tracing::info!("sending {:?} to {addr}", item.name);
    let report = node
        .send(&[addr], None, item)
        .await
        .inspect_err(|e| tracing::error!("sending {:?} to {addr}: {e}", item.name))?;
    tracing::info!("sent {:?} in {:?}", item.name, started.elapsed());
    output.emit(
        "sent",
        json!(report),
        format!(
            "Sent {:?}: {}, {} already there",
            report.name,
            size_text(report.bytes),
            size_text(report.resumed)
        ),
    );
    Ok(())
}

pub async fn receive(node: &Node, listen: SocketAddr, output: Output) -> anyhow::Result<()> {
    let listening = node.listen(listen).await?;
    let addr = listening.addr;
    let _advert = discovery::advertise(node, addr.port())
        .inspect_err(|e| tracing::warn!("not visible on the network: {e}"));
    output.emit(
        "listening",
        json!({"addr": addr, "id": node.id(), "name": node.name()}),
        format!("Waiting for offers on {addr} as {:?}, Ctrl-C to stop", node.name()),
    );
    listening.wait().await;
    anyhow::bail!("the listener stopped")
}

pub async fn peers(node: &Node, wait: Duration, output: Output) -> anyhow::Result<()> {
    let paired = node.peers()?;
    let visible = tokio::task::spawn_blocking(move || discovery::browse(wait, |_| false)).await??;
    for found in visible.iter().filter(|f| f.id != node.id()) {
        let known = paired.iter().any(|p| p.id == found.id);
        let addrs: Vec<String> = found.addrs.iter().map(SocketAddr::to_string).collect();
        output.emit(
            "peer",
            json!({"id": found.id, "name": found.name, "addrs": addrs, "paired": known}),
            format!(
                "{}  {}  {}{}",
                found.id,
                found.name,
                addrs.join(" "),
                if known { "  paired" } else { "" }
            ),
        );
    }
    for peer in paired.iter().filter(|p| visible.iter().all(|f| f.id != p.id)) {
        output.emit(
            "peer",
            json!({"id": peer.id, "name": peer.name, "addrs": [], "paired": true}),
            format!("{}  {}  paired, not visible", peer.id, peer.name),
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use sharebench::{Error, Source};
    use std::io::Read;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    struct Cut {
        data: Vec<u8>,
        opens: AtomicUsize,
    }

    struct Broken;

    impl Read for Broken {
        fn read(&mut self, _: &mut [u8]) -> io::Result<usize> {
            std::thread::sleep(Duration::from_millis(300));
            Err(io::Error::other("cable out"))
        }
    }

    impl Source for Cut {
        fn size(&self) -> u64 {
            self.data.len() as u64
        }

        fn open(&self, offset: u64) -> io::Result<Box<dyn Read + Send>> {
            let rest = io::Cursor::new(self.data[offset as usize..].to_vec());
            Ok(match self.opens.fetch_add(1, Ordering::SeqCst) {
                1 => Box::new(rest.take(3_000_000).chain(Broken)),
                _ => Box::new(rest),
            })
        }
    }

    fn node(dir: &Path, yes: Arc<AtomicBool>) -> Node {
        let asker = Asker {
            output: Output { json: false },
            inbox: dir.join("inbox"),
            answer: Box::new(move || yes.load(Ordering::SeqCst)),
        };
        open(&dir.join("share"), asker).unwrap()
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn nothing_is_taken_without_a_yes_and_a_cut_capture_resumes() {
        let (a, b) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        let yes = Arc::new(AtomicBool::new(true));
        let sender = node(a.path(), Arc::new(AtomicBool::new(true)));
        let receiver = node(b.path(), yes.clone());
        let listening = receiver.listen("127.0.0.1:0".parse().unwrap()).await.unwrap();
        let addr = listening.addr;
        sender.pair(&[addr]).await.unwrap();

        yes.store(false, Ordering::SeqCst);
        let config = Entry {
            kind: Kind::Configs,
            name: "session".into(),
            content: Content::Text("rate = 2\n".into()),
        };
        let configs = bundle(Kind::Configs, &[config], a.path()).unwrap().unwrap();
        let refused = sender.send(&[addr], None, &configs.item).await;
        assert!(matches!(refused, Err(Error::Declined)), "{refused:?}");
        assert!(!b.path().join("inbox").exists());

        yes.store(true, Ordering::SeqCst);
        sender.send(&[addr], None, &configs.item).await.unwrap();
        let got = std::fs::read_to_string(b.path().join("inbox/waveshark-configs/session"));
        assert_eq!(got.unwrap(), "rate = 2\n");

        let data: Vec<u8> = (0..8_000_000u32).map(|i| (i * 7) as u8).collect();
        let capture =
            Item::new("a.cu8", "captures", Cut { data: data.clone(), opens: AtomicUsize::new(0) });
        let cut = sender.send(&[addr], None, &capture).await;
        assert!(cut.is_err(), "{cut:?}");
        let report = sender.send(&[addr], None, &capture).await.unwrap();
        assert!(
            report.resumed > 0 && report.resumed <= 3_000_000,
            "floor 1, ceiling what left before the cut: {}",
            report.resumed
        );
        assert_eq!(std::fs::read(b.path().join("inbox/a.cu8")).unwrap(), data);
    }

    #[test]
    fn the_device_log_is_sent_as_the_same_whole_database_each_time() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("survey.sqlite");
        let writer = survey::Db::open(&file).unwrap();
        let entry = Entry {
            kind: Kind::Devices,
            name: "survey.sqlite".into(),
            content: Content::Database(file.clone(), 0),
        };
        let read = || {
            let bundle =
                bundle(Kind::Devices, std::slice::from_ref(&entry), dir.path()).unwrap().unwrap();
            let mut bytes = Vec::new();
            bundle.item.parts[0].source.open(0).unwrap().read_to_end(&mut bytes).unwrap();
            bytes
        };
        let first = read();
        assert!(first.starts_with(b"SQLite format 3\0"));
        assert_eq!(first, read());
        drop(writer);
    }
}
