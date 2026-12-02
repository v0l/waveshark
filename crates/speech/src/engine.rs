use crate::catalogue::Model;
use inference_bench_client::{Client, Managed, ManagedOptions};
use parking_lot::Mutex;
use std::sync::Arc;

pub const ENDPOINT_ENV: &str = "WAVESHARK_SPEECH_ENGINE";

pub struct Held {
    pub client: Client,
    _managed: Option<Arc<Managed>>,
}

struct Running {
    managed: Arc<Managed>,
    models: Vec<String>,
}

#[derive(Default)]
struct State {
    running: Option<Running>,
    endpoint: Option<String>,
    unusable: Option<String>,
}

fn state() -> &'static Mutex<State> {
    static S: std::sync::OnceLock<Mutex<State>> = std::sync::OnceLock::new();
    S.get_or_init(Default::default)
}

pub fn forget() {
    state().lock().running = None;
}

pub fn point_at(url: Option<&str>) {
    let mut s = state().lock();
    s.endpoint = url.map(str::to_string);
    s.running = None;
    s.unusable = None;
}

fn endpoint() -> Option<String> {
    state()
        .lock()
        .endpoint
        .clone()
        .or_else(|| std::env::var(ENDPOINT_ENV).ok().filter(|u| !u.trim().is_empty()))
}

pub fn external() -> bool {
    endpoint().is_some()
}

pub fn missing() -> Option<String> {
    if let Some(why) = state().lock().unusable.clone() {
        return Some(why);
    }
    if endpoint().is_some() {
        return None;
    }
    inference_bench_client::locate_tool().err().map(|e| e.to_string())
}

pub fn check() -> Option<String> {
    if let Some(why) = missing() {
        return Some(why);
    }
    acquire(&[crate::catalogue::model_or_default(crate::catalogue::DEFAULT_MODEL)]).err()
}

fn too_old(client: &Client) -> Result<(), String> {
    match client.models() {
        Ok(_) => Ok(()),
        Err(e) if e.no_speech_model() => Err(
            "the inference-bench found is too old for speech: update it from the Bench Suite launcher"
                .to_string(),
        ),
        Err(e) => Err(e.to_string()),
    }
}

fn remember(result: Result<Held, String>) -> Result<Held, String> {
    if let Err(why) = &result
        && why.contains("too old for speech")
    {
        let mut s = state().lock();
        s.unusable = Some(why.clone());
        s.running = None;
    }
    result
}

pub fn acquire(models: &[&Model]) -> Result<Held, String> {
    remember(start(models))
}

fn start(models: &[&Model]) -> Result<Held, String> {
    if let Some(why) = state().lock().unusable.clone() {
        return Err(why);
    }
    if let Some(url) = endpoint() {
        let client = Client::new(url);
        client.wait_ready(std::time::Duration::from_secs(10)).map_err(|e| e.to_string())?;
        too_old(&client)?;
        return Ok(Held { client, _managed: None });
    }
    let mut s = state().lock();
    let wanted: Vec<String> = models.iter().map(|m| m.repo.to_string()).collect();
    if let Some(r) = &s.running
        && wanted.iter().all(|w| r.models.contains(w))
    {
        return Ok(Held { client: r.managed.client().clone(), _managed: Some(r.managed.clone()) });
    }
    let mut all = s.running.as_ref().map(|r| r.models.clone()).unwrap_or_default();
    for w in wanted {
        if !all.contains(&w) {
            all.push(w);
        }
    }
    s.running = None;
    let managed = Arc::new(
        Managed::start(&ManagedOptions { models: all.clone(), ..Default::default() })
            .map_err(|e| e.to_string())?,
    );
    too_old(managed.client())?;
    let held = Held { client: managed.client().clone(), _managed: Some(managed.clone()) };
    s.running = Some(Running { managed, models: all });
    Ok(held)
}

pub fn where_it_runs(client: &Client) -> String {
    match client.status() {
        Ok(s) if s.reading_on.is_some() || s.speaking_on.is_some() => {
            s.reading_on.or(s.speaking_on).unwrap_or_else(|| s.device.clone())
        }
        Ok(s) if !s.device.is_empty() => s.device,
        _ => "speech engine".to_string(),
    }
}

pub fn devices() -> Vec<(String, String)> {
    match missing() {
        Some(_) => vec![("none".into(), "No speech engine installed".into())],
        None => vec![("auto".into(), "Auto, chosen by the speech engine".into())],
    }
}

#[cfg(test)]
pub(crate) fn test_lock() -> std::sync::MutexGuard<'static, ()> {
    static L: std::sync::Mutex<()> = std::sync::Mutex::new(());
    L.lock().unwrap_or_else(|e| e.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_engine_with_no_audio_routes_is_too_old_and_says_so() {
        let _lock = test_lock();
        use std::io::{Read, Write};
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}", listener.local_addr().unwrap());
        std::thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                std::thread::spawn(move || {
                    let mut s = stream;
                    let mut head = Vec::new();
                    let mut byte = [0u8; 1];
                    while !head.ends_with(b"\r\n\r\n") {
                        if s.read(&mut byte).unwrap_or(0) == 0 {
                            return;
                        }
                        head.push(byte[0]);
                    }
                    let head = String::from_utf8_lossy(&head).to_string();
                    let path = head.split(' ').nth(1).unwrap_or_default().to_string();
                    let (code, body) = match path.as_str() {
                        "/health" => (200, r#"{"status":"ok"}"#),
                        "/v1/models" => (200, r#"{"object":"list","data":[]}"#),
                        _ => (404, "not found"),
                    };
                    let _ = write!(
                        s,
                        "HTTP/1.1 {code} X\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
                        body.len()
                    );
                });
            }
        });
        point_at(Some(&url));
        let model = crate::catalogue::model(crate::catalogue::DEFAULT_MODEL).unwrap();
        let started = std::time::Instant::now();
        let held = acquire(&[model]);
        assert!(held.is_err(), "an engine with no speech routes was accepted");
        assert!(started.elapsed().as_secs() < 5, "the check hung");
        let why = missing().expect("the engine is unusable and nothing said so");
        assert!(why.contains("too old for speech"), "{why}");
        assert_eq!(devices()[0].0, "none");
        point_at(None);
    }

    #[test]
    fn with_no_engine_the_device_list_says_so() {
        let _lock = test_lock();
        let tool = std::env::var_os("INFERENCE_BENCH_BIN");
        let path = std::env::var_os("PATH");
        let home = std::env::var_os("HOME");
        unsafe {
            std::env::remove_var("INFERENCE_BENCH_BIN");
            std::env::set_var("PATH", "/nonexistent");
            std::env::set_var("HOME", "/nonexistent");
            std::env::remove_var(ENDPOINT_ENV);
        }
        point_at(None);
        assert!(missing().is_some());
        assert_eq!(devices(), vec![("none".to_string(), "No speech engine installed".to_string())]);
        assert!(missing().unwrap().contains("not installed"));
        point_at(Some("http://127.0.0.1:9"));
        assert!(missing().is_none());
        assert_eq!(devices()[0].0, "auto");
        point_at(None);
        unsafe {
            if let Some(t) = tool {
                std::env::set_var("INFERENCE_BENCH_BIN", t);
            }
            if let Some(p) = path {
                std::env::set_var("PATH", p);
            }
            if let Some(h) = home {
                std::env::set_var("HOME", h);
            }
        }
    }
}
