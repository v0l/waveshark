use crate::catalogue::Model;
use inference_bench_client::{Client, Error, Managed, ManagedOptions};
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
    if endpoint().is_some() {
        return None;
    }
    inference_bench_client::locate_tool().err().map(|e| e.to_string())
}

pub fn acquire(models: &[&Model]) -> Result<Held, Error> {
    if let Some(url) = endpoint() {
        let client = Client::new(url);
        client.wait_ready(std::time::Duration::from_secs(10))?;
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
    let managed =
        Arc::new(Managed::start(&ManagedOptions { models: all.clone(), ..Default::default() })?);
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
mod tests {
    use super::*;

    #[test]
    fn with_no_engine_the_device_list_says_so() {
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
