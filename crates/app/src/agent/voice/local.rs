use super::Said;
use crate::agent::config::Config;
use crate::transcripts::{Fetch, ModelState};

fn name(config: &Config) -> String {
    match speech::voice(config.voice_local.trim()) {
        Some(v) => v.id.to_string(),
        None => match config.voice_local.trim() {
            "" => speech::DEFAULT_VOICE.to_string(),
            other => other.to_string(),
        },
    }
}

pub fn speak(config: &Config, text: &str) -> Result<Said, String> {
    let voice = name(config);
    let model = &speech::SPEAKER;
    if let Some(why) = speech::missing() {
        return Err(fault(why));
    }
    let fetching = !speech::installed(model);
    if fetching {
        super::report(|h| h.state = ModelState::Fetching);
    }
    speech::fetch(model, &mut |f| {
        super::report(|h| {
            h.fetch = Fetch {
                file: f.file.clone(),
                done: f.done,
                total: f.total,
                files_done: f.files_done,
                files: f.files,
            };
        })
    })
    .map_err(|e| fault(e.to_string()))?;
    super::report(|h| {
        h.state = ModelState::Loading;
        h.fetch = Fetch::default();
    });
    let engine = speech::acquire(&[model]).map_err(|e| fault(e.to_string()))?;
    let at = common::time::Instant::now();
    let options = speech::SpeakOptions {
        model: Some(model.repo.to_string()),
        voice: Some(voice),
        seed: None,
    };
    let wav = engine.client.speak(text, &options).map_err(|e| fault(e.to_string()))?;
    let said = super::decode(&wav).map_err(fault)?;
    let on = speech::where_it_runs(&engine.client);
    tracing::info!("speech on {on}");
    super::report(|h| {
        h.state = ModelState::Ready;
        h.device = on.clone();
        h.reads += 1;
        h.last_ms = at.elapsed().as_millis() as u64;
        h.last_audio_s = said.samples.len() as f64 / said.rate.max(1.0);
    });
    Ok(said)
}

fn fault(why: String) -> String {
    super::report(|h| h.state = ModelState::Failed(why.clone()));
    why
}
