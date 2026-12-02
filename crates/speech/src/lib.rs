mod cache;
mod catalogue;
mod engine;

pub use cache::{bytes_on_disc, fetch, hub_dir, installed};
pub use catalogue::{
    DEFAULT_MODEL, DEFAULT_VOICE, MODELS, Model, SPEAKER, VOICES, Voice, label_of, model,
    model_or_default, voice, voice_label,
};
pub use engine::{
    ENDPOINT_ENV, Held, acquire, check, devices, forget, missing, point_at, where_it_runs,
};
pub use hfmodel::{Fetching, OnProgress};
pub use inference_bench_client::{Client, Error, SpeakOptions, TranscribeOptions, Transcript};

pub const WINDOW_S: f64 = 30.0;
pub const RATE: u32 = 16_000;
