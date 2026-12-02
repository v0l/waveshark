#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Model {
    pub id: &'static str,
    pub repo: &'static str,
    pub label: &'static str,
    pub mb: u32,
    pub english_only: bool,
    pub files: &'static [&'static str],
}

const WHISPER_FILES: &[&str] = &[
    "config.json",
    "generation_config.json",
    "preprocessor_config.json",
    "tokenizer.json",
    "model.safetensors",
];

pub const MODELS: &[Model] = &[
    Model {
        id: "whisper-tiny.en",
        repo: "openai/whisper-tiny.en",
        label: "Whisper tiny (English)",
        mb: 151,
        english_only: true,
        files: WHISPER_FILES,
    },
    Model {
        id: "whisper-base.en",
        repo: "openai/whisper-base.en",
        label: "Whisper base (English)",
        mb: 290,
        english_only: true,
        files: WHISPER_FILES,
    },
    Model {
        id: "whisper-small.en",
        repo: "openai/whisper-small.en",
        label: "Whisper small (English)",
        mb: 967,
        english_only: true,
        files: WHISPER_FILES,
    },
    Model {
        id: "whisper-large-v3-turbo",
        repo: "openai/whisper-large-v3-turbo",
        label: "Whisper large v3 turbo (multilingual)",
        mb: 1618,
        english_only: false,
        files: WHISPER_FILES,
    },
];

pub const DEFAULT_MODEL: &str = "whisper-base.en";

pub const SPEAKER: Model = Model {
    id: "phonon-31m-en",
    repo: "gradium/phonon-31m-en",
    label: "Phonon 31M (English)",
    mb: 103,
    english_only: true,
    files: &["config.json", "tokenizer.json", "model.safetensors", "default-voice.safetensors"],
};

pub const DEFAULT_VOICE: &str = "Hadley";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Voice {
    pub id: &'static str,
    pub label: &'static str,
}

pub const VOICES: &[Voice] = &[
    Voice { id: "Hadley", label: "Hadley, American" },
    Voice { id: "Zoey", label: "Zoey, American" },
    Voice { id: "Juniper", label: "Juniper, American" },
    Voice { id: "Everly", label: "Everly, American" },
    Voice { id: "Harper", label: "Harper, American" },
    Voice { id: "Delia", label: "Delia, American" },
    Voice { id: "Easton", label: "Easton, American man" },
    Voice { id: "Micah", label: "Micah, American man" },
    Voice { id: "Trevor", label: "Trevor, American man" },
    Voice { id: "Russell", label: "Russell, American man" },
    Voice { id: "Preston", label: "Preston, American man" },
    Voice { id: "Miles", label: "Miles, American man" },
    Voice { id: "Maeve", label: "Maeve, British" },
    Voice { id: "Freya", label: "Freya, British" },
    Voice { id: "Pippa", label: "Pippa, British" },
    Voice { id: "Imogen", label: "Imogen, British" },
    Voice { id: "Alfie", label: "Alfie, British man" },
    Voice { id: "Hugh", label: "Hugh, British man" },
    Voice { id: "Edwin", label: "Edwin, British man" },
    Voice { id: "Toby", label: "Toby, British man" },
];

pub fn model(id: &str) -> Option<&'static Model> {
    MODELS.iter().find(|m| m.id == id || m.repo == id)
}

pub fn model_or_default(id: &str) -> &'static Model {
    model(id.trim()).unwrap_or_else(|| model(DEFAULT_MODEL).expect("the default is listed"))
}

pub fn label_of(id: &str) -> String {
    model(id).map(|m| m.label.to_string()).unwrap_or_else(|| id.to_string())
}

pub fn voice(id: &str) -> Option<&'static Voice> {
    VOICES.iter().find(|v| v.id.eq_ignore_ascii_case(id.trim()))
}

pub fn voice_label(id: &str) -> String {
    voice(id).map(|v| v.label.to_string()).unwrap_or_else(|| id.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_and_repos_are_unique_and_the_default_is_listed() {
        for (i, a) in MODELS.iter().enumerate() {
            for b in &MODELS[i + 1..] {
                assert_ne!(a.id, b.id);
                assert_ne!(a.repo, b.repo);
            }
        }
        assert!(model(DEFAULT_MODEL).is_some());
        assert!(voice(DEFAULT_VOICE).is_some());
    }

    #[test]
    fn an_unknown_model_reads_as_the_default() {
        assert_eq!(model_or_default("qwen3-asr-0.6b").id, DEFAULT_MODEL);
        assert_eq!(model_or_default("openai/whisper-small.en").id, "whisper-small.en");
    }
}
