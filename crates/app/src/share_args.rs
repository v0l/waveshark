use clap::{Subcommand, ValueEnum};

#[derive(Subcommand, Debug)]
pub enum Command {
    /// Share configs, packet logs, the device log and captures with your own machines
    Share {
        #[command(subcommand)]
        action: Action,
    },
}

#[derive(Subcommand, Debug)]
pub enum Action {
    /// List what can be sent, with sizes
    List {
        /// What to list, everything when not given
        kinds: Vec<Kind>,
        /// One JSON object per line
        #[arg(long)]
        json: bool,
    },
}

#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Configs,
    Packets,
    Devices,
    Captures,
}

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
