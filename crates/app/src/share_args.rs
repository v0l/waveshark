use std::net::SocketAddr;
use std::path::PathBuf;

use clap::{Subcommand, ValueEnum};

#[derive(Subcommand, Debug)]
pub enum Command {
    /// Share configs, packet logs, the device log and captures with your own machines
    Share {
        /// One JSON object per line
        #[arg(long, global = true)]
        json: bool,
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
    },
    /// List machines on the network and paired ones
    Peers {
        /// Seconds to look for
        #[arg(long, default_value_t = 3)]
        wait: u64,
    },
    /// Pair with a machine that is running `share receive`
    Pair {
        /// ip:port, as `share peers` prints it
        addr: SocketAddr,
    },
    /// Forget a paired machine
    Unpair {
        /// The whole id, as `share peers` prints it
        id: String,
    },
    /// Offer to a paired machine, which is asked before it takes anything
    Send {
        /// ip:port, as `share peers` prints it
        addr: SocketAddr,
        /// What to send
        #[arg(required = true)]
        kinds: Vec<Kind>,
    },
    /// Wait for offers and ask before taking each one
    Receive {
        /// Where to put what is accepted
        #[arg(long)]
        into: Option<PathBuf>,
        #[arg(long, default_value = "0.0.0.0:0")]
        listen: SocketAddr,
    },
}

#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Configs,
    Packets,
    Devices,
    Captures,
}
