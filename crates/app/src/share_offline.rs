use crate::share_args::Action;

pub fn run(action: Action, json: bool) -> anyhow::Result<()> {
    match action {
        Action::List { kinds } => {
            let _ = kinds;
        }
        Action::Peers { wait } => {
            let _ = (wait, json);
        }
        Action::Pair { addr } => {
            let _ = addr;
        }
        Action::Unpair { id } => {
            let _ = id;
        }
        Action::Send { addr, kinds } => {
            let _ = (addr, kinds);
        }
        Action::Receive { into, listen } => {
            let _ = (into, listen);
        }
    }
    anyhow::bail!("this build has no sharing: build with the `share` feature")
}
