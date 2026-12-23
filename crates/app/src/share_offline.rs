use crate::share_args::Action;

pub fn run(_: Action) -> anyhow::Result<()> {
    anyhow::bail!("this build has no sharing: build with the `share` feature")
}
