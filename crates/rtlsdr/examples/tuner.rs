use common::Device;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .init();
    let found = rtlsdr::enumerate();
    if found.is_empty() {
        println!("no RTL2832U dongle found");
        return Ok(());
    }
    for d in found {
        println!(
            "{}: {} {} serial {} port {}",
            d.index, d.manufacturer, d.product, d.serial, d.port
        );
        match rtlsdr::RtlSdr::open(d.index as u32) {
            Ok(dev) => {
                let info = dev.info();
                println!("  tuner {} driven", info.tuner);
                for s in &info.gain_stages {
                    println!("  gain stage {} ({}): {:?} dB", s.name, s.label, s.values);
                }
                for t in dev.toggles() {
                    println!("  switch {}", t.name);
                }
            }
            Err(e) => println!("  not driven: {e}"),
        }
    }
    Ok(())
}
