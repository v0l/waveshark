//! WaveShark.
//!
//! On Windows a release build is a windows-subsystem binary, so double
//! clicking it opens the receiver and not a console behind it. A debug build
//! keeps the console, which is where its logging goes, and the command line
//! options still work either way: a console application started from a
//! terminal writes to it, and this one attaches to the parent console when
//! there is one, so `--help` and the offline tools still print.
#![cfg_attr(all(target_os = "windows", not(debug_assertions)), windows_subsystem = "windows")]

use clap::{Parser, ValueEnum};
use std::path::PathBuf;

mod agent;
mod bands;
mod beacondb;
mod build;
mod calllog;
mod calls;
mod chain;
mod chainview;
mod control;
#[cfg(test)]
mod corpus;
mod data;
mod devices;
mod dial;
mod dialog;
mod directories;
mod heatmap;
mod i18n;
mod icons;
mod iqstream_listing;
mod keystore;
mod links;
mod locale;
mod map;
mod memory;
mod meshnode;
mod messagelog;
mod messages;
mod mix;
mod oggopus;
#[cfg(any(target_arch = "wasm32", test))]
mod page_args;
mod patch;
mod picsave;
mod places;
mod prof;
mod protocols;
mod radio;
mod record;
mod row;
mod sats;
mod scanners;
mod segments;
mod session;
#[cfg(feature = "share")]
mod share;
#[cfg(not(feature = "share"))]
#[path = "share_offline.rs"]
mod share;
mod share_args;
mod shutdown;
mod station;
mod stations;
mod task;
mod tracks;
/// The transcript view and the model behind it. Only the `stt` feature
/// transcodes anything, so without it the machinery is compiled and never
/// reached.
#[cfg_attr(not(feature = "stt"), allow(dead_code))]
mod transcripts;
mod transmit;
mod tuners;
mod ui;
mod update;
mod videobus;
mod waterfall;
mod webusb;
mod wheel;
mod window;
mod wspkt;

/// `--probe <mhz>` runs the radio thread without a window and reports what the
/// waterfall would be drawing, so the signal path can be checked over ssh.
/// Report what the squelch is measuring on a frequency, for setting one.
///
/// The threshold has to sit above the reading on an empty channel and below
/// the reading on a signal, and neither number can be guessed from a bench
/// test: the IF filter limits how much noise there is to measure, so the
/// figures depend on the mode's own bandwidth.
fn squelch_probe(mhz: f64, mode: radio::Demod) {
    use common::{Hz, Sps};
    let Some(entry) = devices::list().into_iter().next() else {
        println!("no radio found");
        return;
    };
    let r = radio::Radio::start(entry, Hz((mhz * 1e6) as u64), Sps(2_304_000), 0.0, 2048, || {});
    r.send(radio::Cmd::Channels(vec![radio::ChannelSpec {
        id: 1,
        label: String::new(),
        offset_hz: 0.0,
        mode: radio::ChanMode::Audio(mode),
        bandwidth_hz: None,
        audio_low_hz: None,
        squelch_db: None,
        voice: false,
        reads: None,
        agc: true,
        blanker: None,
        denoise: false,
        denoise_db: dsp::denoise::DEFAULT_DEPTH_DB,
        agc_tune: nodes::AgcTune::default(),
        notch: false,
        tx: None,
        tone: None,
    }]));
    // Measuring, not listening: the numbers are the same either way and
    // this can be run over ssh.
    r.send(radio::Cmd::StageParam(
        chain::derived::SPEAKER,
        "muted".into(),
        pipeline::param::ParamValue::Bool(true),
    ));
    std::thread::sleep(common::time::Duration::from_secs(2));

    let mut readings = Vec::new();
    let start = common::time::Instant::now();
    while start.elapsed().as_secs_f32() < 6.0 {
        std::thread::sleep(common::time::Duration::from_millis(50));
        let Some(st) = r.status.channel_state(1) else {
            continue;
        };
        readings.push((st.squelch_db, st.agc_gain_db, st.squelch_open));
    }
    r.send(radio::Cmd::Stop);
    if readings.is_empty() {
        println!("no audio ran");
        return;
    }
    let mut m: Vec<f32> = readings.iter().map(|(v, _, _)| *v).collect();
    m.sort_by(f32::total_cmp);
    let pct = |p: f32| m[((m.len() - 1) as f32 * p) as usize];
    let open = readings.iter().filter(|(_, _, o)| *o).count();
    println!(
        "{mhz} MHz {}: squelch reads {:.1} / {:.1} / {:.1} dB (min/median/max),          open {}% of the time, agc {:+.0} dB",
        mode.label(),
        pct(0.0),
        pct(0.5),
        pct(1.0),
        open * 100 / readings.len(),
        readings.last().unwrap().1,
    );
}

fn probe(mhz: f64, listen: bool, want: Option<String>, dc_on: bool) {
    use common::{Hz, Sps};
    let rate = 2_304_000.0;
    // Picked by name so a HackRF can be probed while an RTL-SDR is plugged in.
    let all = devices::list();
    let Some(entry) = want
        .and_then(|w| {
            all.iter().find(|d| d.label.to_lowercase().contains(&w.to_lowercase())).cloned()
        })
        .or_else(|| all.into_iter().next())
    else {
        println!("no radio found");
        return;
    };
    println!("using {}", entry.label);
    let r = radio::Radio::start(entry, Hz((mhz * 1e6) as u64), Sps(rate as u64), 0.0, 2048, || {});
    r.send(radio::Cmd::DcBlock(dc_on));
    println!("dc block: {}", if dc_on { "on" } else { "off" });
    if listen {
        // Decode a channel off-centre, the case that was dropping samples.
        r.send(radio::Cmd::Channels(vec![radio::ChannelSpec {
            id: 1,
            label: String::new(),
            offset_hz: 0.0,
            mode: radio::ChanMode::Audio(radio::Demod::Wfm),
            bandwidth_hz: None,
            audio_low_hz: None,
            squelch_db: None,
            voice: false,
            reads: None,
            agc: true,
            blanker: None,
            denoise: false,
            denoise_db: dsp::denoise::DEFAULT_DEPTH_DB,
            agc_tune: nodes::AgcTune::default(),
            notch: false,
            tx: None,
            tone: None,
        }]));
        r.send(radio::Cmd::StageParam(
            chain::derived::SPEAKER,
            "muted".into(),
            pipeline::param::ParamValue::Bool(true),
        ));
        println!("decoding a WFM channel while measuring");
    }
    let start = common::time::Instant::now();
    let mut n = 0;
    // RDS needs longer than a spectrum check: a station name is four groups
    // and radiotext is sixteen, repeated every couple of seconds.
    let secs = if listen { 25 } else { 8 };
    while start.elapsed().as_secs() < secs {
        let Ok(f) = r.frames.recv_timeout(common::time::Duration::from_secs(3)) else {
            break;
        };
        n += 1;
        if n % 20 != 0 {
            continue;
        }
        let (mut peak, mut idx) = (f32::MIN, 0);
        for (i, &v) in f.db.iter().enumerate() {
            if v > peak {
                peak = v;
                idx = i;
            }
        }
        let mut s: Vec<f32> = f.db.iter().copied().filter(|x| x.is_finite()).collect();
        s.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let median = s[s.len() / 2];
        // The centre bin is where a direct-conversion receiver puts its own
        // leakage, so report it against the floor: that number is the spur.
        let mid = f.db[f.db.len() / 2];
        let hz = f.center - f.rate / 2.0 + idx as f64 * f.rate / f.db.len() as f64;
        println!(
            "frame {n:3}  peak {peak:6.1} dBFS at {:9.4} MHz  floor {median:6.1}  \
             peak-floor {:5.1} dB  centre-floor {:5.1} dB",
            hz / 1e6,
            peak - median,
            mid - median
        );
    }
    if listen {
        let st = r.status.station();
        println!(
            "\nstereo blend {:.2}   PI {}   name {:?}   pty {:?}",
            r.status.blend(),
            st.pi.map(|p| format!("{p:04X}")).unwrap_or_else(|| "-".into()),
            st.name,
            st.pty
        );
        println!(
            "rds groups {}   block errors {}   synced {}",
            st.groups, st.block_errors, st.synced
        );
        if let Some(rt) = st.radiotext {
            println!("radiotext: {rt}");
        }
    }
    let dropped = r.status.dropped.load(std::sync::atomic::Ordering::Relaxed);
    println!("\n{n} frames in {:.1}s   dropped {dropped}", start.elapsed().as_secs_f64());
    let err = r.status.error.lock().clone();
    if let Some(e) = err {
        println!("error: {e}");
    }
}

/// Report what is actually in the multiplex at a given station.
///
/// Guessing at why RDS will not decode is expensive: the pilot, the difference
/// subcarrier and RDS are all at known frequencies, so measuring their levels
/// says immediately whether the problem is the receiver or the transmitter.
fn mpx_report(mhz: f64) {
    use common::{Hz, Sps};
    use dsp::rds::RdsDemod;
    use dsp::{FirDecim, FmDemod, StereoDecoder};
    use std::f64::consts::TAU;

    let rate = 2_304_000.0;
    let Some(entry) = devices::list().into_iter().next() else {
        println!("no radio found");
        return;
    };
    let mut dev = match devices::open(&entry) {
        Ok(d) => d,
        Err(e) => {
            println!("open failed: {e}");
            return;
        }
    };
    dev.set_rate(Sps(rate as u64)).ok();
    dev.set_center(Hz((mhz * 1e6) as u64)).ok();
    dev.set_gain("tuner", common::device::GainMode::Auto).ok();
    let mut stream = match dev.start_rx() {
        Ok(s) => s,
        Err(e) => {
            println!("start failed: {e}");
            return;
        }
    };

    let dec = 7usize;
    let if_rate = rate / dec as f64;
    let mut iff = FirDecim::design_hz(rate, dec, 132_000.0, 70.0);
    let mut fm = FmDemod::new(if_rate, 75_000.0);
    let mut st = StereoDecoder::new(if_rate);
    let mut rds = RdsDemod::new(if_rate);
    let (mut iq, mut disc) = (Vec::new(), Vec::new());
    let (mut l, mut r, mut bits) = (Vec::new(), Vec::new(), Vec::new());

    let g = |x: &[f32], f: f64| {
        let k = TAU * f / if_rate;
        let c = 2.0 * k.cos();
        let (mut a, mut b) = (0.0f64, 0.0f64);
        for &v in x {
            let t = v as f64 + c * a - b;
            b = a;
            a = t;
        }
        (a * a + b * b - c * a * b).sqrt() / x.len() as f64
    };

    let start = common::time::Instant::now();
    let mut n = 0;
    while start.elapsed().as_secs() < 12 {
        let Ok(buf) = stream.read() else { break };
        iq.clear();
        iff.process(&buf.samples, &mut iq);
        disc.clear();
        fm.process(&iq, &mut disc);
        st.process(&disc, &mut l, &mut r);
        bits.clear();
        rds.process(&disc, st.phases(), &mut bits);
        n += 1;
        if n % 12 != 0 {
            continue;
        }
        let db = |v: f64, r: f64| 20.0 * (v / r.max(1e-15)).log10();
        let a1 = g(&disc, 1_000.0);
        println!(
            "pilot19 {:6.1} dB   diff38 {:6.1} dB   rds57 {:6.1} dB   (ref audio 1 kHz)                lock {:.2} blend {:.2} | rds level {:.5} arm {} margin {:.2} locked {}",
            db(g(&disc, 19_000.0), a1),
            db(g(&disc, 38_000.0), a1),
            db(g(&disc, 57_000.0), a1),
            st.lock(),
            st.blend(),
            rds.level(),
            rds.timing().0,
            rds.timing().1,
            rds.timing_locked(),
        );
    }
}

/// Time the per-channel audio chain against real time, which is the only
/// number that decides whether the radio thread can keep draining USB.
fn bench_audio() {
    use common::C32;
    let rate = 2_304_000.0;
    let block = 262_144usize;
    let sig: Vec<C32> = (0..block)
        .map(|i| {
            let p = std::f64::consts::TAU * 0.1 * i as f64;
            C32::new(p.cos() as f32 * 0.5, p.sin() as f32 * 0.5)
        })
        .collect();
    println!("{:5} {:>44} {:>10} {:>10}", "mode", "filters", "x real", "us/block");
    for mode in [radio::Demod::Wfm, radio::Demod::Nfm, radio::Demod::Am] {
        let mut a = radio::Audio::new(120_000.0, rate, mode, 48_000.0);
        a.process(&sig, 0.5);
        let reps = 24;
        let t = common::time::Instant::now();
        for _ in 0..reps {
            a.process(&sig, 0.5);
        }
        let el = t.elapsed().as_secs_f64();
        let audio_secs = reps as f64 * block as f64 / rate;
        println!(
            "{:5} {:>44} {:>9.1}x {:>9.0}",
            mode.label(),
            a.cost(),
            audio_secs / el,
            el / reps as f64 * 1e6
        );
    }
}

/// Replay a capture through the whole receiver, block by block, and report
/// where throughput drops.
///
/// A lag spike is one block that took longer than the samples in it, so a mean
/// says nothing: the worst blocks, how often they come and which stage was in
/// them are the whole of the answer. The graph is the one the scanner table
/// puts on the capture's frequency, the same as `--replay`, so what is timed
/// is what the live receiver runs.
fn bench_iq(spec: &str, block: usize) -> anyhow::Result<()> {
    let (path, given) =
        sources::parse_spec(spec).map_err(|e| anyhow::anyhow!("--bench-iq: {e}"))?;
    let path = path.display().to_string();
    let src = sources::FileSource::open_as(std::path::Path::new(&path), given)?;
    let buf = src.read_all()?;
    if buf.samples.is_empty() {
        anyhow::bail!("{path} holds no samples");
    }
    let rate = buf.rate.as_f64().max(1.0);
    let block = block.clamp(1, buf.samples.len());
    let block_secs = block as f64 / rate;
    let per_pass = buf.samples.len() / block;
    // Enough blocks that a percentile means something, and a bound so a long
    // capture is not run twice for nothing.
    let passes = (200usize.div_ceil(per_pass.max(1))).clamp(1, 20);

    let mut rx = radio::replay_receiver(&buf, None)?;
    let labels: Vec<String> = rx.node_costs().into_iter().map(|(l, _)| l).collect();
    println!(
        "{path}\n{:.4} MHz at {:.3} MS/s, {:.2} s, {} nodes",
        buf.center.as_f64() / 1e6,
        rate / 1e6,
        buf.samples.len() as f64 / rate,
        labels.len(),
    );
    println!(
        "block {block} samples ({:.2} ms), {} blocks a pass, {passes} pass(es){}\n",
        block_secs * 1e3,
        per_pass,
        if passes > 1 { ", so the file repeats" } else { "" },
    );

    /// One block's measurement: how long it took and where it went.
    struct Blk {
        us: f64,
        top: [(usize, u64); 3],
    }
    let mut blocks: Vec<Blk> = Vec::with_capacity(per_pass * passes);
    let mut prev: Vec<u64> = rx.node_costs().into_iter().map(|(_, us)| us).collect();
    let mut delta = vec![0u64; prev.len()];
    let wall = common::time::Instant::now();
    for _ in 0..passes {
        for chunk in buf.samples.chunks(block) {
            if chunk.len() < block {
                break;
            }
            let t = common::time::Instant::now();
            if rx.process(chunk).is_err() {
                anyhow::bail!("the graph refused a block");
            }
            let us = t.elapsed().as_secs_f64() * 1e6;
            // Read outside the timed region: the strings it allocates would
            // otherwise be counted as the graph's own cost.
            let now = rx.node_costs();
            for (i, d) in delta.iter_mut().enumerate() {
                *d = now.get(i).map(|(_, us)| *us).unwrap_or(0).saturating_sub(prev[i]);
            }
            let mut top = [(0usize, 0u64); 3];
            for (i, &d) in delta.iter().enumerate() {
                if d > top[2].1 {
                    top[2] = (i, d);
                    top.sort_by_key(|t| std::cmp::Reverse(t.1));
                }
            }
            for (i, (_, us)) in now.iter().enumerate() {
                prev[i] = *us;
            }
            let _ = rx.rows(common::time::Instant::now());
            blocks.push(Blk { us, top });
        }
    }
    let wall = wall.elapsed().as_secs_f64();
    if blocks.len() < 8 {
        anyhow::bail!(
            "only {} blocks: use a longer capture or a smaller --bench-block",
            blocks.len()
        );
    }

    // The first blocks allocate, fault in pages and open the sources the
    // detector finds, so they say nothing about a steady state.
    const WARM: usize = 4;
    let timed = &blocks[WARM..];
    let mut sorted: Vec<f64> = timed.iter().map(|b| b.us).collect();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let at = |q: f64| sorted[(((sorted.len() - 1) as f64) * q) as usize];
    let x = |us: f64| block_secs * 1e6 / us.max(1e-9);
    let median = at(0.5);
    println!(
        "{} blocks timed, {:.2} s of signal in {wall:.2} s wall, {:.1}x mean",
        timed.len(),
        timed.len() as f64 * block_secs,
        timed.len() as f64 * block_secs / wall.max(1e-9),
    );
    println!(
        "\n{:>8} {:>10} {:>10}\n{:>8} {:>9.2}x {:>9.2}\n{:>8} {:>9.2}x {:>9.2}\n{:>8} {:>9.2}x {:>9.2}\n{:>8} {:>9.2}x {:>9.2}\n{:>8} {:>9.2}x {:>9.2}",
        "",
        "x real",
        "ms",
        "median",
        x(median),
        median / 1e3,
        "p90",
        x(at(0.90)),
        at(0.90) / 1e3,
        "p99",
        x(at(0.99)),
        at(0.99) / 1e3,
        "worst",
        x(sorted[sorted.len() - 1]),
        sorted[sorted.len() - 1] / 1e3,
        "best",
        x(sorted[0]),
        sorted[0] / 1e3,
    );
    let over = timed.iter().filter(|b| b.us > block_secs * 1e6).count();
    println!(
        "{over} block(s) slower than real time, {} over three times the median",
        timed.iter().filter(|b| b.us > 3.0 * median).count(),
    );

    // A trace of the whole run, with the slowest block in each column, since
    // it is the lows that are being looked for and a mean hides them.
    const COLS: usize = 96;
    let bars = [
        ' ', '\u{2581}', '\u{2582}', '\u{2583}', '\u{2584}', '\u{2585}', '\u{2586}', '\u{2587}',
        '\u{2588}',
    ];
    let per_col = timed.len().div_ceil(COLS).max(1);
    let worst_x = sorted[sorted.len() - 1];
    let trace: String = timed
        .chunks(per_col)
        .map(|c| {
            let slow = c.iter().map(|b| b.us).fold(0.0f64, f64::max);
            let f = (slow / worst_x).clamp(0.0, 1.0);
            bars[(f * (bars.len() - 1) as f64).round() as usize]
        })
        .collect();
    println!("\ntime in a block, tall is slow, full height is {:.1} ms\n{trace}", worst_x / 1e3);

    // How regularly the slow blocks arrive. A spike that comes every N blocks
    // is something running on a period, and the period says which thing.
    let slow: Vec<usize> =
        timed.iter().enumerate().filter(|(_, b)| b.us > 2.0 * median).map(|(i, _)| i).collect();
    if slow.len() > 2 {
        let mut gaps: Vec<usize> = slow.windows(2).map(|w| w[1] - w[0]).collect();
        gaps.sort_unstable();
        let g = gaps[gaps.len() / 2];
        println!(
            "\n{} slow blocks, typically {g} blocks apart ({:.0} ms), spread {}..{}",
            slow.len(),
            g as f64 * block_secs * 1e3,
            gaps[0],
            gaps[gaps.len() - 1],
        );
    }

    let name = |i: usize| labels.get(i).map(String::as_str).unwrap_or("?");
    println!("\n{:>7} {:>9} {:>8}  where the time went", "block", "ms", "x real");
    let mut order: Vec<usize> = (0..timed.len()).collect();
    order.sort_by(|&a, &b| timed[b].us.partial_cmp(&timed[a].us).unwrap());
    for &i in order.iter().take(12) {
        let b = &timed[i];
        let where_ = b
            .top
            .iter()
            .filter(|(_, us)| *us > 0)
            .map(|(n, us)| format!("{} {:.2} ms", name(*n), *us as f64 / 1e3))
            .collect::<Vec<_>>()
            .join(", ");
        println!("{:>7} {:>9.2} {:>7.2}x  {where_}", i + WARM, b.us / 1e3, x(b.us));
    }

    // Past a hundred per cent between them: independent nodes run beside
    // each other, so the shares are of one core's time and not of the wall.
    println!("\n{:>12} {:>10} {:>9}  node", "total ms", "% of wall", "us/block");
    let mut totals: Vec<(String, u64)> = rx.node_costs();
    totals.sort_by_key(|t| std::cmp::Reverse(t.1));
    for (label, us) in totals.into_iter().take(15).filter(|(_, us)| *us > 0) {
        println!(
            "{:>12.1} {:>9.1}% {:>9.0}  {label}",
            us as f64 / 1e3,
            us as f64 / 1e6 / wall * 100.0,
            us as f64 / blocks.len() as f64,
        );
    }

    // Inside the composites, where a node reports its own parts. The p95 is
    // what the chain view shows and is the number a spike lives in.
    for n in rx.topology().nodes.iter().filter(|n| !n.phases.is_empty()) {
        println!("\n{:>10} {:>10} {:>9}  {} phases", "p95 us", "mean us", "calls", n.label);
        let mut ph = n.phases.clone();
        ph.sort_by_key(|p| std::cmp::Reverse(p.1.p95_us));
        for (name, c) in ph.iter().filter(|(_, c)| c.calls > 0) {
            println!("{:>10} {:>10.0} {:>9}  {name}", c.p95_us, c.mean_us, c.calls);
        }
    }
    Ok(())
}

/// How long a retune actually costs, which decides whether a drag can send one
/// per frame.
fn bench_tune() {
    use common::Hz;
    let Some(entry) = devices::list().into_iter().next() else {
        println!("no radio found");
        return;
    };
    println!("using {}", entry.label);
    let mut dev = match devices::open(&entry) {
        Ok(d) => d,
        Err(e) => {
            println!("open failed: {e}");
            return;
        }
    };
    let mut best = f64::MAX;
    let mut worst: f64 = 0.0;
    let mut total = 0.0;
    const N: usize = 60;
    for i in 0..N {
        let f = 95_000_000 + (i as u64 % 20) * 25_000;
        let t = common::time::Instant::now();
        let _ = dev.set_center(Hz(f));
        let ms = t.elapsed().as_secs_f64() * 1e3;
        best = best.min(ms);
        worst = worst.max(ms);
        total += ms;
    }
    println!(
        "set_center x{N}:  min {best:.2} ms   mean {:.2} ms   max {worst:.2} ms",
        total / N as f64
    );
    println!("a 60 fps drag spends {:.0}% of each frame retuning", total / N as f64 / 16.7 * 100.0);
}

/// Frames still delivered while the centre is being dragged.
///
/// A drag issues one retune per displayed frame, and a retune blocks the thread
/// that reads samples, so without coalescing the spectrum stops updating for as
/// long as the drag lasts.
fn bench_pan() {
    use common::{Hz, Sps};
    let Some(entry) = devices::list().into_iter().next() else {
        println!("no radio found");
        return;
    };
    println!("using {}", entry.label);
    let r = radio::Radio::start(entry, Hz(95_800_000), Sps(2_304_000), 0.0, 2048, || {});

    let count = |label: &str, drag: bool| {
        // Settle, then count for three seconds.
        std::thread::sleep(common::time::Duration::from_millis(600));
        while r.frames.try_recv().is_ok() {}
        let t = common::time::Instant::now();
        let mut n = 0;
        let mut step = 0u64;
        while t.elapsed() < common::time::Duration::from_secs(3) {
            if drag {
                // One per frame at 60 fps, which is what a drag produces.
                step = (step + 1) % 200;
                r.send(radio::Cmd::Center(Hz(95_800_000 + step * 500)));
            }
            while r.frames.try_recv().is_ok() {
                n += 1;
            }
            std::thread::sleep(common::time::Duration::from_millis(16));
        }
        println!("{label:22}  {:.1} frames/s", n as f64 / 3.0);
    };
    count("idle", false);
    count(
        if std::env::var("SR_TUNE_GAP_MS").as_deref() == Ok("0") {
            "dragging, uncoalesced"
        } else {
            "dragging the centre"
        },
        true,
    );
    r.send(radio::Cmd::Stop);
    std::thread::sleep(common::time::Duration::from_millis(300));
}

/// Decode a capture, or a directory of them, and print what came out.
///
/// This is the short loop: record once, then run this after every change to
/// a slicer or a protocol and see immediately whether the same burst now
/// decodes. No radio, no waiting for a device to transmit, and the same
/// answer every time.
/// Run the decoders over a packet log.
///
/// The log stores what the demodulator produced rather than what a decoder
/// made of it, so this is not a printout of old conclusions: the protocols
/// run again, now, over the bursts as they were heard. A decoder written
/// after the log was written gets its chance at every burst in it, and a
/// decoder that has since been fixed shows what it used to get wrong.
fn replay_log(path: &std::path::Path) -> anyhow::Result<()> {
    let bursts = wspkt::read(path)?;
    if bursts.is_empty() {
        anyhow::bail!("{} holds no bursts", path.display());
    }
    let protocols = decode::Protocols::all();
    let (mut decoded, mut silent) = (0, 0);
    for p in &bursts {
        let when = crate::segments::when(p.carrier.at_us).format("%H:%M:%S").to_string();
        let mhz = p.center_hz() as f64 / 1e6;
        let pulses = match p.keying.as_ref().map(|k| &k.symbols) {
            Some(common::packet::Symbols::Pulses(v)) => v.clone(),
            _ => Vec::new(),
        };
        if pulses.is_empty() {
            let bytes = p.bytes();
            println!(
                "{when}  {mhz:10.4} MHz  {:>4} B  {}",
                bytes.len(),
                bytes.iter().map(|x| format!("{x:02x}")).collect::<String>()
            );
            decoded += 1;
            continue;
        }
        let reports = protocols.decode_all(&pulses);
        if reports.is_empty() {
            silent += 1;
            println!(
                "{when}  {mhz:10.4} MHz  {:>4} pulses  {:>5.1} dB  unclaimed",
                pulses.len(),
                p.carrier.snr_db,
            );
        }
        for r in reports {
            decoded += 1;
            println!(
                "{when}  {mhz:10.4} MHz  {:>4} pulses  {:>5.1} dB  {:<22} {}",
                pulses.len(),
                p.carrier.snr_db,
                r.model,
                r.fields_line(),
            );
        }
    }
    println!("\n{} burst(s): {decoded} decoded, {silent} unclaimed", bursts.len());
    Ok(())
}

/// Scan a band headless: the receiver as the window runs it, with every
/// packet printed as it arrives instead of listed.
///
/// The same radio thread, the same scanner table and the same decode
/// switch as the interactive receiver, so what this prints is what the
/// window would list, one line per packet in the list's columns. For a
/// capture on disk, `--replay` does the same from the file.
struct Scan {
    mhz: f64,
    span_khz: f64,
    want: Option<String>,
    packet_log: Option<PathBuf>,
    survey: Option<PathBuf>,
    gps: Option<gps::Transport>,
    location: Option<(f64, f64)>,
    ha: Option<nodes::Publish>,
    gains: Vec<(String, common::GainMode)>,
    dc_on: bool,
    print: bool,
}

#[derive(Default)]
struct SeenRunning(bool);

impl SeenRunning {
    fn ended(&mut self, running: bool) -> bool {
        let ended = self.0 && !running;
        self.0 |= running;
        ended
    }
}

fn scan(options: Scan) {
    let Scan { mhz, span_khz, want, packet_log, survey, gps, location, ha, gains, dc_on, print } =
        options;
    use common::{Hz, Sps};
    eprintln!("listing radios");
    let all = devices::list();
    for d in &all {
        eprintln!("  {}", d.label);
    }
    let Some(entry) = want
        .as_ref()
        .and_then(|w| {
            all.iter().find(|d| d.label.to_lowercase().contains(&w.to_lowercase())).cloned()
        })
        .or_else(|| all.into_iter().next())
    else {
        println!("no radio found");
        return;
    };
    let rate = span_khz * 1e3;
    let r = radio::Radio::start(
        entry.clone(),
        Hz((mhz * 1e6) as u64),
        Sps(rate as u64),
        0.0,
        1024,
        || {},
    );
    for (stage, mode) in gains.clone() {
        r.send(radio::Cmd::GainStage(stage, mode));
    }
    r.send(radio::Cmd::DcBlock(dc_on));
    r.send(radio::Cmd::Decode(true));
    if let Some((lat, lon)) = location {
        r.send(radio::Cmd::Location(lat, lon));
    }
    r.send(radio::Cmd::PacketLog(packet_log.clone()));
    r.send(radio::Cmd::Survey(survey.clone()));
    if let Some(p) = ha.clone() {
        eprintln!("publishing devices to {}:{}", p.broker.host, p.broker.port);
        r.send(radio::Cmd::HomeAssistant(Some(p)));
    }
    if let Some(t) = gps.clone() {
        r.send(radio::Cmd::Gps(Some(t)));
    }
    eprintln!(
        "scanning {:.4} MHz at {:.3} MS/s on {}; packet log {}; ctrl-c stops",
        mhz,
        rate / 1e6,
        entry.label,
        packet_log.as_ref().map(|d| d.display().to_string()).unwrap_or_else(|| "off".into())
    );
    if print {
        println!("{}", row::Reception::line_header());
    }
    let start = common::time::Instant::now();
    let mut n = 0u64;
    let requested = gains.clone();
    let mut gain_shown = String::new();
    let mut seen_running = SeenRunning::default();
    loop {
        // The spectrum frames are for a window; drained so the radio thread
        // never waits on a display that is not there.
        while r.frames.try_recv().is_ok() {}
        let gain = gain_line(&r.status.radio().stages);
        if !gain.is_empty() && gain != gain_shown {
            if gain_shown.is_empty()
                && let Err(e) = check_gains(&requested, &r.status.radio().stages)
            {
                eprintln!("gain: {e}");
                break;
            }
            eprintln!("gain {gain}");
            gain_shown = gain;
        }
        match r.decodes.recv_timeout(common::time::Duration::from_millis(500)) {
            Ok(recs) => {
                for rec in recs {
                    n += 1;
                    if print {
                        println!("{}", rec.line(start));
                    }
                }
            }
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                if let Some(e) = r.status.error.lock().clone() {
                    eprintln!("radio: {e}");
                    break;
                }
                if seen_running.ended(r.status.running.load(std::sync::atomic::Ordering::Relaxed)) {
                    break;
                }
            }
            Err(crossbeam_channel::RecvTimeoutError::Disconnected) => {
                if let Some(e) = r.status.error.lock().clone() {
                    eprintln!("radio: {e}");
                }
                break;
            }
        }
    }
    eprintln!("{n} packets");
}

/// List a call log, and write each over out as a WAV when asked.
///
/// The recordings are Opus inside the log's own records, which nothing else
/// opens, so this is how they leave: a table to find the over by, and a
/// folder of WAVs any player, spectrogram or transcriber reads.
fn list_calls(path: &std::path::Path, wavs: Option<&std::path::Path>) -> anyhow::Result<()> {
    let calls = calllog::read(path)?;
    if calls.is_empty() {
        anyhow::bail!("{} holds no calls", path.display());
    }
    let mut seconds = 0.0;
    for (k, c) in calls.iter().enumerate() {
        let when = crate::segments::when(c.at_us).format("%H:%M:%S").to_string();
        seconds += c.seconds();
        println!(
            "{when}  {:10.4} MHz  {:<8} {:>12} -> {:<12} {:>6.1} s  peak {:>5.2}",
            c.channel_hz as f64 / 1e6,
            c.system,
            c.from.as_deref().unwrap_or(""),
            c.to.as_deref().unwrap_or(""),
            c.seconds(),
            c.peak,
        );
        let Some(dir) = wavs else { continue };
        let Some(speech) = c.speech() else {
            eprintln!("call {k} did not decode");
            continue;
        };
        let name = calllog::wav_name(c, k);
        if let Err(e) = mix::write_wav(&dir.join(&name), &speech) {
            eprintln!("{name}: {e}");
        }
    }
    println!("{} calls, {seconds:.0} s of speech", calls.len());
    Ok(())
}

fn replay(spec: &str) -> anyhow::Result<()> {
    let (path, given) = sources::parse_spec(spec).map_err(|e| anyhow::anyhow!("--replay: {e}"))?;
    let path = path.as_path();
    if path.extension().and_then(|s| s.to_str()) == Some("wspkt") {
        return replay_log(path);
    }
    let mut files: Vec<std::path::PathBuf> = if path.is_dir() {
        std::fs::read_dir(path)?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| {
                matches!(
                    p.extension().and_then(|s| s.to_str()),
                    Some("cu8" | "cs8" | "cs16" | "cf32" | "data")
                )
            })
            .collect()
    } else {
        vec![path.to_path_buf()]
    };
    files.sort();
    if files.is_empty() {
        anyhow::bail!("no captures in {}", path.display());
    }

    let (mut decoded, mut unknown) = (0, 0);
    for f in &files {
        let name = f.file_name().and_then(|s| s.to_str()).unwrap_or("");
        match radio::replay_as(f, given) {
            Ok(recs) if recs.is_empty() => println!("{name}: nothing decoded"),
            Ok(recs) => {
                for r in &recs {
                    if !r.is_known() {
                        unknown += 1;
                    } else {
                        decoded += 1;
                    }
                    println!(
                        "{name}: {:.4} MHz {} {:>6.1} dBFS {:>5.1} dB  {:<22} {:>3} B  {}",
                        r.freq() / 1e6,
                        r.modulation(),
                        r.rssi_dbfs(),
                        r.snr_db(),
                        r.protocol(),
                        r.bytes().len(),
                        r.detail(),
                    );
                }
            }
            Err(e) => println!("{name}: {e}"),
        }
    }
    println!("\n{} capture(s): {decoded} decoded, {unknown} unknown", files.len());
    Ok(())
}

/// Command line surface.
///
/// The interactive receiver is what running this with no arguments gives you.
/// Everything else is either a diagnostic that prints numbers and exits, or a
/// switch that sets the receiver up so a session can be reproduced without a
/// dozen clicks first.
/// `53.64,-6.65` as a pair of degrees.
/// `LAT,LON` in decimal degrees, from the command line or the station field.
/// A GPS source as the operator writes one on the command line.
fn parse_gps(s: &str) -> Result<gps::Transport, String> {
    gps::Transport::parse(s)
        .ok_or_else(|| format!("{s:?} is not a serial port, a modem or a gpsd address"))
}

/// `homeassistant.local`, `host:1883`, or `mqtt://user:pass@host:1883`.
///
/// One argument rather than five, because what a person has in front of them
/// is the line their broker is described by somewhere else.
fn parse_broker(s: &str) -> Result<nodes::Publish, String> {
    let rest = s.trim().trim_start_matches("mqtt://");
    if rest.is_empty() {
        return Err("expected [user:password@]host[:port]".into());
    }
    let (creds, hostport) = match rest.rsplit_once('@') {
        Some((c, h)) => (Some(c), h),
        None => (None, rest),
    };
    let common::addr::HostPort { host, port } =
        common::addr::HostPort::parse(hostport, 1883).map_err(|e| e.to_string())?;
    let (username, password) = match creds {
        Some(c) => match c.split_once(':') {
            Some((u, p)) => (u.to_string(), p.to_string()),
            None => (c.to_string(), String::new()),
        },
        None => (String::new(), String::new()),
    };
    let broker = nodes::Broker { port, username, password, ..nodes::Broker::new(&host) };
    Ok(nodes::Publish { broker, spaces: session::DEFAULT_HA_SPACES.into(), buses: true })
}

/// `8931` or `127.0.0.1:8931`, for a server's address.
///
/// A bare port means loopback: a socket that drives the receiver should not
/// be offered to a network by leaving a host out.
///
/// Where to serve something, or nowhere.
///
/// A word for "nowhere" is an answer to the question the option asks rather
/// than a bad answer, so it parses rather than failing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Listen(pub Option<std::net::SocketAddr>);

impl std::str::FromStr for Listen {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        if matches!(s.trim().to_ascii_lowercase().as_str(), "off" | "no" | "none") {
            return Ok(Self(None));
        }
        common::addr::listen(s, std::net::Ipv4Addr::LOCALHOST.into())
            .map(|a| Self(Some(a)))
            .map_err(|e| format!("{s:?}: {e}"))
    }
}

/// Where the span is served over iqstream, and whether the dial goes with it.
///
/// `1234`, `0.0.0.0:1234`, `1234,tune`, or `off`. A bare port binds every
/// interface rather than loopback, because a stream nothing outside this
/// machine can reach is not worth serving; MCP defaults the other way because
/// it is an agent driving this receiver rather than a decoder reading it.
#[derive(Clone, Debug, PartialEq)]
pub struct Serve(pub Option<crate::chain::IqStreamPlan>);

impl std::str::FromStr for Serve {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let (addr, rest) = match s.split_once(',') {
            Some((a, r)) => (a.trim(), r.trim()),
            None => (s.trim(), ""),
        };
        if matches!(addr.to_ascii_lowercase().as_str(), "off" | "no" | "none") {
            return Ok(Self(None));
        }
        let tunable = match rest.to_ascii_lowercase().as_str() {
            "" => false,
            "tune" | "tunable" => true,
            other => return Err(format!("{other:?} is not `tune`")),
        };
        let addr = common::addr::listen(addr, std::net::Ipv4Addr::UNSPECIFIED.into())
            .map_err(|e| format!("{addr:?}: {e}"))?;
        Ok(Self(Some(crate::chain::IqStreamPlan { addr, tunable })))
    }
}

/// A recording to open as a receiver, and what its name does not say.
///
/// `x.cu8`, `x.iq,rate=250k,format=cs16`, `x.iq,rate=2.4M,centre=433.92M`: a
/// capture from another program is named for what it holds rather than in the
/// rtl_433 convention, and a soak run or a script has no file dialog to
/// describe it in.
#[derive(Clone, Debug, PartialEq)]
pub struct CaptureSpec {
    pub path: PathBuf,
    pub meta: sources::FileMeta,
}

impl std::str::FromStr for CaptureSpec {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let (path, meta) = sources::parse_spec(s)?;
        Ok(Self { path, meta })
    }
}

/// A radio this receiver is not listening to, handed out beside the span.
///
/// `1`, `RTL2838`, `1,2.4M`, `1,2.4M,433.92`: which radio, then optionally the
/// rate and where to park it. The radio is its position in the receiver list
/// or a piece of its label. Its dial is always offered, since nothing here is
/// watching it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ServeTuner(pub crate::chain::TunerServePlan);

impl std::str::FromStr for ServeTuner {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        let mut parts = s.split(',').map(str::trim);
        let radio = parts.next().unwrap_or_default().to_string();
        if radio.is_empty() {
            return Err("name a radio, by its number in the list or by its label".into());
        }
        let rate = match parts.next().filter(|p| !p.is_empty()) {
            Some(r) => Some(common::Sps(parse_rate(r)? as u64)),
            None => None,
        };
        let center = match parts.next().filter(|p| !p.is_empty()) {
            Some(c) => Some(common::Hz::parse_mhz(c)?),
            None => None,
        };
        Ok(Self(crate::chain::TunerServePlan {
            radio,
            // Filled in from --iqstream-listen once the arguments are read,
            // because a tuner is served on the same port as the span.
            addr: std::net::SocketAddr::from(([0, 0, 0, 0], 0)),
            stream: String::new(),
            rate,
            center,
        }))
    }
}

fn parse_gain_stage(s: &str) -> Result<(String, f32), String> {
    let (name, db) = s.split_once('=').ok_or("expected STAGE=DB, as lna=32")?;
    let name = name.trim();
    if name.is_empty() {
        return Err("the stage has no name".into());
    }
    let db: f32 = db.trim().parse().map_err(|_| format!("{:?} is not a gain in dB", db.trim()))?;
    if !db.is_finite() {
        return Err("the gain is not a number".into());
    }
    Ok((name.to_string(), db))
}

fn check_gains(
    requests: &[(String, common::GainMode)],
    stages: &[(common::GainStage, common::GainMode)],
) -> Result<(), String> {
    for (name, mode) in requests {
        let common::GainMode::Manual(db) = mode else { continue };
        if name == "tuner" {
            continue;
        }
        let Some((stage, _)) = stages.iter().find(|(s, _)| s.name == *name) else {
            let known: Vec<&str> = stages.iter().map(|(s, _)| s.name.as_str()).collect();
            return Err(format!("no {name} stage on this radio, it has {}", known.join(", ")));
        };
        if !stage.range.contains(db) {
            return Err(format!(
                "{name} takes {} to {} dB, not {db}",
                stage.range.start(),
                stage.range.end()
            ));
        }
    }
    Ok(())
}

fn gain_line(stages: &[(common::GainStage, common::GainMode)]) -> String {
    stages
        .iter()
        .map(|(stage, mode)| match mode {
            common::GainMode::Auto => format!("{} auto", stage.name),
            common::GainMode::Manual(db) => format!("{} {db} dB", stage.name),
        })
        .collect::<Vec<_>>()
        .join(", ")
}

fn gain_requests(
    rf_gain: Option<f32>,
    stages: &[(String, f32)],
) -> Vec<(String, common::GainMode)> {
    rf_gain
        .map(|db| ("tuner".to_string(), common::GainMode::Manual(db)))
        .into_iter()
        .chain(stages.iter().map(|(name, db)| (name.clone(), common::GainMode::Manual(*db))))
        .collect()
}

/// `2.4M`, `2400k` or `2400000`, all of which mean the same rate.
fn parse_rate(s: &str) -> Result<f64, String> {
    sources::parse_si(s.trim())
        .filter(|n| *n > 0.0)
        .ok_or_else(|| format!("{s:?} is not a sample rate"))
}

pub fn parse_location(s: &str) -> Result<(f64, f64), String> {
    let (a, o) = s.split_once(',').ok_or("expected LAT,LON")?;
    let lat: f64 = a.trim().parse().map_err(|_| "latitude is not a number")?;
    let lon: f64 = o.trim().parse().map_err(|_| "longitude is not a number")?;
    if !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
        return Err("outside the range of a coordinate".into());
    }
    Ok((lat, lon))
}

#[derive(Parser, Debug)]
#[command(name = "waveshark", about = "Wideband SDR receiver and RF protocol analyser", version)]
struct Args {
    #[command(subcommand)]
    command: Option<share_args::Command>,

    /// Start tuned to this frequency, in MHz, and listening to it. Repeat it
    /// to open several channels at once, which are mixed together
    #[arg(long, value_name = "MHZ")]
    tune: Vec<f64>,

    /// Demodulator to start in
    #[arg(long, value_enum, default_value_t = Mode::Wfm)]
    mode: Mode,

    /// Start at the nearest span to this, in kHz, narrowing in software when
    /// the radio cannot sample that slowly
    #[arg(long, value_name = "KHZ")]
    span: Option<f64>,

    /// Pick a radio by name, for when several are plugged in
    #[arg(long, value_name = "NAME")]
    device: Option<String>,

    /// Total tuner gain in dB, distributed across the radio's stages
    #[arg(long, value_name = "DB")]
    rf_gain: Option<f32>,

    /// One gain stage by the name the radio gives it, after `--rf-gain`:
    /// `amp=14`, `lna=32`, `vga=30` on a HackRF. Repeat it for each stage
    #[arg(long, value_name = "STAGE=DB", value_parser = parse_gain_stage)]
    gain_stage: Vec<(String, f32)>,

    /// Offer a network tuner as a radio, as host, host:port, or
    /// rtl_tcp://, spyserver:// or kiwisdr://host:port. Repeatable, and added
    /// to whatever the session already holds
    #[arg(long, value_name = "HOST")]
    stream: Vec<String>,

    /// Open a recorded capture as the receiver and replay it at the rate it
    /// was recorded at, which is what the receiver list's file dialog does.
    /// A name that does not say adds what it holds:
    /// `x.iq,rate=250k,format=cs16,centre=433.92M`
    #[arg(long, value_name = "FILE")]
    capture: Vec<CaptureSpec>,

    /// Write a PNG of the interface and exit
    #[arg(long, value_name = "PATH", num_args = 0..=1, default_missing_value = "/tmp/shot.png")]
    shot: Option<String>,

    /// Seconds to wait before the screenshot, for views that need traffic
    #[arg(long, value_name = "SECS", default_value_t = 6.0)]
    shot_after: f32,

    /// Open on the signal chain view
    #[arg(long)]
    chain: bool,

    /// Open on the flight tracker
    #[arg(long)]
    flights: bool,

    /// Open on the call list
    #[arg(long)]
    calls: bool,

    /// Open on the messages received
    #[arg(long)]
    messages: bool,

    /// Open on the transcript: what the local model read off the audio bus
    #[arg(long)]
    transcript: bool,

    /// Open on the data links: who is talking to whom, and what passed
    #[arg(long)]
    links: bool,

    /// Open on the control links: where the sticks are on every handset heard
    #[arg(long)]
    control: bool,

    /// Open on the channels: what is on each one, and how crowded it is
    #[arg(long)]
    channels: bool,

    /// Start the radio as soon as the window opens, without a click on play
    #[arg(long)]
    run: bool,

    /// Open with a settings dialog up: agent, radio, spectrum, waterfall,
    /// log, scanners, memory, data, app, spyservers or pointing:GROUP:NORAD
    /// (the ISS when bare). For looking at one in a
    /// screenshot
    #[arg(long, value_name = "NAME")]
    settings: Option<String>,

    /// Publish every device heard to this MQTT broker, so Home Assistant
    /// builds them: [user:password@]host[:port]
    #[arg(long, value_name = "BROKER", value_parser = parse_broker)]
    ha_broker: Option<nodes::Publish>,

    /// Publish only these identity spaces, comma separated. `ism,wmbus`, a
    /// house's own sensors and meters, unless given; `all` for everything,
    /// which on a Bluetooth band is every handset walking past
    #[arg(long, value_name = "SPACES")]
    ha_spaces: Option<String>,
    /// Serve a KISS TNC on this address, so packet software can use the
    /// radio: a port, host:port, or `off`. Loopback unless a host is given.
    /// The Packet log settings hold the switch; this overrides it for the
    /// session
    #[arg(long, value_name = "ADDR")]
    kiss_listen: Option<Listen>,

    /// Serve MCP on this address, so an agent can drive this receiver:
    /// a port, or host:port. Loopback unless a host is given. Served on
    /// 127.0.0.1:8931 unless this says otherwise, and `off` turns it off
    #[cfg(feature = "mcp")]
    #[arg(long, value_name = "ADDR", default_value = "8931")]
    mcp_listen: Listen,

    /// Serve the span over IQStream, SpyServer and rtl_tcp on one port, so
    /// another machine can read the same samples: a port, or host:port.
    /// Every interface unless a host is given.
    /// Add `,tune` to let a subscriber move this receiver's dial, which moves
    /// it on this screen too
    #[arg(long, value_name = "ADDR", default_value = "off")]
    iqstream_listen: Serve,

    /// Serve a radio this receiver is not listening to, as its own stream on
    /// the same port: its number in the receiver list or a piece of its
    /// label, then optionally a rate and a frequency in MHz, as
    /// `1,2.4M,433.92`. Repeat it for each radio. Their dials are offered,
    /// since nothing here is watching them
    #[arg(long = "iqstream-tuner", value_name = "RADIO")]
    iqstream_tuners: Vec<ServeTuner>,

    /// Open on the picture, for analogue video
    #[arg(long)]
    video: bool,

    /// Tune here, in MHz, without opening a channel on it
    #[arg(long, value_name = "MHZ")]
    center: Option<f64>,

    /// Open the radio's own controls
    #[arg(long)]
    gain: bool,

    /// Open the scanner table, which decides what runs on which frequency
    #[arg(long)]
    scanners: bool,

    /// Open setup, which is where the cached datasets are listed
    #[arg(long)]
    setup: bool,

    /// Write every burst that decodes into this directory
    #[arg(long, value_name = "DIR", num_args = 0..=1, default_missing_value = "captures")]
    record: Option<PathBuf>,

    /// Start writing the raw span to a file as soon as the radio is running
    #[arg(long)]
    capture_iq: bool,

    /// Write a binary packet log, one file a day. Off unless asked for, and
    /// in the interface the switch is remembered. Defaults to
    /// $XDG_DATA_HOME/waveshark/packets
    #[arg(long, value_name = "DIR", num_args = 0..=1, default_missing_value = "")]
    packet_log: Option<PathBuf>,

    /// Do not write the packet log, whatever the saved setting says
    #[arg(long)]
    no_packet_log: bool,

    /// Record a database of the devices heard and where they were heard. Off
    /// unless asked for. Defaults to
    /// $XDG_DATA_HOME/waveshark/survey.sqlite
    #[arg(long, value_name = "FILE", num_args = 0..=1, default_missing_value = "")]
    survey: Option<PathBuf>,

    /// Do not record a device database, whatever the saved setting says
    #[arg(long)]
    no_survey: bool,

    /// Read the receiver's own position from a GPS other than the local gpsd,
    /// which is looked for anyway: a serial port (/dev/ttyACM0, or
    /// /dev/ttyUSB0@4800), a sub-ghz-modem (modem:/dev/ttyACM0) or a gpsd
    /// address (gpsd:host:port)
    #[arg(long, value_name = "SOURCE", value_parser = parse_gps)]
    gps: Option<gps::Transport>,

    /// Receiver position as LAT,LON in degrees, which lets one ADS-B frame
    /// fix an aircraft instead of needing a matching pair
    #[arg(long, value_name = "LAT,LON", value_parser = parse_location)]
    location: Option<(f64, f64)>,

    /// How much may be written before recording stops
    #[arg(long, value_name = "MB")]
    record_mb: Option<u64>,

    /// Decode a capture, or a directory of them, and print what came out. A
    /// name that does not say adds what it holds:
    /// `x.iq,rate=250k,format=cs16`
    #[arg(long, value_name = "PATH", num_args = 0..=1, default_missing_value = "captures")]
    replay: Option<String>,

    /// With a call log, write every over in it here as a WAV
    #[arg(long, value_name = "DIR")]
    extract_calls: Option<PathBuf>,

    /// Run for this many seconds, then report CPU and span timings
    #[arg(long, value_name = "SECS", num_args = 0..=1, default_missing_value = "12")]
    soak: Option<f32>,

    /// Check the signal path with no display
    #[arg(long, value_name = "MHZ", num_args = 0..=1, default_missing_value = "95.8")]
    probe: Option<f64>,

    /// Decode a channel while probing, the case that used to drop samples
    #[arg(long)]
    listen: bool,

    /// Run the receiver without a window, on the radio at `--tune` and
    /// `--span`, scanning and logging as the window would.
    #[arg(long)]
    headless: bool,

    /// Print every packet to standard output as it arrives, in the packet
    /// list's columns, with or without a window.
    #[arg(long)]
    print_log: bool,

    /// Report what the squelch reads on a frequency
    #[arg(long, value_name = "MHZ", num_args = 0..=1, default_missing_value = "145.5")]
    squelch_probe: Option<f64>,

    /// Report FM multiplex levels
    #[arg(long, value_name = "MHZ", num_args = 0..=1, default_missing_value = "95.8")]
    mpx: Option<f64>,

    /// Leave the centre spur in, for measuring what removing it does
    #[arg(long)]
    no_dc: bool,

    /// Read the M17 streams out of a packet log and report what their
    /// payloads decode to, for tracing a call that arrived silent
    #[arg(long, value_name = "LOG")]
    m17_dump: Option<PathBuf>,

    /// Time a retune
    #[arg(long)]
    bench_tune: bool,

    /// Frames delivered while the centre is dragged
    #[arg(long)]
    bench_pan: bool,

    /// Audio chain throughput
    #[arg(long)]
    bench_audio: bool,

    /// Replay a capture through the receiver and report where throughput
    /// drops, which is where a lag spike comes from
    #[arg(long, value_name = "PATH")]
    bench_iq: Option<String>,

    /// Samples a block for `--bench-iq`. The default is a HackRF transfer,
    /// which is the parcel the live radio hands the graph, so anything that
    /// runs once a block keeps its period
    #[arg(long, value_name = "SAMPLES", default_value_t = 131_072)]
    bench_block: usize,

    /// Download or revalidate the cached datasets and exit, for warming the
    /// cache before going somewhere without a connection
    #[arg(long)]
    fetch_data: bool,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, ValueEnum)]
enum Mode {
    Wfm,
    Nfm,
    Am,
    Usb,
    Lsb,
    Cw,
}

impl From<Mode> for radio::Demod {
    fn from(m: Mode) -> Self {
        match m {
            Mode::Wfm => radio::Demod::Wfm,
            Mode::Nfm => radio::Demod::Nfm,
            Mode::Am => radio::Demod::Am,
            Mode::Usb => radio::Demod::Usb,
            Mode::Lsb => radio::Demod::Lsb,
            Mode::Cw => radio::Demod::Cw,
        }
    }
}

/// What a logged M17 transmission holds, and what the vocoder makes of it.
///
/// The log keeps every stream frame's payload, so a call that sounded wrong
/// can be taken apart afterwards: whether the frames are there, whether their
/// payloads are anything but zero, and what level the speech comes out at.
fn m17_dump(path: &std::path::Path) {
    use decode::m17::Event;
    let packets = match wspkt::read(path) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("cannot read {}: {e}", path.display());
            return;
        }
    };
    let mut runs: Vec<Vec<(u16, [u8; 16])>> = Vec::new();
    let mut setups = 0usize;
    for p in &packets {
        let b = p.bytes();
        if b.is_empty() {
            continue;
        }
        match Event::parse(b) {
            Some(Event::LinkSetup { lsf, .. }) => {
                setups += 1;
                println!("setup: {} to {}", lsf.source(), lsf.destination());
                runs.push(Vec::new());
            }
            Some(Event::StreamFrame { number, payload, .. }) => {
                if runs.is_empty() {
                    runs.push(Vec::new());
                }
                runs.last_mut().unwrap().push((number, payload));
            }
            _ => {}
        }
    }
    println!("{} packets, {setups} link setups, {} streams", packets.len(), runs.len());
    for (i, run) in runs.iter().enumerate().filter(|(_, r)| !r.is_empty()) {
        let zeros = run.iter().filter(|(_, p)| p.iter().all(|b| *b == 0)).count();
        let bytes: Vec<u8> = run.iter().flat_map(|(_, p)| p.iter().copied()).collect();
        let pcm = nodes::m17_nodes::decode_stream_voice(&bytes);
        let peak = pcm.iter().fold(0.0f32, |a, b| a.max(b.abs()));
        let rms = (pcm.iter().map(|v| v * v).sum::<f32>() / pcm.len().max(1) as f32).sqrt();
        let db = |v: f32| 20.0 * v.max(1e-9).log10();
        println!(
            "stream {i}: {} frames, numbers {:?}..{:?}, {zeros} payloads all zero",
            run.len(),
            run.first().map(|(n, _)| *n),
            run.last().map(|(n, _)| *n),
        );
        for (n, p) in run.iter().take(3) {
            println!(
                "  frame {n:>3}: {}",
                p.iter().map(|b| format!("{b:02x}")).collect::<String>()
            );
        }
        println!("  {} samples, peak {:.1} dBFS, rms {:.1} dBFS", pcm.len(), db(peak), db(rms));
        // The payloads as they were on the air, for taking apart with
        // anything else that speaks Codec 2.
        let out = path.with_extension(format!("stream{i}.c2"));
        match std::fs::write(&out, &bytes) {
            Ok(()) => println!("  payloads written to {}", out.display()),
            Err(e) => eprintln!("  cannot write {}: {e}", out.display()),
        }
    }
}

/// Write to the console that started this, if one did.
///
/// A windows-subsystem binary has no console of its own, which is the point:
/// double clicking it must not put a black window behind the receiver. Run
/// from a terminal it should still answer `--help` and print what the
/// offline tools say, and that needs the parent's console attached by hand.
#[cfg(windows)]
fn attach_console() {
    use windows_sys::Win32::System::Console::{ATTACH_PARENT_PROCESS, AttachConsole};
    // SAFETY: no arguments, no handles, and a failure (there is no parent
    // console) is reported by the return value rather than by anything
    // happening.
    unsafe {
        AttachConsole(ATTACH_PARENT_PROCESS);
    }
}

#[cfg(not(windows))]
fn attach_console() {}

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result<()> {
    if let Some(code) = agent::sandbox::run_helper() {
        std::process::exit(code);
    }
    run(Args::parse())
}

#[cfg(target_arch = "wasm32")]
fn main() {}

fn run(args: Args) -> eframe::Result<()> {
    attach_console();

    if let Some(share_args::Command::Share { action, json }) = args.command {
        if let Err(e) = share::run(action, json) {
            eprintln!("share failed: {e:#}");
            std::process::exit(1);
        }
        return Ok(());
    }

    // Registered before anything enumerates: a radio on the network is
    // configuration, and nothing on the bus will reveal it.
    for s in &args.stream {
        match remote::parse_spec(s) {
            Some((proto, addr)) => {
                devices::add_stream(proto, &addr, "");
            }
            None => {
                eprintln!(
                    "--stream {s}: expected host, host:port, or rtl_tcp://, spyserver:// or kiwisdr://host:port"
                );
                std::process::exit(1);
            }
        }
    }
    for c in &args.capture {
        if devices::add_described_capture(c.path.clone(), c.meta).is_none() {
            eprintln!(
                "--capture {}: name it like <what>_<centre>_<rate>.<format>, \
                 e.g. bench_433.92M_250k.cu8, or say what it holds as \
                 {},rate=250k,format=cs16",
                c.path.display(),
                c.path.display()
            );
            std::process::exit(1);
        }
    }

    if args.fetch_data {
        data::fetch_all();
        return Ok(());
    }
    // Before any path that builds a decoder, so a replay and the receiver
    // read with the same descriptions.
    protocols::load();
    if let Some(log) = &args.m17_dump {
        m17_dump(log);
        return Ok(());
    }
    if args.bench_pan {
        bench_pan();
        return Ok(());
    }
    if args.bench_tune {
        bench_tune();
        return Ok(());
    }
    if args.bench_audio {
        bench_audio();
        return Ok(());
    }
    if let Some(path) = &args.bench_iq {
        if let Err(e) = bench_iq(path, args.bench_block) {
            eprintln!("bench failed: {e}");
            std::process::exit(1);
        }
        return Ok(());
    }
    if let Some(mhz) = args.mpx {
        mpx_report(mhz);
        return Ok(());
    }
    if let Some(mhz) = args.squelch_probe {
        squelch_probe(mhz, args.mode.into());
        return Ok(());
    }
    if let Some(mhz) = args.probe {
        probe(mhz, args.listen, args.device.clone(), !args.no_dc);
        return Ok(());
    }
    if args.headless {
        // The agent server hands out the interface's own state, so there is
        // nothing to serve without one. Said rather than ignored: an agent
        // waiting on a port that will never open is a worse failure.
        #[cfg(feature = "mcp")]
        if args.mcp_listen.0.is_some() && std::env::args().any(|a| a == "--mcp-listen") {
            eprintln!("--mcp-listen needs the window: it serves the receiver the interface holds");
            std::process::exit(1);
        }
        // Nothing is written down unless it was asked for. Headless has no
        // session to remember a choice in, so the choice is the command line.
        let log = args
            .packet_log
            .clone()
            .filter(|_| !args.no_packet_log)
            .map(|d| if d.as_os_str().is_empty() { None } else { Some(d) })
            .map(|d| d.or_else(wspkt::PacketLog::default_dir))
            .unwrap_or(None);
        let survey = args
            .survey
            .clone()
            .filter(|_| !args.no_survey)
            .map(|f| if f.as_os_str().is_empty() { None } else { Some(f) })
            .map(|f| f.or_else(wspkt::PacketLog::default_survey_path))
            .unwrap_or(None);
        scan(Scan {
            mhz: args.tune.first().copied().unwrap_or(433.92),
            span_khz: args.span.unwrap_or(2_400.0),
            want: args.device.clone(),
            packet_log: log,
            survey,
            gps: args.gps.clone(),
            location: args.location,
            ha: args.ha_broker.clone().map(|mut p| {
                p.spaces =
                    args.ha_spaces.clone().unwrap_or_else(|| session::DEFAULT_HA_SPACES.into());
                p
            }),
            gains: gain_requests(args.rf_gain, &args.gain_stage),
            dc_on: !args.no_dc,
            print: args.print_log,
        });
        return Ok(());
    }
    if let Some(path) = &args.replay {
        let p = std::path::Path::new(path);
        let done = match p.extension().and_then(|s| s.to_str()) == Some("wscal") {
            true => list_calls(p, args.extract_calls.as_deref()),
            false => replay(path),
        };
        if let Err(e) = done {
            eprintln!("replay failed: {e}");
            std::process::exit(1);
        }
        return Ok(());
    }

    if args.soak.is_some() {
        use tracing_subscriber::prelude::*;
        prof::enable();
        tracing_subscriber::registry().with(prof::Timing).init();
    } else if std::env::var_os("RUST_LOG").is_some() {
        // The window build logs nothing by default, which is right: the
        // interface is where things are said. With RUST_LOG set it should
        // still be possible to see what the radio thread is doing, and
        // without this every tracing call in the receiver went nowhere.
        let _ = tracing_subscriber::fmt()
            .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
            .try_init();
    }

    // Started before the window: on a warm cache the airports are parsed
    // before the first frame that could draw them.
    data::start();
    // One request, so it is asked for before the window and answered while
    // the first frames draw.
    update::check();

    let large = args.shot.is_some();
    window::open(
        large,
        Box::new(move |cc| {
            let mut app = ui::App::new(cc, args.device.as_deref());
            for (stage, mode) in gain_requests(args.rf_gain, &args.gain_stage) {
                app.set_gain(&stage, mode);
            }
            if let Some(khz) = args.span {
                app.set_span(khz * 1e3);
            }
            for mhz in &args.tune {
                app.tune_to(*mhz, args.mode.into());
            }
            // The command line overrides the saved switch in either
            // direction, and says nothing when it is not given: the receiver
            // then does what it was last told in the interface.
            let named = |p: &Option<PathBuf>| p.clone().filter(|d| !d.as_os_str().is_empty());
            if args.no_packet_log || args.packet_log.is_some() {
                app.set_packet_log(args.no_packet_log, named(&args.packet_log));
            }
            if args.no_survey || args.survey.is_some() {
                app.set_survey(args.no_survey, named(&args.survey));
            }
            if let Some(t) = args.gps.clone() {
                app.set_gps(Some(t));
            }
            if let Some((lat, lon)) = args.location {
                app.set_location(lat, lon);
            }
            if let Some(mut p) = args.ha_broker.clone() {
                p.spaces =
                    args.ha_spaces.clone().unwrap_or_else(|| session::DEFAULT_HA_SPACES.into());
                app.publish_to(p);
            }
            // Off unless asked for, unlike the agent server: this one hands
            // the samples themselves to anything that can reach the port, and
            // with `,tune` it hands over the dial as well.
            if let Some(serving) = args.iqstream_listen.0.clone() {
                app.serve_iqstream(serving);
            }
            // A spare radio is served on the same port as the span, which has
            // to be open for there to be one: on its own, --iqstream-tuner
            // opens the default port rather than serving nothing.
            if !args.iqstream_tuners.is_empty() {
                let addr = args.iqstream_listen.0.map(|s| s.addr).unwrap_or_else(|| {
                    std::net::SocketAddr::from(([0, 0, 0, 0], nodes::iqstream_nodes::DEFAULT_PORT))
                });
                let tuners = args
                    .iqstream_tuners
                    .iter()
                    .map(|t| crate::chain::TunerServePlan { addr, ..t.0.clone() })
                    .collect();
                app.serve_tuners(tuners);
            }
            // On unless asked otherwise, on the loopback: an agent that has
            // to be enabled by a flag nobody remembers is an agent nobody
            // uses, and a port on 127.0.0.1 reaches no further than this
            // machine. A port already in use is said once and carried on
            // from, because it is not a reason to refuse to be a receiver.
            match args.kiss_listen {
                Some(Listen(Some(addr))) => app.serve_kiss(addr),
                Some(Listen(None)) => app.stop_kiss(),
                None => {}
            }
            #[cfg(feature = "mcp")]
            if let Some(addr) = args.mcp_listen.0
                && let Err(e) = app.serve_mcp(addr)
            {
                eprintln!("not serving MCP on {addr}: {e}");
            }
            app.shot = args.shot.clone();
            app.shot_after = args.shot_after;
            app.set_print_log(args.print_log);
            if let Some(dir) = args.record.clone() {
                app.record_to(dir, args.record_mb);
            }
            if args.capture_iq {
                app.set_capture(true);
            }
            if args.gain {
                app.show_radio_settings();
            }
            if args.scanners {
                app.show_scanner_settings();
            }
            if args.setup {
                app.show_setup();
            }
            if let Some(mhz) = args.center {
                app.set_center(mhz);
            }
            if args.chain {
                app.show_chain();
            }
            if let Some(name) = &args.settings {
                match (name.as_str(), ui::Settings::parse(name)) {
                    (_, Some(s)) => app.open_settings(s),
                    ("spyservers", None) => app.find_in(directories::Directory::SpyServer),
                    ("network", None) => app.open_network_settings(),
                    ("iqstreams", None) => app.find_in(directories::Directory::IqStream),
                    ("kiwisdrs", None) => app.find_in(directories::Directory::KiwiSdr),
                    (n, None) if n.starts_with("pointing") => {
                        if !app.point_at(n.trim_start_matches("pointing").trim_start_matches(':')) {
                            eprintln!("--settings {name}: expected pointing:GROUP:NORAD");
                        }
                    }
                    (_, None) => eprintln!("--settings {name}: no such dialog"),
                }
            }
            if args.flights {
                app.show_map();
            }
            if args.calls {
                app.show_calls();
            }
            if args.messages {
                app.show_messages();
            }
            if args.transcript {
                app.show_transcript(None);
            }
            if args.video {
                app.show_video();
            }
            if args.links {
                app.show_links();
            }
            if args.control {
                app.show_control();
            }
            if args.channels {
                app.show_channels();
            }
            if args.run {
                app.start_on_open();
            }
            app.soak = args.soak;
            Ok(Box::new(app))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::str::FromStr;

    #[test]
    fn a_radio_still_opening_after_half_a_second_has_not_ended() {
        let mut seen = SeenRunning::default();
        let polls = [false, false, true, true, false];
        assert_eq!(polls.map(|running| seen.ended(running)), [false, false, false, false, true]);
    }

    #[test]
    fn a_gain_stage_the_radio_lacks_or_out_of_range_is_refused_with_what_it_has() {
        use common::{GainMode::Manual, GainStage};
        let stage = |name: &str, hi: f32| {
            (
                GainStage {
                    name: name.into(),
                    label: String::new(),
                    range: 0.0..=hi,
                    values: vec![],
                    step: 0.0,
                    auto: false,
                },
                Manual(0.0),
            )
        };
        let stages = [stage("lna", 40.0), stage("vga", 62.0)];
        let ask = |n: &str, db: f32| vec![(n.to_string(), Manual(db))];
        assert_eq!(check_gains(&ask("lna", 32.0), &stages), Ok(()));
        assert_eq!(check_gains(&ask("tuner", 90.0), &stages), Ok(()));
        assert_eq!(
            check_gains(&ask("amp", 14.0), &stages),
            Err("no amp stage on this radio, it has lna, vga".to_string())
        );
        assert_eq!(
            check_gains(&ask("lna", 50.0), &stages),
            Err("lna takes 0 to 40 dB, not 50".to_string())
        );
        let rtlsdr = [stage("tuner", 49.6)];
        assert_eq!(check_gains(&ask("tuner", 30.0), &rtlsdr), Ok(()));
        assert_eq!(
            check_gains(&ask("lna", 32.0), &rtlsdr),
            Err("no lna stage on this radio, it has tuner".to_string())
        );
    }

    #[test]
    fn a_gain_stage_reads_name_and_db_and_follows_the_total() {
        assert_eq!(parse_gain_stage("lna=32"), Ok(("lna".into(), 32.0)));
        assert_eq!(parse_gain_stage(" amp = 14 "), Ok(("amp".into(), 14.0)));
        assert!(parse_gain_stage("lna").is_err());
        assert!(parse_gain_stage("=32").is_err());
        assert!(parse_gain_stage("lna=loud").is_err());
        assert!(parse_gain_stage("lna=NaN").is_err());

        use common::GainMode::Manual;
        let stages = [("amp".to_string(), 14.0), ("vga".to_string(), 30.0)];
        assert_eq!(
            gain_requests(Some(40.0), &stages),
            vec![
                ("tuner".to_string(), Manual(40.0)),
                ("amp".to_string(), Manual(14.0)),
                ("vga".to_string(), Manual(30.0)),
            ]
        );
        assert_eq!(gain_requests(None, &[]), vec![]);
    }

    /// What an operator types for a spare radio: which one, and optionally
    /// what to run it at and where to park it.
    #[test]
    fn a_served_tuner_reads_its_radio_rate_and_frequency() {
        let bare = ServeTuner::from_str("1").unwrap().0;
        assert_eq!(bare.radio, "1");
        assert_eq!(bare.rate, None, "the stage picks what the radio can do");
        assert_eq!(bare.center, None);

        let full = ServeTuner::from_str("RTL2838, 2.4M, 433.92").unwrap().0;
        assert_eq!(full.radio, "RTL2838");
        assert_eq!(full.rate, Some(common::Sps(2_400_000)));
        assert_eq!(full.center, Some(common::Hz(433_920_000)));

        assert_eq!(ServeTuner::from_str("0,1024k").unwrap().0.rate, Some(common::Sps(1_024_000)));
        assert_eq!(ServeTuner::from_str("0,250000").unwrap().0.rate, Some(common::Sps(250_000)));
        assert!(ServeTuner::from_str("").is_err());
        assert!(ServeTuner::from_str("0,fast").is_err());
        assert!(ServeTuner::from_str("0,2.4M,here").is_err());
    }

    /// What a script opens a recording another program made with, and what a
    /// capture named in the rtl_433 convention still needs, which is nothing.
    #[test]
    fn a_capture_argument_takes_the_rate_and_format_a_name_does_not_carry() {
        let named = CaptureSpec::from_str("fineoffset_433.92M_250k.cu8").unwrap();
        assert_eq!(named.path, PathBuf::from("fineoffset_433.92M_250k.cu8"));
        assert_eq!(named.meta, sources::FileMeta::default(), "the name says it all");

        let told = CaptureSpec::from_str("/tmp/x.iq,rate=250k,format=cs16,centre=433.92M").unwrap();
        assert_eq!(told.path, PathBuf::from("/tmp/x.iq"));
        assert_eq!(told.meta.rate, Some(common::Sps(250_000)));
        assert_eq!(told.meta.format, Some(common::SampleFormat::Cs16));
        assert_eq!(told.meta.center, Some(common::Hz(433_920_000)));

        assert!(CaptureSpec::from_str("/tmp/x.iq,rate=fast").is_err());
        assert!(CaptureSpec::from_str("/tmp/x.iq,depth=8").is_err());

        let args = Args::parse_from([
            "waveshark",
            "--capture",
            "a_433.92M_250k.cu8",
            "--capture",
            "b.iq,rate=2.4M,format=cu8",
        ]);
        assert_eq!(args.capture.len(), 2);
        assert_eq!(args.capture[0].meta.rate, None);
        assert_eq!(args.capture[1].path, PathBuf::from("b.iq"));
        assert_eq!(args.capture[1].meta.rate, Some(common::Sps(2_400_000)));
        assert_eq!(args.capture[1].meta.format, Some(common::SampleFormat::Cu8));
    }

    /// The short decoder loop over somebody else's recording: refused while
    /// nothing says what it holds, read once the argument does, and reading
    /// nothing out of noise either way.
    #[test]
    fn a_replay_reads_a_recording_named_for_nothing_once_the_argument_describes_it() {
        let dir = common::platform::scratch_dir().join("sr_replay_spec");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("someone elses recording.iq");
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let noise: Vec<u8> = (0..500_000)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 56) as u8
            })
            .collect();
        std::fs::write(&path, &noise).unwrap();

        let bare = radio::replay(&path).unwrap_err().to_string();
        assert!(bare.contains("sample format"), "unhelpful: {bare}");

        protocols::load();
        let told = sources::FileMeta {
            rate: Some(common::Sps(250_000)),
            center: Some(common::Hz(433_920_000)),
            format: Some(common::SampleFormat::Cu8),
        };
        let recs = radio::replay_as(&path, told).expect("a described replay");
        assert_eq!(recs.len(), 0, "one second of noise is no receptions");

        let spec = format!("{},rate=250k,centre=433.92M,format=cu8", path.display());
        replay(&spec).expect("a described replay from the command line");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A port is every interface and a tuner goes with it, which is what
    /// makes a receiver on a mast worth serving at all.
    #[test]
    fn a_bare_port_serves_the_network_and_takes_the_dial_only_when_asked() {
        assert_eq!(
            Serve::from_str("1234").unwrap().0,
            Some(crate::chain::IqStreamPlan {
                addr: std::net::SocketAddr::from(([0, 0, 0, 0], 1234)),
                tunable: false,
            })
        );
        assert!(Serve::from_str("1234,tune").unwrap().0.is_some_and(|s| s.tunable));
        assert_eq!(Serve::from_str("off").unwrap().0, None);
        assert!(Serve::from_str("1234,nope").is_err());
        assert_eq!(
            Serve::from_str("localhost:1234").unwrap().0.map(|s| s.addr),
            Some(std::net::SocketAddr::from(([127, 0, 0, 1], 1234)))
        );
        assert_eq!(
            Serve::from_str("0.0.0.0:99999").unwrap_err(),
            "\"0.0.0.0:99999\": \"99999\" is not a port, which is 1 to 65535"
        );
    }

    #[test]
    fn an_agent_listens_on_loopback_unless_told_an_address() {
        let at = |s: &str| Listen::from_str(s).map(|l| l.0);
        assert_eq!(at("8931"), Ok(Some(std::net::SocketAddr::from(([127, 0, 0, 1], 8931)))));
        assert_eq!(at("[::1]:8931"), Ok(Some("[::1]:8931".parse().unwrap())));
        assert_eq!(at("localhost:8931"), Ok(Some("127.0.0.1:8931".parse().unwrap())));
        assert_eq!(at("off"), Ok(None));
        assert_eq!(at("::1"), Err("\"::1\": no port".into()));
    }

    #[test]
    fn a_broker_is_a_host_with_1883_unless_it_says_otherwise() {
        let at = |s: &str| parse_broker(s).map(|p| (p.broker.host, p.broker.port));
        assert_eq!(at("homeassistant.local"), Ok(("homeassistant.local".into(), 1883)));
        assert_eq!(at("mqtt://u:p@pi:1884"), Ok(("pi".into(), 1884)));
        assert_eq!(at("::1"), Ok(("::1".into(), 1883)));
        assert_eq!(at("[::1]:1884"), Ok(("::1".into(), 1884)));
        assert_eq!(at("pi:99999"), Err("\"99999\" is not a port, which is 1 to 65535".into()));
        assert_eq!(at("u:p@:1883"), Err("no host before the port".into()));
        assert_eq!(at("mqtt://u:p@[fd00::1]:1884"), Ok(("fd00::1".into(), 1884)));
        assert_eq!(at("pi local"), Err("an address has no spaces in it".into()));
        let creds = parse_broker("mqtt://u:p@pi").unwrap().broker;
        assert_eq!((creds.username.as_str(), creds.password.as_str()), ("u", "p"));
    }

    #[test]
    fn a_rate_is_written_with_or_without_its_multiplier() {
        assert_eq!(parse_rate("2.4M"), Ok(2_400_000.0));
        assert_eq!(parse_rate(" 250k "), Ok(250_000.0));
        assert_eq!(parse_rate("2400000"), Ok(2_400_000.0));
        assert_eq!(parse_rate("0"), Err("\"0\" is not a sample rate".into()));
        assert_eq!(parse_rate("fast"), Err("\"fast\" is not a sample rate".into()));
    }
}
