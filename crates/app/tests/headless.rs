#![cfg(feature = "rtl_tcp")]

use std::io::{Read, Write};
use std::net::TcpListener;
use std::process::Command;
use std::time::Duration;

#[test]
fn headless_waits_for_a_slow_radio_and_says_why_it_failed_to_open() {
    let server = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = server.local_addr().unwrap().to_string();
    std::thread::spawn(move || {
        for client in server.incoming() {
            let mut client = client.unwrap();
            std::thread::sleep(Duration::from_millis(1500));
            let _ = client.write_all(b"HTTP/1.1 400");
            let _ = client.read(&mut [0; 64]);
        }
    });
    let home = std::env::temp_dir().join(format!("waveshark-headless-{}", std::process::id()));
    std::fs::create_dir_all(&home).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_waveshark"))
        .args(["--headless", "--stream", &format!("rtl_tcp://{addr}"), "--device", &addr])
        .env("HOME", &home)
        .env("XDG_CONFIG_HOME", &home)
        .env("XDG_DATA_HOME", &home)
        .env("XDG_CACHE_HOME", &home)
        .output()
        .unwrap();
    let _ = std::fs::remove_dir_all(&home);

    let said = String::from_utf8_lossy(&out.stderr);
    assert_eq!(said.lines().filter(|l| l.starts_with("radio: ")).count(), 1, "{said}");
    assert_eq!(said.lines().filter(|l| *l == "0 packets").count(), 1, "{said}");
}
