# Changelog

All notable changes to WaveShark are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the project
uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

Entries say what changed for somebody running the receiver. What changed in
the code is in the commit log.

## [Unreleased]

## [0.5.7] - 2026-12-30

### Added

- Intel Mac builds: `.dmg` and bare binaries, without multiplex pictures.
- AUR package and apt.v0l.io Debian repository, published with each release.
- `share` command: send configs, packet logs, device log and captures between your machines.
- E4000 tuner on the NESDR SMArTee XTR and other E4000 dongles, with IF gain stages and offset tuning.
- Remote ID spoofing alerts on Bluetooth aircraft that jump farther than F3411 can fly or clone another's serial.
- `--gain-stage` for one named gain stage, such as `lna=32` or `amp=14` on a HackRF.

### Fixed

- DMR and other voice on the tuned frequency went undecoded where the scanner missed it.
- DMR calls dropped by the automatic scanner when burst splatter widened the channel.
- Amateur 70 cm at 430 to 432 and 438 to 440 MHz had no automatic scanner.
- Empty call list no longer says only M17 makes calls.
- `--headless` ignored `--rf-gain` and ran the radio at its automatic gain.
- Macs without a microphone, such as a Mac mini, stopped the radio as it started.
- `--headless` quit when a radio took more than half a second to open, and hid why one failed.
- Transcript line left as partial when the audio graph was rebuilt mid-read.

## [0.5.6] - 2026-12-16

### Added

- Linux udev rules and a `dvb_usb_rtl28xxu` blacklist for the RTL-SDR, HackRF and Airspy, installed by the packages.

### Changed

- Speech through the inference-bench engine: Whisper reads and Phonon speaks, replacing the built in Whisper, Qwen3-ASR and Kokoro. Without the engine the receiver runs and says what to install.

### Fixed

- Windows and Linux without an NVIDIA driver crashed on start; speech now runs on the CPU.
- TETRA decryption on a GPU that is lost mid search falls back to the CPU instead of crashing.

## [0.5.5] - 2026-11-25

### Fixed

- rtl_tcp sources dropped by the server a moment after connecting.

### Changed

- Every release now includes a source archive with its checksum.

## [0.5.4] - 2026-11-14

### Fixed

- The macOS build runs on a runner GitHub still offers. 0.5.3 was tagged but never published.

## [0.5.3] - 2026-11-14

### Changed

- The agent view comes from the agentbench crates, pinned by revision, on egui 0.37.

## [0.5.2] - 2026-10-19

### Fixed

- Agent shell on macOS: names resolve and a compiler runs.

## [0.5.1] - 2026-10-19

### Added

- Agent view as a coding agent: markdown replies, files in a workspace folder, skills from `~/.agents/skills`, and commands run in a sandbox on Linux and macOS. It asks before using a folder outside the workspace.

## [0.5.0] - 2026-10-14

### Added

- VOR radials and Morse identifiers.
- MSF, DCF77 and TDF time and date.
- System Fusion calls, callsigns and speech.
- NAVTEX bulletins on 518, 490 and 4209.5 kHz, by station, subject and number.
- SSTV PD 50, 90, 120, 160, 180, 240 and 290, received and sent.
- DVB-S2 off a satellite LNB: QPSK to 32APSK, symbol rate measured, pictures and sound.
- DAB and DAB+ sound, the station picked from the ensemble on the channel strip.
- LTE cells, found on every carrier of a span over an LTE downlink or read on a decode channel: PCI, network, tracking area, band, bandwidth, RSRP, RSRQ and neighbouring carriers.
- LTE cells on the cell map, looked up on and sent to beaconDB and WiGLE alongside GSM.
- Aero 10500 bit/s channels, the Aero-H and H+ satellite ACARS downlink.
- Zigbee network headers: each hop's EUI-64 and vendor, network addresses, beacons and the key in use.
- Walksnail Avatar 20 MHz video links: channel, frame rate, frame counter, modulation, MER, antenna balance and the goggles' bursts.
- ADALM-PLUTO receive and full duplex transmit, on USB or over the network, up to 4 MS/s.
- Airspy R2, Mini, HF+ and HF+ Discovery as local radios, with no libairspy needed.
- LimeSDR on Windows, with LimeSuite installed.
- Browser version at app.waveshark.io: RTL-SDR, HackRF and Airspy over WebUSB, IQStream servers over WebSocket and their public list, transmit,
  speaker, microphone, replayed captures, and settings and datasets kept between visits. Command line flags go in the address, `?stream=` opening a tuner.
- IQStream over WebSocket, WebTransport and WebRTC: `ws://`, `wss://`, `https://` and `webrtc://` remote tuners.
- SpyServer, rtl_tcp and IQStream WebSocket clients on the IQ server's port of waveshark and wave1090, each tuning anywhere inside the span.
- Airspy SpyServer directory listing of the IQ server, with its owner email.
- IQStream directory location accuracy, from 150 km to 150 m, and wave1090 `--iqstream-accuracy`.
- KiwiSDR directory from kiwisdr.com's public list, checked and opened with TUNE.
- TUNERS map layer of public IQStream servers, SpyServers and KiwiSDRs, each opened with CONNECT.
- SigMF recordings replayed and trimmed, with a `.sigmf-meta` written beside raw span captures and transmit files.
- Satellite pointing window for any satellite: azimuth, elevation, pass, Doppler, LNB skew and a level to peak on.
- Trilateration list and map LOCATED layer of surveyed transmitters placed within a chosen accuracy.
- Cell tower map marking the cells this receiver decoded in cyan.
- Noise blanker and noise reduction on AM, SSB, CW and NFM channels, and auto notch on AM and SSB.
- AGC decay and maximum gain, set per channel on the strip.
- Channel passband edges drawn and dragged on the spectrum, and SSB and CW low and high edges on the strip.
- Chain view editing: stages dragged from a searchable list onto a port or wire, switched off singly or all of receive at once, CLEAR, zoom, FIT, and why a stage was left out.
- Roger beep styles: Quindar, Baofeng UV-5R, Cobra AM845, Motorola TLKR, Morse K and R.
- Transmit key red until the opening Quindar tone is out.
- Mouse wheel on faders and squelch thresholds.

### Changed

- RTTY speed, shift and tuning found on their own, and RTTY read on the HF fixed service bands.
- FT8 and FT4 read more stations on a crowded band.
- TETRA calls several sites send at once, heard and listed once with every site.
- TETRA neighbour cells listed with their carrier frequencies.
- DJI DroneID bursts too weak to read clean now error corrected rather than dropped.
- GSM downlinks read in real time at 20 MS/s, with no burst classifier on cellular allocations.
- XN297 remotes read at a quarter of the processor time on a quiet band.
- Spectrum at half the processor time on a wide span.
- DVB-T and DVB-S2 pictures decoded on the graphics card where FFmpeg can, and colour converted there.
- Video pane programme table across every multiplex, with scrambling, codecs and now and next, only the watched one decoded.
- Video pane overlay with the service, now and next, frame rate and decoder, shown on hover, tap or a change of channel.
- Video pane shows the first picture when nothing is picked, no longer a best picture choice.
- Channel strip cards fold their settings away, and the channel list scrolls.
- SSB channel width as the sideband filter's, 2.4 kHz by default rather than 6, in memories too.
- Scanner front ends and channels run out to the span edge, with no rolloff held back.
- Centre spur removal only on radios that make one, never on a KiwiSDR or an Airspy.
- Burst recorder decodes as SigMF annotations beside each burst, in place of `index.jsonl`.
- Survey tab holding devices, trilateration, data links, channels, control links and keys, and Transcript a tab of Calls.
- Survey sightings written only from places not yet heard from, none while parked.
- Cell tower map layer drawing only cells placed by 20 or more reports within 1 km.
- IQStream server serving only a radio attached here, idle with nobody subscribed and spare radios left stopped.
- IQ server default port 5555, SpyServer's, in place of 1234.
- SpyServer directory frequency filter keeping a server without control only where its span reaches.
- Speaker and microphone lists without ALSA's default alias beside System default.

### Fixed

- HackRF cutting the last quarter second off every over.
- Roger beep cut short at the end of an over, and the source heard again after it.
- Spectrum on a half duplex radio dropping the last fifth of a second of its own over.
- Spectrum trace missing after switching to a radio that cannot reach the dial's frequency.
- AIS and Mode S frames listed without their level or samples.
- Auto scanner blocks crashing the receiver on a span narrower than 100 kHz.
- Auto channels on spans under about 50 kS/s losing part of every block after the first decode.
- Recording names with a centre below 1 MHz, like `clock_0.11M_192k.cs16`, read as a rate.
- Repeated packets dropped as copies when a recording replays faster than the air.
- DAB ensembles and stations and DRM services missing from the packet list, and DRM labels sent in 16-QAM.
- M17 and NXDN rows read out of other signals.
- ICAO addresses and other hex identifiers shown without their leading zero.
- APRS frames shown as unchecked though every one passed its FCS.
- RTTY stations with a stop of one and a half bits, or recorded at a low level, breaking up.
- SSTV pictures losing their last line when the transmission ends.
- Inmarsat STD-C and Aero satellite ACARS decoding nothing off the air.
- TETRA speech coming out silent, or muted as enciphered, on clear calls.
- Digital voice calls breaking up on the speaker.
- 802.15.4 frames over about 2 ms missed, or dropped with a Bluetooth LE frame a few megahertz away.
- DVB-T pictures and sound stopping, freezing or drifting apart after a damaged packet, late sound or a change of service.
- DVB-T interlaced pictures combed on movement, now shown a field at a time.
- DVB-T multiplexes not locking on a tuner more than a few kHz out, or reading badly through its DC spike.
- Channel width stopping at 20 MHz on a wider span.
- SSB and CW channel markers shading both sides of the dial instead of the passband.
- Radios left busy after a chain rebuild, span change or USB fault.
- Sound lost for good after a patch edit the graph refused.
- Chain view timings frozen while the spectrum is switched off.
- Chain view text settings dropping what was typed, and Backspace in one deleting the stage.
- IQStream directory listings reaching only the span's edges, stale after a retune, or left up on a dead port.
- sub-ghz-modem DETECT hanging, and taking over or reconfiguring serial ports other programs had open.
- Display leakage locking on 2.4 GHz traffic and stalling the receiver.
- Cell towers and beaconDB estimates missing from the map after a restart, or too faint to find.
- GSM cells never looked up on or sent to beaconDB and WiGLE, their names missing the location area.
- Map layers left blank until the pointer moved, after their data had loaded.

## [0.5.0-rc1] - 2026-10-12

### Added

- A test build. What is in it is listed under [0.5.0].

## [0.4.0] - 2026-09-24

### Added

- `wave1090`, a Mode S receiver on dump1090's AVR, BaseStation and Beast
  ports, taking mlat back and writing tar1090's JSON.
- IQStream server on `--iqstream-listen` or the setup card, sharing the span
  and spare radios, through NAT.
- IQStream, rtl_tcp, SpyServer and KiwiSDR as remote tuners, beside packet feeds in one dialog.
- IQStream remote tuners set from here: dial, gain, switches, trim and span.
- IQStream directory on nostr, listed from the receiver or wave1090 `--iqstream-list`, opened with TUNE.
- SpyServer directory, listed by frequency and free slot, opened with TUNE.
- rtl_tcp bias tee, direct sampling, RTL AGC and E4000 offset tuning.
- Stitched receivers from several matching tuners, their drift taken out and trimmed per tuner.
- Protocol descriptions fetched from waveshark-protocols: ISM sensors, remotes
  and FSK links as YAML, each a mode in the menu, overridden from
  `~/.config/waveshark/protocols`.
- Transmit for POCSAG, APRS, RTTY, BLE advertising, SSTV and RDS, on a channel decoding one.
- VOX and a roger beep on the transmit channel.
- CTCSS tones and DCS codes on a saved channel, squelched on and sent when keyed.
- Flipper `.sub` files in a scripts panel, keyed at their frequency, and eight collections to download.
- Captures transmitted from a channel, trimmed to their transmissions or a window first.
- Captures named outside the rtl_433 convention, with rate, format and centre given on a card or `--capture`.
- Raw capture armed on energy, a file per burst with its lead-in.
- FT8 and FT4 on the HF dials, live or replayed, with grid squares on the map.
- NXDN talk groups and callers, with speech where it is not enciphered.
- P25 phase 1 talk groups, radio ids and keys, without speech.
- DAB ensembles and their stations, without sound.
- DRM services and their labels, without sound.
- IEEE 802.15.4 at 2.4 GHz, with the addresses under Zigbee, Thread and Matter.
- Z-Wave locks, sensors and plugs on 868 and 908 MHz.
- FLEX paging at 1600 and 3200 baud, and P2000 dispatch pins on the map.
- Two-tone paging, named from an operator's list.
- MDC-1200 unit ids, still named from a damaged burst.
- RTTY and Morse as text in the message view.
- EAS and SAME alert headers, on the NOAA Weather Radio channels.
- SSTV, APT, WEFAX and EAS read off a listening channel's audio, picked on the strip.
- NOAA APT, HF weather fax and Meteor-M LRPT pictures on the video pane.
- Inmarsat STD-C broadcasts and Aero ACARS off an L-band patch.
- Iridium ring alerts, with the satellite and its beam on the map.
- UAT at 978 MHz: light aircraft, weather and traffic.
- COSPAS-SARSAT 406 MHz beacons on the map.
- Radiosondes on the map: Vaisala RS41, Graw DFM, M10, M20, iMet, iMS-100, MRZ and LMS6.
- Radiosonde launch sites from SondeHub, with the time to the next release.
- Open Drone ID aircraft on the map, off Bluetooth and Wi-Fi.
- Display signal leakage read as pictures, TempestSDR-style, with a scanner table block.
- Analogue FPV video named with its channel, R1, F4, A5.
- Itron ERT meters, XN297 remotes, Ford and Renault tyre sensors, Chrysler fobs, Eco-Eye and SPC775.
- Aircraft registration and type from the Mictronics database, drawn as the type's silhouette.
- VesselFinder link on each vessel in the track table.
- Distress and emergency alerts first on a map row.
- HF band plan below 30 MHz, per region, with the sideband each uses.
- Channel view: how loud and how crowded each Wi-Fi, Bluetooth and 802.15.4 channel is.
- Heatmap export, a zoomable page of the span over time.
- Band walk in the scanner settings, stepping the dial past the span.
- Memory bank import from Chirp, CSV, Freqman and SDR#, and export as Chirp.
- Call timeline under the call list, with a stretch written out as one Opus file.
- Recordings table filters by talk group, caller, system or frequency.
- KISS TNC on `--kiss-listen` or the setup card.
- Decoder state on the channel strip: locked, acquiring or searching.
- Packet list type and modulation columns.
- Trace and waterfall detectors chosen apart: newest, mean, loudest or a percentile.
- Channel strip that can be put away and brought back.
- Text field right-click menu with cut, copy, paste and select all.
- sub-ghz-modem as the station's GPS, found with DETECT.
- LimeSDR ports picked by the name printed on the board.
- Agent and MCP reach into the settings, and arm the raw capture.
- Dataset downloads with a progress bar.
- Compiled features listed under the version in Setup.
- Installers: .deb, .rpm, .msi and .dmg, with Linux arm64 for a Raspberry Pi 4 or 5.
- Test recordings licensed CC BY 4.0, terms in `testdata/LICENSE.md`.

### Changed

- RTL-SDR driven by the receiver's own USB driver, with no librtlsdr to install.
- Mode S reads more frames, several times faster on a Raspberry Pi 4 and x86.
- Agent voice is Kokoro: fifteen speakers, 330 MB, faster than real time on a CPU.
- One build per platform, speech on an NVIDIA card or the CPU.
- Release assets named with their version, an installer and a bare binary each.
- Windows draws through DirectX 12 where the card has it.
- IBM Plex type throughout, and dialogs on the darker chassis.
- Setup NETWORK tab for what this receiver serves.
- Call recording settings on a card off the call list.
- Map layers on a panel in the map's corner.
- Map draws anything that reports where it was.
- Auto mode places a decoder only where its service is.
- Busy 2.4 GHz band at 61.44 MS/s twice as fast.
- Transcript reads only channels with VOICE on.
- Span shows a rate off the list as its size.
- Span rolloff named on the channels and front ends in it.
- Band ribbon names the European land mobile allocations at 162, 410 and 440 MHz.
- FSK transmit rests keyed as no carrier.
- Packet log folder, unrecognised-burst filter and raw capture switch remembered between runs.

### Fixed

- AIS frames missed on weak signals, with the DC block on, and on the second channel.
- RDS groups lost on a station whose subcarrier is in quadrature with the pilot.
- SSTV pictures washed out, black read as dark grey.
- Comm-B and surveillance replies filed under an address no aircraft has.
- Mode S frames across a block edge reported twice.
- RTL-SDR samples lost between USB transfers.
- RTL-SDR direct sampling hanging, and losing rate and gain when switched off.
- HackRF gain and bias tee reset after a span change.
- LimeSDR transmitting into an unselected port.
- Linux packages failing to start without a matching LimeSuite.
- Sensors invented out of a neighbour's burst.
- PWM sensors and remotes missed when the first or last pulse clipped.
- GT-TMBBQ05 thermometers read out of noise.
- Squelch hiss at the end of every over.
- CTCSS tones and DCS codes heard under the speech and in recordings.
- Settings that did not stick between runs or across a radio restart.
- Keying that never took while a stage refused the span.
- Span claims reported as faults on the waterfall.
- Auto mode opening sources across the band after a clipped transmitter.
- Call list airtime climbing with no channel open, and calls that never ended.
- Graph emptied by a saved patch naming a stage this build lacks.
- Receiver freezing on a rebuild behind a DVB-T channel.
- Receiver stopping when a strip channel's decoder refused its input.
- Waterfall auto scale stretched by a strong carrier.
- Waterfall stripe and trace jump when the dial moved.
- Mixer shift doing nothing until the graph was rebuilt.
- Located transmitters drawn with a circle smaller than the error.
- Home Assistant publishing stopped after a radio restart.
- Band ribbon labels overlapping where one allocation sits inside another.
- Scanner blocks placed across a radio's filter rolloff.
- `--device` opening the saved radio first, and not tuning or starting the one named.
- Captures with a sequence number before the rate replayed at 1 S/s.
- Address fields misreading IPv6, `localhost:port` and typos.

### Removed

- Agent voice described in a sentence, and its precision setting.
- Packet log (+) button for adding a row's frequency as a channel.
- ISM868-Link decoder for an unidentified 868 MHz link.

## [0.4.0-rc2] - 2026-09-22

### Added

- A second test build. What is in it is still listed under [Unreleased].

## [0.4.0-rc1] - 2026-09-21

### Added

- A test build of the installers. What is in it is still listed under
  [Unreleased].

## [0.3.0] - 2026-09-16

### Added

- An agent on the air. Set a channel's transmit source to AGENT, give it a
  name, and it answers when called: it hears the over, replies in its own
  voice, and keeps the conversation going for half a minute without being
  named again. It can tune, key, read the spectrum and say what it heard.
- Speech both ways through a model on this machine or on a server: a voice
  picker for what it sounds like, and a reading server for what it hears.
- Call recording. Every over is kept as Opus from the Record switch, and a
  Recordings table under the call list plays them back. `--replay` lists what
  a log holds and `--extract-calls` writes the overs out as WAVs.
- Who keyed up and which group, on an analogue channel: the DTMF unit number
  a radio sends, and the CTCSS tone or DCS code its users are set to.
- Television off a DVB-T multiplex, at full frame rate with its sound in step,
  and a service picker for the programmes on it.
- Transmit a multiplex: a transport stream file, anything ffmpeg can open, or
  colour bars and a tone when nothing is chosen.
- SSTV pictures on the video pane: Martin, Scottie and Robot modes. Every
  still is saved to `~/.local/share/waveshark/pictures`.
- ACARS and VDL Mode 2, the two aircraft datalinks, on every channel in use.
- Messages are written down as they arrive, a file a day, and read back at
  start.
- A call bus and a message bus in Home Assistant, with an on-air lamp.
- More sensors: Ambient Weather F007TH, Prologue, Hideki and Alecto V1
  weather stations, and Interlogix security contacts on 319.5 MHz.
- Channel numbers beside the band: UHF TV, DAB blocks, PMR446, marine, CB,
  LPD433, FRS and GMRS.
- A bias tee switch for the HackRF, and a converter setting so the dial reads
  the frequency at the aerial through an LNB or transverter.

### Changed

- The MCP server is on by default, on 127.0.0.1:8931. `--mcp-listen off`
  turns it off.
- The audio path is a mixer: a fader per channel, a level and a mute on each,
  kept across a restart, and a played-back over with a strip of its own.
- A channel marked as voice is listed as a call, the agent's own included.
- Every settings dialog is a column of cards with a lamp saying whether what
  is set will work, and `--settings NAME` opens on one.

### Fixed

- Keying a channel just added or recalled said there was no transmit side.
- Keying a second transmit channel put nothing, or the first channel's
  source, on the air.
- A radio unplugged mid-transmission left the key lit and the chain running.
- Every device published to Home Assistant read as made by "unknown".
- A wrapped line in the scanners file dropped half the channels it listed.
- The transcriber and the call recorder came up switched off, whatever was
  saved.
- A machine with no microphone started up showing a fault.

## [0.2.0] - 2026-09-12

### Added

- Publish what is heard to Home Assistant. Point it at the MQTT broker Home
  Assistant already uses, in the device list or with `--ha-broker`, and every
  transmitter the decoders can name becomes a device there: a weather
  station's temperature and humidity, a meter's reading, a tyre sensor's
  pressure, and the level each was heard at. Say which kinds are worth
  keeping (`ism,wmbus` is your own sensors and meters) or a band full of
  phones will fill the house with devices that rotate their address every
  quarter of an hour.
- `--mcp-listen 8931` serves the receiver to an agent over the Model Context
  Protocol: it can tune, open channels, set gains, read the spectrum, the
  packets, the calls, the transcript and the flight tracker, switch recording
  on, change any setting in the signal chain and take a picture of the
  window. It can also draw the chain by hand: add stages, wire them, delete
  them, undo, and go back to the automatic graph. It drives the
  receiver on the screen rather than one of its own, so what it does can be
  watched. It cannot transmit.

- "Open capture…" in the receiver list. Pick a recorded capture and it
  becomes the receiver, playing back at the rate it was recorded at through
  the same graph, detector and panes as an aerial, looping so a few seconds of
  signal can be watched more than once. Its dial is a readout, since a
  recording cannot be retuned. `--capture FILE` opens one from the command
  line and `--run` starts the radio without a click on play.
- A control view: where the sticks are on every model control link heard, a
  bar per channel in microseconds with the frame rate, the level and whether
  the handset is asking to arm. ExpressLRS is the link the receiver places for
  itself; FrSky and FlySky are read but have no front end yet.
- A camera's sound. Analogue video links carry audio on a subcarrier of the
  same transmission, 6.5 MHz on the one recorded here, and it is now heard
  alongside the picture. A picture with no sound was half a receiver. It is
  not listed as a call: nobody keyed up to start it and it names nobody.
- The model card shows a download as it happens: which file, how much of it
  and how many files are left, with a bar. It used to say "downloading" and
  nothing else for as long as a multi-gigabyte model takes.
- A dashboard, and the receiver opens on it: what the application can do, as
  cards that take you there, and while a radio is running what it is doing.
  What is tuned, whether the host is keeping up, how much has been decoded,
  what is transmitting right now, and what has been heard so far. Turn it off
  in Settings, App, or from the corner of the view itself, and the receiver
  opens on the spectrum again.

- DJI DroneID: a DJI aircraft's own broadcast is read, so a row names the
  airframe by the serial printed on it, with its position, height, home point
  and the operator's position where the aircraft has a fix. Needs 15.36 MS/s,
  so a HackRF or a LimeSDR and not an RTL-SDR.
- The picture pane has a channel chooser: pick a transmission to watch from
  the dropdown, or leave it on the most complete picture the receiver has.
  It is there whether or not anything is on the air, and says how many
  channels are being received.
- `iq_clipper`, which cuts a recording to the bursts in it and can tune it
  onto one channel first, replacing the `cut` example.
- `--bench-iq FILE`, which replays a capture through the receiver a block at
  a time and reports where the throughput drops: the slowest blocks, how
  regularly they come, and which stage the time went into. For finding what
  causes a lag spike without a radio and with the same answer every run.

- The WaveShark mark is the window's icon, so the dock, the task bar and the
  window switcher show it instead of a blank default. On Windows it is in the
  executable as well, and the release archives carry the icon file for a
  desktop entry to point at.
- The transcript view's model card offers a list of models to pick from,
  every size of Whisper plus Qwen3-ASR, and a list of devices to run on,
  the CPU and each GPU by name. A model picked is fetched on first use into
  its own directory, so switching back costs nothing.

- Qwen3-ASR (0.6B and 1.7B) as a transcriber beside Whisper. It reads
  noisy and accented speech better and says what language it heard.

- A Transcript view: what the local speech model read off
  everything the receiver heard, newest at the bottom, with a line still
  being spoken marked as it grows and a low-confidence reading flagged. It
  can be filtered by words or opened on one conversation, and the calls list
  has a "read" button on each row the model heard speech on that opens it
  there.

- The transcript view says what the speech-to-text is doing: which model, the
  directory its files are in, how much is on disc and whether they are the
  English-only or multilingual weights, whether it is loading, ready or
  failed and why, whether it is running on CPU, CUDA or Metal, and how much
  faster than real time it read the last window. A button loads or downloads
  the model there and then instead of waiting for the first transmission.

- The views are a strip of tabs in the top bar instead of a dropdown: one
  click to switch, the keyboard shortcuts Ctrl+1 to Ctrl+0,
  Ctrl+` to go back to the last view, and a dot on any tab whose view has
  taken something in since you last looked at it.

- An OPEN button beside the raw capture folder, with the path next to it, so a
  recording can be replayed or trimmed without typing the path out.

- Drone Remote ID over Wi-Fi: an aircraft that broadcasts its identity in a
  beacon or a NAN discovery frame is read on the 802.11 receiver, and its
  serial, position and operator are the front of the row instead of a
  network's name.

- A Satellites view: every pass over the station in the next day, ordered by
  rise time, with the peak elevation, which way to point, live az/el and
  Doppler for whatever is up now, and how stale the elements it was worked
  out from are.
- Listening to a pass: the listen button on a transmitter's row puts a
  channel on that downlink, keeps it there as the pass moves, and closes it
  when the satellite sets, so it does not
  drift out of the channel before the satellite is overhead. The strip names
  it after the satellite and the transmitter, says it is following, and its
  dial is locked while it is; the chain is the demodulator for the mode, or
  the auto front end where this receiver has none.
- A sky plot on the selected pass: the track across the sky with north at
  the top, where it rises and where it sets, and where it is now.
- Free-space loss, one-way delay and footprint radius on a pass in progress.
- A SATS layer on the map, drawing the ground track of whatever is above the
  horizon, brighter ahead of the satellite than behind, with the selected
  one drawn whether or not it is up and its footprint circle with it.
  Clicking a satellite on the map selects it, and clicking it again lets it
  go.
- Orbital elements from CelesTrak, as datasets of their own: amateur,
  weather, CubeSats, space stations and GNSS, each a row that refreshes and
  fails on its own.
- What each satellite transmits on, from the SatNOGS database, so a pass
  quotes the satellite's own downlink and tunes to it.
- A selected pass lists every transmitter the satellite is still using as a
  table of downlink, where it is arriving now, the Doppler on it, mode,
  baud, uplink and what the channel is, beside the sky plot for the pass.
  Listening is a button on the row, so it is asked for on the downlink it is
  about. The ISS has forty-one live transmitters and only one was ever
  quoted.
- Listening to a satellite builds the chain its mode calls for: LoRa gets the
  LoRa front end at the bandwidth SatNOGS quotes, packet AFSK gets the AX.25
  one, DMR gets DMR, and voice and Morse get the demodulator. Only a mode
  with no decoder here falls back to the auto front end.
- A pass card says what the satellite is for in the words an operator uses,
  such as VHF voice, SSTV, APRS and DVB, instead of leaving forty rows of
  free text to be read.
- Every catalogued object still in orbit, from Space-Track, for a satellite
  no group has classified yet. It needs a free account of your own, entered
  on the row in Datasets.
- The satellites the TinyGS network tracks, as a group of their own: the
  LoRa and FSK cubesats around 400 and 900 MHz, with the elements TinyGS
  points its own stations by.
- A cell you have decoded that the OpenCelliD export has no row for can be
  placed from beaconDB, drawn as a cross with the accuracy it came with.
  Off until switched on: asking says which cells this receiver has heard.
- Feed beacondb.net: Bluetooth devices and cells heard with a position are
  spooled and submitted, from the button beside WiGLE in the devices pane.
  No account, off until it is switched on, and a drive with no coverage
  sends when it gets home.
- Which mobile network an MCC and MNC belong to, and cell positions from
  OpenCelliD for the country set in Setup, which needs a download token of
  your own entered in the datasets window.
- A CELLS layer on the map, drawing each cell in the export at the position
  the crowd averaged for it, with the radius that position is good to and
  the network it belongs to on hover.
- Bluetooth LE advertising, including Bluetooth 5 Long Range, and Open
  Drone ID out of it or off a beacon.
- Wi-Fi: 802.11a/g and single-stream 802.11n frames off a 20 MHz channel,
  with the network name, the addresses talking, the rate each frame
  arrived at and whether an address is randomised. Aggregated 802.11n
  transmissions are listed as the frames inside them. A span wider than
  one channel is read a channel at a time, so a LimeSDR at 61.44 MS/s
  watches the whole 2.4 GHz band at once. 802.11b at 1 and 2 Mbit/s as
  well, which is what every access point sends its beacon at, so networks
  are listed by name with their access point and security. Needs a HackRF
  or a LimeSDR, since one channel is 20 MHz wide. The channels are read in
  parallel, a channel with nothing in it is skipped, and a channel is
  opened when a beacon says its network is there, so a LimeSDR watching
  the whole 2.4 GHz band keeps up with the radio.
- GSM: a cell's identity off its synchronisation burst, the blocks it
  broadcasts, who a page is calling, and the signalling channel a phone is
  sent to, on the beacon carrier or on another carrier timed from it.
- ExpressLRS at 2.4 GHz as a front end the auto node places and a strip
  mode: the SX1280's long interleaved coding measured off the air, the
  link learned from a sync packet or from the packets' own CRC seeds, and
  the sticks read. FrSky ACCST, FlySky AFHDS-2A and XN297 remotes as
  decoders.
- LoRa at 2.4 GHz as the SX128x sends it, and inverted LoRa as a setting.
- Analogue video: a camera's picture off the span, PAL or NTSC, with
  colour, on a video bus and pane of its own.
- Transcription of decoded speech with a local Whisper model, off the
  audio bus, for every call and for any strip channel marked as voice.
- A survey: every transmitter that identifies itself, recorded once with
  the places it was heard from, exported as WiGLE CSV, and an estimate of
  where each one probably is from the levels along a drive, with how far
  out that might be.
- A links directory with a follow view, and messages as the decoder names
  them.
- The GPS drives the station position, with the satellite count and
  dilution from gpsd.
- Every protocol is a mode a strip channel can be set to, span-wide ones
  included, and a frequency in any scanner block.
- A newer release is reported in setup and shown in the header.
- Wardriving: Bluetooth devices and GSM cells heard with a position can be
  uploaded to wigle.net while you drive. Rows are spooled to disc and sent
  when there is a network, so a drive with no coverage uploads when it gets
  home. The API name and token go in the WiGLE dialog on the devices pane,
  which also shows what is waiting, what has been sent and why an upload
  failed.

### Changed
- A hopping link is read as one transmitter rather than as a new signal on
  every channel it visits. Once an ExpressLRS handset's link has been read
  once, the receiver knows the eighty channels it uses and hands each visit
  straight to the ExpressLRS decoder, without measuring the burst or building
  anything else on it. A busy 2.4 GHz band keeps up better for it, and the
  handset is named on every hop it is heard on. If the guess starts being
  wrong the receiver notices, says so, and goes back to looking.
- The device database's record switch is on the devices view, beside the
  export and feed buttons, as well as in Setup next to the GPS.

- Less processor for the same signal on a wide span. Watching a 20 MS/s band
  costs about a third less than it did, hearing a camera about a fifth less,
  and every capture in the corpus decodes exactly what it did before.
- The Wi-Fi and video front ends stop reading a band nothing is transmitting
  on, and start again the moment something does, so a quiet 2.4 or 5.8 GHz
  span costs almost nothing. They used to demodulate an empty band all day.
  A camera that has claimed the span now closes the sources found inside its
  own carrier as well, which was most of what the receiver spent a picture on.
- A wide signal nobody can decode leaves a row of its own: the centre, the
  width, how long it was on the air and how strong it was, as the detector
  measured them. The burst classifier no longer runs on a signal megahertz
  wide, because nothing it could say about one is readable by any front end,
  and 2.4 GHz keeps up far better for it.
- The type line under a box in the chain view names the stage type, so the
  automatic stage reads "auto", a channel bank "bank" and the source decoder
  "source_decode". Three of them repeated the label above instead, which said
  nothing about which stage it was and nothing that could be looked up.
- The chain view draws every front end the receiver has found work for, not
  one of them: the decoders watching the whole span and each decoder on each
  source it has open. It used to show a single chain inside the automatic
  stage, so most of what the receiver was doing was not on the screen.
- A warning in the status line names the stage that raised it as the chain
  view labels it, "868.1000 LORA" rather than "lora", so a message says which
  of several front ends of the same kind is complaining.
- The transmission drawn on the waterfall while a half duplex radio is keyed
  is a stage in the chain now, "Transmit monitor", so it can be seen, tapped
  and switched off like everything else the receiver does.
- Nothing is written down until it is asked for. The packet log, the device
  survey and the transcriber are all off on a new install and on an upgrade,
  and each is remembered from then on, so it is a decision made once rather
  than a switch to find at every start. `--packet-log` and `--survey` turn
  them on from the command line and `--no-packet-log` and `--no-survey` turn
  them off whatever was saved.
- On Windows the receiver no longer opens a console window behind itself. Run
  from a terminal it still prints, so `--help` and the offline tools work as
  before.
- The transcript card no longer prints what the last window came back as
  verbatim.
- The transcript is a table: time, frequency, speaker, group or channel,
  and the words, which wrap.

- CUDA is on by default in a build from source, and the release publishes
  a `-cuda` build for Linux and Windows beside the plain one. Building
  needs the CUDA toolkit; `--no-default-features --features limesdr,stt`
  builds without it, and the `-cuda` binary needs the CUDA 12 runtime.

- The model card names the model rather than printing the path to its
  files; the path is on hover over the "on disc" line.

- The toolbar and view tabs use the Phosphor icon set, so the icons share one
  weight and one grid at every size instead of drifting between the top bar
  and the channel strip.
- The keying column spells every modulation one way, so a pager and a meter
  keyed the same both read `2-FSK` where one used to say `FSK` and the other
  `2-FSK`.
- The frequency correction is saved against the radio it was measured on
  rather than shared by all of them, so plugging in a second receiver no
  longer applies the first one's crystal error to it. A correction saved by
  an earlier version moves to the radio that was in use when it was written.

- A second transmitter sharing a channel with one already being read is
  found and given a decoder of its own. Two LoRa networks on one frequency
  at different bandwidths, such as Meshtastic on 250 kHz and MeshCore on
  125 kHz, both decode; before, whichever was heard first kept the channel
  and the other was silent for the rest of the session.
- The map credits what it is drawing, in one plate in the corner: the tiles
  and every layer's data source, each name a link to the publisher, so
  OpenCelliD's masts are credited while they are on screen.
- The cached datasets have a window of their own, opened from the icon
  beside Setup, and each digital voice network is a row of its own that
  refreshes and fails on its own.
- The WiGLE CSV export writes a Bluetooth row and a cell row the way the
  format defines them, and leaves out what the format has no type for:
  aircraft, vessels, pagers and sensors were being exported as Bluetooth
  devices.
- The auto front end asks one protocol registry where each decoder belongs,
  what it reads, how sticky its channel is and how to build it; the
  scanner table, the strip and the spectrum markers read the same
  registry.
- A decoder can ask the receiver for a band, a channel beside its own, a
  reshape of its stream, to be dropped, or a retune; a TETRA control
  channel asks for the traffic carrier a call is sent to, a camera claims
  the span once it has a picture.
- A decoder placed late on a source catches up on the samples it missed
  over several blocks rather than in one, which stalled the radio thread
  on a LoRa chirp and dropped samples.
- wM-Bus is placed by its band rather than on every source of a meter's
  width.
- Every packet carries its level, noise and the samples it was read from,
  bounded and compressed in the log.
- The header is laid out as fixed cells with the setup control pinned
  right.
- TETRA decryption (`tea`) and the AMBE vocoder (`ambe`) build from source
  and are not in a published binary.

### Fixed
- The receiver no longer stops when a band is busy enough for a decoder to
  ask for a channel in the same block that its source closes. The request
  was remembered by position in the list of open sources, which is compacted
  when one closes, so an ask from a source near the end of the list could be
  read against another source or off the end of the list and stop the
  radio.
- A DJI drone broadcasting its serial is read while Wi-Fi is on the band. The
  DroneID front end now reads the five 2.4 GHz centres straight off the span,
  the way the Wi-Fi one reads its channels, and what it reads reaches the
  packet list: on the bench capture of a Mini 4K the receiver read nothing at
  all before and reads all seven of the aircraft's bursts now.
- A whole 2.4 GHz band at 61.44 MS/s keeps up better with Wi-Fi, Bluetooth
  and DroneID all reading it at once. Each front end skips a channel nothing
  is transmitting on, the drone correlator runs once per centre rather than
  once per signal the detector finds, and the history the receiver keeps for
  reopening a source no longer stalls a block to shuffle 148 MB. The worst
  block on that capture went from a twenty-fifth of real time to a
  fourteenth, and the usual block from 0.45 to 0.51.
- A device that names itself after it was first heard is renamed in Home
  Assistant. The name is in the entity configurations, which went out once
  on the first frame, so a Bluetooth device heard first from an unnamed
  advertisement stayed an address for good.
- The Home Assistant feed publishes a house's sensors and meters unless told
  otherwise, rather than everything: on a 2.4 GHz span "everything" was a
  device per Bluetooth address, each reporting every ten seconds. Readings
  are no longer retained on the broker either, since the entity expires
  them itself.
- A Fine Offset weather station and a Hanshow shelf label are devices in
  the device database and in Home Assistant. Both name their transmitter in
  a field not called `id`, so neither counted as identified, and a house
  whose only sensor was a WH1080 published nothing at all.
- Pointing the Home Assistant feed at a broker connects at once rather
  than after the five seconds the connection thread was sleeping between
  tries.
- A source the receiver opens from its history no longer arrives all at
  once. A signal that had sat below the opening threshold for a while was
  handed to its decoders from the moment it was first seen, half a second
  of a 20 MHz span in one block, which stalled the receiver for 170 ms; a
  stream now starts from when the source was confirmed and catches up over
  a few blocks. DJI DroneID is also no longer tried on every narrow burst on
  the band.
- A 2.4 GHz span with DJI DroneID on it no longer stalls the receiver:
  the DroneID search correlated sample by sample whenever the band was
  busy, which on 2.4 GHz is always, and cost six times real time. It is a
  fast correlation now, at a fifteenth of that. The burst classifier also
  stops sorting every sample of a long burst to find its edges, and the
  pulse front ends no longer read a burst megahertz wide for sensor pulses.
- The radio thread no longer stalls for a tenth of a second on every
  spectrum frame in a CUDA build. The transcript's device list was rebuilt
  each frame, and naming a card means opening it, so the speed trace was a
  sawtooth and samples were dropped by the million.
- A channel a front end has locked onto reads no level on the spectrum and
  on the dashboard, rather than "NaN dB". A lock is a decision the receiver
  made and not a measurement, so there is no level to print.
- The waterfall keeps its frame to frame averaging when the dial moves. The
  spectrum is built again on every retune, and the averaging came back at its
  default each time, so a display set up for a weak signal lost its settling
  the moment it was tuned to one.
- A station name is read off an FM broadcast with no sound card in the
  machine. RDS is decoded in the graph, but the name was only published
  while there was a speaker to play the audio on, so a receiver with no
  audio device showed an unnamed station it was decoding perfectly well.
- An edit the receiver cannot build says so. The message was written over by
  the next line of the same rebuild, so an edit went back to the last one
  that worked with nothing on screen to say why.
- The map, the device survey and the packet feeds see the same rows the
  packet list does. The copies of a burst its neighbouring channels also
  heard were dropped after the graph, so everything reading the bus counted
  one transmission several times.
- M17, DMR and TETRA rows say how strongly they were heard and carry the
  samples they were read from, like every other packet. Those three front
  ends measured nothing and relied on whatever placed them to fill a level
  in, so a channel opened from the strip logged every transmission with a
  blank level column and nothing to look at when the bytes were wrong.
- The packet list says how many things are being tracked whenever anything
  is tracking, including from a feed or from a front end the receiver found
  for itself. It counted only the three front ends it knew by name, so a
  band being tracked through a feed showed frames and no tracks.

- With the device on Auto, a card that has no room for the model, or that
  opens and then cannot run it, hands the model to the CPU and the card
  says why. It used to be a failed model.

- The model and device picked on the transcript card, and any setting
  changed in the chain inspector, are remembered across a restart. They
  reached the receiver but were never written to the edits file.

- The transcript view and the call list fill in as speech is read. Both
  were only read under the soak option, so a model that read every word
  showed "0 lines" and the call list stayed empty.

- A channel marked as voice is heard through its own fader like any other
  channel. It used to be wrapped in an empty packet so the call list would
  see it, which put a "voice" row saying nothing into the packet list and the
  log for every transmission, and left the channel silent until something
  subscribed to it. Analogue speech is audio, not a packet, and no longer
  touches the packet log at all. It is not listed as a call either: a mode
  and a frequency do not say whether what is coming out is a conversation.
  It is still transcribed.

- The speaker is fed a block of silence rather than nothing at all when
  nothing on the bus is playing, which used to starve the sound card.

- Speech is transcribed as it is spoken instead of piling up: nothing is
  held longer than the thirty seconds the model reads in one pass, and a
  transmission that runs past that is cut at a pause and written down as far
  as it got. A repeater left keyed used to collect a minute and a half of
  audio and show nothing.

- A reading the model was unsure of is shown, marked "unsure", rather than
  thrown away. A weak or fading handheld produced an empty transcript before,
  which looked like a receiver that was not listening.

- A channel carrying noise rather than speech, an open squelch or a hiss, is
  left alone after two windows the model finds no speech in, instead of being
  read over and over for as long as it hisses.

- Weak analogue video decodes. The picture was read off the whole sampled
  span, so a 4.6 MHz camera arrived with 20 MHz of noise on it; it is band
  limited first, which turned a 5.8 GHz link that produced nothing into one
  that produces a picture, and halved what the front end costs.
- Only one video front end is placed on a span. The 5.8 GHz plan names 5865
  and 5866 as different channels, so a receiver on either read the span
  twice and published every field twice.
- Mode S on a wide span reads the 2.4 MS/s it asks for instead of everything
  the radio is sampling. On a 20 MS/s span it was 127% of a processor core
  looking at an empty band, and is now 37%.
- Wi-Fi samples the air, a fifth of a second in every second, until it hears
  something. Every network beacons ten times a second so they are all still
  found within a second, and a band with no Wi-Fi on it no longer costs more
  than everything else the receiver is doing put together.
- A scanner block added in the interface now demodulates the channel typed
  into it. It kept the protocol's own default frequency instead, so a camera
  asked for on 5800 MHz was read on 5865 and nothing appeared.
- While a camera owns the span, the Wi-Fi and other span-wide decoders stop
  reading it. An OFDM search through an FM picture was eighteen times real
  time, which is what kept the picture breaking up.
- A picture that goes away gives the band back, so a receiver that locked onto
  a moment of noise recovers after a few seconds instead of staying deaf for
  the session.
- A front end that reads the whole span is left out, with a reason, when the
  span is too narrow for it. It used to be built anyway and take the whole
  receiver down with it.

- Wi-Fi on a busy 2.4 GHz band costs a sixth of what it did. A hopping
  transmitter held the preamble detector open and cost a training-symbol
  search every 64 samples for as long as it lasted, which on one capture was
  132,000 searches a second and read nothing.
- The Windows build works again, and a GPS on a COM port is opened there the
  way it is on Linux: the serial settings are applied to the port instead of
  being left at whatever the driver came up with.
- "Folder holds" in the packet log settings reports what is on the disk. It
  showed 0 B until the log had written its first burst, and stayed at 0 B on
  a span where nothing produces packets, beside gigabytes of captures.
- A dataset a publisher refused is not asked for again until somebody presses
  refresh. CelesTrak asks for this in writing and firewalls clients that keep
  retrying.
- The divider between the map and the tracks table can be dragged, and
  double-clicked to put it back. Switching the TRACKS layer off hides the
  table too and gives the map the whole pane.
- The map's status line says why the cells layer is drawing nothing: zoomed
  out past where it draws, or no export downloaded.
- A refused cell tower download no longer throws away the export already
  held. OpenCelliD answers a used-up daily allowance with a success and a
  short complaint, which was being stored as the dataset.
- The cell tower download no longer asks for a country that is already set.
  It was waiting on the mobile networks list, which it now fetches itself,
  and `--fetch-data` reads the country and token out of the saved settings
  instead of skipping the export.
- A burst of several packets with silence between them, which is what a
  hopping link leaves on one channel, is classified from one of the
  packets rather than as a keyed envelope; sources open as wide as the
  widest channel any protocol reads rather than 600 kHz.

- The dial no longer caps every radio at 3 GHz.
- A loud keyed burst is not reopened around its own splatter, and no
  source opens on the spikes of a blanketed band.
- A remembered channel is read by the front end that earned it alone.

## [0.1.0] - 2026-09-06

First tagged release: the auto front end over the ISM bands, Mode S, AIS,
APRS, POCSAG, M17, DMR, TETRA, LoRa, wM-Bus and the rtl_433 sensor
tables, with the packet log, the map, the chain view and transmit.

[Unreleased]: https://github.com/v0l/waveshark/compare/v0.5.7...HEAD
[0.5.7]: https://github.com/v0l/waveshark/compare/v0.5.6...v0.5.7
[0.5.6]: https://github.com/v0l/waveshark/compare/v0.5.5...v0.5.6
[0.5.4]: https://github.com/v0l/waveshark/compare/v0.5.3...v0.5.4
[0.5.3]: https://github.com/v0l/waveshark/compare/v0.5.2...v0.5.3
[0.5.2]: https://github.com/v0l/waveshark/compare/v0.5.1...v0.5.2
[0.5.1]: https://github.com/v0l/waveshark/compare/v0.5.0...v0.5.1
[0.5.0]: https://github.com/v0l/waveshark/compare/v0.4.0...v0.5.0
[0.5.0-rc1]: https://github.com/v0l/waveshark/compare/v0.4.0...v0.5.0-rc1
[0.4.0]: https://github.com/v0l/waveshark/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/v0l/waveshark/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/v0l/waveshark/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/v0l/waveshark/releases/tag/v0.1.0
