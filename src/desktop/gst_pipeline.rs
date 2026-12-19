//! `<exe> --gst-pipeline [options] <pipeline>`: runs a pipeline described like
//! `gst-launch-1.0`'s, in its own process as before, with a control channel on stdin: each `k`
//! byte sends the encoder a force-key-unit event, so the next frame is an IDR. A keyframe the
//! headset asks for (its decoder dropped a frame and skips everything up to the next keyframe)
//! then costs one frame instead of restarting the pipeline and the PipeWire stream (~300 ms).

use std::io::Read;

use anyhow::{Context, Result, anyhow};
use gstreamer as gst;
use gstreamer::prelude::*;
use gstreamer_video as gst_video;

pub const ARG: &str = "--gst-pipeline";

/// Run the pipeline and exit if this process was started as the helper. Call first in `main`.
pub fn run_if_requested() {
    let mut args = std::env::args();
    if args.nth(1).as_deref() != Some(ARG) {
        return;
    }
    let code = match run(args.collect()) {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("gst-pipeline: {e:#}");
            1
        }
    };
    std::process::exit(code);
}

fn run(args: Vec<String>) -> Result<()> {
    gst::init().context("gst_init")?;
    // gst-launch options (`-q`) come first; the description is the rest.
    let desc: Vec<&str> = args
        .iter()
        .map(String::as_str)
        .skip_while(|a| a.starts_with('-'))
        .collect();
    let pipeline = gst::parse::launchv(&desc).context("parse pipeline")?;
    super::kms_client::attach(&pipeline)?;
    let bus = pipeline.bus().context("pipeline has no bus")?;
    pipeline
        .set_state(gst::State::Playing)
        .context("set pipeline to PLAYING")?;

    let weak = pipeline.downgrade();
    std::thread::spawn(move || {
        let mut stdin = std::io::stdin().lock();
        let mut buf = [0u8; 64];
        while let Ok(n @ 1..) = stdin.read(&mut buf) {
            if !buf[..n].contains(&b'k') {
                continue;
            }
            let Some(pipeline) = weak.upgrade() else {
                break;
            };
            // Upstream events sent to a bin go to its sinks and travel up to the encoder.
            let event = gst_video::UpstreamForceKeyUnitEvent::builder()
                .all_headers(true)
                .build();
            if !pipeline.send_event(event) {
                eprintln!("gst-pipeline: force-key-unit event not handled");
            }
        }
    });

    let result = loop {
        let Some(msg) = bus.timed_pop(gst::ClockTime::NONE) else {
            continue;
        };
        match msg.view() {
            gst::MessageView::Eos(_) => break Ok(()),
            gst::MessageView::Error(e) => {
                break Err(anyhow!(
                    "{} from {:?} ({:?})",
                    e.error(),
                    e.src().map(|s| s.path_string()),
                    e.debug()
                ));
            }
            _ => {}
        }
    };
    let _ = pipeline.set_state(gst::State::Null);
    result
}

/// A command running `args` (gst-launch-1.0 arguments) in the helper.
pub fn command(args: &[String]) -> tokio::process::Command {
    let exe = std::env::current_exe().unwrap_or_else(|_| "pico-connect-linux".into());
    let mut cmd = tokio::process::Command::new(exe);
    cmd.arg(ARG).args(args);
    cmd
}
