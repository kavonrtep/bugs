//! Follows the visible windows through sway's IPC socket. Without it (another
//! compositor, no SWAYSOCK) the bugs simply know nothing about windows.

use std::io::{self, Read, Write};
use std::os::unix::net::UnixStream;
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, Instant};

use rustix::event::{PollFd, PollFlags, Timespec, poll};
use serde_json::Value;

use crate::sim::{Rect, Window};

const SUBSCRIBE: u32 = 2;
const GET_TREE: u32 = 4;
/// Resizing and moving send no events, so look regularly as well.
const POLL: Duration = Duration::from_millis(1000);
/// Never ask more often than this, however many events arrive.
const MIN_GAP: Duration = Duration::from_millis(80);

fn send(sock: &mut UnixStream, kind: u32, payload: &str) -> io::Result<()> {
    let mut msg = b"i3-ipc".to_vec();
    msg.extend((payload.len() as u32).to_ne_bytes());
    msg.extend(kind.to_ne_bytes());
    msg.extend(payload.as_bytes());
    sock.write_all(&msg)
}

fn receive(sock: &mut UnixStream) -> io::Result<Value> {
    let mut head = [0; 14];
    sock.read_exact(&mut head)?;
    let len = u32::from_ne_bytes(head[6..10].try_into().unwrap());
    let mut body = vec![0; len as usize];
    sock.read_exact(&mut body)?;
    Ok(serde_json::from_slice(&body)?)
}

fn connect() -> io::Result<UnixStream> {
    let path = std::env::var_os("SWAYSOCK").ok_or(io::ErrorKind::NotFound)?;
    let sock = UnixStream::connect(path)?;
    sock.set_read_timeout(Some(Duration::from_secs(2)))?;
    Ok(sock)
}

/// Collects visible windows from bottom to top, including their title bars.
fn collect(node: &Value, out: &mut Vec<Window>) {
    if node["pid"].is_number() && node["visible"] == true {
        let n = |v: &Value| v.as_f64().unwrap_or(0.0) as f32;
        let (r, title) = (&node["rect"], n(&node["deco_rect"]["height"]));
        out.push(Window {
            id: node["id"].as_i64().unwrap_or(0),
            rect: Rect {
                x: n(&r["x"]),
                y: n(&r["y"]) - title,
                w: n(&r["width"]),
                h: n(&r["height"]) + title,
            },
        });
    }
    for list in ["nodes", "floating_nodes"] {
        for child in node[list].as_array().into_iter().flatten() {
            collect(child, out);
        }
    }
}

fn query(sock: &mut UnixStream) -> io::Result<Vec<Window>> {
    send(sock, GET_TREE, "")?;
    let mut windows = vec![];
    collect(&receive(sock)?, &mut windows);
    Ok(windows)
}

/// Waits until windows may have changed.
fn wait(events: &mut UnixStream) -> io::Result<()> {
    std::thread::sleep(MIN_GAP);
    let deadline = Instant::now() + POLL;
    loop {
        let left = deadline.saturating_duration_since(Instant::now());
        let timeout = Timespec {
            tv_sec: left.as_secs() as _,
            tv_nsec: left.subsec_nanos() as _,
        };
        if poll(&mut [PollFd::new(events, PollFlags::IN)], Some(&timeout))? == 0 {
            return Ok(());
        }
        // Busy terminals change their title many times a second.
        if receive(events)?["change"] != "title" {
            return Ok(());
        }
    }
}

/// Returns the current windows and a channel that delivers every change.
pub fn watch() -> (Vec<Window>, Receiver<Vec<Window>>) {
    let (tx, rx) = channel();
    let start = || -> io::Result<_> {
        let mut sock = connect()?;
        let windows = query(&mut sock)?;
        let mut events = connect()?;
        send(&mut events, SUBSCRIBE, r#"["window","workspace"]"#)?;
        receive(&mut events)?;
        Ok((sock, events, windows))
    };
    let Ok((mut sock, mut events, first)) = start() else {
        return (vec![], rx);
    };
    let mut last = first.clone();
    std::thread::spawn(move || {
        // Ends when sway goes away or the app stops listening.
        while wait(&mut events).is_ok() {
            let Ok(now) = query(&mut sock) else { break };
            if now != last {
                last = now.clone();
                if tx.send(now).is_err() {
                    break;
                }
            }
        }
    });
    (first, rx)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_windows_bottom_to_top() {
        let tree = serde_json::json!({"nodes": [{"nodes": [
            {"id": 7, "pid": 1, "visible": true, "deco_rect": {"height": 25},
             "rect": {"x": 1920, "y": 25, "width": 640, "height": 1175}},
            {"id": 8, "pid": 2, "visible": false,
             "rect": {"x": 0, "y": 0, "width": 9, "height": 9}}],
            "floating_nodes": [{"id": 10, "pid": 3, "visible": true, "deco_rect": {"height": 0},
             "rect": {"x": 5, "y": 6, "width": 7, "height": 8}}]}]});
        let mut out = vec![];
        collect(&tree, &mut out);
        let ids: Vec<_> = out.iter().map(|w| w.id).collect();
        assert_eq!(ids, [7, 10]);
        let full = Rect {
            x: 1920.0,
            y: 0.0,
            w: 640.0,
            h: 1200.0,
        };
        assert_eq!(out[0].rect, full);
    }
}
