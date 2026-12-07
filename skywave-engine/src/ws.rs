// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir Skywave contributors

//! WebSocket transport (ws:// and wss://), behind the `ws` cargo feature.
//! One protocol message is one binary WebSocket message, with no length
//! prefix. Ping and pong are ignored (tungstenite answers pings itself);
//! text messages and close are errors.
//!
//! The socket sits in a `Mutex` so the reader thread and the writer can share
//! it. A short read timeout is set on the underlying stream, so `recv` gives
//! the lock back regularly and a waiting `send` gets its turn.

use std::io;
use std::net::TcpStream;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use tungstenite::protocol::WebSocketConfig;
use tungstenite::stream::MaybeTlsStream;
use tungstenite::{Error, Message, WebSocket};

use crate::net::MAX_FRAME;

/// How long one read attempt may hold the lock.
const READ_SLICE: Duration = Duration::from_millis(50);

/// Overall deadline for flushing one queued message.
const SEND_DEADLINE: Duration = Duration::from_secs(10);

/// True once a flush has been retried for too long.
fn flush_expired(elapsed: Duration) -> bool {
    elapsed >= SEND_DEADLINE
}

/// tungstenite limits so oversize messages are refused while being read,
/// not after they are buffered.
fn ws_config() -> WebSocketConfig {
    let mut c = WebSocketConfig::default();
    c.max_message_size = Some(MAX_FRAME);
    c.max_frame_size = Some(MAX_FRAME);
    c
}

/// True when the address is a WebSocket URL.
pub fn is_ws_url(s: &str) -> bool {
    s.starts_with("ws://") || s.starts_with("wss://")
}

fn to_io(e: Error) -> io::Error {
    match e {
        Error::Io(e) => e,
        Error::ConnectionClosed | Error::AlreadyClosed => {
            io::Error::new(io::ErrorKind::UnexpectedEof, "WebSocket closed")
        }
        other => io::Error::new(io::ErrorKind::Other, other.to_string()),
    }
}

fn is_timeout(e: &Error) -> bool {
    matches!(e, Error::Io(io) if matches!(
        io.kind(),
        io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut
    ))
}

fn poisoned() -> io::Error {
    io::Error::new(io::ErrorKind::Other, "socket lock poisoned")
}

/// A shared WebSocket connection. Clones talk to the same socket.
#[derive(Clone)]
pub struct WsConn {
    sock: Arc<Mutex<WebSocket<MaybeTlsStream<TcpStream>>>>,
}

impl WsConn {
    pub fn connect(url: &str) -> io::Result<WsConn> {
        let (sock, _resp) =
            tungstenite::client::connect_with_config(url, Some(ws_config()), 3).map_err(to_io)?;
        let tcp: Option<&TcpStream> = match sock.get_ref() {
            MaybeTlsStream::Plain(s) => Some(s),
            MaybeTlsStream::Rustls(s) => Some(&s.sock),
            _ => None,
        };
        if let Some(s) = tcp {
            s.set_nodelay(true)?;
            s.set_read_timeout(Some(READ_SLICE))?;
        }
        Ok(WsConn {
            sock: Arc::new(Mutex::new(sock)),
        })
    }

    /// Send one protocol message as one binary WebSocket message.
    pub fn send(&self, payload: &[u8]) -> io::Result<()> {
        if payload.len() > MAX_FRAME {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "message too large",
            ));
        }
        let mut g = self.sock.lock().map_err(|_| poisoned())?;
        match g.send(Message::Binary(payload.to_vec())) {
            Ok(()) => Ok(()),
            // A timeout here means the message is queued but not yet flushed.
            Err(ref e) if is_timeout(e) => {
                let start = Instant::now();
                loop {
                    match g.flush() {
                        Ok(()) => break Ok(()),
                        Err(ref e) if is_timeout(e) => {
                            if flush_expired(start.elapsed()) {
                                break Err(io::Error::new(
                                    io::ErrorKind::TimedOut,
                                    "WebSocket send timed out",
                                ));
                            }
                            thread::sleep(Duration::from_millis(5));
                        }
                        Err(e) => break Err(to_io(e)),
                    }
                }
            }
            Err(e) => Err(to_io(e)),
        }
    }

    /// Wait for the next protocol message.
    pub fn recv(&self) -> io::Result<Vec<u8>> {
        loop {
            let res = {
                let mut g = self.sock.lock().map_err(|_| poisoned())?;
                g.read()
            };
            match res {
                Ok(Message::Binary(b)) => {
                    if b.len() > MAX_FRAME {
                        return Err(io::Error::new(
                            io::ErrorKind::InvalidData,
                            "message too large",
                        ));
                    }
                    return Ok(b);
                }
                Ok(Message::Text(_)) => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "unexpected text WebSocket message",
                    ))
                }
                Ok(Message::Close(_)) => {
                    return Err(io::Error::new(
                        io::ErrorKind::UnexpectedEof,
                        "WebSocket closed by server",
                    ))
                }
                Ok(_) => {}
                Err(ref e) if is_timeout(e) => {
                    // The lock is released; let a waiting writer take it.
                    thread::sleep(Duration::from_millis(1));
                }
                Err(e) => return Err(to_io(e)),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn url_scheme_detection() {
        assert!(is_ws_url("ws://127.0.0.1:4000/ws"));
        assert!(is_ws_url("wss://example.com/ws"));
        assert!(!is_ws_url("127.0.0.1:4000"));
        assert!(!is_ws_url("http://example.com"));
        assert!(!is_ws_url("WSS"));
    }

    #[test]
    fn config_limits_match_max_frame() {
        let c = ws_config();
        assert_eq!(c.max_message_size, Some(MAX_FRAME));
        assert_eq!(c.max_frame_size, Some(MAX_FRAME));
    }

    #[test]
    fn flush_deadline() {
        assert!(!flush_expired(Duration::from_secs(1)));
        assert!(flush_expired(SEND_DEADLINE));
    }

    #[test]
    fn loopback_hello_and_welcome() {
        use crate::protocol::{ClientMsg, ServerMsg, PROTOCOL_VERSION};
        use std::net::TcpListener;

        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let hello = ClientMsg::Hello {
            version: PROTOCOL_VERSION,
            callsign: "TEST".to_string(),
        }
        .encode();
        let welcome = ServerMsg::Welcome {
            version: PROTOCOL_VERSION,
            station_count: 3,
        }
        .encode();

        let expect = hello.clone();
        let reply = welcome.clone();
        let server = thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            let mut ws = tungstenite::accept(stream).unwrap();
            match ws.read().unwrap() {
                Message::Binary(b) => assert_eq!(b, expect),
                other => panic!("unexpected message {other:?}"),
            }
            ws.send(Message::Binary(reply)).unwrap();
            // Keep the socket open until the client has read the reply.
            let _ = ws.read();
        });

        let conn = WsConn::connect(&format!("ws://127.0.0.1:{port}/ws")).unwrap();
        conn.send(&hello).unwrap();
        assert_eq!(conn.recv().unwrap(), welcome);
        drop(conn);
        server.join().unwrap();
    }
}
