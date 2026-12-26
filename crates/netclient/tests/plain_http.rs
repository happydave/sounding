//! The client is built without TLS and speaks plain HTTP only.

use sounding_netclient::{NetClient, NetConfig, NetError};
use std::io::Read;
use std::net::TcpListener;
use std::thread;
use std::time::{Duration, Instant};

/// Everything the first connection sends until it closes, or `None` if nobody
/// connects. Closing the socket after `limit` releases a client that is still
/// waiting for a reply.
fn record_first_connection(listener: TcpListener, limit: Duration) -> Option<Vec<u8>> {
    listener.set_nonblocking(true).unwrap();
    let deadline = Instant::now() + limit;
    let mut stream = loop {
        match listener.accept() {
            Ok((stream, _)) => break stream,
            Err(_) if Instant::now() < deadline => thread::sleep(Duration::from_millis(5)),
            Err(_) => return None,
        }
    };
    stream.set_nonblocking(false).unwrap();
    stream.set_read_timeout(Some(limit)).unwrap();
    let mut received = Vec::new();
    // A timeout is an error here; what arrived before it stays in `received`.
    let _ = stream.read_to_end(&mut received);
    Some(received)
}

/// An `https://` server is refused before anything is sent: the handshake
/// carries the invite token, which must not go out in the clear.
#[test]
fn https_server_is_refused_before_the_token_is_sent() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("https://{}", listener.local_addr().unwrap());
    let server = thread::spawn(move || record_first_connection(listener, Duration::from_secs(2)));

    let config = NetConfig::new(&url, "secret-invite", "alice", "content-a");
    let result = NetClient::new(&url).handshake(&config);

    let received = server.join().unwrap().expect("the client connected");
    assert_eq!(received.len(), 0, "bytes sent to an https:// server");
    match result {
        Err(NetError::Transport(message)) => {
            assert!(message.contains("TLS required"), "message: {message}")
        }
        Err(other) => panic!("expected a transport error, got: {other}"),
        Ok(_) => panic!("the handshake succeeded"),
    }
}
