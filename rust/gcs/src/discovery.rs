use tokio::{sync::watch, net::UdpSocket};
use std::net::Ipv4Addr;
use std::error::Error;
use std::{io, net::SocketAddr};
use dioxus::logger::tracing;

pub async fn run_discovery_task(mut shutdown_rx: watch::Receiver<bool>) -> Result<(), Box<dyn Error>>{
    let host = "0.0.0.0";
    let port: u16 = 18766;
    let discovery_socket = UdpSocket::bind((host, port)).await?;
    tracing::info!("Background discovery socket binded to {host}:{port}");
    discovery_socket.join_multicast_v4(Ipv4Addr::new(239, 255, 42, 99), Ipv4Addr::UNSPECIFIED)?;

    let mut buf = [0u8; 2048];
    loop {
        tokio::select! {
            _ = shutdown_rx.wait_for(|shutdown| *shutdown) => {
                return Ok(())
            }
            result = discovery_socket.recv_from(&mut buf) => {
                let (len, sender) = match result {
                    Ok(received) => received,
                    Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                    Err(error) => return Err(error.into()),
                };

                let [b'P', b'A', namespace_id, port_hi, port_lo] = &buf[..len] else {
                    tracing::debug!(%sender, len, "Ignoring malformed discovery heartbeat");
                    continue;
                };

                let port = u16::from_be_bytes([*port_hi, *port_lo]);
                if port == 0 {
                    tracing::debug!(%sender, "Ignoring discovery heartbeat with port zero");
                    continue;
                }

                let endpoint = SocketAddr::new(sender.ip(), port);
                tracing::debug!(namespace_id = *namespace_id, %endpoint, "Received discovery heartbeat");
            }
        }
    }
}
