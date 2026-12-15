use crate::ros::parse::{encode_service_call_request, parse_binary_message, ParseError};
use crate::ros::server_types::{CallId, ServerMessage, ServiceId};
use crate::ros::SubscriptionId;
use futures_util::{
    stream::{SplitSink, SplitStream},
    SinkExt, StreamExt,
};
use std::fmt;

use serde_json::json;
use tokio::{
    net::TcpStream,
    sync::{broadcast, watch},
    task::{JoinError, JoinHandle},
};
use tokio_tungstenite::{
    connect_async,
    tungstenite::{client::IntoClientRequest, http::HeaderValue, Message},
    MaybeTlsStream, WebSocketStream,
};

pub type ServerMessageBroadcaster = broadcast::Sender<ServerMessage>;
pub type ServerMessageReceiver = broadcast::Receiver<ServerMessage>;
type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;
type SocketReader = SplitStream<Socket>;
type SocketWriter = SplitSink<Socket, Message>;

const FOXGLOVE_SUBPROTOCOL: &str = "foxglove.sdk.v1";

#[derive(Debug)]
pub enum FoxgloveClientError {
    NotConnected,
    JsonError(serde_json::Error),
    BinError(ParseError),
    WsError(tokio_tungstenite::tungstenite::Error),
    ReaderJoin(JoinError),
}

// These 'impl From's let '?' automatically convert errors to the FoxgloveClientError enum
impl From<serde_json::Error> for FoxgloveClientError {
    fn from(error: serde_json::Error) -> Self {
        FoxgloveClientError::JsonError(error)
    }
}

impl From<tokio_tungstenite::tungstenite::Error> for FoxgloveClientError {
    fn from(error: tokio_tungstenite::tungstenite::Error) -> Self {
        FoxgloveClientError::WsError(error)
    }
}

impl From<ParseError> for FoxgloveClientError {
    fn from(error: ParseError) -> Self {
        FoxgloveClientError::BinError(error)
    }
}

// allows easy logging for debugging
impl fmt::Display for FoxgloveClientError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotConnected => write!(f, "FoxgloveClient NotConnected Error: Operation not permitted if FoxgloveClient is not connected to a bridge"),
            Self::JsonError(error) => write!(f, "FoxgloveClient JSON Error: {}", error),
            Self::BinError(error) => write!(f, "FoxgloveClient: {}", error),
            Self::WsError(error) => write!(f, "FoxgloveClient Websocket Error: {}", error),
            Self::ReaderJoin(error) => write!(f, "failed to join Foxglove reader: {error}"),
        }
    }
}

struct ReaderTask {
    stop: watch::Sender<bool>,
    task: JoinHandle<()>,
}

// Invariant: if connected, the client owns the writer and reader task.
pub struct FoxgloveClient {
    socket_writer: Option<SocketWriter>,
    reader: Option<ReaderTask>,
    broadcaster: ServerMessageBroadcaster,
    receiver: ServerMessageReceiver,
    next_subscription_id: SubscriptionId,
    next_call_id: CallId,
}

impl Default for FoxgloveClient {
    fn default() -> Self {
        Self::new()
    }
}

impl FoxgloveClient {
    pub fn new() -> FoxgloveClient {
        let (broadcaster, receiver) = broadcast::channel(1000); // 1000 max buffer
        FoxgloveClient {
            socket_writer: None,
            reader: None,
            broadcaster,
            receiver,
            next_subscription_id: 0,
            next_call_id: 0,
        }
    }

    pub async fn connect(&mut self, url: &str) -> Result<(), FoxgloveClientError> {
        let mut request = url.into_client_request()?;

        request.headers_mut().insert(
            "Sec-WebSocket-Protocol",
            HeaderValue::from_static(FOXGLOVE_SUBPROTOCOL),
        );

        let (socket, response) = connect_async(request).await?;
        let protocol = response
            .headers()
            .get("Sec-WebSocket-Protocol")
            .and_then(|value| value.to_str().ok())
            .unwrap_or("None");

        println!("Connection Success with subprotocol: {}", protocol);
        let (socket_writer, socket_reader) = socket.split();
        self.socket_writer = Some(socket_writer);

        // start the message handling loop
        let broadcaster_clone = self.broadcaster.clone();
        let (stop_tx, stop_rx) = watch::channel(false);
        let task = tokio::spawn(async move {
            if let Err(err) =
                FoxgloveClient::on_message_loop(broadcaster_clone, socket_reader, stop_rx).await
            {
                println!("Error occurred during on_message_loop: {err}");
            }
        });
        self.reader = Some(ReaderTask { stop: stop_tx, task });
        Ok(())
    }

    /// Stops the reader and releases the local WebSocket connection.
    pub async fn disconnect(&mut self) -> Result<(), FoxgloveClientError> {
        let Some(reader) = self.reader.as_mut() else {
            return Ok(());
        };

        // A closed watch channel means the reader has already exited.
        let _ = reader.stop.send(true);
        self.socket_writer = None;
        let result = (&mut reader.task).await;
        self.reader = None;
        self.receiver = self.receiver.resubscribe();
        self.next_subscription_id = 0;
        self.next_call_id = 0;
        result.map_err(FoxgloveClientError::ReaderJoin)
    }

    // keep as associated function (no &mut self) bc we move all necessary resources into it
    async fn on_message_loop(
        broadcaster: ServerMessageBroadcaster,
        mut socket_reader: SocketReader,
        mut stop_signal: watch::Receiver<bool>,
    ) -> Result<(), FoxgloveClientError> {
        loop {
            tokio::select! {
                biased; // favors stop branch over message branch if both are polled simultaneously
                _ = stop_signal.changed() => break,
                msg = socket_reader.next() => {
                    let Some(msg) = msg else {
                        break; // websocket stream ended
                    };

                    let msg = match msg {
                        Ok(msg) => msg,
                        Err(error) => {
                            let _ = broadcaster.send(ServerMessage::ServerDisconnected);
                            return Err(error.into());
                        }
                    };

                    match msg {
                        Message::Close(_) => break,
                        Message::Text(text) => {
                            let server_message: ServerMessage =
                                match serde_json::from_str::<ServerMessage>(&text) {
                                    Ok(message) => message,
                                    Err(error) => {
                                        eprintln!("Failed to parse text server message: {error}");
                                        continue;
                                    }
                                };

                            if let Err(error) = broadcaster.send(server_message) {
                                eprintln!("No active listeners for message: {:?}", error.0);
                            }
                        },
                        Message::Binary(bytes) => {
                            let parse_result = parse_binary_message(&bytes);
                            if parse_result.is_err() {
                                println!("Failed to parse message: {:?}", bytes);
                                continue;
                            }
                            let server_message = parse_result.unwrap();
                            // cloning a Bytes object is cheap here bc of reference counting
                            let res = broadcaster.send(server_message.clone());
                            if res.is_err() {
                                println!(
                                    "Warning: no active listeners to message {:?}",
                                    server_message
                                );
                            }
                        }
                        _ => (),
                    }
                }
            }
        }
        let _ = broadcaster.send(ServerMessage::ServerDisconnected);
        Ok(())
    }

    pub async fn subscribe(
        &mut self,
        channel_id: u32,
    ) -> Result<SubscriptionId, FoxgloveClientError> {
        if !self.is_connected() {
            return Err(FoxgloveClientError::NotConnected);
        }
        let id = self.next_subscription_id;
        self.next_subscription_id += 1;
        let subscriptions = json!({
            "op": "subscribe",
            "subscriptions": [
                {
                    "id": id,
                    "channelId": channel_id
                }
            ]
        });
        let msg_str: String = serde_json::to_string(&subscriptions)?; // return JsonError error if fails
        let msg = Message::Text(msg_str.into());
        self.socket_writer
            .as_mut()
            .expect("Must be connected() before subscribe()")
            .send(msg)
            .await?; // return WsError if fails
        Ok(id)
    }

    /// Sends a service call request and returns the call id its response will carry.
    pub async fn call_service(
        &mut self,
        service_id: ServiceId,
        encoding: &str,
        payload: &[u8],
    ) -> Result<CallId, FoxgloveClientError> {
        if !self.is_connected() {
            return Err(FoxgloveClientError::NotConnected);
        }
        let call_id = self.next_call_id;
        self.next_call_id = self.next_call_id.wrapping_add(1);
        let frame = encode_service_call_request(service_id, call_id, encoding, payload);
        self.socket_writer
            .as_mut()
            .expect("Must be connected() before call_service()")
            .send(Message::Binary(frame.into()))
            .await?; // return WsError if fails
        Ok(call_id)
    }

    pub async fn recv(&mut self) -> Result<ServerMessage, broadcast::error::RecvError> {
        self.receiver.recv().await
    }

    pub fn is_connected(&self) -> bool {
        // connected if we have valid socket writers, readers, and ongoing read task
        self.socket_writer.is_some()
            && self
                .reader
                .as_ref()
                .is_some_and(|reader| !reader.task.is_finished())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;
    use tokio::{net::TcpListener, time::timeout};
    use tokio_tungstenite::accept_async;

    const TEST_TIMEOUT: Duration = Duration::from_secs(2);

    #[tokio::test]
    async fn disconnect_discards_messages_queued_before_reader_exits() {
        let mut client = FoxgloveClient::new();
        let broadcaster = client.broadcaster.clone();
        let (stop, mut stopped) = watch::channel(false);
        let task = tokio::spawn(async move {
            stopped.changed().await.unwrap();
            let message =
                serde_json::from_str(r#"{"op":"advertise","channels":[]}"#).unwrap();
            broadcaster.send(message).unwrap();
        });
        client.reader = Some(ReaderTask { stop, task });
        client.next_subscription_id = 3;
        client.next_call_id = 5;

        timeout(TEST_TIMEOUT, client.disconnect())
            .await
            .expect("disconnect timed out")
            .unwrap();

        assert!(!client.is_connected());
        assert_eq!(client.next_subscription_id, 0);
        assert_eq!(client.next_call_id, 0);
        let message =
            serde_json::from_str(r#"{"op":"advertiseServices","services":[]}"#).unwrap();
        client.broadcaster.send(message).unwrap();
        assert!(matches!(
            timeout(TEST_TIMEOUT, client.recv()).await.unwrap().unwrap(),
            ServerMessage::AdvertiseServices(_)
        ));
    }

    async fn websocket_pair() -> (Socket, WebSocketStream<TcpStream>) {
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("ws://{}", listener.local_addr().unwrap());
        let server = async {
            let (stream, _) = listener.accept().await.unwrap();
            accept_async(stream).await.unwrap()
        };
        let (client, server) = timeout(TEST_TIMEOUT, async {
            tokio::join!(connect_async(url.as_str()), server)
        })
        .await
        .expect("WebSocket handshake timed out");

        (client.unwrap().0, server)
    }

    #[tokio::test]
    async fn stop_signal_wakes_idle_reader() {
        let (socket, _peer) = websocket_pair().await;
        let (_writer, reader) = socket.split();
        let (broadcaster, _messages) = broadcast::channel(1);
        let (stop_tx, stop_rx) = watch::channel(false);
        let read = FoxgloveClient::on_message_loop(broadcaster, reader, stop_rx);
        tokio::pin!(read);

        assert!(futures_util::poll!(read.as_mut()).is_pending());
        stop_tx.send(true).unwrap();

        timeout(TEST_TIMEOUT, read)
            .await
            .expect("reader did not exit after the stop signal")
            .unwrap();
    }

    #[tokio::test]
    async fn dropping_stop_sender_wakes_idle_reader() {
        let (socket, _peer) = websocket_pair().await;
        let (_writer, reader) = socket.split();
        let (broadcaster, _messages) = broadcast::channel(1);
        let (stop_tx, stop_rx) = watch::channel(false);
        let read = FoxgloveClient::on_message_loop(broadcaster, reader, stop_rx);
        tokio::pin!(read);

        assert!(futures_util::poll!(read.as_mut()).is_pending());
        drop(stop_tx);

        timeout(TEST_TIMEOUT, read)
            .await
            .expect("reader did not exit after the stop sender was dropped")
            .unwrap();
    }

    #[tokio::test]
    async fn peer_close_broadcasts_close_once() {
        let (socket, mut peer) = websocket_pair().await;
        let (_writer, reader) = socket.split();
        let (broadcaster, mut messages) = broadcast::channel(2);
        let (_stop_tx, stop_rx) = watch::channel(false);

        timeout(TEST_TIMEOUT, async {
            peer.send(Message::Close(None)).await.unwrap();
            FoxgloveClient::on_message_loop(broadcaster, reader, stop_rx).await
        })
        .await
        .expect("reader did not exit after the peer sent a close frame")
        .unwrap();

        assert!(matches!(messages.try_recv(), Ok(ServerMessage::ServerDisconnected)));
        assert!(matches!(
            messages.try_recv(),
            Err(broadcast::error::TryRecvError::Closed)
        ));
    }

    #[tokio::test]
    async fn peer_drop_broadcasts_close_once_and_returns_websocket_error() {
        let (socket, peer) = websocket_pair().await;
        let (_writer, reader) = socket.split();
        let (broadcaster, mut messages) = broadcast::channel(2);
        let (_stop_tx, stop_rx) = watch::channel(false);

        drop(peer);
        let result = timeout(
            TEST_TIMEOUT,
            FoxgloveClient::on_message_loop(broadcaster, reader, stop_rx),
        )
        .await
        .expect("reader did not exit after the peer dropped the socket");

        assert!(matches!(result, Err(FoxgloveClientError::WsError(_))));
        assert!(matches!(messages.try_recv(), Ok(ServerMessage::ServerDisconnected)));
        assert!(matches!(
            messages.try_recv(),
            Err(broadcast::error::TryRecvError::Closed)
        ));
    }
}
