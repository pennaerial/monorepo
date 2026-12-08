use crate::ros::parse::{encode_service_call_request, parse_binary_message, ParseError};
use crate::ros::server_types::{CallId, ServerMessage, ServiceId};
use crate::ros::SubscriptionId;
use futures_util::{
    stream::{SplitSink, SplitStream},
    SinkExt, StreamExt,
};
use std::fmt;

#[cfg(target_arch = "wasm32")]
use gloo_net::websocket::{futures::WebSocket as Socket, Message, State};
use serde_json::json;
#[cfg(not(target_arch = "wasm32"))]
use tokio::net::TcpStream;
use tokio::sync::broadcast;
#[cfg(not(target_arch = "wasm32"))]
use tokio_tungstenite::{
    connect_async,
    tungstenite::{client::IntoClientRequest, http::HeaderValue, Message},
    MaybeTlsStream, WebSocketStream,
};

pub type ServerMessageBroadcaster = broadcast::Sender<ServerMessage>;
pub type ServerMessageReceiver = broadcast::Receiver<ServerMessage>;

#[cfg(not(target_arch = "wasm32"))]
type Socket = WebSocketStream<MaybeTlsStream<TcpStream>>;
type SocketReader = SplitStream<Socket>;
type SocketWriter = SplitSink<Socket, Message>;

const FOXGLOVE_SUBPROTOCOL: &str = "foxglove.sdk.v1";

#[derive(Debug)]
pub enum FoxgloveClientError {
    NotConnected,
    JsonError(serde_json::Error),
    BinError(ParseError),
    WsError(String),
}

// These 'impl From's let '?' automatically convert errors to the FoxgloveClientError enum
impl From<serde_json::Error> for FoxgloveClientError {
    fn from(error: serde_json::Error) -> Self {
        FoxgloveClientError::JsonError(error)
    }
}

#[cfg(not(target_arch = "wasm32"))]
impl From<tokio_tungstenite::tungstenite::Error> for FoxgloveClientError {
    fn from(error: tokio_tungstenite::tungstenite::Error) -> Self {
        FoxgloveClientError::WsError(error.to_string())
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
        }
    }
}

// Invariant: if connected, then all resources are valid
pub struct FoxgloveClient {
    connected: bool,
    socket_writer: Option<SocketWriter>,
    reader_task: Option<futures_util::future::AbortHandle>,
    broadcaster: ServerMessageBroadcaster,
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
        let (broadcaster, _) = broadcast::channel(100); // 100 max buffer
        FoxgloveClient {
            connected: false,
            socket_writer: None,
            reader_task: None,
            broadcaster,
            next_subscription_id: 0,
            next_call_id: 0,
        }
    }

    pub async fn connect(&mut self, url: &str) -> Result<(), FoxgloveClientError> {
        #[cfg(not(target_arch = "wasm32"))]
        let socket = {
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
            socket
        };
        #[cfg(target_arch = "wasm32")]
        let socket = {
            let socket = Socket::open_with_protocol(url, FOXGLOVE_SUBPROTOCOL)
                .map_err(|error| FoxgloveClientError::WsError(error.to_string()))?;
            for _ in 0..200 {
                if !matches!(socket.state(), State::Connecting) {
                    break;
                }
                gloo_timers::future::TimeoutFuture::new(50).await;
            }
            if !matches!(socket.state(), State::Open) || socket.protocol() != FOXGLOVE_SUBPROTOCOL {
                return Err(FoxgloveClientError::WsError(
                    "Could not connect to the Foxglove server.".into(),
                ));
            }
            socket
        };
        let (socket_writer, socket_reader) = socket.split();
        self.socket_writer = Some(socket_writer);

        // start the message handling loop
        let broadcaster_clone = self.broadcaster.clone();
        let (abort, registration) = futures_util::future::AbortHandle::new_pair();
        let receive = futures_util::future::Abortable::new(
            async move {
                if let Err(err) =
                    FoxgloveClient::on_message_loop(broadcaster_clone, socket_reader).await
                {
                    println!("Error occurred during on_message_loop: {err}");
                }
            },
            registration,
        );
        #[cfg(not(target_arch = "wasm32"))]
        tokio::spawn(receive);
        #[cfg(target_arch = "wasm32")]
        wasm_bindgen_futures::spawn_local(async move {
            let _ = receive.await;
        });
        self.reader_task = Some(abort);
        self.connected = true;
        Ok(())
    }

    // keep as associated function (no &mut self) bc we move all necessary resources into it
    async fn on_message_loop(
        broadcaster: ServerMessageBroadcaster,
        mut socket_reader: SocketReader,
    ) -> Result<(), FoxgloveClientError> {
        while let Some(msg) = socket_reader.next().await {
            let msg = msg.map_err(|error| FoxgloveClientError::WsError(error.to_string()))?;
            let parsed = match msg {
                Message::Text(text) => {
                    serde_json::from_str::<ServerMessage>(&text).map_err(FoxgloveClientError::from)
                }
                #[cfg(not(target_arch = "wasm32"))]
                Message::Binary(bytes) => {
                    parse_binary_message(&bytes).map_err(FoxgloveClientError::from)
                }
                #[cfg(target_arch = "wasm32")]
                Message::Bytes(bytes) => {
                    parse_binary_message(&bytes.into()).map_err(FoxgloveClientError::from)
                }
                #[cfg(not(target_arch = "wasm32"))]
                _ => continue,
            };
            match parsed {
                Ok(message) => {
                    let _ = broadcaster.send(message);
                }
                Err(error) => dioxus::logger::tracing::debug!("Ignoring Foxglove message: {error}"),
            }
        }
        Ok(())
    }

    pub async fn subscribe(
        &mut self,
        channel_id: u32,
    ) -> Result<SubscriptionId, FoxgloveClientError> {
        if !self.connected {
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
        self.send(Message::Text(serde_json::to_string(&subscriptions)?.into()))
            .await?;
        Ok(id)
    }

    /// Sends a service call request and returns the call id its response will carry.
    pub async fn call_service(
        &mut self,
        service_id: ServiceId,
        encoding: &str,
        payload: &[u8],
    ) -> Result<CallId, FoxgloveClientError> {
        if !self.connected {
            return Err(FoxgloveClientError::NotConnected);
        }
        let call_id = self.next_call_id;
        self.next_call_id = self.next_call_id.wrapping_add(1);
        let frame = encode_service_call_request(service_id, call_id, encoding, payload);
        #[cfg(not(target_arch = "wasm32"))]
        let message = Message::Binary(frame.into());
        #[cfg(target_arch = "wasm32")]
        let message = Message::Bytes(frame);
        self.send(message).await?;
        Ok(call_id)
    }

    async fn send(&mut self, message: Message) -> Result<(), FoxgloveClientError> {
        self.socket_writer
            .as_mut()
            .ok_or(FoxgloveClientError::NotConnected)?
            .send(message)
            .await
            .map_err(|error| FoxgloveClientError::WsError(error.to_string()))
    }

    pub fn get_receiver(&mut self) -> ServerMessageReceiver {
        self.broadcaster.subscribe()
    }

    pub fn is_connected(&self) -> bool {
        self.connected
    }
}

impl Drop for FoxgloveClient {
    fn drop(&mut self) {
        if let Some(task) = self.reader_task.take() {
            task.abort();
        }
    }
}
