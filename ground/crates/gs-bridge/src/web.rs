//! HTTP side: the `/ws` WebSocket endpoint and the static web UI.

use std::path::PathBuf;
use std::sync::Arc;

use axum::extract::ws::{Message, Utf8Bytes, WebSocket, WebSocketUpgrade};
use axum::extract::{Request, State};
use axum::http::header::{HeaderMap, HOST, ORIGIN};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::Router;
use gs_protocol::CommandKind;
use tokio::sync::broadcast::error::RecvError;
use tokio::sync::{mpsc, oneshot};
use tower::ServiceExt;
use tower_http::services::{ServeDir, ServeFile};
use tracing::{debug, warn};

use crate::hub::Hub;
use crate::live::LinkRequest;
use crate::messages::{ClientMessage, ServerMessage};
use crate::routing::{Endpoints, RoutedCommand};

const UI_NOT_BUILT: &str = "gs-bridge is running, but the web UI has not been built.\n\
    Run `npm install && npm run build` in web/ (or pass --web-dir), then reload.\n\
    The WebSocket API is available at /ws.\n";

#[derive(Clone)]
pub struct AppState {
    pub hub: Arc<Hub>,
    /// `None` in replay mode, where there is nothing to command or record.
    pub link: Option<LinkHandle>,
    pub web_dir: PathBuf,
}

/// Where browser messages go: the routing table and the queue into the link task.
#[derive(Clone)]
pub struct LinkHandle {
    pub endpoints: Endpoints,
    pub tx: mpsc::Sender<LinkRequest>,
}

pub fn router(state: AppState) -> Router {
    Router::new()
        .route("/ws", get(ws_upgrade))
        .fallback(static_files)
        .with_state(state)
}

/// Serves the built UI with a fallback to `index.html` so client-side routes work.
/// The directory is checked per request, so building the UI needs no bridge restart.
async fn static_files(State(state): State<AppState>, request: Request) -> Response {
    let index = state.web_dir.join("index.html");
    if !index.is_file() {
        return UI_NOT_BUILT.into_response();
    }
    let service = ServeDir::new(&state.web_dir).fallback(ServeFile::new(index));
    match service.oneshot(request).await {
        Ok(response) => response.into_response(),
        Err(never) => match never {},
    }
}

async fn ws_upgrade(
    State(state): State<AppState>,
    headers: HeaderMap,
    upgrade: WebSocketUpgrade,
) -> Response {
    let origin = headers.get(ORIGIN).map(|v| v.to_str().unwrap_or(""));
    let host = headers.get(HOST).and_then(|v| v.to_str().ok());
    if !origin_allowed(origin, host) {
        warn!("refused a WebSocket from another site: origin {origin:?}, host {host:?}");
        return (StatusCode::FORBIDDEN, "cross-site WebSocket refused\n").into_response();
    }
    upgrade.on_upgrade(move |socket| client_session(socket, state))
}

/// Whether a WebSocket handshake may proceed. Browsers do not apply the same-origin policy to
/// WebSockets, so without this any page open on the operator's laptop could send commands.
///
/// Allowed: no `Origin` (scripts, not browsers), a page served by this bridge (origin and `Host`
/// name the same host and port), and a page served from this computer (the Vite dev server).
fn origin_allowed(origin: Option<&str>, host: Option<&str>) -> bool {
    let Some(origin) = origin else { return true };
    let Some(authority) = origin
        .strip_prefix("http://")
        .or_else(|| origin.strip_prefix("https://"))
    else {
        return false;
    };
    if host.is_some_and(|host| host.eq_ignore_ascii_case(authority)) {
        return true;
    }
    let name = match authority.rsplit_once(':') {
        Some((name, port)) if port.bytes().all(|b| b.is_ascii_digit()) => name,
        _ => authority,
    };
    name.eq_ignore_ascii_case("localhost") || name == "127.0.0.1" || name == "[::1]"
}

async fn client_session(mut socket: WebSocket, state: AppState) {
    let (snapshot, mut live) = state.hub.join();
    debug!("WebSocket client connected");
    for message in snapshot {
        if socket.send(Message::Text(message)).await.is_err() {
            return;
        }
    }

    loop {
        tokio::select! {
            broadcast = live.recv() => match broadcast {
                Ok(message) => {
                    if socket.send(Message::Text(message)).await.is_err() {
                        break;
                    }
                }
                // This client fell behind; it skips the missed telemetry and carries on.
                Err(RecvError::Lagged(_)) => {}
                Err(RecvError::Closed) => break,
            },
            incoming = socket.recv() => match incoming {
                Some(Ok(Message::Text(text))) => {
                    if let Err(message) = handle_client_text(&text, &state).await {
                        let reply = Utf8Bytes::from(ServerMessage::error(message).to_json());
                        if socket.send(Message::Text(reply)).await.is_err() {
                            break;
                        }
                    }
                }
                Some(Ok(Message::Close(_))) | Some(Err(_)) | None => break,
                // Pings are answered by axum; binary frames are not part of the API.
                Some(Ok(_)) => {}
            },
        }
    }
    debug!("WebSocket client disconnected");
}

/// Handles one browser message: a command is routed and queued for the UDP link, a
/// control message is answered by the link task. The error string goes back to that
/// client only.
async fn handle_client_text(text: &str, state: &AppState) -> Result<(), String> {
    let message = ClientMessage::parse(text)?;
    let Some(link) = &state.link else {
        return Err("replay mode: commands and recording controls are ignored".into());
    };
    const LINK_DOWN: &str = "the UDP link is not running";
    match message {
        ClientMessage::Command(kind) => {
            if kind == CommandKind::Heartbeat {
                return Err("heartbeats are generated by the bridge".into());
            }
            let endpoint = link.endpoints.route(&kind).map_err(str::to_string)?;
            link.tx
                .send(LinkRequest::Command(RoutedCommand { endpoint, kind }))
                .await
                .map_err(|_| LINK_DOWN.to_string())
        }
        ClientMessage::Control(control) => {
            let (reply, answer) = oneshot::channel();
            link.tx
                .send(LinkRequest::Control { control, reply })
                .await
                .map_err(|_| LINK_DOWN.to_string())?;
            answer.await.map_err(|_| LINK_DOWN.to_string())?
        }
    }
}

#[cfg(test)]
mod tests {
    use super::origin_allowed;

    #[test]
    fn pages_served_by_the_bridge_and_non_browsers_may_connect() {
        assert!(origin_allowed(None, Some("127.0.0.1:8080")));
        assert!(origin_allowed(Some("http://localhost:8080"), Some("localhost:8080")));
        assert!(origin_allowed(Some("http://192.168.1.20:8080"), Some("192.168.1.20:8080")));
        assert!(origin_allowed(Some("http://GS-Laptop.local:8080"), Some("gs-laptop.local:8080")));
    }

    #[test]
    fn the_dev_server_on_this_computer_may_connect() {
        // Vite proxies /ws with the bridge's own address as Host.
        assert!(origin_allowed(Some("http://localhost:5173"), Some("127.0.0.1:8080")));
        assert!(origin_allowed(Some("http://127.0.0.1:5173"), Some("127.0.0.1:8080")));
        assert!(origin_allowed(Some("http://[::1]:5173"), Some("127.0.0.1:8080")));
    }

    #[test]
    fn other_sites_may_not_connect() {
        for origin in [
            "https://example.com",
            "http://example.com:8080",
            "http://localhost.example.com",
            "http://127.0.0.1.example.com:8080",
            "http://192.168.1.20:9000",
            "null",
            "",
        ] {
            assert!(!origin_allowed(Some(origin), Some("192.168.1.20:8080")), "{origin}");
        }
    }
}
