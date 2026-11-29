// SPDX-License-Identifier: AGPL-3.0-only
//! The MCP handler: `robot://graph` as a readable, subscribable resource,
//! `robot://state/{name}` for the manifest's state topics, and the tools of
//! [`crate::tools`].
//!
//! Both subscription shapes are served for `robot://graph`:
//! `subscriptions/listen` (protocol 2026-07-28) and the legacy
//! `resources/subscribe`. Either way a subscriber gets
//! `notifications/resources/updated` after each document refresh. A handler
//! built with [`RcpServer::new`] serves no tools and no state resources.

use std::sync::{Arc, Mutex};

use rmcp::model::{
    CallToolRequestParams, CallToolResponse, ExperimentalCapabilities, Implementation, JsonObject,
    ListResourcesResult, ListToolsResult, PaginatedRequestParams, ReadResourceRequestParams,
    ReadResourceResponse, ReadResourceResult, Resource, ResourceContents,
    ResourceUpdatedNotification, ResourceUpdatedNotificationParam, ServerCapabilities,
    ServerConfig, ServerNotification, SubscribeRequestParams, SubscriptionFilter,
    UnsubscribeRequestParams,
};
use rmcp::service::{RequestContext, SubscriptionContext};
use rmcp::{ErrorData, RoleServer, ServerHandler};
use tokio::task::AbortHandle;

use crate::body::BODY_URI;
use crate::caller::CALLER_HEADER;
use crate::manifest::StateResource;
use crate::observer::GraphFeed;
use crate::tools::ToolHost;
use crate::{Rcp, GRAPH_URI, RCP_CAPABILITY_KEY, SERVER_NAME, STATE_URI_PREFIX};

const GRAPH_MIME: &str = "application/json";

/// One MCP session's handler. Each session gets its own clone of the feed.
#[derive(Debug, Clone)]
pub struct RcpServer {
    feed: GraphFeed,
    legacy_subscription: Arc<Mutex<Option<AbortHandle>>>,
    tools: Option<Arc<ToolHost>>,
    state: Arc<Vec<StateResource>>,
    rcp: Rcp,
}

impl RcpServer {
    /// A handler serving the document behind `feed`, with no tools.
    pub fn new(feed: GraphFeed) -> Self {
        Self {
            feed,
            legacy_subscription: Arc::new(Mutex::new(None)),
            tools: None,
            state: Arc::new(Vec::new()),
            rcp: Rcp::V1,
        }
    }

    /// A handler that also serves `tools` and the `state` resources, using
    /// `tools`'s configured RCP version.
    pub fn with_tools(feed: GraphFeed, tools: Arc<ToolHost>, state: Vec<StateResource>) -> Self {
        let rcp = tools.rcp();
        Self {
            feed,
            legacy_subscription: Arc::new(Mutex::new(None)),
            tools: Some(tools),
            state: Arc::new(state),
            rcp,
        }
    }

    /// Set which RCP version this handler advertises in `initialize`.
    #[must_use]
    pub fn with_rcp(mut self, rcp: Rcp) -> Self {
        self.rcp = rcp;
        self
    }

    /// Which RCP version this handler advertises in `initialize`.
    pub fn rcp(&self) -> Rcp {
        self.rcp
    }

    fn replace_legacy_subscription(&self, next: Option<AbortHandle>) {
        let mut slot = self
            .legacy_subscription
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some(previous) = std::mem::replace(&mut *slot, next) {
            previous.abort();
        }
    }
}

impl Drop for RcpServer {
    fn drop(&mut self) {
        if Arc::strong_count(&self.legacy_subscription) == 1 {
            self.replace_legacy_subscription(None);
        }
    }
}

fn graph_resource() -> Resource {
    Resource::new(GRAPH_URI, "robot graph")
        .with_description(
            "Runs, declared nodes, live topics with liveness and rates, and monitor flags",
        )
        .with_mime_type(GRAPH_MIME)
}

/// The remote caller behind `context`: its validated header, or socket provenance
/// for a direct non-loopback HTTP connection. Local requests return `None`.
///
/// # Errors
///
/// `invalid_params` when the header appears more than once or fails
/// [`crate::caller::valid_caller`].
fn remote_caller(context: &RequestContext<RoleServer>) -> Result<Option<String>, ErrorData> {
    match context.extensions.get::<hyper::http::request::Parts>() {
        Some(parts) => {
            let named = caller_from_headers(&parts.headers)?;
            Ok(named.or_else(|| {
                parts
                    .extensions
                    .get::<crate::http::HttpPeer>()
                    .filter(|peer| !peer.0.ip().is_loopback())
                    .map(|_| "http:remote".to_string())
            }))
        }
        None => Ok(None),
    }
}

/// The [`CALLER_HEADER`] in `headers`; see `remote_caller`.
fn caller_from_headers(headers: &hyper::HeaderMap) -> Result<Option<String>, ErrorData> {
    let mut values = headers.get_all(CALLER_HEADER).iter();
    let Some(value) = values.next() else {
        return Ok(None);
    };
    let caller = value
        .to_str()
        .ok()
        .filter(|c| values.next().is_none() && crate::caller::valid_caller(c));
    match caller {
        Some(c) => Ok(Some(c.to_string())),
        None => Err(ErrorData::invalid_params(
            "the caller header is repeated or malformed",
            None,
        )),
    }
}

fn unknown_resource(uri: &str) -> ErrorData {
    ErrorData::resource_not_found("unknown resource", Some(serde_json::json!({ "uri": uri })))
}

impl ServerHandler for RcpServer {
    fn get_info(&self) -> ServerConfig {
        let mut rcp_cap = JsonObject::new();
        rcp_cap.insert(
            String::from("number"),
            serde_json::Value::from(self.rcp.number()),
        );
        let mut experimental = ExperimentalCapabilities::new();
        experimental.insert(String::from(RCP_CAPABILITY_KEY), rcp_cap);
        let capabilities = if self.tools.is_some() {
            ServerCapabilities::builder()
                .enable_experimental_with(experimental)
                .enable_resources()
                .enable_resources_subscribe()
                .enable_tools()
                .build()
        } else {
            ServerCapabilities::builder()
                .enable_experimental_with(experimental)
                .enable_resources()
                .enable_resources_subscribe()
                .build()
        };
        ServerConfig::new(capabilities)
            .with_server_info(Implementation::new(SERVER_NAME, env!("CARGO_PKG_VERSION")))
    }

    async fn list_resources(
        &self,
        _request: Option<PaginatedRequestParams>,
        context: RequestContext<RoleServer>,
    ) -> Result<ListResourcesResult, ErrorData> {
        let remote = remote_caller(&context)?.is_some();
        let mut resources = vec![graph_resource()];
        if self.tools.as_deref().and_then(ToolHost::body).is_some() {
            resources.push(Resource::new(BODY_URI, "robot body").with_mime_type(GRAPH_MIME));
        }
        resources.extend(
            self.state
                .iter()
                .filter(|entry| !remote || self.feed.remote_topic_scope(&entry.topic).is_ok())
                .map(|entry| {
                    Resource::new(
                        format!("{STATE_URI_PREFIX}{}", entry.name),
                        entry.name.clone(),
                    )
                    .with_description(format!("The newest frame on {}", entry.topic))
                    .with_mime_type(GRAPH_MIME)
                }),
        );
        Ok(ListResourcesResult::with_all_items(resources))
    }

    async fn list_tools(
        &self,
        _request: Option<PaginatedRequestParams>,
        _context: RequestContext<RoleServer>,
    ) -> Result<ListToolsResult, ErrorData> {
        let tools = self
            .tools
            .as_ref()
            .map(|host| host.list())
            .unwrap_or_default();
        Ok(ListToolsResult::with_all_items(tools))
    }

    async fn call_tool(
        &self,
        request: CallToolRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<CallToolResponse, ErrorData> {
        let Some(host) = self.tools.as_ref() else {
            return Err(ErrorData::invalid_params("this server has no tools", None));
        };
        let call = host.call_mcp(request.name.into_owned(), request.arguments);
        match remote_caller(&context)? {
            Some(caller) => Ok(crate::caller::scope(caller, call).await.into()),
            None => Ok(call.await.into()),
        }
    }

    async fn read_resource(
        &self,
        request: ReadResourceRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<ReadResourceResponse, ErrorData> {
        let remote = remote_caller(&context)?.is_some();
        if request.uri == BODY_URI {
            let body = self
                .tools
                .as_deref()
                .and_then(ToolHost::body)
                .ok_or_else(|| unknown_resource(BODY_URI))?;
            return Ok(ReadResourceResult::new(vec![ResourceContents::text(
                body.body_json().to_string(),
                BODY_URI,
            )
            .with_mime_type(GRAPH_MIME)])
            .into());
        }
        if let Some(name) = request.uri.strip_prefix(STATE_URI_PREFIX) {
            let known = self.state.iter().any(|entry| entry.name == name);
            let host = self.tools.as_ref().filter(|_| known);
            let Some(host) = host else {
                return Err(unknown_resource(&request.uri));
            };
            let _scope = if remote {
                let topic = &self
                    .state
                    .iter()
                    .find(|entry| entry.name == name)
                    .expect("known state checked above")
                    .topic;
                Some(
                    self.feed
                        .remote_topic_scope(topic)
                        .map_err(|error| ErrorData::invalid_params(error, None))?,
                )
            } else {
                None
            };
            let text = if remote {
                host.journal()
                    .remote_state(name)
                    .map_err(|error| ErrorData::invalid_params(error, None))?
            } else {
                host.journal().state(name)
            };
            let Some(text) = text else {
                return Err(ErrorData::resource_not_found(
                    "no frame seen on this state topic yet",
                    Some(serde_json::json!({ "uri": request.uri })),
                ));
            };
            return Ok(ReadResourceResult::new(vec![ResourceContents::text(
                text,
                request.uri.clone(),
            )
            .with_mime_type(GRAPH_MIME)])
            .into());
        }
        if request.uri != GRAPH_URI {
            return Err(unknown_resource(&request.uri));
        }
        let json = if remote {
            let feed = self.feed.clone();
            tokio::task::spawn_blocking(move || feed.remote_snapshot())
                .await
                .map_err(|error| ErrorData::internal_error(error.to_string(), None))?
                .map_err(|error| ErrorData::invalid_params(error, None))?
                .json
        } else {
            self.feed.current().json.clone()
        };
        Ok(ReadResourceResult::new(vec![
            ResourceContents::text(json, GRAPH_URI).with_mime_type(GRAPH_MIME)
        ])
        .into())
    }

    fn accepted_subscription_filter(
        &self,
        requested: &SubscriptionFilter,
    ) -> Option<SubscriptionFilter> {
        let wants_graph = requested
            .resource_subscriptions
            .as_ref()
            .is_some_and(|uris| uris.iter().any(|uri| uri == GRAPH_URI));
        let mut accepted = SubscriptionFilter::new();
        if wants_graph {
            accepted.resource_subscriptions = Some(vec![GRAPH_URI.to_string()]);
        }
        Some(accepted)
    }

    async fn listen(&self, context: SubscriptionContext) -> Result<(), ErrorData> {
        let wants_graph = context
            .accepted()
            .resource_subscriptions
            .as_ref()
            .is_some_and(|uris| uris.iter().any(|uri| uri == GRAPH_URI));
        if !wants_graph {
            context.cancelled().await;
            return Ok(());
        }
        let mut feed = self.feed.clone();
        loop {
            tokio::select! {
                () = context.cancelled() => return Ok(()),
                alive = feed.changed() => {
                    if !alive {
                        return Ok(());
                    }
                    let notification = ServerNotification::ResourceUpdatedNotification(
                        ResourceUpdatedNotification::new(ResourceUpdatedNotificationParam::new(
                            GRAPH_URI,
                        )),
                    );
                    if context.sink().send(notification).await.is_err() {
                        return Ok(());
                    }
                }
            }
        }
    }

    #[allow(
        deprecated,
        reason = "legacy clients still subscribe with resources/subscribe"
    )]
    async fn subscribe(
        &self,
        request: SubscribeRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<(), ErrorData> {
        if request.uri != GRAPH_URI {
            return Err(unknown_resource(&request.uri));
        }
        let mut feed = self.feed.clone();
        let peer = context.peer.clone();
        let task = tokio::spawn(async move {
            while feed.changed().await {
                let param = ResourceUpdatedNotificationParam::new(GRAPH_URI);
                if peer.notify_resource_updated(param).await.is_err() {
                    break;
                }
            }
        });
        self.replace_legacy_subscription(Some(task.abort_handle()));
        Ok(())
    }

    #[allow(
        deprecated,
        reason = "legacy clients still subscribe with resources/subscribe"
    )]
    async fn unsubscribe(
        &self,
        request: UnsubscribeRequestParams,
        _context: RequestContext<RoleServer>,
    ) -> Result<(), ErrorData> {
        if request.uri != GRAPH_URI {
            return Err(unknown_resource(&request.uri));
        }
        self.replace_legacy_subscription(None);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hyper::header::HeaderValue;

    #[test]
    fn the_caller_header_is_absent_one_valid_value_or_refused() {
        let mut h = hyper::HeaderMap::new();
        assert_eq!(caller_from_headers(&h).ok(), Some(None));
        h.insert(
            CALLER_HEADER,
            HeaderValue::from_static("iroh:ab/account:cd"),
        );
        assert_eq!(
            caller_from_headers(&h).ok(),
            Some(Some("iroh:ab/account:cd".to_string()))
        );
        h.append(CALLER_HEADER, HeaderValue::from_static("iroh:ef"));
        assert!(
            caller_from_headers(&h).is_err(),
            "a repeated header is refused"
        );
        for bad in ["a b", "", "x;y"] {
            let mut h = hyper::HeaderMap::new();
            h.insert(CALLER_HEADER, HeaderValue::from_str(bad).unwrap());
            assert!(caller_from_headers(&h).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn get_info_reports_the_configured_rcp_number_in_experimental_capabilities() {
        let mgr = cerulion_core::TransportManager::init_for_test(
            cerulion_core::TransportConfig {
                node_name: format!("rcpd_server_info_{}", std::process::id()),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let source = crate::observer::GraphSource::new(
            mgr,
            crate::manifest::RobotIdentity {
                robot: String::from("unit"),
                nodes: Vec::new(),
            },
        );
        for (rcp, expected) in [(Rcp::V1, 1u64), (Rcp::V2, 2u64)] {
            let server = RcpServer::new(source.feed()).with_rcp(rcp);
            assert_eq!(server.rcp(), rcp);
            let info = server.get_info();
            let experimental = info
                .capabilities
                .experimental
                .as_ref()
                .expect("experimental capabilities present");
            assert_eq!(
                experimental
                    .get(RCP_CAPABILITY_KEY)
                    .and_then(|o| o.get("number"))
                    .and_then(serde_json::Value::as_u64),
                Some(expected)
            );
        }
    }

    #[test]
    fn with_tools_inherits_the_tool_hosts_rcp_version() {
        let dir = tempfile::tempdir().expect("tempdir");
        let receipts = dir.path().join("log.jsonl");
        let tag = format!("rcpd_server_tools_rcp_{}", std::process::id());
        let mgr = cerulion_core::TransportManager::init_for_test(
            cerulion_core::TransportConfig {
                node_name: tag.clone(),
                ..Default::default()
            },
            cerulion_core::testing::iceoryx_test_config(),
        )
        .expect("transport");
        let latch = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let lock = crate::tools::ReceiptLock::acquire(&receipts).expect("lock");
        crate::tools::ensure_latch_file(&receipts).expect("latch file");
        let journal = crate::journal::Journal::spawn(
            mgr.clone(),
            crate::manifest::JournalConfig {
                calls_topic: format!("/{tag}/calls"),
                results_topic: format!("/{tag}/results"),
            },
            Vec::new(),
            latch.clone(),
        )
        .expect("journal");
        let host = Arc::new(
            ToolHost::open(Vec::new(), journal, latch, &receipts, lock)
                .expect("host")
                .with_rcp(Rcp::V2),
        );
        let source = crate::observer::GraphSource::new(
            mgr,
            crate::manifest::RobotIdentity {
                robot: String::from("unit"),
                nodes: Vec::new(),
            },
        );
        let server = RcpServer::with_tools(source.feed(), host, Vec::new());
        assert_eq!(server.rcp(), Rcp::V2);
        let info = server.get_info();
        assert_eq!(
            info.capabilities
                .experimental
                .as_ref()
                .and_then(|e| e.get(RCP_CAPABILITY_KEY))
                .and_then(|o| o.get("number"))
                .and_then(serde_json::Value::as_u64),
            Some(2)
        );
    }
}
