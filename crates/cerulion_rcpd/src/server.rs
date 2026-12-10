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
    CallToolRequestParams, CallToolResponse, Implementation, ListResourcesResult, ListToolsResult,
    PaginatedRequestParams, ReadResourceRequestParams, ReadResourceResponse, ReadResourceResult,
    Resource, ResourceContents, ResourceUpdatedNotification, ResourceUpdatedNotificationParam,
    ServerCapabilities, ServerConfig, ServerNotification, SubscribeRequestParams,
    SubscriptionFilter, UnsubscribeRequestParams,
};
use rmcp::service::{RequestContext, SubscriptionContext};
use rmcp::{ErrorData, RoleServer, ServerHandler};
use tokio::task::AbortHandle;

use crate::caller::{
    EstopGeneration, LeaseContext, CALLER_HEADER, ESTOP_GEN_HEADER, FENCING_TOKEN_HEADER,
    LEASE_ID_HEADER,
};
use crate::manifest::StateResource;
use crate::observer::GraphFeed;
use crate::tools::ToolHost;
use crate::{GRAPH_URI, SERVER_NAME, STATE_URI_PREFIX};

const GRAPH_MIME: &str = "application/json";

/// One MCP session's handler. Each session gets its own clone of the feed.
#[derive(Debug, Clone)]
pub struct RcpServer {
    feed: GraphFeed,
    legacy_subscription: Arc<Mutex<Option<AbortHandle>>>,
    tools: Option<Arc<ToolHost>>,
    state: Arc<Vec<StateResource>>,
}

impl RcpServer {
    /// A handler serving the document behind `feed`, with no tools.
    pub fn new(feed: GraphFeed) -> Self {
        Self {
            feed,
            legacy_subscription: Arc::new(Mutex::new(None)),
            tools: None,
            state: Arc::new(Vec::new()),
        }
    }

    /// A handler that also serves `tools` and the `state` resources.
    pub fn with_tools(feed: GraphFeed, tools: Arc<ToolHost>, state: Vec<StateResource>) -> Self {
        Self {
            feed,
            legacy_subscription: Arc::new(Mutex::new(None)),
            tools: Some(tools),
            state: Arc::new(state),
        }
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

/// The [`ESTOP_GEN_HEADER`] in `context`, if present.
///
/// # Errors
///
/// `invalid_params` when the header appears more than once or fails
/// [`EstopGeneration::parse`].
fn remote_estop_gen(
    context: &RequestContext<RoleServer>,
) -> Result<Option<EstopGeneration>, ErrorData> {
    match context.extensions.get::<hyper::http::request::Parts>() {
        Some(parts) => estop_gen_from_headers(&parts.headers),
        None => Ok(None),
    }
}

/// The [`ESTOP_GEN_HEADER`] in `headers`; see `remote_estop_gen`.
fn estop_gen_from_headers(
    headers: &hyper::HeaderMap,
) -> Result<Option<EstopGeneration>, ErrorData> {
    let mut values = headers.get_all(ESTOP_GEN_HEADER).iter();
    let Some(value) = values.next() else {
        return Ok(None);
    };
    let parsed = value
        .to_str()
        .ok()
        .filter(|_| values.next().is_none())
        .and_then(EstopGeneration::parse);
    match parsed {
        Some(generation) => Ok(Some(generation)),
        None => Err(ErrorData::invalid_params(
            "the e-stop generation header is repeated or malformed",
            None,
        )),
    }
}

/// The [`LEASE_ID_HEADER`] and [`FENCING_TOKEN_HEADER`] pair in `context`, if
/// present.
///
/// # Errors
///
/// `invalid_params` when either header is repeated, malformed, or supplied
/// without its companion header.
fn remote_lease(context: &RequestContext<RoleServer>) -> Result<Option<LeaseContext>, ErrorData> {
    match context.extensions.get::<hyper::http::request::Parts>() {
        Some(parts) => lease_from_headers(&parts.headers),
        None => Ok(None),
    }
}

/// The control-lease header pair in `headers`; see `remote_lease`.
fn lease_from_headers(headers: &hyper::HeaderMap) -> Result<Option<LeaseContext>, ErrorData> {
    let mut id_values = headers.get_all(LEASE_ID_HEADER).iter();
    let mut token_values = headers.get_all(FENCING_TOKEN_HEADER).iter();
    let id_first = id_values.next();
    let token_first = token_values.next();
    match (id_first, token_first) {
        (None, None) => Ok(None),
        (Some(_), None) | (None, Some(_)) => Err(ErrorData::invalid_params(
            "both x-cerulion-lease-id and x-cerulion-fencing-token headers must be provided together",
            None,
        )),
        (Some(id_val), Some(token_val)) => {
            if id_values.next().is_some() {
                return Err(ErrorData::invalid_params(
                    "the lease id header is repeated",
                    None,
                ));
            }
            if token_values.next().is_some() {
                return Err(ErrorData::invalid_params(
                    "the fencing token header is repeated",
                    None,
                ));
            }
            let lease_id = id_val
                .to_str()
                .ok()
                .filter(|s| crate::caller::valid_lease_id(s))
                .ok_or_else(|| {
                    ErrorData::invalid_params("the lease id header is malformed", None)
                })?;
            let fencing_token = token_val
                .to_str()
                .ok()
                .and_then(crate::caller::parse_fencing_token)
                .ok_or_else(|| {
                    ErrorData::invalid_params("the fencing token header is malformed", None)
                })?;
            Ok(Some(LeaseContext {
                lease_id: lease_id.to_string(),
                fencing_token,
            }))
        }
    }
}

async fn scope_tool_call<F: std::future::Future>(
    caller: Option<String>,
    estop_gen: Option<EstopGeneration>,
    lease: Option<LeaseContext>,
    fut: F,
) -> F::Output {
    let fut = async move {
        match lease {
            Some(lease) => crate::caller::lease_scope(lease, fut).await,
            None => fut.await,
        }
    };
    let fut = async move {
        match estop_gen {
            Some(generation) => crate::caller::estop_gen_scope(generation, fut).await,
            None => fut.await,
        }
    };
    match caller {
        Some(caller) => crate::caller::scope(caller, fut).await,
        None => fut.await,
    }
}

fn unknown_resource(uri: &str) -> ErrorData {
    ErrorData::resource_not_found("unknown resource", Some(serde_json::json!({ "uri": uri })))
}

impl ServerHandler for RcpServer {
    fn get_info(&self) -> ServerConfig {
        let capabilities = if self.tools.is_some() {
            ServerCapabilities::builder()
                .enable_resources()
                .enable_resources_subscribe()
                .enable_tools()
                .build()
        } else {
            ServerCapabilities::builder()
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
        let caller = remote_caller(&context)?;
        let estop_gen = remote_estop_gen(&context)?;
        let lease = remote_lease(&context)?;
        let result = scope_tool_call(
            caller,
            estop_gen,
            lease,
            host.call(&request.name, request.arguments),
        )
        .await;
        Ok(result.into())
    }

    async fn read_resource(
        &self,
        request: ReadResourceRequestParams,
        context: RequestContext<RoleServer>,
    ) -> Result<ReadResourceResponse, ErrorData> {
        let remote = remote_caller(&context)?.is_some();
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
    fn the_lease_headers_are_absent_valid_pair_or_refused() {
        let mut h = hyper::HeaderMap::new();
        assert_eq!(lease_from_headers(&h).ok(), Some(None));

        // Partial pair is refused.
        h.insert(LEASE_ID_HEADER, HeaderValue::from_static("lease-1"));
        assert!(lease_from_headers(&h).is_err());

        // Valid pair is accepted.
        h.insert(FENCING_TOKEN_HEADER, HeaderValue::from_static("1"));
        assert_eq!(
            lease_from_headers(&h).ok(),
            Some(Some(LeaseContext {
                lease_id: "lease-1".to_string(),
                fencing_token: 1,
            }))
        );

        // Duplicate lease id is refused.
        let mut dup_id = h.clone();
        dup_id.append(LEASE_ID_HEADER, HeaderValue::from_static("lease-2"));
        assert!(lease_from_headers(&dup_id).is_err());

        // Duplicate fencing token is refused.
        let mut dup_tok = h.clone();
        dup_tok.append(FENCING_TOKEN_HEADER, HeaderValue::from_static("2"));
        assert!(lease_from_headers(&dup_tok).is_err());

        // Zero or non-numeric fencing token is refused.
        for bad in ["", "0", "-1", "abc"] {
            let mut h = hyper::HeaderMap::new();
            h.insert(LEASE_ID_HEADER, HeaderValue::from_static("lease-1"));
            h.insert(FENCING_TOKEN_HEADER, HeaderValue::from_str(bad).unwrap());
            assert!(lease_from_headers(&h).is_err(), "{bad:?}");
        }

        // Malformed lease id is refused.
        for bad in ["", "lease 1", "lease/1"] {
            let mut h = hyper::HeaderMap::new();
            h.insert(LEASE_ID_HEADER, HeaderValue::from_str(bad).unwrap());
            h.insert(FENCING_TOKEN_HEADER, HeaderValue::from_static("1"));
            assert!(lease_from_headers(&h).is_err(), "{bad:?}");
        }
    }
}
