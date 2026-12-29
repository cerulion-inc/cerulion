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
use crate::caller::{
    ArrivalTime, EstopGeneration, LeaseContext, LeaseDirective, CALLER_HEADER, ESTOP_GEN_HEADER,
    FENCING_TOKEN_HEADER, LEASE_BLOCKED_HEADER, LEASE_CLEAR_GEN_HEADER, LEASE_ID_HEADER,
    LEASE_REMAINING_MS_HEADER,
};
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

    /// A handler that also serves `tools` and the `state` resources, reporting
    /// `tools`'s configured RCP version in `initialize`.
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

/// The control-lease directive headers in `context`, if present, stamping
/// active lease arrival using `arrival`.
///
/// # Errors
///
/// `invalid_params` when any lease header is repeated, malformed, conflicting,
/// or supplied without its required companion header.
fn remote_lease(
    context: &RequestContext<RoleServer>,
    arrival: impl FnOnce() -> ArrivalTime,
) -> Result<Option<LeaseDirective>, ErrorData> {
    match context.extensions.get::<hyper::http::request::Parts>() {
        Some(parts) => lease_from_headers_with_arrival(&parts.headers, arrival),
        None => Ok(None),
    }
}

fn single_header<'a>(
    headers: &'a hyper::HeaderMap,
    name: &'static str,
) -> Result<Option<&'a str>, ErrorData> {
    let mut values = headers.get_all(name).iter();
    let Some(first) = values.next() else {
        return Ok(None);
    };
    if values.next().is_some() {
        return Err(ErrorData::invalid_params(
            format!("the {name} header is repeated"),
            None,
        ));
    }
    let text = first.to_str().map_err(|_| {
        ErrorData::invalid_params(format!("the {name} header is not valid UTF-8"), None)
    })?;
    Ok(Some(text))
}

/// The control-lease directive headers in `headers`; see `remote_lease`.
#[cfg(test)]
fn lease_from_headers(headers: &hyper::HeaderMap) -> Result<Option<LeaseDirective>, ErrorData> {
    lease_from_headers_with_arrival(headers, || ArrivalTime::Instant(std::time::Instant::now()))
}

fn lease_from_headers_with_arrival(
    headers: &hyper::HeaderMap,
    arrival: impl FnOnce() -> ArrivalTime,
) -> Result<Option<LeaseDirective>, ErrorData> {
    let lease_id = single_header(headers, LEASE_ID_HEADER)?;
    let fencing_token = single_header(headers, FENCING_TOKEN_HEADER)?;
    let remaining_ms = single_header(headers, LEASE_REMAINING_MS_HEADER)?;
    let clear_gen = single_header(headers, LEASE_CLEAR_GEN_HEADER)?;
    let blocked = single_header(headers, LEASE_BLOCKED_HEADER)?;

    let has_active = lease_id.is_some() || fencing_token.is_some() || remaining_ms.is_some();
    let has_clear = clear_gen.is_some();
    let has_blocked = blocked.is_some();
    let modes = usize::from(has_active) + usize::from(has_clear) + usize::from(has_blocked);
    if modes > 1 {
        return Err(ErrorData::invalid_params(
            "conflicting control-lease headers",
            None,
        ));
    }
    if let Some(raw_blocked) = blocked {
        if !crate::caller::valid_lease_blocked(raw_blocked) {
            return Err(ErrorData::invalid_params(
                "the lease blocked header is malformed",
                None,
            ));
        }
        return Ok(Some(LeaseDirective::Blocked {
            reason: raw_blocked.to_string(),
        }));
    }
    if let Some(raw_clear) = clear_gen {
        let high_water_token =
            crate::caller::parse_non_negative_u64(raw_clear).ok_or_else(|| {
                ErrorData::invalid_params("the lease clear generation header is malformed", None)
            })?;
        return Ok(Some(LeaseDirective::Clear { high_water_token }));
    }
    if !has_active {
        return Ok(None);
    }
    let (Some(raw_id), Some(raw_token)) = (lease_id, fencing_token) else {
        return Err(ErrorData::invalid_params(
            "both x-cerulion-lease-id and x-cerulion-fencing-token headers must be provided together",
            None,
        ));
    };
    if !crate::caller::valid_lease_id(raw_id) {
        return Err(ErrorData::invalid_params(
            "the lease id header is malformed",
            None,
        ));
    }
    let token = crate::caller::parse_fencing_token(raw_token)
        .ok_or_else(|| ErrorData::invalid_params("the fencing token header is malformed", None))?;
    let parsed_remaining_ms =
        match remaining_ms {
            Some(raw_rem) => Some(crate::caller::parse_non_negative_u64(raw_rem).ok_or_else(
                || ErrorData::invalid_params("the lease remaining ms header is malformed", None),
            )?),
            None => None,
        };
    Ok(Some(LeaseDirective::Active(LeaseContext {
        lease_id: raw_id.to_string(),
        fencing_token: token,
        remaining_ms: parsed_remaining_ms,
        received_at: Some(arrival()),
    })))
}

async fn scope_tool_call<F: std::future::Future>(
    caller: Option<String>,
    estop_gen: Option<EstopGeneration>,
    lease: Option<LeaseDirective>,
    fut: F,
) -> F::Output {
    let fut = async move {
        match lease {
            Some(directive) => crate::caller::lease_directive_scope(directive, fut).await,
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
        let rcp = self.tools.as_deref().map_or(Rcp::V1, ToolHost::rcp);
        let mut rcp_cap = JsonObject::new();
        rcp_cap.insert(
            String::from("number"),
            serde_json::Value::from(rcp.number()),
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
        let is_estop = request.name == crate::tools::ESTOP_TOOL;
        // Warnings about dropped headers wait until the call returns, so a
        // blocked stderr cannot hold an `estop` before its latch closes.
        let mut dropped_caller = None;
        let mut dropped_gen = None;
        let mut dropped_lease = None;
        let caller = match remote_caller(&context) {
            Ok(caller) => caller,
            Err(error) if is_estop => {
                dropped_caller = Some(error.message);
                Some("http:unknown".to_string())
            }
            Err(error) => return Err(error),
        };
        let estop_gen = match remote_estop_gen(&context) {
            Ok(estop_gen) => estop_gen,
            Err(error) if is_estop => {
                dropped_gen = Some(error.message);
                None
            }
            Err(error) => return Err(error),
        };
        let lease = match remote_lease(&context, || host.stamp_arrival()) {
            Ok(lease) => lease,
            Err(error) if is_estop => {
                dropped_lease = Some(error.message);
                None
            }
            Err(error) => return Err(error),
        };
        let token = context.ct.clone();
        let call = scope_tool_call(
            caller,
            estop_gen,
            lease,
            host.call_mcp(request.name.into_owned(), request.arguments, move || {
                token.is_cancelled()
            }),
        );
        let result = if dropped_gen.is_some() {
            crate::caller::unreadable_estop_gen_scope(call).await
        } else {
            call.await
        };
        if let Some(error) = dropped_caller {
            tracing::warn!(error = %error, "ignoring malformed or repeated caller header on estop");
        }
        if let Some(error) = dropped_gen {
            tracing::warn!(
                error = %error,
                "ignoring malformed or repeated e-stop generation header on estop"
            );
        }
        if let Some(error) = dropped_lease {
            tracing::warn!(
                error = %error,
                "ignoring malformed or repeated control-lease header on estop"
            );
        }
        Ok(result.into())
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
    fn get_info_reports_the_rcp_number_in_experimental_capabilities() {
        let num = |s: &RcpServer| -> Option<u64> {
            let exp = s.get_info().capabilities.experimental?;
            exp.get(RCP_CAPABILITY_KEY)?.get("number")?.as_u64()
        };
        let tag = format!("rcpd_server_info_{}", std::process::id());
        let cfg = cerulion_core::TransportConfig {
            node_name: tag.clone(),
            ..Default::default()
        };
        let shm = cerulion_core::testing::iceoryx_test_config();
        let mgr = cerulion_core::TransportManager::init_for_test(cfg, shm).expect("transport");
        let id = crate::manifest::RobotIdentity {
            robot: "unit".into(),
            nodes: vec![],
        };
        let source = crate::observer::GraphSource::new(mgr.clone(), id);
        assert_eq!(num(&RcpServer::new(source.feed())), Some(1));
        for (rcp, expected) in [(Rcp::V1, 1u64), (Rcp::V2, 2u64)] {
            let dir = tempfile::tempdir().expect("tempdir");
            let receipts = dir.path().join("log.jsonl");
            let latch = Arc::new(std::sync::atomic::AtomicBool::new(false));
            let lock = crate::tools::ReceiptLock::acquire(&receipts).expect("lock");
            let jcfg = crate::manifest::JournalConfig {
                calls_topic: format!("/{tag}_{expected}/calls"),
                results_topic: format!("/{tag}_{expected}/results"),
            };
            let j = crate::journal::Journal::spawn(mgr.clone(), jcfg, vec![], latch.clone())
                .expect("journal");
            let host = ToolHost::open(vec![], j, latch, &receipts, lock)
                .unwrap()
                .with_rcp(rcp);
            assert_eq!(
                num(&RcpServer::with_tools(
                    source.feed(),
                    Arc::new(host),
                    vec![]
                )),
                Some(expected)
            );
        }
    }

    #[test]
    fn the_lease_headers_are_absent_valid_directive_or_refused() {
        let mut h = hyper::HeaderMap::new();
        assert_eq!(lease_from_headers(&h).ok(), Some(None));

        // Partial pair is refused.
        h.insert(LEASE_ID_HEADER, HeaderValue::from_static("lease-1"));
        assert!(lease_from_headers(&h).is_err());

        // Remaining ms without active pair is refused.
        let mut only_rem = hyper::HeaderMap::new();
        only_rem.insert(LEASE_REMAINING_MS_HEADER, HeaderValue::from_static("500"));
        assert!(lease_from_headers(&only_rem).is_err());

        // Valid active pair with remaining_ms is accepted and stamps arrival.
        h.insert(FENCING_TOKEN_HEADER, HeaderValue::from_static("1"));
        h.insert(LEASE_REMAINING_MS_HEADER, HeaderValue::from_static("2500"));
        match lease_from_headers(&h).expect("valid active headers") {
            Some(LeaseDirective::Active(ctx)) => {
                assert_eq!(ctx.lease_id, "lease-1");
                assert_eq!(ctx.fencing_token, 1);
                assert_eq!(ctx.remaining_ms, Some(2500));
                assert!(ctx.received_at.is_some());
            }
            other => panic!("expected Active directive, got {other:?}"),
        }

        // Duplicate lease id, fencing token, or remaining ms is refused.
        let mut dup_id = h.clone();
        dup_id.append(LEASE_ID_HEADER, HeaderValue::from_static("lease-2"));
        assert!(lease_from_headers(&dup_id).is_err());

        let mut dup_tok = h.clone();
        dup_tok.append(FENCING_TOKEN_HEADER, HeaderValue::from_static("2"));
        assert!(lease_from_headers(&dup_tok).is_err());

        let mut dup_rem = h.clone();
        dup_rem.append(LEASE_REMAINING_MS_HEADER, HeaderValue::from_static("100"));
        assert!(lease_from_headers(&dup_rem).is_err());

        // Conflicting directives are refused.
        let mut active_and_clear = h.clone();
        active_and_clear.insert(LEASE_CLEAR_GEN_HEADER, HeaderValue::from_static("1"));
        assert!(lease_from_headers(&active_and_clear).is_err());

        let mut active_and_blocked = h.clone();
        active_and_blocked.insert(
            LEASE_BLOCKED_HEADER,
            HeaderValue::from_static("lease_required"),
        );
        assert!(lease_from_headers(&active_and_blocked).is_err());

        let mut clear_and_blocked = hyper::HeaderMap::new();
        clear_and_blocked.insert(LEASE_CLEAR_GEN_HEADER, HeaderValue::from_static("1"));
        clear_and_blocked.insert(
            LEASE_BLOCKED_HEADER,
            HeaderValue::from_static("lease_required"),
        );
        assert!(lease_from_headers(&clear_and_blocked).is_err());

        // Valid clear generation header.
        let mut clear_h = hyper::HeaderMap::new();
        clear_h.insert(LEASE_CLEAR_GEN_HEADER, HeaderValue::from_static("0"));
        assert_eq!(
            lease_from_headers(&clear_h).expect("clear gen 0"),
            Some(LeaseDirective::Clear {
                high_water_token: 0
            })
        );
        clear_h.insert(LEASE_CLEAR_GEN_HEADER, HeaderValue::from_static("7"));
        assert_eq!(
            lease_from_headers(&clear_h).expect("clear gen 7"),
            Some(LeaseDirective::Clear {
                high_water_token: 7
            })
        );

        // Valid blocked header.
        let mut blocked_h = hyper::HeaderMap::new();
        blocked_h.insert(
            LEASE_BLOCKED_HEADER,
            HeaderValue::from_static("lease_held:deadbeef"),
        );
        assert_eq!(
            lease_from_headers(&blocked_h).expect("blocked"),
            Some(LeaseDirective::Blocked {
                reason: "lease_held:deadbeef".to_string()
            })
        );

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

        // Malformed blocked reason or clear gen is refused.
        for bad in ["", "lease held", "lease;held"] {
            let mut h = hyper::HeaderMap::new();
            h.insert(LEASE_BLOCKED_HEADER, HeaderValue::from_str(bad).unwrap());
            assert!(lease_from_headers(&h).is_err(), "{bad:?}");
        }
        for bad in ["", "-1", "abc"] {
            let mut h = hyper::HeaderMap::new();
            h.insert(LEASE_CLEAR_GEN_HEADER, HeaderValue::from_str(bad).unwrap());
            assert!(lease_from_headers(&h).is_err(), "{bad:?}");
        }
    }
}
