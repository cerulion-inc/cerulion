//! Node-owned raw ports. Escaped Python handles only hold weak access.
use cerulion_core::error::TransportError;
use cerulion_core::graph::node_plugin_abi::{RawIngress, RawPublisher};
use cerulion_core::transport::FullQueueSend;
use cerulion_core::wire::MaxSliceLen;
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, Weak};

type PublisherSlot = Arc<Mutex<Option<RawPublisher>>>;

struct Ports {
    ingress: Option<RawIngress>,
    next: u64,
    publishers: BTreeMap<u64, PublisherSlot>,
}

type Registry = Mutex<Option<Ports>>;
#[derive(Clone)]
pub(crate) struct PortAccess(Weak<Registry>);

pub(crate) struct RawPorts(Arc<Registry>);

impl RawPorts {
    pub(crate) fn new(ingress: Option<RawIngress>) -> Self {
        Self(Arc::new(Mutex::new(Some(Ports {
            ingress,
            next: 0,
            publishers: BTreeMap::new(),
        }))))
    }

    pub(crate) fn access(&self) -> PortAccess {
        PortAccess(Arc::downgrade(&self.0))
    }

    pub(crate) fn close(&self) {
        let closed = self.0.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some(ports) = closed {
            for slot in ports.publishers.into_values() {
                let publisher = slot.lock().unwrap_or_else(|e| e.into_inner()).take();
                drop(publisher);
            }
            drop(ports.ingress);
        }
    }
}

impl Drop for RawPorts {
    fn drop(&mut self) {
        self.close();
    }
}

fn with_ports<T>(access: &PortAccess, f: impl FnOnce(&mut Ports) -> PyResult<T>) -> PyResult<T> {
    let dead = || PyRuntimeError::new_err("node context is no longer alive");
    let registry = access.0.upgrade().ok_or_else(dead)?;
    let mut ports = registry.lock().unwrap_or_else(|e| e.into_inner());
    f(ports.as_mut().ok_or_else(dead)?)
}

fn raw_error(error: TransportError) -> PyErr {
    match error {
        TransportError::SchemaMismatch { .. } | TransportError::Deserialization { .. } => {
            PyValueError::new_err(error.to_string())
        }
        _ => PyRuntimeError::new_err(error.to_string()),
    }
}

pub(crate) fn open_ingress(ports: &PortAccess) -> PyResult<HostRawIngress> {
    with_ports(ports, |state| {
        if state.ingress.is_none() {
            return Err(PyRuntimeError::new_err(
                "node context carries no process transport for raw ingress",
            ));
        }
        Ok(HostRawIngress {
            ports: ports.clone(),
        })
    })
}

#[pyclass]
pub(crate) struct HostRawIngress {
    ports: PortAccess,
}

#[pymethods]
impl HostRawIngress {
    fn create_publisher(
        &self,
        topic: &str,
        schema_hash: u64,
        max_slice_len: u32,
        full_queue: &str,
    ) -> PyResult<HostRawPublisher> {
        let max = MaxSliceLen::try_new(max_slice_len).ok_or_else(|| {
            PyValueError::new_err("max_slice_len must hold a complete wire header")
        })?;
        let queue = match full_queue {
            "config_default" => FullQueueSend::ConfigDefault,
            "discard" => FullQueueSend::Discard,
            _ => {
                return Err(PyValueError::new_err(
                    "full_queue must be 'config_default' or 'discard'",
                ))
            }
        };
        with_ports(&self.ports, |ports| {
            let ingress = ports.ingress.as_ref().ok_or_else(|| {
                PyRuntimeError::new_err("node context carries no process transport for raw ingress")
            })?;
            let id = ports.next;
            let next = id
                .checked_add(1)
                .ok_or_else(|| PyRuntimeError::new_err("raw publisher ids exhausted"))?;
            let publisher = ingress
                .create_publisher(topic, schema_hash, max, queue)
                .map_err(raw_error)?;
            ports
                .publishers
                .insert(id, Arc::new(Mutex::new(Some(publisher))));
            ports.next = next;
            Ok(HostRawPublisher {
                ports: self.ports.clone(),
                id,
            })
        })
    }
}

#[pyclass]
pub(crate) struct HostRawPublisher {
    ports: PortAccess,
    id: u64,
}

impl HostRawPublisher {
    fn slot(&self) -> PyResult<PublisherSlot> {
        with_ports(&self.ports, |ports| {
            ports
                .publishers
                .get(&self.id)
                .cloned()
                .ok_or_else(|| PyRuntimeError::new_err("raw publisher is closed"))
        })
    }
}

#[pymethods]
impl HostRawPublisher {
    fn ensure_open(&self) -> PyResult<()> {
        let slot = self.slot()?;
        let guard = slot.lock().unwrap_or_else(|e| e.into_inner());
        if guard.is_none() {
            return Err(PyRuntimeError::new_err("raw publisher is closed"));
        }
        Ok(())
    }

    fn publish_raw(&self, frame: &Bound<'_, PyBytes>) -> PyResult<usize> {
        let slot = self.slot()?;
        let bytes = frame.as_bytes();
        // Keep the GIL across the non-blocking SHM send so parallel scheduler
        // levels cannot switch `_NodeImports`'s active directory mid-tick.
        let mut guard = slot.lock().unwrap_or_else(|e| e.into_inner());
        let publisher = guard
            .as_mut()
            .ok_or_else(|| PyRuntimeError::new_err("raw publisher is closed"))?;
        publisher.publish_raw(bytes).map_err(raw_error)
    }

    fn register_egress(&self) -> PyResult<()> {
        let slot = self.slot()?;
        let mut guard = slot.lock().unwrap_or_else(|e| e.into_inner());
        let publisher = guard
            .as_mut()
            .ok_or_else(|| PyRuntimeError::new_err("raw publisher is closed"))?;
        publisher.register_egress().map_err(raw_error)
    }

    fn close(&self) {
        let removed = self.ports.0.upgrade().and_then(|registry| {
            let mut guard = registry.lock().unwrap_or_else(|e| e.into_inner());
            guard
                .as_mut()
                .and_then(|ports| ports.publishers.remove(&self.id))
        });
        if let Some(slot) = removed {
            let publisher = slot.lock().unwrap_or_else(|e| e.into_inner()).take();
            drop(publisher);
        }
    }
}

impl Drop for HostRawPublisher {
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::Context;
    use cerulion_core::clock::RealClock;
    use cerulion_core::graph::node::{NodeContext as NativeContext, ShutdownSignal};
    use cerulion_core::transport::TransportManager;
    use cerulion_core::wire::WireHeader;
    use indexmap::IndexMap;
    use std::collections::HashMap;

    #[test]
    fn native_context_without_transport_has_no_raw_ingress() {
        let native = NativeContext::with_runtime_env(
            IndexMap::new(),
            IndexMap::new(),
            Arc::new(RealClock),
            ShutdownSignal::new(),
            Arc::new(HashMap::new()),
        );
        let ctx = Context::Native(Box::new(native));
        assert!(ctx.raw_ingress().is_none());
    }

    #[test]
    fn native_raw_ports_create_publish_and_drop_transport_on_close() {
        let mgr = TransportManager::get_or_init().expect("transport manager");
        let before = Arc::strong_count(&mgr);
        let mut native = NativeContext::with_runtime_env(
            IndexMap::new(),
            IndexMap::new(),
            Arc::new(RealClock),
            ShutdownSignal::new(),
            Arc::new(HashMap::new()),
        );
        native.set_transport(Arc::clone(&mgr));
        let ctx = Context::Native(Box::new(native));
        let ingress = ctx.raw_ingress().expect("native raw ingress");
        drop(ctx);

        let ports = RawPorts::new(Some(ingress));
        let access = ports.access();
        assert!(Arc::strong_count(&mgr) > before);

        let topic = format!("/cerulion_pynode/test/raw_ingress_{}", std::process::id());
        let sub = mgr.create_subscriber(&topic).expect("subscriber");
        let hash = 0x1234_5678_9abc_def0;
        let max = MaxSliceLen::try_new(64).expect("max slice len");

        let slot = with_ports(&access, |state| {
            let pubr = state
                .ingress
                .as_ref()
                .expect("ingress present")
                .create_publisher(&topic, hash, max, FullQueueSend::Discard)
                .expect("publisher");
            let slot = Arc::new(Mutex::new(Some(pubr)));
            state.publishers.insert(0, Arc::clone(&slot));
            Ok(slot)
        })
        .expect("insert publisher");

        let mut frame = vec![0u8; 64];
        let mut header = WireHeader::new(hash, 7, 99);
        header.total_size = 64;
        header.offset_table_offset = 64;
        header.offset_table_count = 0;
        header.write_to_buf(&mut frame[..WireHeader::SIZE]);
        frame[40..44].copy_from_slice(&42u32.to_le_bytes());

        let sent = slot
            .lock()
            .unwrap()
            .as_mut()
            .expect("open")
            .publish_raw(&frame)
            .expect("publish_raw");
        assert_eq!(sent, 1);

        let received = sub
            .try_receive_one_owned()
            .expect("receive")
            .expect("one frame");
        assert_eq!(received.payload(), frame.as_slice());
        drop(received);
        drop(sub);

        ports.close();
        assert!(slot.lock().unwrap().is_none());
        assert_eq!(Arc::strong_count(&mgr), before);
        drop(access);
    }
}
