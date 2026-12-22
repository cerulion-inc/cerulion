
    #[test]
    #[ignore = "tmp watcher latency measurement on a03884e8"]
    fn tmp_measure_watcher_stop_latency() {
        let pid = std::process::id();
        let manager =
            cerulion_core::TransportManager::init(cerulion_core::TransportConfig::default())
                .expect("init transport manager");
        const RUNS: usize = 20;

        fn pct(sorted: &[f64], num: usize, den: usize) -> f64 {
            if sorted.is_empty() {
                return 0.0;
            }
            sorted[((sorted.len() - 1) * num) / den]
        }

        for trigger_kind in ["estop", "disconnect"] {
            for use_injected in [true, false] {
                let mut last_after_ms = Vec::with_capacity(RUNS);
                let mut extra_frames = Vec::with_capacity(RUNS);
                for run in 0..RUNS {
                    let topic = format!("/watch_lat_{trigger_kind}_{use_injected}_{pid}_{run}");
                    let l = lease();
                    let cancel = Arc::new(AtomicBool::new(false));
                    let triggered_at: Arc<std::sync::OnceLock<Instant>> = Arc::new(std::sync::OnceLock::new());
                    let arrivals = Arc::new(std::sync::Mutex::new(Vec::<Instant>::new()));
                    let sub_done = Arc::new(AtomicBool::new(false));
                    let sub_ready = Arc::new(AtomicBool::new(false));

                    let sub_thread = {
                        let topic = topic.clone();
                        let l = l.clone();
                        let cancel = Arc::clone(&cancel);
                        let triggered_at = Arc::clone(&triggered_at);
                        let arrivals = Arc::clone(&arrivals);
                        let sub_done = Arc::clone(&sub_done);
                        let sub_ready = Arc::clone(&sub_ready);
                        let injected_mgr = if use_injected {
                            Some(Arc::clone(&manager))
                        } else {
                            None
                        };
                        std::thread::spawn(move || {
                            let mgr = injected_mgr.unwrap_or_else(|| {
                                cerulion_core::TransportManager::get_or_init()
                                    .expect("process transport")
                            });
                            let sub = mgr.create_subscriber(&topic).expect("create subscriber");
                            sub_ready.store(true, std::sync::atomic::Ordering::Release);
                            let mut fired = false;
                            while !sub_done.load(std::sync::atomic::Ordering::Relaxed) {
                                let _ = sub.try_receive(|_| {
                                    let now = Instant::now();
                                    arrivals.lock().unwrap().push(now);
                                    if !fired {
                                        fired = true;
                                        let _ = triggered_at.set(now);
                                        if trigger_kind == "estop" {
                                            let _ = l.engage("watcher-latency-test");
                                        } else {
                                            cancel.store(true, std::sync::atomic::Ordering::Release);
                                        }
                                    }
                                });
                                std::thread::sleep(Duration::from_millis(1));
                            }
                        })
                    };
                    while !sub_ready.load(std::sync::atomic::Ordering::Acquire) {
                        std::thread::sleep(Duration::from_millis(1));
                    }

                    let mut verb = TopicPublishVerb::new(l.clone());
                    if use_injected {
                        verb = verb.with_transport(Arc::clone(&manager));
                    }
                    let ctx = ExecutionContext {
                        cancel: Some(Arc::clone(&cancel)),
                        liveness_probe: None,
                    };
                    let caller = CallerIdentity::verified("watcher-lat");
                    let _ = verb.execute_with_context(
                        &caller,
                        &json!({
                            "topic": topic,
                            "type": "std_msgs/String",
                            "message": {"data": "w"},
                            "times": 31,
                            "rate_hz": 60.0,
                            "wait_subscribers_s": 0.5,
                        }),
                        &ctx,
                    );
                    std::thread::sleep(Duration::from_millis(50));
                    sub_done.store(true, std::sync::atomic::Ordering::Release);
                    sub_thread.join().unwrap();

                    let at = arrivals.lock().unwrap().clone();
                    if let Some(&t_trig) = triggered_at.get() {
                        let after: Vec<f64> = at
                            .iter()
                            .skip(1)
                            .filter(|&&t| t >= t_trig)
                            .map(|&t| t.duration_since(t_trig).as_secs_f64() * 1000.0)
                            .collect();
                        extra_frames.push(after.len() as f64);
                        last_after_ms.push(after.last().copied().unwrap_or(0.0));
                    }
                }
                last_after_ms.sort_by(|a, b| a.total_cmp(b));
                extra_frames.sort_by(|a, b| a.total_cmp(b));
                let nonzero = extra_frames.iter().filter(|&&x| x > 0.0).count();
                eprintln!(
                    "[C] a03884e8 {trigger_kind} injected={use_injected}: runs={} nonzero={nonzero} extra_max={:.0} last_after_p50={:.2}ms last_after_p95={:.2}ms last_after_p99={:.2}ms last_after_max={:.2}ms",
                    last_after_ms.len(),
                    extra_frames.last().copied().unwrap_or(0.0),
                    pct(&last_after_ms, 50, 100),
                    pct(&last_after_ms, 95, 100),
                    pct(&last_after_ms, 99, 100),
                    last_after_ms.last().copied().unwrap_or(0.0),
                );
            }
        }
    }
