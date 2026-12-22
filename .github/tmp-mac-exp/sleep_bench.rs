use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

fn pct(sorted: &[f64], num: usize, den: usize) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) * num) / den;
    sorted[idx]
}

fn summarize(label: &str, mut vals: Vec<f64>) {
    vals.sort_by(|a, b| a.total_cmp(b));
    let min = vals.first().copied().unwrap_or(0.0);
    let p50 = pct(&vals, 50, 100);
    let p95 = pct(&vals, 95, 100);
    let p99 = pct(&vals, 99, 100);
    let max = vals.last().copied().unwrap_or(0.0);
    println!(
        "{label}: n={} min={min:.2}ms p50={p50:.2}ms p95={p95:.2}ms p99={p99:.2}ms max={max:.2}ms",
        vals.len()
    );
}

fn measure_plain_sleep(mode: &str, target_ms: u64, samples: usize) {
    let target = Duration::from_millis(target_ms);
    let mut lateness_ms = Vec::with_capacity(samples);
    for _ in 0..samples {
        let t0 = Instant::now();
        std::thread::sleep(target);
        let elapsed = t0.elapsed();
        let late = elapsed.saturating_sub(target).as_secs_f64() * 1000.0;
        lateness_ms.push(late);
    }
    summarize(&format!("[A] sleep_{target_ms}ms_lateness[{mode}]"), lateness_ms);
}

enum WaitKind {
    SliceMs(u64),
    Tail1Ms { slice_ms: u64, tail_ms: u64 },
    SpinTail { slice_ms: u64, spin_ms: u64 },
    YieldOnly,
}

fn wait_until(target: Instant, kind: &WaitKind) {
    loop {
        let now = Instant::now();
        if now >= target {
            return;
        }
        let remaining = target - now;
        match *kind {
            WaitKind::SliceMs(ms) => {
                std::thread::sleep(remaining.min(Duration::from_millis(ms)));
            }
            WaitKind::Tail1Ms { slice_ms, tail_ms } => {
                if remaining <= Duration::from_millis(tail_ms) {
                    std::thread::sleep(remaining.min(Duration::from_millis(1)));
                } else {
                    std::thread::sleep(remaining.min(Duration::from_millis(slice_ms)));
                }
            }
            WaitKind::SpinTail { slice_ms, spin_ms } => {
                if remaining <= Duration::from_millis(spin_ms) {
                    std::thread::yield_now();
                } else {
                    let sleep_for = (remaining - Duration::from_millis(spin_ms))
                        .min(Duration::from_millis(slice_ms));
                    std::thread::sleep(sleep_for);
                }
            }
            WaitKind::YieldOnly => {
                std::thread::yield_now();
            }
        }
    }
}

fn measure_loop(mode: &str, name: &str, kind: WaitKind, runs: usize) {
    let period = Duration::from_millis(100);
    let nominal = Duration::from_millis(500);
    let mut span_over_ms = Vec::with_capacity(runs);
    let mut gaps_ms = Vec::with_capacity(runs * 5);
    let mut out_of_60_160 = 0usize;
    let mut over_50ms_span = 0usize;

    for _ in 0..runs {
        let mut ticks = Vec::with_capacity(6);
        let mut next = Instant::now();
        ticks.push(next);
        for _ in 1..6 {
            next += period;
            wait_until(next, &kind);
            ticks.push(Instant::now());
        }
        let span = ticks[5].duration_since(ticks[0]);
        let over = span.saturating_sub(nominal).as_secs_f64() * 1000.0;
        if over > 50.0 {
            over_50ms_span += 1;
        }
        span_over_ms.push(over);
        for w in ticks.windows(2) {
            let g = w[1].duration_since(w[0]).as_secs_f64() * 1000.0;
            if !(60.0..=160.0).contains(&g) {
                out_of_60_160 += 1;
            }
            gaps_ms.push(g);
        }
    }
    summarize(&format!("[B/C] {name}_span_over_500ms[{mode}]"), span_over_ms);
    summarize(&format!("[B/C] {name}_gap_ms[{mode}]"), gaps_ms);
    println!(
        "[B/C] {name}_counts[{mode}]: runs={runs} span_over_50ms={over_50ms_span} gaps_outside_60_160={out_of_60_160}/{}",
        runs * 5
    );
}

fn main() {
    let cpus = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4);
    println!("os={} arch={} cpus={cpus}", std::env::consts::OS, std::env::consts::ARCH);

    for loaded in [false, true] {
        let mode = if loaded { "loaded" } else { "idle" };
        let stop = Arc::new(AtomicBool::new(false));
        let mut burners = Vec::new();
        if loaded {
            for _ in 0..cpus {
                let flag = Arc::clone(&stop);
                burners.push(std::thread::spawn(move || {
                    let mut acc = 1u64;
                    while !flag.load(Ordering::Relaxed) {
                        acc = acc.wrapping_mul(6364136223846793005).wrapping_add(1);
                        std::hint::black_box(acc);
                    }
                }));
            }
        }

        measure_plain_sleep(mode, 10, 2500);
        measure_plain_sleep(mode, 50, 200);
        measure_loop(mode, "loop_10ms_slice", WaitKind::SliceMs(10), 60);
        measure_loop(mode, "loop_50ms_slice", WaitKind::SliceMs(50), 60);
        measure_loop(
            mode,
            "loop_1ms_tail",
            WaitKind::Tail1Ms {
                slice_ms: 10,
                tail_ms: 15,
            },
            60,
        );
        measure_loop(
            mode,
            "loop_spin_2ms",
            WaitKind::SpinTail {
                slice_ms: 10,
                spin_ms: 2,
            },
            60,
        );
        measure_loop(mode, "loop_yield_only", WaitKind::YieldOnly, 30);

        stop.store(true, Ordering::Relaxed);
        for h in burners {
            let _ = h.join();
        }
    }
}
