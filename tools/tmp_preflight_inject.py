import sys
from pathlib import Path

mode = sys.argv[1]

NEW_GATE_TESTS = r'''
    #[test]
    fn shared_lane_clock_pin_does_not_jump_ahead_of_earlier_take_on_different_subscription() {
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        const C: EntityId = 3;
        let waits = [
            wait(5, 0, RMW_RET_OK, &[A, C]),
            wait(8, 5, RMW_RET_OK, &[A]),
            wait(9, 9, RMW_RET_OK, &[CLOCK]),
        ];
        let takes = [
            take(6, 0, A),
            take(9, 0, C),
            take(10, 9, CLOCK),
            take(12, 0, A),
        ];
        let s = Schedule::build_with_lanes(
            &waits,
            &takes,
            &clock_set(),
            &HashSet::new(),
            &lanes,
            &HashMap::new(),
        );
        let summary: Vec<(u64, u32, Vec<EntityId>, Option<(u64, EntityId)>)> = s
            .units
            .iter()
            .map(|u| (u.key, u.thread, u.ready.clone(), u.retire_on_take))
            .collect();
        assert_eq!(
            summary,
            vec![
                (6, 0, vec![A], Some((6, A))),
                (9, 0, vec![C], Some((9, C))),
                (10, 9, vec![CLOCK], None),
                (12, 0, vec![A], Some((12, A))),
            ],
            "unit released by take(12, A) must not be placed before earlier take(9, C) on thread 0"
        );

        let gate = Arc::new(Gate::new(&s));
        let g_clk = Arc::clone(&gate);
        let clk_thread = std::thread::spawn(move || {
            assert_eq!(
                g_clk.wait_turn_for(9, 9, |st| panic!("clock stalled: {st:?}")),
                Turn::Serve(2)
            );
            g_clk.take_turn_for(9, 9, 10, CLOCK, |st| panic!("clock take stalled: {st:?}"));
            assert_eq!(
                g_clk.wait_turn_for(9, 9, |st| panic!("clock exit stalled: {st:?}")),
                Turn::NoMore
            );
        });

        assert_eq!(
            gate.wait_turn_for(0, 0, |st| panic!("w0 wait stalled: {st:?}")),
            Turn::Serve(0)
        );
        gate.take_turn_for(0, 0, 6, A, |st| panic!("w0 take 6 stalled: {st:?}"));
        gate.take_turn_for(0, 0, 9, C, |st| panic!("w0 take 9 stalled: {st:?}"));
        gate.take_turn_for(0, 0, 12, A, |st| panic!("w0 take 12 stalled: {st:?}"));
        assert_eq!(
            gate.wait_turn_for(0, 0, |st| panic!("w0 exit stalled: {st:?}")),
            Turn::Exhausted
        );
        clk_thread.join().unwrap();
    }

    #[test]
    fn seeded_random_shared_lane_traces_never_place_unit_before_earlier_take_on_same_thread() {
        const C: EntityId = 3;
        const D: EntityId = 4;
        const SUBS: [EntityId; 4] = [A, B, C, D];
        let lanes = LaneMap::from_pairs(&[(0, 5)]);
        let guards: HashSet<EntityId> = [GUARD].into_iter().collect();
        let mut rng: u64 = 0x5EED_1620_CAFE_BABE;
        let mut next_u64 = || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            rng
        };

        let mut same_sub_violations = 0usize;
        let mut diff_sub_violations = 0usize;

        for _case in 0..2000 {
            let mut waits: Vec<WaitRec> = Vec::new();
            let mut takes: Vec<TakeRec> = Vec::new();
            let mut wait_outputs: HashMap<u64, u64> = HashMap::new();
            let mut k = 1u64;
            let n_steps = 8 + (next_u64() % 14) as usize;
            let mut pending_entities: Vec<EntityId> = Vec::new();

            for _ in 0..n_steps {
                let kind = next_u64() % 10;
                if kind < 4 {
                    // Shared-lane wait by worker 0 or 5
                    let thr = if (next_u64() & 1) == 0 { 0 } else { 5 };
                    let mut ready = Vec::new();
                    let n_r = 1 + (next_u64() % 3) as usize;
                    for _ in 0..n_r {
                        let e = SUBS[(next_u64() as usize) % SUBS.len()];
                        if !ready.contains(&e) {
                            ready.push(e);
                            pending_entities.push(e);
                        }
                    }
                    let timeout_ns = if (next_u64() % 5) == 0 { 0 } else { -1 };
                    if (next_u64() % 6) == 0 {
                        wait_outputs.insert(k, k);
                    }
                    waits.push(WaitRec {
                        k,
                        thread: thr,
                        ret: RMW_RET_OK,
                        timeout_ns,
                        attached: vec![A, B, C, D, GUARD],
                        ready,
                    });
                } else if kind < 8 && !pending_entities.is_empty() {
                    // Shared-lane take by worker 0 or 5
                    let thr = if (next_u64() & 1) == 0 { 0 } else { 5 };
                    let idx = (next_u64() as usize) % pending_entities.len();
                    let e = pending_entities.swap_remove(idx);
                    takes.push(take(k, thr, e));
                } else {
                    // /clock wait + take on lane 9
                    waits.push(WaitRec {
                        k,
                        thread: 9,
                        ret: RMW_RET_OK,
                        timeout_ns: -1,
                        attached: vec![CLOCK],
                        ready: vec![CLOCK],
                    });
                    k += 1;
                    takes.push(take(k, 9, CLOCK));
                }
                k += 1;
            }

            let s = Schedule::build_with_lanes(
                &waits,
                &takes,
                &clock_set(),
                &guards,
                &lanes,
                &wait_outputs,
            );

            // Map each (take_k, entity) -> thread
            let take_thread: HashMap<(u64, EntityId), u32> = takes
                .iter()
                .map(|t| ((t.k, t.entity), t.thread))
                .collect();

            // Check invariant: for every unit retired by (tk, ent) on thread thr,
            // no earlier take prev_t by the same thread thr has prev_t.k > unit.key.
            for u in &s.units {
                let Some((tk, ent)) = u.retire_on_take else { continue };
                let Some(&thr) = take_thread.get(&(tk, ent)) else { continue };
                for prev in &takes {
                    if prev.thread == thr && prev.k < tk && u.key < prev.k {
                        if prev.entity == ent {
                            same_sub_violations += 1;
                        } else {
                            diff_sub_violations += 1;
                        }
                        break;
                    }
                }
            }
        }

        eprintln!(
            "RANDOM_INVARIANT_RESULT same_sub_violations={same_sub_violations} diff_sub_violations={diff_sub_violations}"
        );
        assert_eq!(
            same_sub_violations + diff_sub_violations,
            0,
            "found {same_sub_violations} same-sub and {diff_sub_violations} diff-sub invariant violations across 2000 seeded traces"
        );
    }
'''

if mode == "gate_tests":
    p = Path("crates/rmw_cerulion/src/replay/gate.rs")
    s = p.read_text()
    idx = s.rfind("\n}\n")
    assert idx != -1
    s = s[:idx] + "\n" + NEW_GATE_TESTS + "\n}\n"
    p.write_text(s)
    print("Injected gate tests into gate.rs")

elif mode == "repair_overlap":
    p = Path("crates/rmw_cerulion/tests/rmw_replay_mt_xproc_test.rs")
    s = p.read_text()
    old_prod = '''    publish_i64(pub_a, 10);
    wait_marker("cb_a_entered");
    publish_i64(pub_b, 100);
    for round in 2..=4i64 {'''
    new_prod = '''    publish_i64(pub_a, 10);
    wait_marker("cb_a_entered");
    publish_i64(pub_b, 100);
    wait_marker("overlap_reached");
    for round in 2..=4i64 {'''
    assert old_prod in s, "old_prod not found"
    s = s.replace(old_prod, new_prod, 1)

    old_lock = '''                let _group_guard = cb_group_locks[idx].lock().unwrap();'''
    new_lock = '''                let Ok(_group_guard) = cb_group_locks[idx].try_lock() else {
                    std::thread::yield_now();
                    continue;
                };'''
    assert old_lock in s, "old_lock not found"
    s = s.replace(old_lock, new_lock, 1)

    old_wait = '''                        let d = Instant::now() + Duration::from_secs(5);
                        while !st.1 && Instant::now() < d {
                            st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
                        }
                    }'''
    new_wait = '''                        let d = Instant::now() + Duration::from_secs(5);
                        while !st.1 && Instant::now() < d {
                            st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
                        }
                        assert!(
                            st.1,
                            "recording overlap was never reached: sibling worker did not enter rmw_wait while cbA(10) held /in_a"
                        );
                        touch_marker("overlap_reached");
                        eprintln!("OVERLAP_REACHED");
                    }'''
    assert old_wait in s, "old_wait not found"
    s = s.replace(old_wait, new_wait, 1)

    old_v = '''        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");'''
    new_v = '''        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert!(v["watchdog"].is_null(), "run {run_idx} unexpected watchdog: {v:#}");'''
    assert old_v in s, "old_v not found"
    s = s.replace(old_v, new_v, 1)

    old_vd = '''    assert_eq!(v_div["verdict"], "diverged", "{v_div:#}");'''
    new_vd = '''    assert_eq!(v_div["verdict"], "diverged", "{v_div:#}");
    assert!(v_div["watchdog"].is_null(), "mutate unexpected watchdog: {v_div:#}");'''
    assert old_vd in s, "old_vd not found"
    s = s.replace(old_vd, new_vd, 1)

    p.write_text(s)
    print("Repaired overlap test in rmw_replay_mt_xproc_test.rs")
