#!/usr/bin/env python3
"""Fail if a hooked allocator can reach __tls_get_addr or a TLSDESC slot.

Normal-path reachability stops at `rust_begin_unwind` (the cold abort landing
pad rustc emits on `extern "C"` functions in a `panic = "unwind"` workspace;
it never returns to the caller). Any dynamic-TLS users reachable past
`rust_begin_unwind` are printed in a separate list instead of being hidden.
Indirect register calls are counted and listed by source function, but not
followed; that is a limit of this check, not a proof that those targets are
safe.

The 9 hooked names are resolved through the dynamic symbol table
(`readelf --dyn-syms -W`), by address, so identical-code folding that makes
one name an alias of another at the same address still checks that body. A
hooked name that is not a defined exported function fails the check.
"""
import re
import subprocess
import sys
from collections import defaultdict, deque

HOOKS = [
    "malloc",
    "free",
    "calloc",
    "realloc",
    "memalign",
    "aligned_alloc",
    "posix_memalign",
    "malloc_usable_size",
    "reallocarray",
]


EXIT_DYNAMIC_TLS_FOUND = 1
EXIT_ANALYSIS_ERROR = 2


def run(args):
    return subprocess.check_output(args, text=True, errors="replace")


def parse_imm(text):
    text = text.strip()
    if text.startswith("0x") or text.startswith("0X"):
        return int(text, 16)
    return int(text, 10)


def is_unwind_abort_boundary(sym):
    return "rust_begin_unwind" in sym


def main():
    if len(sys.argv) != 2:
        print("ERROR: usage: check_heaphook_dynamic_tls.py <shared library>")
        return EXIT_ANALYSIS_ERROR
    path = sys.argv[1]
    dis = run(["objdump", "-d", path]).splitlines()
    rel = run(["readelf", "-rW", path])

    funcs = []
    for i, line in enumerate(dis):
        m = re.match(r"^([0-9a-f]+) <(.+)>:$", line)
        if m:
            funcs.append([int(m.group(1), 16), m.group(2).split("@")[0], i])
    for k in range(len(funcs)):
        funcs[k].append(funcs[k + 1][2] if k + 1 < len(funcs) else len(dis))

    # Defined exported functions from the dynamic symbol table: name -> address.
    dyn_funcs = {}
    for line in run(["readelf", "--dyn-syms", "-W", path]).splitlines():
        parts = line.split()
        if len(parts) < 8 or not parts[0].endswith(":"):
            continue
        _num, value, _size, typ, _bind, _vis, ndx = parts[:7]
        name = parts[7].split("@")[0]
        if typ not in ("FUNC", "IFUNC") or ndx == "UND":
            continue
        try:
            dyn_funcs.setdefault(name, int(value, 16))
        except ValueError:
            continue

    def enclosing(addr):
        best = None
        for a, n, _i, _e in funcs:
            if a <= addr:
                best = n
            else:
                break
        return best

    got_target = {}
    tlsdesc_slots = set()
    for line in rel.splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        try:
            slot = int(parts[0], 16)
        except ValueError:
            continue
        kind = parts[2]
        if kind in ("R_X86_64_RELATIVE", "R_AARCH64_RELATIVE"):
            got_target[slot] = enclosing(int(parts[-1], 16))
        elif "TLSDESC" in kind:
            tlsdesc_slots.add(slot)
        elif "JUMP_SLOT" in kind or "GLOB_DAT" in kind:
            name = parts[4] if len(parts) > 4 else parts[-1]
            got_target[slot] = name.split("@")[0]

    starts = {a: n for a, n, _i, _e in funcs}
    calls = defaultdict(set)
    tls_users = set()
    indirect = defaultdict(int)

    for _a, n, i, e in funcs:
        reg_page = {}
        for line in dis[i:e]:
            if "__tls_get_addr" in line and ("call" in line or "jmp" in line):
                tls_users.add(n)
            mslot = re.search(r"# ([0-9a-f]+)", line)
            if mslot and int(mslot.group(1), 16) in tlsdesc_slots:
                tls_users.add(n)

            m_adrp = re.search(r"\badrp\s+(x\d+),\s+([0-9a-f]+)", line)
            if m_adrp:
                reg_page[m_adrp.group(1)] = int(m_adrp.group(2), 16)
                continue

            m_ldr = re.search(
                r"\bldr\s+(x\d+),\s+\[(x\d+)(?:,\s*#((?:0x)?[0-9a-fA-F]+))?\]",
                line,
            )
            if m_ldr:
                rd, rn, imm_s = m_ldr.group(1), m_ldr.group(2), m_ldr.group(3)
                if rn in reg_page:
                    slot = reg_page[rn] + (parse_imm(imm_s) if imm_s else 0)
                    if slot in tlsdesc_slots:
                        tls_users.add(n)
                    elif slot in got_target and got_target[slot]:
                        calls[n].add(got_target[slot])
                reg_page.pop(rd, None)

            m_add = re.search(
                r"\badd\s+(x\d+),\s+(x\d+),\s+#((?:0x)?[0-9a-fA-F]+)",
                line,
            )
            if m_add:
                rd, rn, imm_s = m_add.group(1), m_add.group(2), m_add.group(3)
                if rn in reg_page:
                    slot = reg_page[rn] + parse_imm(imm_s)
                    if slot in tlsdesc_slots:
                        tls_users.add(n)
                if rd != rn:
                    reg_page.pop(rd, None)

            is_call = "call" in line or re.search(r"\b(jmp|bl|b|blr)\b", line)
            if not is_call:
                continue
            direct = re.search(r"\b([0-9a-f]+) <([^>]+)>", line)
            if direct and "rip" not in line and "[x" not in line:
                target_addr = int(direct.group(1), 16)
                target = starts.get(target_addr, direct.group(2).split("@")[0])
                calls[n].add(target)
                continue
            if mslot and ("call" in line or "jmp" in line or "ldr" in line):
                slot = int(mslot.group(1), 16)
                tgt = got_target.get(slot)
                if tgt:
                    calls[n].add(tgt)
                elif "call" in line:
                    indirect[n] += 1
                continue
            if re.search(r"\b(call|jmp)\s+\*", line) or re.search(r"\bblr\b", line):
                indirect[n] += 1

    byname = {n for _a, n, _i, _e in funcs}
    label_at = {}
    for a, n, _i, _e in funcs:
        label_at.setdefault(a, n)

    # Map every name to the label objdump printed for the body at its address,
    # so an alias and its target share one disassembled body, as a root and as
    # a call target.
    canon = {}
    for name, addr in dyn_funcs.items():
        canon[name] = label_at.get(addr, name)

    def canonical(name):
        name = name.split("@")[0]
        return canon.get(name, name)

    for src in list(calls):
        calls[src] = {canonical(v) for v in calls[src]}

    failed = False
    missing = []
    all_unwind_boundaries = set()
    all_indirect_funcs = {}

    for hook in HOOKS:
        if hook not in dyn_funcs:
            print(f"{hook}: FAIL not exported as a defined function")
            missing.append(hook)
            failed = True
            continue
        root = canonical(hook)
        if root != hook:
            others = sorted(
                n for n, a in dyn_funcs.items()
                if a == dyn_funcs[hook] and n != hook
            )
            print(
                f"{hook}: alias at 0x{dyn_funcs[hook]:x}, same body as "
                + ", ".join(others)
                + f" (checked as {root})"
            )
        if root not in byname:
            print(f"{hook}: FAIL exported at 0x{dyn_funcs[hook]:x} but no disassembled body")
            missing.append(hook)
            failed = True
            continue
        seen = set()
        parent = {}
        q = deque([root])
        while q:
            u = q.popleft()
            if u in seen:
                continue
            seen.add(u)
            if is_unwind_abort_boundary(u):
                all_unwind_boundaries.add(u)
                continue
            for v in calls[u]:
                v = v.split("@")[0]
                if v not in parent and v != root:
                    parent[v] = u
                if v in byname and v not in seen:
                    q.append(v)
        hits = sorted(u for u in seen if u in tls_users)
        ind = sum(indirect[u] for u in seen)
        for u in seen:
            if indirect[u] > 0:
                all_indirect_funcs[u] = indirect[u]
        print(f"{hook}: reachable={len(seen)} tls_users={len(hits)} unresolved_indirect={ind}")
        for h in hits:
            path_syms = [h]
            cur = h
            for _ in range(12):
                if cur not in parent:
                    break
                cur = parent[cur]
                path_syms.append(cur)
            print("  " + " <- ".join(path_syms))
            failed = True

    # Report dynamic-TLS users reachable past rust_begin_unwind separately.
    if all_unwind_boundaries:
        seen_u = set()
        parent_u = {}
        qu = deque(sorted(all_unwind_boundaries))
        while qu:
            u = qu.popleft()
            if u in seen_u:
                continue
            seen_u.add(u)
            for v in calls[u]:
                v = v.split("@")[0]
                if v not in parent_u and v not in all_unwind_boundaries:
                    parent_u[v] = u
                if v in byname and v not in seen_u:
                    qu.append(v)
        hits_u = sorted(u for u in seen_u if u in tls_users)
        print(f"past_rust_begin_unwind: reachable={len(seen_u)} tls_users={len(hits_u)}")
        for h in hits_u:
            print(f"  [past_unwind] {h}")

    if all_indirect_funcs:
        print(f"unresolved_indirect_by_func: funcs={len(all_indirect_funcs)} total={sum(all_indirect_funcs.values())}")
        for fn, cnt in sorted(all_indirect_funcs.items(), key=lambda kv: (-kv[1], kv[0])):
            print(f"  [indirect] {fn}: {cnt}")

    if missing:
        print("ERROR: hooked function(s) not checked: " + ", ".join(missing))
        return EXIT_ANALYSIS_ERROR
    if failed:
        print("FAIL: a hooked function reaches dynamic TLS")
        return EXIT_DYNAMIC_TLS_FOUND
    print("PASS: no hooked function reaches __tls_get_addr or a TLSDESC slot")
    return 0


if __name__ == "__main__":
    # Exit codes: 0 clean, 1 dynamic TLS found, 2 the check could not analyze
    # the image (bad usage, unreadable file, missing tool, missing export, or
    # an internal error). An uncaught exception would exit 1, so every error
    # is turned into 2 here and callers can require exactly 1 for a detection.
    try:
        code = main()
    except Exception as err:  # noqa: BLE001
        print(f"ERROR: dynamic TLS check could not analyze the input: {err!r}")
        code = EXIT_ANALYSIS_ERROR
    sys.exit(code)
