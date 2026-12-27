#!/usr/bin/env python3
"""leak_scan.py: the in-tree leak guard.

Keeps machine names, addresses, home paths, logins, people, co-author trailers
(all but the forge's squash trailer naming an identity on record) and location
metadata out of everything this repository publishes: file
contents, file and branch names, commit messages and identities, pull request
text, and media containers.

Two tiers:
  GENERIC classes ship here. They are SHAPES only (a home path, an address in
  a shared range, a login at a host). Nothing in this file names a real
  machine, address, login or person.
  PRIVATE patterns never ship. They load from the environment or from a file
  outside the tree. A private hit prints the file, the line number and the
  pattern INDEX, never the matched text, so a CI log cannot publish the name.
  A generic hit whose text is itself an address, host, login or path segment
  (IDENTITY_CLASSES) prints its value only with the private tier loaded and
  text output; with no tier, or in --format github, it prints a masked shape.

Usage:
  leak_scan.py tree      [--ref REV | --staged] [--files-from FILE|-] [--untracked] [common]
  leak_scan.py diff      (--range A..B | --staged) [common]
  leak_scan.py messages  [--range A..B] [--message-file F] [--pr-title-env VAR]
                         [--pr-body-env VAR] [--pr-title-file F] [--pr-body-file F]
                         [--body-env VAR] [--body-label NAME]
                         [--allow-email-file F] [--ident-from-git] [--require-commits] [common]
  leak_scan.py names     [--ref REV | --staged | --range A..B]
                         [--branch NAME | --branch-env VAR] [--untracked] [common]
  leak_scan.py media     [--ref REV | --staged | --files-from FILE|-] [common]
  leak_scan.py hook      (pre-commit | commit-msg FILE)
  leak_scan.py --self-test
  leak_scan.py --list-classes
  leak_scan.py --list-lan-values
  common: --require-private  --no-private  --hard CLASS (repeatable)
          --format text|github  --allow FILE  --no-allow  --allow-empty  --quiet
          --offline (resolve no reference, report every candidate unverified)
          --skip-code (blank fenced blocks and inline code spans first; the
          conversation surfaces only, where a quoted example is not a link)
          --conversation (someone else's issue or comment: only the identity and
          reference classes are HARD there; a style class reports and no more)
          --self-repo OWNER/REPO (the repository being scanned; else the forge
          environment, else the origin remote)

Private pattern sources, first one that yields a pattern wins (never merged):
  1. env LEAK_PATTERNS (newline separated)
  2. the file named by env LEAK_PATTERNS_FILE
  3. the default file under the user's config directory
Entry forms, one per line, '#' comments:
  word:<literal>   case-insensitive, alphanumeric boundaries, tolerant of a
                   separator at every letter/digit transition (fast path)
  text:<literal>   case-insensitive substring, no boundaries (fast path)
  <regex>          any other line is a Python regex (slow path)
  tracker-host:<host>   a tracker whose links a stranger cannot open
  repo-slug:<slug>      a repository name that must not appear even as text
  An entry may end in a category tag from a fixed public vocabulary
  (@host @device @person @login @lan @nickname @slug @hygiene @never). A
  tagged hit reports as private#<index>@<tag>. A machine spoken about by a
  NICKNAME rather than by its host name is @nickname: no generic class can
  see that shape, so the list is the only place it is refused. A @person
  entry does not read an author or committer name or the name in a co-author
  trailer on record; a @never entry reads all three, for a person named on no
  surface. The two KEY
  forms carry their own category and take no tag; they behave in every other
  way like the entries above, and `tracker-host:` also tells the reference
  classes that a link to that host is a defect.

References a stranger cannot open are their own pair of classes. The scanner
holds no list of repositories: it resolves what a link or a `#` shorthand
points at and asks the forge's repository endpoint, once per distinct repository
per run, whether the credential the question carries is served that repository.
WHO ASKS DECIDES THE ANSWER: the Actions job token is scoped to the repository
the workflow runs in, so for every other repository it is a stranger and a 404
there is the not-found verdict, while a personal token used locally is not a
stranger, so a local online run with a personal token can read clean where the
job reads a leak. 404 and 410 are a defect whether the target is private or
absent; a tracker link is a defect with no question asked. NO ANSWER AT ALL is a
failure of this tool and not a verdict: the reference is retried, then recorded
as NOT QUERIED, and it carries no row.

Exit codes:
  0  ran, controls passed, zero HARD hits
  1  ran, at least one HARD hit (or a stale allowlist entry in full-tree mode),
     a reference nobody answered about beside it or not
  2  malformed invocation
  3  COULD NOT RUN (bad ref, git failure, zero units, a private pattern that
     does not compile, a dead built-in control, --require-private with no
     private pattern loaded, or a reference nobody answered about on a run that
     otherwise reads OK)

Stdlib only. Python 3.8 or newer.
"""
import argparse
import base64
import bisect
import binascii
import collections
import json
import os
import re
import stat
import struct
import subprocess
import sys
import tempfile
import time
import unicodedata
import urllib.error
import urllib.parse
import urllib.request
import zlib

EXIT_OK, EXIT_HIT, EXIT_USAGE, EXIT_NORUN = 0, 1, 2, 3


class NoRun(Exception):
    """The scan could not run. Maps to exit 3."""


class Usage(Exception):
    """Malformed invocation. Maps to exit 2."""


# ---------------------------------------------------------------------------
# Fragments. Every literal that a class would match is ASSEMBLED here, so this
# file scans clean against its own class table with no allowlist entry. The
# self-test pins that both ways.
# ---------------------------------------------------------------------------
SL = '/'
BSL = chr(92)
ESC = chr(27)
TILDE = chr(126)
P_MAC = SL + 'Users' + SL
P_LINUX = SL + 'home' + SL
P_TEMP = SL + 'var' + SL + 'folders' + SL
OVERLAY_WORDS = ('tail' + 'scale', 'tail' + 'net', 'magic' + 'dns', 'head' + 'scale')
DNS_LABEL = 'ts'
DNS_TLD = 'net'
DASH_EN = chr(0x2013)
DASH_EM = chr(0x2014)
DASH_ESCAPE = BSL + 'u201'
PROJECT_DOMAIN = 'cerulion' + '.com'
FORGE_NOREPLY = 'users.noreply.' + 'github.com'
FORGE_WEBFLOW = 'noreply@' + 'github.com'
PRAGMA_WORD = 'leak-scan' + ':'
TEXT_CAP = 64 * 1024 * 1024
CHUNK = 1024 * 1024
OVERLAP = 4096
NESTED_CAP = 4 * 1024 * 1024
INFLATE_CAP = 1024 * 1024
MAX_REPORT_LINES = 20
WITHHELD = '(text withheld: a private pattern touches this line)'
# `nickname` is the class for a machine spoken about by a nickname rather than
# by its host name ("the Air", "the big box"): the shape carries no host name,
# no address and no login, so no generic class can see it and only an entry in
# this list can.
# `never` is a person who is not named on any surface, their own commit identity
# included. A `person` entry stands down on an author or committer name and on
# the name in a co-author trailer on record; a `never` entry stands down nowhere.
TAGS = ('host', 'device', 'person', 'login', 'lan', 'nickname', 'slug', 'hygiene', 'never')
# Tags that are also ordinary words. One counts as a tag only as the whitespace
# separated `@<tag>` suffix; spelled bare or glued inside an entry it is part of
# the entry (`text:now or never` is a literal), so a list line that loaded
# before the tag existed still loads the same way.
WORD_TAGS = frozenset(('never',))
# The generic classes whose matched text IS the address, host, login or path
# segment. Their value prints only where the private tier is loaded AND the
# output is a terminal (text format): with no tier the scanner cannot know the
# value is not a name the tier would have withheld, and a CI log (github
# format) outlives the force-push that scrubs a branch, so both get a masked
# shape. style-dash and overlay-word are not here: their text names nothing.
# The reference classes are here too: when a reference is unopenable BECAUSE the
# repository is closed, the slug it names is itself the secret, and a CI log
# outlives the force-push that scrubs the branch.
# The attribution trailer is here for the same reason. Its match reaches one
# character past the colon, so what it would print is the trailer and the
# author's INITIAL; on a public pull request that initial arrives with a file
# and a line number beside it, which is more of a person than a log should
# carry. Masked, the finding still says where and what.
IDENTITY_CLASSES = frozenset((
    'lan-addr', 'cgnat-addr', 'home-mac', 'home-linux', 'home-win', 'home-tilde', 'temp-root',
    'login-at-host', 'mdns-local', 'host-field', 'overlay-dns', 'email-personal', 'acl-tag',
    'ref-unopenable', 'ref-unverified', 'attribution-trailer'))
MASK_RX = re.compile(r'[^\W_]')
# What is HARD on a CONVERSATION surface: an issue body, an issue comment, a
# review comment. Exactly the classes whose finding is a value a reader should
# not have been shown, which is the identity classes and, inside them, the two
# reference classes. A typographic class is not one of them: a dash in someone's
# prose is a house style note about text WE write, and turning it into a label,
# an ask and a red run on a contributor's thread is the guard crying wolf on a
# page that leaks nothing. The private tier stays hard here as everywhere.
# The attribution trailer is one of them: a pull request BODY is scanned as a
# conversation, and a trailer there names a second author on this repository's
# own record, which is an identity statement rather than a house style note.
CONVERSATION_HARD = IDENTITY_CLASSES

# Published placeholder vocabularies. Explicit sets, never a length rule.
PH_USER = frozenset((
    'dev', 'someone', 'you', 'me', 'user', 'username', 'name', 'example', 'runner', 'shared',
    'alice', 'bob', 'ubuntu', 'root', 'ros', 'robot', 'builder', 'ci', 'yourname', 'your_user',
    'your-user', 'foo', 'bar', 'test', 'tester', 'nobody', 'x', 'u', 'h', 'op', 'unitree',
    'vscode', 'docker', 'app', 'work', 'build', 'home', 'jenkins', 'git'))
PH_HOST = frozenset((
    'box-x86', 'box-arm', 'box-jetson', 'box-ci', 'mac-m4', 'localhost', 'host', 'hostname',
    'example', 'redacted', 'unknown', 'runner', 'robot', 'desk', 'none', 'null', 'my-robot',
    'myrobot', 'robot1', 'robot2', 'go2', 'test-host', 'testhost'))
ROLE_LOCAL = frozenset((
    'licensing', 'packaging', 'bench', 'conduct', 'security', 'dev', 'build-test', 'legal',
    'support', 'hello', 'press', 'noreply'))
ROLE_PREFIXES = ('apt-',)
CONSUMER_MAIL = ('gmail', 'googlemail', 'outlook', 'hotmail', 'live', 'yahoo', 'icloud', 'me',
                 'mac', 'proton', 'protonmail', 'pm', 'fastmail', 'hey', 'aol', 'gmx', 'yandex',
                 'qq', '163')

# The published example set for private-range addresses: the distinct values
# present in the tree when the guard landed (regenerate and review with
# --list-lan-values). New text reuses one of these or a documentation range.
# A subnet-shaped allowance is NOT used: real addresses live in the same
# conventional subnets that examples use, so only exact values are excused.
LAN_EXAMPLES = frozenset((
    '10.0.0.1', '10.0.0.2', '10.0.0.3', '10.0.0.4', '10.0.0.42', '10.0.0.5', '10.0.0.6',
    '10.0.0.7', '10.0.0.8', '10.0.0.9', '10.1.2.3', '10.1.2.5', '10.9.9.9', '192.168.0.1',
    '192.168.1.0', '192.168.1.1', '192.168.1.10', '192.168.1.11', '192.168.1.126',
    '192.168.1.127', '192.168.1.128', '192.168.1.20', '192.168.1.254', '192.168.1.255',
    '192.168.1.4', '192.168.1.42', '192.168.1.49', '192.168.1.5', '192.168.1.50',
    '192.168.1.51', '192.168.1.63', '192.168.1.64', '192.168.1.65', '192.168.1.66',
    '192.168.1.7', '192.168.1.8', '192.168.1.9', '192.168.123.100', '192.168.123.161',
    '192.168.123.18', '192.168.123.5', '192.168.123.99'))

GUARD_FILES = frozenset((
    'tools/scripts/leak_scan.py', 'tools/scripts/leak_scan_allow.txt',
    'tools/scripts/install_hooks.sh', '.github/workflows/leak-guard.yml',
    '.github/workflows/leak-guard-conversation.yml', 'docs/leak_guard.md'))
GUARD_PREFIXES = ('tools/hooks/',)

OCT = r'(?:25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)'
NB_L = r'(?<![0-9.])'
NB_R = r'(?![0-9]|\.[0-9])'
SEG = r'([^/\s"\'`<>|:,;)\]}]+)'
IPV4_RX = re.compile(OCT + r'(?:\.' + OCT + r'){3}')
ANSI_RX = re.compile(
    '\x1b\\[[0-9;?]*[ -/]*[@-~]|\x1b\\][^\x07\x1b\n]*(?:\x07|\x1b' + BSL + BSL + ')|\x1b[@-Z'
    + BSL + BSL + '-_]')
DEBRACKET_RX = re.compile(r'\[([A-Za-z0-9])\]')
UESC_RX = re.compile(BSL + BSL + r'u([0-9a-fA-F]{4})')
DATA_URI_RX = re.compile(r'base64,([A-Za-z0-9+/=\s]{16,})')
PRAGMA_RX = re.compile(re.escape(PRAGMA_WORD) + r'\s*allow\s+(\S+)\s+(.*)$')
# The control sequence forms only (CSI and OSC): used on a DECODED view, where a
# bare escape that is not one of these is blanked rather than allowed to eat the
# letter after it.
CSI_OSC_RX = re.compile(
    '\x1b\\[[0-9;?]*[ -/]*[@-~]|\x1b\\][^\x07\x1b\n]*(?:\x07|\x1b' + BSL + BSL + ')')
# Backslash escapes (C, Rust, Python, shell and regex spellings) and runs of
# percent escapes, in four passes so that every pattern starts with a literal
# and the engine can skip to the next candidate instead of trying each offset:
# numeric and ESC-producing escapes (a callback decodes them), percent runs, then
# a backslash before a single letter (an escape in every one of those languages,
# so the letter goes with it), then a backslash before anything else (dropped).
ESC_NUMERIC_RX = re.compile(
    BSL + BSL + r'(?:x([0-9a-fA-F]{2})|u\{([0-9a-fA-F]{1,6})\}|u([0-9a-fA-F]{4})'
    r'|U([0-9a-fA-F]{8})|([0-7]{1,3})|([eE]))')
PCT_RUN_RX = re.compile(r'(?:%[0-9a-fA-F]{2})+')
ESC_LETTER_RX = re.compile(BSL + BSL + r'[A-Za-z]')
ESC_OTHER_RX = re.compile(BSL + BSL + r'(.)')
INVISIBLE_EXTRA = ((0x034F, 0x034F), (0xFE00, 0xFE0F), (0xE0100, 0xE01EF))
_CF_RX = [None]
_CONTROL_RX = re.compile('[\x00-\x08\x0a-\x1f\x7f-\x9f\u2028\u2029]')


def _cf_rx():
    """A class of every Unicode format character (Cf) plus the invisible joiners
    and selectors, built once from the running interpreter's Unicode tables."""
    if _CF_RX[0] is None:
        ranges = []
        start = prev = None
        for code in range(0x80, sys.maxunicode + 1):
            if unicodedata.category(chr(code)) != 'Cf':
                continue
            if start is None:
                start = prev = code
            elif code == prev + 1:
                prev = code
            else:
                ranges.append((start, prev))
                start = prev = code
        if start is not None:
            ranges.append((start, prev))
        ranges.extend(INVISIBLE_EXTRA)
        body = ''.join('%s-%s' % (re.escape(chr(a)), re.escape(chr(b))) if a != b
                       else re.escape(chr(a)) for a, b in ranges)
        _CF_RX[0] = re.compile('[' + body + ']')
    return _CF_RX[0]


def drop_cf(text):
    """The text without format characters: a zero width space, a soft hyphen or a
    word joiner splits a name on the screen of nothing and must not split it here."""
    if text.isascii():
        return text
    return _cf_rx().sub('', text)


def _decoded_char(code):
    if code == 0x1B:
        return ESC
    if code < 0x20 or 0x7F <= code <= 0x9F or 0xD800 <= code <= 0xDFFF or code in (
            0x2028, 0x2029) or code > 0x10FFFF:
        return ' '
    return chr(code)


def _decode_numeric(m):
    for i, base in ((1, 16), (2, 16), (3, 16), (4, 16), (5, 8)):
        if m.group(i):
            return _decoded_char(int(m.group(i), base))
    return ESC


def _decode_percent(m):
    raw = bytes(int(h, 16) for h in m.group(0)[1:].split('%'))
    return ''.join(_decoded_char(ord(ch)) for ch in raw.decode('utf-8', 'replace'))


def decode_escapes(text):
    """One pass over backslash and percent escapes, then the control sequences they
    spell are stripped and every other decoded control character is a space, so a
    name written right after a literal escape has the boundary it has on screen."""
    out = text
    if BSL in out:
        out = ESC_NUMERIC_RX.sub(_decode_numeric, out)
    if '%' in out:
        out = PCT_RUN_RX.sub(_decode_percent, out)
    if ESC in out:
        out = CSI_OSC_RX.sub('', out).replace(ESC, ' ')
    if BSL in out:
        out = ESC_LETTER_RX.sub(' ', out)
        out = ESC_OTHER_RX.sub(r'\1', out)
    return out


def _blank_unchanged(view, parent):
    """The view with every line identical to the parent's blanked: the parent was
    scanned already, and hits are keyed per line. Line counts are equal by
    construction (no transform adds or removes a newline); if not, keep the view."""
    if '\n' not in view:
        return view
    a, b = view.split('\n'), parent.split('\n')
    if len(a) != len(b):
        return view
    return '\n'.join('' if x == y else x for x, y in zip(a, b))


def text_views(text):
    """The raw text and every normalised view of it that could hide a name: escapes
    stripped, format characters dropped, brackets removed, JSON escapes and then
    backslash and percent escapes decoded (twice, for once-nested strings). Each
    derived view carries only the lines its parent did not already show."""
    out = [text]
    a = text
    if not a.isascii():
        a = drop_cf(a)
    if ESC in a:
        a = ANSI_RX.sub('', a)
    if a != text:
        out.append(_blank_unchanged(a, text))
    if '[' in a:
        d = DEBRACKET_RX.sub(r'\1', a)
        if d != a:
            out.append(_blank_unchanged(d, a))
    if (BSL + '/') in a or (BSL + 'u') in a:
        j = a.replace(BSL + '/', '/')
        j = UESC_RX.sub(lambda m: _safe_chr(int(m.group(1), 16)), j)
        if j != a:
            out.append(_blank_unchanged(j, a))
    e = a
    for _ in range(2):
        if BSL not in e and '%' not in e:
            break
        n = decode_escapes(e)
        if n == e:
            break
        nb = _blank_unchanged(n, e)
        if not nb.isascii():
            nb = drop_cf(nb)
        if '[' in nb:
            nb = DEBRACKET_RX.sub(r'\1', nb)
        out.append(nb)
        e = n
    return out


def clean(text):
    """A fragment about to be PRINTED: no escape sequence, no format character, no
    control character, no line break, and no old-style workflow command marker."""
    if ESC in text:
        text = ANSI_RX.sub('', text)
    text = drop_cf(text)
    text = _CONTROL_RX.sub('?', text)
    return text.replace('##[', '# #[')


def shape_of(text):
    """`text` with every letter and digit replaced: the length and the punctuation
    stay, the value does not."""
    return MASK_RX.sub('x', clean(text))[:80]


def mask_shape(text):
    """The matched text as a masked shape, so the author can tell which token on
    the line it was, and the value does not leave the scanner."""
    return '(value masked, %d chars: %s)' % (len(clean(text)), shape_of(text))


def safe_line(line):
    """Every printed line passes here: a line break inside it would let untrusted
    text (a path, a match) start a new line at column zero, which is where a
    workflow command lives; a control or format character has no business in a
    log either."""
    line = _CONTROL_RX.sub('?', line)
    if not line.isascii():
        line = drop_cf(line)
    return line.replace('##[', '# #[')


def user_ok(seg):
    """True when a path or login segment is a published placeholder."""
    s = seg.lower()
    return (s in PH_USER or s.startswith(('<', '$', '{', '%', '*', '.', TILDE))
            or 'example' in s or s.startswith('your') or s == 'boxhome')


def host_ok(host):
    """True when a host label is a published placeholder or an address (other classes judge)."""
    s = host.lower().rstrip('.')
    if s in PH_HOST or s.startswith(('example', 'your', 'my', 'robot-', 'box-', 'mac-')):
        return True
    if s.endswith(('.example', '.invalid', '.test', '.example.com', '.example.org',
                   '.example.net')):
        return True
    return IPV4_RX.fullmatch(s) is not None


def in_results_tree(path):
    parts = path.lower().split('/')
    return 'results' in parts or 'evidence' in parts


def is_guard_file(path):
    return path in GUARD_FILES or path.startswith(GUARD_PREFIXES)


def _network_definition(line, end, addr):
    """True when the address at line[:end] is followed by /N and has no host bits set."""
    m = re.match(r'/(\d{1,2})(?!\d)', line[end:end + 4])
    if not m:
        return False
    bits = int(m.group(1))
    if bits > 30:
        return False
    a, b, c, d = (int(x) for x in addr.split('.'))
    value = (a << 24) | (b << 16) | (c << 8) | d
    hostmask = (1 << (32 - bits)) - 1
    return value & hostmask == 0


class Cls(object):
    """One generic class: a shape, its anchors, its filter and its severity per mode."""

    def __init__(self, cid, rx, anchors, flt, sev, sample, flags=re.I, what=''):
        self.id = cid
        self.rx = re.compile(rx, flags)
        self.anchors = [a.lower() for a in anchors]
        self.flt = flt
        self._sev = sev
        self.sample = sample
        self.what = what

    def sev(self, mode, path):
        s = self._sev.get(mode)
        if callable(s):
            return s(path)
        return s


ALL_HARD = {'tree': 'HARD', 'diff': 'HARD', 'messages': 'HARD', 'names': 'HARD'}
CONTENT_HARD = {'tree': 'HARD', 'diff': 'HARD', 'messages': 'HARD', 'names': None}


def _sev_tilde(path):
    return 'HARD' if in_results_tree(path) else 'REPORT'


def _sev_overlay(path):
    return 'HARD' if path.startswith(('.github/', 'tools/')) else 'REPORT'


def _sev_dash(path):
    return 'HARD' if is_guard_file(path) else 'REPORT'


STANDIN_USER = 'qz' + 'rkv'
STANDIN_HOST = 'labrig' + '-42'
STANDIN_WORD = 'labrig' + '42'


def _addr(*octets):
    return '.'.join(str(o) for o in octets)


def build_classes(neuter=None):
    """The class table. `neuter` is a self-test seam: that class gets a regex that cannot match."""
    out = []

    def add(cid, rx, anchors, flt, sev, sample, flags=re.I, what=''):
        if cid == neuter:
            rx = r'(?!x)x'
        out.append(Cls(cid, rx, anchors, flt, sev, sample, flags, what))

    add('home-mac', re.escape(P_MAC) + SEG + '/', [P_MAC],
        lambda m, ln: not user_ok(m.group(1)), ALL_HARD,
        P_MAC + STANDIN_USER + '/src', what='a macOS home path')
    add('home-linux', r'(?<![A-Za-z0-9_.-])' + re.escape(P_LINUX) + SEG + '/?', [P_LINUX],
        lambda m, ln: not user_ok(m.group(1)), ALL_HARD,
        P_LINUX + STANDIN_USER + '/src', what='a Linux home path')
    add('home-win', r'[A-Za-z]:' + BSL * 2 + r'{1,2}Users' + BSL * 2 + r'{1,2}([^'
        + BSL * 2 + r'\s"\'<>|:]+)', [BSL + 'users'],
        lambda m, ln: not user_ok(m.group(1)), ALL_HARD,
        'C:' + BSL + 'Users' + BSL + STANDIN_USER + BSL + 'src', what='a Windows home path')
    add('home-tilde', r'(?<![A-Za-z0-9_/.' + TILDE + r'-])' + TILDE + r'/([A-Za-z0-9_]'
        + SEG[1:-2] + '*)', [TILDE + '/'],
        lambda m, ln: not user_ok(m.group(1)),
        {'tree': _sev_tilde, 'diff': _sev_tilde, 'messages': 'HARD', 'names': None},
        'cd ' + TILDE + '/' + STANDIN_USER + '-notes/run', what='a path under the home shorthand')
    add('temp-root', re.escape(P_TEMP) + r'[A-Za-z0-9_+]{2}/[A-Za-z0-9_+]{6,}/', [P_TEMP],
        None, ALL_HARD, P_TEMP + 'ab/cdefgh123456/T/', what='a per-user temp root')

    lo, hi = _addr(100, 64, 0, 0), _addr(100, 127, 255, 255)

    def cgnat_hit(m, ln):
        a = m.group(0)
        if a in (lo, hi):
            return False
        return not _network_definition(ln, m.end(), a)

    add('cgnat-addr', NB_L + r'100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7])\.' + OCT + r'\.' + OCT
        + NB_R, ['100.'], cgnat_hit, ALL_HARD, 'peer ' + _addr(100, 64, 0, 1) + ' up',
        what='an address in the RFC 6598 shared range')
    suffix = DNS_LABEL + r'\.' + DNS_TLD
    add('overlay-dns', r'(?:(?<![A-Za-z0-9-])(?:[a-z0-9-]+\.)+|\.)' + suffix + r'(?![A-Za-z0-9-])',
        ['.' + DNS_LABEL + '.' + DNS_TLD], None, ALL_HARD,
        'ssh host.' + STANDIN_USER + '.' + DNS_LABEL + '.' + DNS_TLD,
        what="the overlay vendor's DNS suffix")

    def lan_hit(m, ln):
        a = m.group(0)
        if a in LAN_EXAMPLES:
            return False
        return not _network_definition(ln, m.end(), a)

    add('lan-addr', NB_L + r'(?:10\.' + OCT + r'|192\.168|172\.(?:1[6-9]|2\d|3[01]))\.' + OCT
        + r'\.' + OCT + NB_R, ['10.', '192.168.', '172.'], lan_hit, ALL_HARD,
        'robot at ' + _addr(10, 77, 13, 9), what='an RFC 1918 address outside the example set')

    def login_hit(m, ln):
        user = m.group(1) or m.group(3)
        host = m.group(2) or m.group(4)
        if user.lower() == 'git':
            return False
        return not (user_ok(user) and host_ok(host))

    add('login-at-host',
        r'(?:\b(?:ssh|scp|rsync|sftp|mosh|ssh-copy-id)\b[^\n|;&]*?\s)([a-z_][a-z0-9_.-]*)@'
        r'([a-z0-9][a-z0-9_.-]*)'
        r'|(?<![A-Za-z0-9_.+-])([a-z_][a-z0-9_-]*)@([a-z0-9][a-z0-9.-]*)(?=:[' + TILDE + r'/])',
        ['@'], login_hit, ALL_HARD, 'ssh ' + STANDIN_USER + '@' + STANDIN_HOST,
        what='a login at a host')

    def mdns_hit(m, ln):
        lab = m.group(1).lower()
        if lab in PH_HOST or lab.startswith(('example', 'your', 'my', 'robot-', 'box-', 'mac-')):
            return False
        ctx = ln[max(0, m.start() - 12):m.start()].lower()
        hostish = '-' in lab or any(ch.isdigit() for ch in lab)
        locator = ctx.endswith(('tcp/', 'udp/', '://', '@', 'ssh ', 'ping ', 'robot ',
                                'connect '))
        return hostish or locator

    add('mdns-local', r'(?<![A-Za-z0-9_<{$.-])([a-z0-9][a-z0-9-]*)\.local(?![A-Za-z0-9_(.-])',
        ['.local'], mdns_hit, ALL_HARD, 'tcp/' + STANDIN_HOST + '.local:7447',
        what='a multicast DNS host name')

    def email_hit(m, ln):
        local, domain = m.group(1).lower(), m.group(2).lower()
        if domain == PROJECT_DOMAIN:
            return not (local in ROLE_LOCAL or local.startswith(ROLE_PREFIXES))
        return True

    add('email-personal',
        r'([A-Za-z0-9._%+-]+)@((?:' + '|'.join(CONSUMER_MAIL)
        + r')\.(?:com|me|net|org|co\.[a-z]{2}|ch|de)|' + re.escape(PROJECT_DOMAIN) + r')\b',
        ['@'], email_hit, CONTENT_HARD, STANDIN_USER + '@' + 'gmail' + '.com',
        what='a personal mail address, or a non-role address at the project domain')

    def hostfield_hit(m, ln):
        v = m.group(3).lower()
        if v in ('linux', 'darwin', 'freebsd', 'windows'):
            return False
        return v not in PH_HOST and not v.startswith(('box-', 'mac-', 'example', 'robot-'))

    add('host-field',
        r'(?:"(uname|nodename|hostname|host_name|machine_name|computer_name)"\s*:\s*"'
        r'|(?-i:\b(uname|nodename)\b)\s*[:=]\s*"?)(?:(?:Linux|Darwin|FreeBSD)\s+)?'
        r'([A-Za-z0-9][A-Za-z0-9._-]*)',
        ['uname', 'nodename', 'hostname', 'host_name', 'machine_name', 'computer_name'],
        hostfield_hit, CONTENT_HARD, '"nodename": "' + STANDIN_HOST + '"',
        what='a host identity field with a value')
    add('acl-tag', r'(?<![A-Za-z0-9_.:/-])tag:[a-z][a-z0-9]*(?:-[a-z0-9]+)+(?![A-Za-z0-9_])',
        ['tag:'], None, CONTENT_HARD, 'owner tag' + ':' + 'lab-runner', flags=0,
        what='an overlay access control tag')
    add('overlay-word', '|'.join(OVERLAY_WORDS), list(OVERLAY_WORDS), None,
        {'tree': _sev_overlay, 'diff': _sev_overlay, 'messages': 'REPORT', 'names': 'REPORT'},
        'join the ' + OVERLAY_WORDS[1] + ' first', what='an overlay network product word')
    add('style-dash', '[' + DASH_EN + DASH_EM + ']|' + re.escape(DASH_ESCAPE) + '[34]',
        [DASH_EN, DASH_EM, DASH_ESCAPE], None,
        {'tree': _sev_dash, 'diff': _sev_dash, 'messages': 'HARD', 'names': 'REPORT'},
        'range 3' + DASH_EN + '5', what='an en dash or an em dash')
    # A hand-written co-author trailer names a second author on a commit this
    # repository publishes under one identity, and a squash concatenates every
    # message it folds, so one trailer reaches main as text on a commit nobody can
    # attach it to. The shape is assembled from fragments, like every literal here.
    # A real trailer is a git trailer: it STARTS its line and names someone. Prose
    # explaining the format mid-sentence is not one, and an authorless template
    # is not one either, so the match is anchored and needs a name after the
    # colon. Both shapes appear in documentation and neither is an attribution.
    # One trailer passes, on a commit message of a scanned range and nowhere else:
    # the exact shape the forge writes, in the trailer block, naming a noreply
    # identity already on record as an author, or the app that authors that
    # commit (COAUTHOR_RX, coauthors_on_record).
    add('attribution-trailer', '^[ \t]*co-?' + 'authored-by' + r'[ \t]*:[ \t]*\S',
        ['authored-by'], None, CONTENT_HARD,
        'Co-' + 'authored-by' + ': A Contributor', what='a co-author trailer')
    return out


# Classes with no regex: they are raised by structure, not by a line shape.
STRUCT_CLASSES = (
    ('identity-email', 'HARD', 'an author or committer address outside the identity policy'),
    ('media-meta', 'HARD', 'identifying metadata inside a media container'),
    ('media-time', 'REPORT', 'a timestamp inside a media container'),
    ('media-unparsed', 'HARD', 'a media, document or archive container no walker can read'),
)
CLASS_FLOOR = 15


# ---------------------------------------------------------------------------
# References a stranger cannot open.
#
# A repository or a tracker reference is a leak surface of its own. The shape
# carries no address, no host and no login, so no other class can see it, and
# the harm runs both ways: a reader outside this project cannot open what the
# text points at, and when the target is closed its NAME is itself the secret
# the text just published.
#
# Nothing here names a repository. The classes resolve what the text points at
# and then ASK the forge's repository endpoint whether the credential the
# question carries is served the repository: 200 is served, 404 and 410 are
# private or absent and a defect either way. One question per distinct
# repository per run, cached, to the host the reference names and to no other
# host. A tracker link needs no question: a tracker is closed to a stranger by
# construction.
#
# THE CREDENTIAL GOES TO THE API HOST AND TO NO OTHER HOST. urllib's own redirect
# handler copies the Authorization header onto a hop to any host that answers, so
# a 3xx is followed here only while its Location is https on that one host, and
# only REF_REDIRECT_HOPS hops deep: a renamed repository answers 301 at the old
# name and the verdict comes from the new one. A redirect naming any other host is
# not followed, no request is built for it, and the reference is NOT QUERIED with
# 'foreign redirect' named as the cause.
#
# WHO ASKS DECIDES THE ANSWER. The Actions job token is scoped to the repository
# the workflow runs in, so for every other repository it is a stranger and a 404
# there is the not-found verdict. A personal token is not a stranger, so a local
# online run carrying one can read clean what the job reads as a leak, and a
# disagreement between the two is the two identities, not a flake.
#
# AN ANSWER IS A VERDICT; NO ANSWER IS A TOOL FAILURE. A throttle (429, or 403
# carrying a rate limit signal), a server error, a transport error and a timeout
# say nothing about the reference, so they are retried with a growing backoff
# inside the run's time budget and, failing that, the reference is recorded as
# NOT QUERIED: the run names it, names the status or the error kind the last
# attempt saw, and asserts no leak about it. That is the whole reason this file
# reads status codes in two groups. Reporting no answer as a finding is what made
# the guard red four times out of four on content that was already on main.
#
# What no answer DOES NOT do is silence the rest of the run. The hits and the
# verdict summary are printed first, so a run that reads FAIL on its own evidence
# (a HARD hit, or a waiver that matched nothing or excused nothing) keeps that
# summary and EXIT_HIT and prints the NOT QUERIED lines beside it; a run that
# otherwise reads OK is the one that turns into the NON-RUN at EXIT_NORUN.
# Printing "no leak is asserted" over an asserted leak, and dropping the FAIL
# summary with it, is the shape this ordering exists to stop.
#
# OFFLINE (--offline, and every hook) is the operator's own choice not to ask, so
# it keeps reporting each candidate as a scoped ref-unverified note instead, and
# that is where --require-private, and --hard ref-unverified, still make the class
# a finding; the shipped hooks pass neither flag, so an offline run that passes
# one is where they bind. On an online run the one ref-unverified left is a bare
# shorthand with no owner to resolve it against, which is a reference the text did
# not write down rather than a question the forge refused, and the escalation
# flags do raise that row.
# ---------------------------------------------------------------------------
REF_DEFECT = 'ref-unopenable'
REF_UNVERIFIED = 'ref-unverified'
# The two reference classes are two VERDICTS on the same reference, and a line
# pragma judges the reference ("this token is not a repository name"), which no
# verdict changes. So a pragma naming either one excuses the other on that line:
# a line excused as a 404 by an author who ran the scan online would otherwise go
# hard the moment the same line is scanned with --offline, where the same token
# reads unverified, and no exemption written in advance would cover both.
REF_PAIR = frozenset(('ref-unopenable', 'ref-unverified'))
# Not a class: no row, no allowlist entry and no pragma carries this, and
# `RefScan.findings` drops it, so a reference the forge did not answer about
# reaches the NON-RUN summary and never the report. It survives in
# `RefScan.matches`, which masks a slug sitting in a file or directory NAME out
# of every printed location whatever the forge said about it, and that mask is
# labelled with the class below so a location reads the same either way.
REF_NOANSWER = 'ref-unqueried'
REF_CLASSES = (
    (REF_DEFECT, 'HARD', 'a repository or tracker reference a stranger cannot open'),
    (REF_UNVERIFIED, 'scoped',
     'a candidate the scan did not resolve: --offline, or no owner to resolve a bare '
     'shorthand against (HARD with --require-private or --hard; a reference the forge '
     'did not answer about is NOT QUERIED instead, and carries no row at all)'),
)
FORGE_HOST = 'github' + '.com'
# The probe goes to the API, not to the repository's HTML page. Both answer 200
# for a repository the asker is served and 404 for one that is private, renamed
# away or absent, and only the API prices the question: it returns
# X-RateLimit-Limit and X-RateLimit-Remaining (60 an hour anonymous, 5,000 with a
# token) and a Retry-After when it throttles, where the HTML page returns no
# budget header at all and a throttle there cannot be told from a server fault.
FORGE_API_HOST = 'api.' + FORGE_HOST
# A tracker is unreadable to a stranger whoever they are, so a link to one is a
# defect on its face. This tuple is a PRODUCT host, not a private name; a
# project's own tracker host goes in the private tier under `tracker-host:`.
TRACKER_HOSTS = ('linear' + '.app',)
# The first path segment of a forge URL is an owner only when it is not one of
# the forge's own reserved words. This is the forge NAMESPACE, which changes
# about never, not a list of repositories, which changes every week.
FORGE_RESERVED = frozenset((
    'about', 'account', 'apps', 'blog', 'codespaces', 'collections', 'contact',
    'customer-stories', 'dashboard', 'edu', 'enterprise', 'events', 'explore', 'features',
    'git-lfs', 'issues', 'join', 'login', 'logout', 'marketplace', 'new', 'nonprofit',
    'notifications', 'organizations', 'orgs', 'pricing', 'pulls', 'readme', 'search',
    'security', 'sessions', 'settings', 'signup', 'site', 'sitemap', 'sponsors', 'stars',
    'topics', 'trending', 'users', 'watching'))
REF_NAME = r'[A-Za-z0-9](?:[A-Za-z0-9._-]{0,98}[A-Za-z0-9])?'
# A number sign, one to six digits, and then nothing that continues a token: a
# commit hash after the number sign (`#4f18a0`) is a URL fragment, and `#3@host`
# is this scanner's own report vocabulary, not a reference.
REF_NUM = r'#[0-9]{1,6}(?![0-9A-Za-z_@])'
REF_EDGE = r'(?<![A-Za-z0-9._/#@-])'
# A bare `<repo>#<n>` is a repository reference only when the token is SLUG
# shaped, that is when it carries a separator between alphanumerics. An English
# word before a number sign is prose (`issue#5`, `demand#1`, `Alive#2`), and a
# guard that reds on prose is a guard nobody keeps. A ONE WORD repository name
# written bare is the shape this cannot see, which is exactly what the private
# tier's `repo-slug:` key is for.
REF_SLUGGY = r'[A-Za-z0-9]+(?:[._-][A-Za-z0-9]+)+'
REF_LINK_RX = re.compile(r'(?<![A-Za-z0-9._-])https?://(?:www\.)?' + re.escape(FORGE_HOST)
                         + r'/(' + REF_NAME + r')/(' + REF_NAME + r')(?![A-Za-z0-9_-])', re.I)
# A file attached to an issue or a pull request is served under the forge's own
# 'user-attachments' path, which the link shape above reads as owner
# 'user-attachments', repository 'assets': a repository the API answers 404 for,
# so every attached video or image in a body read ref-unopenable. Only the exact
# https URL on the forge host, with a well formed UUID and nothing after it but
# a query or a fragment, is asked about as an attachment. Every other spelling
# under that path (http, www, another case, a malformed UUID, '/files/', an
# extra segment) stays the repository reference it was.
ATTACH_OWNER = 'user-attachments'
ATTACH_REPO = 'assets'
ATTACH_UUID = r'[0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12}'
ATTACH_RX = re.compile(r'https://' + re.escape(FORGE_HOST) + '/' + ATTACH_OWNER + '/'
                       + ATTACH_REPO + r'/(' + ATTACH_UUID + r')'
                       + r'(?![0-9A-Za-z_~%/-]|\.[0-9A-Za-z]|%[0-9A-Fa-f]{2})')
REF_SLUG_RX = re.compile(REF_EDGE + r'(' + REF_NAME + r')/(' + REF_NAME + r')' + REF_NUM)
REF_BARE_RX = re.compile(REF_EDGE + r'(' + REF_SLUGGY + r')' + REF_NUM)
REF_SELF_RX = re.compile(r'(?:' + re.escape(FORGE_HOST) + r'[:/])([A-Za-z0-9._-]+)/'
                         r'([A-Za-z0-9._-]+?)(?:\.git)?/?$', re.I)
REF_TIMEOUT = 6.0
REF_BACKOFF = 1.5
# How many times one reference is asked about before it is recorded as not
# queried, and how the waits between those attempts grow: REF_BACKOFF doubles per
# attempt (1.5s, then 3s), so a throttle that clears in a second or two costs the
# run one wait and still yields an answer. Three attempts, not two: a single
# retry left the guard reading a leak off a rate limit.
REF_ATTEMPTS = 3
# A Retry-After this short is waited out as the forge asked. A longer one is not
# shortened: retrying sooner than the forge said is what earns a longer block, so
# the reference goes unqueried and the run says so.
REF_RETRY_AFTER_MAX = 5.0
# How many redirect hops one question follows on the API host, and how many times
# it follows the same URL. A renamed repository is ONE hop: the forge answers 301
# at the old name and 200 or a not-found at the new one. Two, so a repository
# renamed twice still resolves, and past that the 3xx is raised rather than
# walked: urllib counts distinct hops under one bound and repeats of a single URL
# under the other, so both carry this value.
REF_REDIRECT_HOPS = 2
# A ceiling on the questions one run may ask. Past it every further repository is
# NOT QUERIED, which makes the run a NON-RUN: it slows down and says what it did
# not get to, it never quietly scans less and it never calls the rest clean.
REF_BUDGET = 300
# ... and a ceiling on the TIME they may take together. A count alone is not a
# bound: 300 repositories behind a black-holed network are 300 timeouts in a
# row, which outlives the job that started the scan. Past the deadline no further
# repository is asked about at all and each one is NOT QUERIED, so a scan that
# cannot finish asking still finishes, and says what it could not reach.
REF_DEADLINE = 120.0
REF_AGENT = 'leak-scan (repository reachability check)'


# An inline code span of any backtick run length. Markdown closes a span with a
# run of exactly the same length, and the forge does not autolink anything
# inside a span or a fenced block, so a reference there is a quotation of a
# reference and not one a reader can follow.
SPAN_RX = re.compile(r'(?<!`)(`+)(?!`)(.+?)(?<!`)\1(?!`)', re.S)
FENCE_OPEN_RX = re.compile(r'[ \t]{0,3}(`{3,}|~{3,})')


def _blank(text):
    return re.sub(r'[^\n]', ' ', text)


def blank_code(text):
    """`text` with every fenced block and inline code span replaced, character
    for character, by spaces. Length, line count and every offset are preserved,
    so a line number and a column still point where they did. Only the
    conversation surfaces use this: in a source file a code span is just text.

    Fences are walked line by line rather than matched by one regular
    expression, because a closing fence is valid at the opener's length OR
    LONGER and no backreference can say that. Getting it wrong is not a near
    miss: an opener of three backticks closed by four would leave no close at
    all, the block would run to the end of the body, and every reference after
    it would be blanked out of the scan. An opener that is never closed does run
    to the end, which is what the format says and what this does."""
    out, fence = [], None
    for line in text.split('\n'):
        if fence is None:
            m = FENCE_OPEN_RX.match(line)
            # An opening backtick fence may not carry a backtick in its info
            # string; that spelling is a code span, not a fence.
            if m and not (m.group(1)[0] == '`' and '`' in line[m.end():]):
                fence = (m.group(1)[0], len(m.group(1)))
                out.append(_blank(line))
                continue
            out.append(line)
            continue
        out.append(_blank(line))
        closing = re.fullmatch(r'[ \t]{0,3}(' + re.escape(fence[0]) + r'+)[ \t]*', line)
        if closing and len(closing.group(1)) >= fence[1]:
            fence = None
    return SPAN_RX.sub(lambda m: _blank(m.group(0)), '\n'.join(out))


def tracker_rx(hosts):
    """A link to any of `hosts`, subdomains included. Group 1 is the registered
    host, which is all a finding ever prints: the path of a tracker link can
    carry a ticket title."""
    return re.compile(r'https?://(?:[A-Za-z0-9-]+\.)*('
                      + '|'.join(re.escape(h) for h in hosts) + r')(?![A-Za-z0-9.-])', re.I)


def _header(headers, name):
    """One response header as a string, '' when it is absent. A live response's
    headers answer `get` without regard to case; the self-test writes the
    canonical spelling."""
    got = headers.get(name) if headers is not None else None
    return got.strip() if isinstance(got, str) else ''


def _no_answer(code, headers):
    """True when a status says the forge DID NOT ANSWER the question rather than
    answered it: a throttle (429, or 403 carrying a rate limit signal) or a server
    error. Such an attempt is retried. The verdict map is wider than this: it
    reads every status that is neither 200 nor a not-found as no answer, retried
    or not, because only those two codes say what the asker is served."""
    if code == 429 or 500 <= code < 600:
        return True
    if code != 403:
        return False
    return (bool(_header(headers, 'Retry-After'))
            or _header(headers, 'X-RateLimit-Remaining') == '0')


def _retry_wait(headers, attempt):
    """How long to wait before the next attempt, or None to stop asking. The
    forge's own Retry-After wins when it asks for a wait this run will pay for;
    past REF_RETRY_AFTER_MAX the answer is to stop, never to retry sooner than
    the forge said."""
    asked = _header(headers, 'Retry-After')
    if asked.isdigit():
        wait = float(asked)
        return wait if wait <= REF_RETRY_AFTER_MAX else None
    return REF_BACKOFF * (2 ** attempt)


def _api_host_url(base, url):
    """True when `url`, read against the request it answers, is an https URL on
    FORGE_API_HOST: the one host a question carries its credential to. The whole
    netloc is compared, not the parsed host, so a port or a userinfo that reads as
    the API host and connects elsewhere is not it, and a Location that carries no
    host at all is joined onto `base` first, which keeps a path-only hop on the
    host it came from."""
    parts = urllib.parse.urlsplit(urllib.parse.urljoin(base, url))
    return parts.scheme == 'https' and parts.netloc.lower() == FORGE_API_HOST


def _foreign_redirect(base, code, headers):
    """True when a 3xx reached the caller because its Location leaves the API
    host. The opener follows a same-host hop itself, so a 3xx that surfaces at all
    is one it would not follow, and this reads WHICH refusal off the response's own
    Location: a hop the credential was not carried over is named as such, while a
    3xx carrying no Location at all, and one REF_REDIRECT_HOPS stopped, is not."""
    if not 300 <= code < 400:
        return False
    loc = _header(headers, 'Location') or _header(headers, 'URI')
    return bool(loc) and not _api_host_url(base, loc)


class ApiHostRedirects(urllib.request.HTTPRedirectHandler):
    """A redirect is followed only while it stays on the API host.

    urllib's own handler copies every header but the content ones onto the next
    hop, the Authorization header included, so a 3xx naming another host hands
    that host the credential the question carries. This one builds the next
    request only when the Location is https on FORGE_API_HOST, and returns None
    for every other host and scheme, which leaves the 3xx to the opener's default
    error handler to raise as an HTTPError. Nothing is sent to that host: the
    request for it is never built. At most REF_REDIRECT_HOPS hops, past which
    urllib raises the 3xx the same way.
    """

    max_redirections = REF_REDIRECT_HOPS
    max_repeats = REF_REDIRECT_HOPS

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        if not _api_host_url(req.full_url, newurl):
            return None
        new = urllib.request.HTTPRedirectHandler.redirect_request(
            self, req, fp, code, msg, headers, newurl)
        if new is not None and code != 303:
            # urllib builds the next hop with no method of its own, which turns
            # this HEAD into a GET and pulls a body no caller reads. 303 is the one
            # code that asks for the method to change.
            new.method = req.get_method()
        return new


# THE ONE WAY OUT OF THIS PROCESS for a reachability question, built once because
# a handler holds no per-request state. The chain is spelled out rather than
# urlopen's, whose redirect handler follows a hop to whatever host answers. A
# one-item list, so the self-test can seat a canned transport under the real
# handler and read the handler's own decision.
FORGE_OPENER = [urllib.request.build_opener(ApiHostRedirects())]


def forge_status(owner, repo, remaining=None, clock=time.monotonic, token=None,
                 note=None):
    """Ask the forge whether the credential this question carries is served this
    repository. A HEAD for the repository's own API resource: no body, no
    credentials beyond `token`, and to the host the reference names and to no
    other host. Returns the status code, or None when no attempt got an ANSWER.

    200 and a not-found are answers and return at once. A throttle, a server
    error, a transport error and a timeout are not: each is retried up to
    REF_ATTEMPTS attempts with the wait REF_BACKOFF doubles per attempt, or the
    wait the forge asked for, and None goes back when the attempts run out. The
    caller records such a reference as not queried and asserts nothing about it.

    THE CREDENTIAL GOES TO THE API HOST AND TO NO OTHER HOST. The request is
    opened through `FORGE_OPENER`, whose redirect policy is `ApiHostRedirects`, so
    a 3xx is followed only while its Location is https on FORGE_API_HOST and only
    REF_REDIRECT_HOPS hops deep: a renamed repository answers 301 at the old name
    and the verdict is the 200 or the not-found at the new one. A 3xx naming any
    other host is not followed, nothing reaches that host, and the question counts
    as no answer with the cause 'status <code> foreign redirect'. That one is NOT
    retried: where a host routes this request is settled, and a second attempt
    would read the same Location, where a throttle, a server error and a transport
    error are faults that can clear and are retried.

    `token` lifts the budget the forge prices this question under from 60 an hour
    to the authenticated ceiling. It is sent as a bearer credential and is never
    logged, echoed or passed as an argument to anything. It also changes WHO IS
    ASKING: the Actions job token is scoped to the repository the workflow runs
    in, so for every other repository it is a stranger and a 404 is the not-found
    verdict, while a personal token is not a stranger and reads repositories its
    owner is a member of as served.

    `note`, when given, is called with what each attempt last saw, as
    'status <code>' or 'transport <error kind>'. The caller prints the last of
    them beside a reference it records as not queried, so a stale credential
    (401) reads as one rather than as a bare count.

    `remaining` is what is left of the run's whole time budget. It caps this
    request's own timeout and it decides whether there is room for another
    attempt, so the budget binds the request IN FLIGHT and not only the decision
    to start the next one. The budget is spent as it goes: what each attempt and
    each wait actually took is measured and subtracted before the next attempt is
    priced, because pricing it off the figure handed in would let a request, a
    sleep and one more request together run past the whole run's deadline.
    `clock` is a seam for the self-test."""
    url = ('https' + '://' + FORGE_API_HOST + '/repos/'
           + urllib.parse.quote(owner, safe='') + '/' + urllib.parse.quote(repo, safe=''))
    headers = {'User-Agent': REF_AGENT, 'Accept': '*/*'}
    if token:
        headers['Authorization'] = 'Bearer ' + token
    req = urllib.request.Request(url, method='HEAD', headers=headers)
    started = clock()

    def left():
        if remaining is None:
            return REF_TIMEOUT
        return min(REF_TIMEOUT, max(0.0, remaining - (clock() - started)))

    def say(what):
        if note is not None:
            note(what)

    for attempt in range(REF_ATTEMPTS):
        room = left()
        try:
            with FORGE_OPENER[0].open(req, timeout=max(0.1, room)) as resp:
                return resp.status
        except urllib.error.HTTPError as e:
            foreign = _foreign_redirect(url, e.code, e.headers)
            say('status %d%s' % (e.code, ' foreign redirect' if foreign else ''))
            if foreign:
                # The hop was refused before a request for that host existed, so
                # the credential stayed here and the question has no answer. ONE
                # attempt: a redirect to another host is where the forge routes
                # this request, not a fault that clears, and the next attempt
                # would read the same Location.
                return None
            if not _no_answer(e.code, e.headers):
                return e.code
            wait = _retry_wait(e.headers, attempt)
        except Exception as e:
            # A transport error and a timeout carry no headers and no status at
            # all, which is the plainest case of no answer there is. The TYPE is
            # what the caller prints: it separates a refused connection from a
            # name that does not resolve and from a socket that went quiet.
            say('transport %s' % type(e).__name__)
            wait = REF_BACKOFF * (2 ** attempt)
        if wait is None or attempt + 1 >= REF_ATTEMPTS:
            return None
        # Priced before the sleep, so a budget that cannot pay for the wait plus
        # one more attempt does not spend the wait either, and priced again after
        # it, on what the sleep actually cost: a descheduled process wakes late
        # and a suspended one wakes much later.
        if left() <= wait + 0.1:
            return None
        time.sleep(wait)
        if left() <= 0.1:
            return None
    return None


class NoRedirects(urllib.request.HTTPRedirectHandler):
    """Follows no redirect at all. An attachment question is answered by the
    forge's FIRST response, so the hop to the storage host is never made and the
    file is never downloaded."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


ATTACH_OPENER = [urllib.request.build_opener(NoRedirects())]
# The one host GitHub redirects an attachment to. Seen live, anonymously, for
# videos and png images alike: the first response is 302 with a Location on it.
ATTACH_STORE_HOST = 'github-production-user-asset-6210df' + '.s3.amazonaws.com'
# Cache keys for attachments carry this prefix, which no repository owner can
# be, so an attachment and a repository reference spelled with the same UUID
# never share a verdict.
ATTACH_CACHE = chr(0) + 'attachment'


def _attachment_location_ok(loc):
    """True only for an absolute https URL whose host is exactly
    ATTACH_STORE_HOST, with no userinfo and no port other than 443. Anything
    else, a malformed URL included, is False and never raises."""
    if not loc.lower().startswith('https://'):
        return False
    try:
        parts = urllib.parse.urlsplit(loc)
        if parts.scheme != 'https' or '@' in parts.netloc:
            return False
        if parts.username is not None or parts.password is not None:
            return False
        port = parts.port
        host = parts.hostname
    except ValueError:
        return False
    if port not in (None, 443):
        return False
    return host == ATTACH_STORE_HOST


def attachment_status(uuid, remaining=None, clock=time.monotonic, note=None):
    """Ask the forge whether a stranger is served one attached file. An anonymous
    GET of the attachment URL itself, carrying no credential of any kind (the
    GITHUB_TOKEN the repository question may carry is never read here), with no
    redirect followed and no body read.

    The forge's first response already separates the two verdicts: an attachment
    a stranger can open answers 302 with a Location naming the storage host, and
    one that is missing or closed to a stranger answers 404. So 302 is returned
    as the served answer and 404 or 410 as the not-found one. A 302 with no
    Location, any other 3xx, and every other status that is not a not-found say
    nothing and are returned as they are, which the resolver records as no
    answer. Throttles, server errors, transport errors and timeouts are retried
    on the same terms as the repository question: REF_ATTEMPTS attempts, the
    same waits, inside what is left of the run's time budget."""
    url = ('https' + '://' + FORGE_HOST + '/' + ATTACH_OWNER + '/' + ATTACH_REPO + '/'
           + urllib.parse.quote(uuid, safe=''))
    req = urllib.request.Request(url, method='GET',
                                 headers={'User-Agent': REF_AGENT, 'Accept': '*/*'})
    started = clock()

    def left():
        if remaining is None:
            return REF_TIMEOUT
        return min(REF_TIMEOUT, max(0.0, remaining - (clock() - started)))

    def say(what):
        if note is not None:
            note(what)

    for attempt in range(REF_ATTEMPTS):
        room = left()
        wait = None
        try:
            with ATTACH_OPENER[0].open(req, timeout=max(0.1, room)) as resp:
                # A 2xx is not what the forge answers for an attachment, so it is
                # no verdict either way.
                return resp.status
        except urllib.error.HTTPError as e:
            if e.code == 302:
                if _attachment_location_ok(_header(e.headers, 'Location')):
                    return 302
                # A 302 that does not name the storage host, a sign-in page for
                # one, serves nothing a stranger is known to be able to open.
                say('status 302 unchecked redirect')
                return None
            say('status %d' % e.code)
            if not _no_answer(e.code, e.headers):
                return e.code
            wait = _retry_wait(e.headers, attempt)
        except Exception as e:
            say('transport %s' % type(e).__name__)
            wait = REF_BACKOFF * (2 ** attempt)
        if wait is None or attempt + 1 >= REF_ATTEMPTS:
            return None
        if left() <= wait + 0.1:
            return None
        time.sleep(wait)
        if left() <= 0.1:
            return None
    return None


class RefResolver(object):
    """Is a repository openable by the identity this run asks with? One question
    per distinct repository per run, answered by the forge itself and cached in
    memory, so no list of repositories lives in the tree and none can go stale.
    A job token is a stranger to every repository but the one its workflow runs
    in, which is why CI reads the verdict a stranger gets.

      public      the forge served the repository (200)
      closed      the forge answered 404 or 410: private, renamed away, taken
                  down or never there, and a stranger is given nothing in every
                  one of those cases
      unqueried   no answer came back (a throttle, a server error, a transport
                  error, a timeout, or this run had spent its asking budget).
                  Nothing is asserted about such a reference: see `unqueried`
      unverified  the scanner was told not to ask at all (--offline, every hook)

    `unqueried` maps each unanswered repository to (the `owner/repo` the summary
    prints, why nobody answered), in the order the scan met them, so the caller
    names every one of them and what it last saw rather than a bare count. The
    why is 'status <code>' or 'transport <error kind>' from the last attempt, or
    'budget spent' for a repository no question was put about at all; a stale
    credential answers 401 and reads as such instead of hiding in a count.
    """

    def __init__(self, fetch=None, offline=False, budget=REF_BUDGET, deadline=REF_DEADLINE,
                 clock=time.monotonic, token=None):
        # The default fetch is bound at CALL time, not here, because only it takes
        # a token: an injected fetch is the self-test's canned forge and asks
        # nothing of the network.
        self.fetch = fetch
        self.token = token
        self.offline = offline
        self.budget = budget
        self.deadline = deadline
        self.clock = clock
        self.started = None
        self.cache = {}
        self.unqueried = collections.OrderedDict()
        self.asked = 0
        self.spent = False

    def out_of_budget(self):
        """True once this run has asked enough questions, or spent enough time
        asking them. The clock starts at the FIRST question, so a run that
        resolves nothing is never charged for a scan that took a while."""
        if self.asked >= self.budget:
            return True
        if self.started is None:
            return False
        return self.clock() - self.started >= self.deadline

    def _unqueried(self, key, owner, repo, why):
        """Record one repository nobody got an answer about, under the name the
        summary prints and with what the asking last saw, and cache the verdict so
        the same repository is neither asked about nor counted twice."""
        self.unqueried[key] = (owner + '/' + repo, why)
        self.cache[key] = 'unqueried'
        return 'unqueried'

    def verdict(self, owner, repo):
        key = (owner.lower(), repo.lower())
        if key in self.cache:
            return self.cache[key]
        if self.offline:
            return 'unverified'
        if self.out_of_budget():
            # The run stopped asking of its own accord, which is still nobody
            # answering: a reference the scan never put a question about cannot be
            # cleared or condemned, so it goes in with the throttled ones.
            self.spent = True
            return self._unqueried(key, owner, repo, 'budget spent')
        if self.started is None:
            self.started = self.clock()
        self.asked += 1
        remaining = max(0.0, self.deadline - (self.clock() - self.started))
        # What the asking last saw, for a reference that ends up unqueried. The
        # default probe reports every attempt through `note`; an injected fetch
        # reports nothing, so a status it hands back, or the exception it raised,
        # is what names the cause.
        seen = []
        try:
            code = (forge_status(owner, repo, remaining, token=self.token,
                                 note=seen.append)
                    if self.fetch is None else self.fetch(owner, repo, remaining))
        except Exception as e:
            code = None
            seen.append('transport %s' % type(e).__name__)
        if code == 200:
            verdict = 'public'
        elif code in (404, 410):
            verdict = 'closed'
        else:
            if code is not None:
                why = 'status %d' % code
            else:
                why = seen[-1] if seen else 'no answer'
            return self._unqueried(key, owner, repo, why)
        self.cache[key] = verdict
        return verdict

    def attachment_verdict(self, uuid):
        """The verdict on one attached file, on the same terms as verdict: one
        question per distinct attachment per run, cached, counted against the
        same budget and deadline, 'unverified' under --offline. 302 is served.
        An injected fetch (the self-test's canned forge) is asked under the
        owner 'user-attachments' and the UUID in place of a repository."""
        key = (ATTACH_CACHE, uuid.lower())
        if key in self.cache:
            return self.cache[key]
        if self.offline:
            return 'unverified'
        if self.out_of_budget():
            self.spent = True
            return self._unqueried(key, ATTACH_OWNER, ATTACH_REPO + '/' + uuid, 'budget spent')
        if self.started is None:
            self.started = self.clock()
        self.asked += 1
        remaining = max(0.0, self.deadline - (self.clock() - self.started))
        seen = []
        try:
            code = (attachment_status(uuid, remaining, note=seen.append)
                    if self.fetch is None
                    else self.fetch(ATTACH_OWNER, uuid.lower(), remaining))
        except Exception as e:
            code = None
            seen.append('transport %s' % type(e).__name__)
        if code == 302:
            verdict = 'public'
        elif code in (404, 410):
            verdict = 'closed'
        else:
            if code is not None:
                why = 'status %d' % code
            else:
                why = seen[-1] if seen else 'no answer'
            return self._unqueried(key, ATTACH_OWNER, ATTACH_REPO + '/' + uuid, why)
        self.cache[key] = verdict
        return verdict


class _Span(object):
    """The two offsets take() reads off a match, for a span a regex match does
    not hand back on its own."""

    def __init__(self, start, end):
        self._start, self._end = start, end

    def start(self):
        return self._start

    def end(self):
        return self._end


class RefScan(object):
    """The reference pass over one line. Finds the shapes, resolves each to a
    repository or a tracker host, asks the resolver, and yields (class, token).
    The token is the reference stripped to what a reader needs to find it on the
    line: an owner and a repository, or a tracker host. Never a full link."""

    def __init__(self, resolver, self_owner=None, self_repo=None, tracker_hosts=(),
                 require=False):
        self.res = resolver
        self.self_owner = (self_owner or '').lower()
        self.self_repo = (self_repo or '').lower()
        self.hosts = tuple(TRACKER_HOSTS) + tuple(h for h in tracker_hosts if h)
        self.tracker_rx = tracker_rx(self.hosts)
        self.require = require

    def matches(self, text):
        """EVERY occurrence as (start, end, class id) over `text`, for masking a
        reference that sits inside a file or directory NAME. The span covers the
        whole matched reference, so nothing of a closed slug survives in a
        printed location. Deliberately not deduplicated: one finding per token is
        right for a report, and wrong for masking, because a name that carries
        the same slug twice would have kept the second copy in clear.

        A reference the forge did not answer about carries REF_NOANSWER, which is
        not a class and never prints: its span is labelled with the reference class
        here, so a masked location reads the same whether the forge answered or
        not, and `findings` drops it so no row does."""
        return [(s, e, REF_UNVERIFIED if cid == REF_NOANSWER else cid)
                for cid, _, s, e in self._scan(text, dedupe=False)]

    def _attachment(self, line, m):
        """(end, uuid) when the forge link matched at m is exactly an attachment
        URL, else None. The link match ends inside 'assets', so the rest of the
        URL is read off the line from the match start."""
        a = ATTACH_RX.match(line, m.start())
        if a is None or a.end() < m.end():
            return None
        return a.end(), a.group(1)

    def _attachment_ref(self, uuid):
        verdict = self.res.attachment_verdict(uuid)
        if verdict == 'public':
            return None
        token = ATTACH_OWNER + '/' + ATTACH_REPO + '/' + uuid
        if verdict == 'unqueried':
            return (REF_NOANSWER, token)
        return (REF_DEFECT if verdict == 'closed' else REF_UNVERIFIED, token)

    def _repo(self, owner, repo):
        """(class, token) for one resolved repository, or None when the forge
        served it to this run, when it is the repository being scanned, or when
        the first segment is a forge word and names no owner at all."""
        if repo.lower().endswith('.git'):
            repo = repo[:-4]
        if not owner or not repo or owner.lower() in FORGE_RESERVED:
            return None
        if (owner.lower(), repo.lower()) == (self.self_owner, self.self_repo):
            return None
        verdict = self.res.verdict(owner, repo)
        if verdict == 'public':
            return None
        if verdict == 'unqueried':
            return (REF_NOANSWER, owner + '/' + repo)
        return (REF_DEFECT if verdict == 'closed' else REF_UNVERIFIED, owner + '/' + repo)

    def findings(self, line):
        """Every finding on one line as (class id, token), in order, one per
        distinct token. A reference nobody got an answer about is not among them:
        the resolver holds it for the NON-RUN summary, and a tool failure that
        printed a row here is the defect this split exists to stop."""
        return [(cid, token) for cid, token, _, _ in self._scan(line)
                if cid != REF_NOANSWER]

    def _scan(self, line, dedupe=True):
        out, seen = [], set()

        def take(cid, token, m):
            if dedupe and token.lower() in seen:
                return
            seen.add(token.lower())
            out.append((cid, token, m.start(), m.end()))

        for m in self.tracker_rx.finditer(line):
            take(REF_DEFECT, m.group(1), m)
        for m in REF_LINK_RX.finditer(line):
            att = self._attachment(line, m)
            if att is not None:
                got = self._attachment_ref(att[1])
                if got:
                    end = att[0]
                    take(got[0], got[1], _Span(m.start(), end))
                continue
            got = self._repo(m.group(1), m.group(2))
            if got:
                take(got[0], got[1], m)
        for m in REF_SLUG_RX.finditer(line):
            got = self._repo(m.group(1), m.group(2))
            if got:
                take(got[0], m.group(0), m)
        for m in REF_BARE_RX.finditer(line):
            # The forge reads a bare shorthand in the owner's own namespace, so
            # that is where it is resolved. With no owner known (no remote, no
            # forge environment) the reference cannot be resolved at all, which
            # is unverified, never clean.
            repo = m.group(1)
            if repo.lower() == self.self_repo:
                continue
            if not self.self_owner:
                take(REF_UNVERIFIED, m.group(0), m)
                continue
            got = self._repo(self.self_owner, repo)
            if got:
                take(got[0], m.group(0), m)
        return out


def self_slug(args, env, git):
    """The repository being scanned, as (owner, repo): the flag, then the forge's
    own environment, then the origin remote. (None, None) when nothing says, in
    which case a bare shorthand resolves to nothing and reads unverified."""
    raw = (getattr(args, 'self_repo', None) or env.get('GITHUB_REPOSITORY', '') or '').strip()
    if not raw and git is not None:
        try:
            raw = git.run(['remote', 'get-url', 'origin'],
                          ok_codes=(0, 1, 2, 128)).decode('utf-8', 'replace').strip()
        except NoRun:
            raw = ''
    m = REF_SELF_RX.search(raw)
    if m:
        return m.group(1), m.group(2)
    m = re.fullmatch(r'([A-Za-z0-9._-]+)/([A-Za-z0-9._-]+)', raw)
    if m:
        return m.group(1), m.group(2)
    return None, None


# ---------------------------------------------------------------------------
# Private patterns.
# ---------------------------------------------------------------------------
class PrivatePattern(object):
    __slots__ = ('index', 'tag', 'rx', 'anchor', 'host')

    def __init__(self, index, tag, rx, anchor, host=None):
        self.index, self.tag, self.rx, self.anchor = index, tag, rx, anchor
        # Set only by a `tracker-host:` key: the reference class needs the host
        # to judge a link to it. It is never printed.
        self.host = host

    def label(self):
        return 'private#%d%s' % (self.index, ('@' + self.tag) if self.tag else '')

    def allow_class(self):
        return ('private@' + self.tag) if self.tag else None


def _expand_word(lit):
    """word:<literal> to (regex source, anchor). Separator tolerant at letter/digit seams."""
    if re.fullmatch(r'[0-9.]+', lit):
        return NB_L + re.escape(lit) + NB_R, lit.lower()
    tokens = re.findall(r'[A-Za-z]+|[0-9]+|[-_. ]+|.', lit, re.S)
    parts, runs, prev = [], [], None
    for tok in tokens:
        if re.fullmatch(r'[-_. ]+', tok):
            kind = 'sep'
            if prev != 'sep':
                parts.append('[-_. ]?')
        elif tok.isalpha() and tok.isascii():
            kind = 'alpha'
            if prev == 'digit':
                parts.append('[-_. ]?')
            parts.append(re.escape(tok))
            runs.append(tok)
        elif tok.isdigit():
            kind = 'digit'
            if prev == 'alpha':
                parts.append('[-_. ]?')
            parts.append(re.escape(tok))
            runs.append(tok)
        else:
            kind = 'other'
            parts.append(re.escape(tok))
        prev = kind
    if not runs:
        return None, None
    anchor = max(runs, key=len).lower()
    return r'(?<![A-Za-z0-9])' + ''.join(parts) + r'(?![A-Za-z0-9])', anchor


INLINE_COMMENT_RX = re.compile(r'\s+#(?:\s|$).*')
TRAILING_TAG_RX = re.compile(r'\s+@(\S+)$')
PREFIX_RX = re.compile(r'(word|text):', re.I)
GLUED_TAG_RX = re.compile(r'@(?:' + '|'.join(t for t in TAGS if t not in WORD_TAGS) + r')$',
                          re.I)
# The two KEYS. A key is an entry like any other: it counts in the index, it
# compiles to a pattern that is HARD in every mode, and its value never prints.
# `tracker-host:` additionally tells the reference class that a link to that
# host is a defect, the way a host in `TRACKER_HOSTS` already is. `repo-slug:`
# is the one shape the generic reference class cannot see: a repository named
# by a single word, with no separator and no link around it, reading as prose.
KEYS = {'tracker-host': 'host', 'repo-slug': 'slug'}
KEY_PREFIX_RX = re.compile(r'(?:' + '|'.join(KEYS) + r'):', re.I)
KEY_RX = re.compile(r'(' + '|'.join(KEYS) + r'):(\S+)$')
ACCEPTED_FORMS = ('accepted forms: a blank line; a line starting with #; word:<literal>, '
                  'text:<literal>, <key>:<value> (%s, no tag) or <regex>, then optionally '
                  'whitespace and @<tag> (%s), then optionally whitespace, # and a comment; '
                  'LF line endings'
                  % (' '.join(k + ':' for k in sorted(KEYS)), ' '.join('@' + t for t in TAGS)))


def _entry_fault(body):
    """Why `body` (the comment and the trailing tag already cut) is not an entry,
    or None. Every shape here used to LOAD as a pattern that could never match:
    the word: expander made the stray `@`, `#` or word a required literal, so the
    tier counted as LOADED(n) while the entry was dead. The reasons name no text."""
    if any(ord(ch) < 0x20 or ch == '\x7f' for ch in body):
        return 'a control character (a tab, say) inside the entry'
    if re.search(r'\s//', body):
        return 'a comment starts with #, not //'
    if re.search(r'\s#', body):
        return 'a comment needs a space after the #'
    if re.search(r'\s@', body):
        return 'the tag must be the last thing on the line, and there is one tag'
    if GLUED_TAG_RX.search(body):
        return 'the tag needs whitespace before it'
    tokens = body.split()
    if len(tokens) > 1 and tokens[-1].lower() in TAGS and tokens[-1].lower() not in WORD_TAGS:
        return 'a tag starts with @'
    m = PREFIX_RX.match(body)
    if m and m.group(1) not in ('word', 'text'):
        return 'the prefix is lowercase, word: or text:'
    if m:
        rest = body[5:]
        if not rest:
            return 'nothing after the prefix'
        if rest[0].isspace():
            return 'no whitespace after the prefix'
        if m.group(1) == 'word' and ('@' in rest or '#' in rest):
            return 'a word: literal cannot contain @ or #'
    return None


def parse_private(text):
    """Parse private entries. Raises NoRun naming the INDEX, the LIST LINE and the
    accepted forms, never the entry.

    The grammar is strict: a line is blank, a comment (`#` first), or exactly one
    entry, `word:<literal>`, `text:<literal>` or `<regex>`, then optionally
    whitespace and `@<tag>` from the vocabulary, then optionally whitespace, `#`
    and a comment. A byte order mark is dropped. Anything else refuses the load:
    a tolerant parser turned every ordinary misspelling into an entry that
    loaded, counted as LOADED and matched nothing."""
    out = []
    index = 0
    for lineno, raw in enumerate(text.lstrip('\ufeff').split('\n'), 1):
        line = raw.strip().lstrip('\ufeff')
        if not line or line.startswith('#'):
            continue
        index += 1
        if '\r' in raw:
            raise NoRun('private pattern #%d is malformed (a carriage return; Windows line '
                        'endings); list line %d; %s' % (index, lineno, ACCEPTED_FORMS))
        line = INLINE_COMMENT_RX.sub('', line).rstrip()
        is_key = KEY_PREFIX_RX.match(line) is not None
        tag = None
        m = TRAILING_TAG_RX.search(line)
        if m:
            if m.group(1).lower() not in TAGS:
                raise NoRun('private pattern #%d ends in a tag outside the vocabulary (%s); '
                            'list line %d' % (index, ' '.join('@' + t for t in TAGS), lineno))
            tag = m.group(1).lower()
            line = line[:m.start()].rstrip()
        if is_key:
            if tag is not None:
                raise NoRun('private pattern #%d is malformed (a key line carries its own '
                            'category and takes no tag); list line %d; %s'
                            % (index, lineno, ACCEPTED_FORMS))
            km = KEY_RX.match(line)
            src, anchor = _expand_word(km.group(2)) if km else (None, None)
            if src is None:
                raise NoRun('private pattern #%d is malformed (a key is <key>:<value>, the '
                            'key lowercase, no whitespace, and a value that carries a letter '
                            'or a digit); list line %d; %s'
                            % (index, lineno, ACCEPTED_FORMS))
            key, value = km.group(1).lower(), km.group(2)
            out.append(PrivatePattern(index, KEYS[key], re.compile(src, re.I), anchor,
                                      host=value.lower() if key == 'tracker-host' else None))
            continue
        fault = _entry_fault(line)
        if fault:
            raise NoRun('private pattern #%d is malformed (%s); list line %d; %s'
                        % (index, fault, lineno, ACCEPTED_FORMS))
        try:
            if line.startswith('word:'):
                src, anchor = _expand_word(line[5:])
                if src is None:
                    raise re.error('empty word')
                rx = re.compile(src, re.I)
            elif line.startswith('text:'):
                lit = line[5:]
                rx, anchor = re.compile(re.escape(lit), re.I), lit.lower()
            else:
                if '[[:' in line:
                    raise re.error('POSIX class')
                rx, anchor = re.compile(line, re.I | re.M), None
                if rx.search('') is not None:
                    raise re.error('matches empty')
        except (re.error, OverflowError, RecursionError):
            raise NoRun('private pattern #%d does not compile; list line %d' % (index, lineno))
        out.append(PrivatePattern(index, tag, rx, anchor))
    return out


def load_private(env, home):
    """Returns (patterns, kind, warnings). First source that yields a pattern wins."""
    warnings = []
    text = env.get('LEAK_PATTERNS', '')
    if text.strip():
        pats = parse_private(text)
        if pats:
            return pats, 'env', warnings
    candidates = []
    if env.get('LEAK_PATTERNS_FILE'):
        candidates.append((env['LEAK_PATTERNS_FILE'], 'file-env'))
    if home:
        candidates.append((os.path.join(home, '.config', 'cerulion', 'leak-patterns.txt'),
                           'default-file'))
    for path, kind in candidates:
        try:
            st = os.stat(path)
            with open(path, 'r', encoding='utf-8') as fh:
                body = fh.read()
        except OSError:
            if kind == 'file-env':
                raise NoRun('the private pattern file named by the environment is unreadable')
            continue
        except UnicodeDecodeError:
            raise NoRun('the private pattern file (%s) is not UTF-8' % kind)
        if stat.S_IMODE(st.st_mode) & 0o077:
            warnings.append('private pattern file (%s) is readable by others; chmod 600 it'
                            % kind)
        pats = parse_private(body)
        if pats:
            return pats, kind, warnings
    return [], None, warnings


class PrivateSet(object):
    def __init__(self, patterns):
        self.patterns = list(patterns)
        self.fast = [p for p in self.patterns if p.anchor]
        self.slow = [p for p in self.patterns if not p.anchor]
        # The hosts the `tracker-host:` keys named, for the reference class. The
        # values are never printed; only the judgement they produce is.
        self.tracker_hosts = tuple(p.host for p in self.patterns if p.host)
        self.combined = None
        if self.slow:
            try:
                self.combined = re.compile(
                    '|'.join('(?:%s)' % p.rx.pattern for p in self.slow), re.I | re.M)
            except re.error:
                self.combined = None

    def __len__(self):
        return len(self.patterns)

    def touches(self, text):
        """True when any private pattern matches `text` in ANY view of it."""
        for v in text_views(text):
            if any(p.rx.search(v) for p in self.patterns):
                return True
        return False

    def _view_touch(self, text):
        """The first pattern that matches a NORMALISED view of `text` (not the raw
        text): such a match has no span in the raw text, so the whole of `text`
        is withheld rather than a guessed part of it."""
        for v in text_views(text)[1:]:
            for p in self.patterns:
                if p.rx.search(v):
                    return p
        return None

    def mask(self, text):
        """`text` with every private match replaced by the pattern's label. Spans
        come from EVERY pattern on the raw text and are merged before anything is
        replaced, so the order of the entries cannot leave the tail of a longer
        entry in clear; a match found only in a normalised view withholds the
        whole string."""
        label = self.view_label(text)
        if label is not None:
            return label
        return mask_spans(text, self._spans(text))

    def view_label(self, text):
        """The label that stands for the WHOLE of `text` when a pattern matches only
        a normalised view of it (such a match has no span in the raw text), else
        None."""
        p = self._view_touch(text)
        return None if p is None else '<%s>' % p.label()

    def path_spans(self, path):
        """Every private match in `path` as (start, end, label): the spans on the raw
        text, plus each whole component a normalised view of which matches, so a
        match found only in a view withholds that component and keeps the rest of
        the location."""
        spans = self._spans(path)
        pos = 0
        for comp in path.split('/'):
            if comp:
                label = self.view_label(comp)
                if label is not None:
                    spans.append((pos, pos + len(comp), label))
            pos += len(comp) + 1
        return spans

    def mask_path(self, path):
        """A path masked per component; a match found only in a view of the whole
        path (and of no one component) withholds the whole location."""
        spans = self.path_spans(path)
        if not spans:
            return self.view_label(path) or path
        return mask_spans(path, spans)

    def _spans(self, text):
        spans = []
        for p in self.patterns:
            for m in p.rx.finditer(text):
                if m.end() > m.start():
                    spans.append((m.start(), m.end(), '<%s>' % p.label()))
        return spans


def merge_spans(spans):
    """(start, end, tag) spans sorted and merged where they touch or overlap. The
    tag of the leftmost survives; where two start together the longer wins, then
    the one added first (a private label ahead of a generic one)."""
    out = []
    for start, end, tag in sorted(spans, key=lambda t: (t[0], -t[1])):
        if out and start <= out[-1][1]:
            out[-1][1] = max(out[-1][1], end)
        else:
            out.append([start, end, tag])
    return out


def mask_spans(text, spans):
    """`text` with every (start, end, label) span replaced by its label. Spans are
    merged before anything is replaced, so the order of the entries cannot leave
    the tail of a longer one in clear."""
    if not spans:
        return text
    out = []
    pos = 0
    for start, end, label in merge_spans(spans):
        out.append(text[pos:start])
        out.append(label)
        pos = end
    out.append(text[pos:])
    return ''.join(out)


# The generic twin of the private path masker: wherever an identity-bearing
# VALUE prints as a masked shape, a value inside a file or directory NAME prints
# as <class:shape> in its place. The location beside a masked value must not
# carry that value, and a CI log keeps the location after the branch is scrubbed.
def identity_label(cid, text):
    return '<%s:%s>' % (cid, shape_of(text))


def identity_spans(classes, text, refs=None):
    """Every identity-bearing generic match in `text` as (start, end, class id): the
    classes, regexes and filters the name scan runs, over the same text. Two
    adjacent matches can share their boundary character (two home paths share
    a slash), so the search resumes ON the last character of a match, not after
    it; a sub-match found that way sits inside the match before it and merges.
    `refs` adds the reference classes, which have no regex in the class table and
    whose text is a slug the tier may not know."""
    spans = list(refs.matches(text)) if refs is not None else []
    low = text.lower()
    for c in classes:
        if c.id not in IDENTITY_CLASSES or not any(a in low for a in c.anchors):
            continue
        pos = 0
        while pos <= len(text):
            m = c.rx.search(text, pos)
            if m is None:
                break
            if m.end() > m.start() and (c.flt is None or c.flt(m, text)):
                spans.append((m.start(), m.end(), c.id))
            pos = max(m.end() - 1, m.start() + 1)
    return spans


def identity_path_spans(classes, path, refs=None):
    """Returns (spans, withheld). `spans` are the (start, end, label) triples to mask
    in `path`: every match on the raw path, plus each whole component a normalised
    view of which matches (such a match has no span in the raw text), as
    `PrivateSet.path_spans` does for the tier. `withheld` is a label for the WHOLE
    path when a normalised view of the path holds more matches of some class than
    the raw spans and the components account for (a home path whose separators
    are encoded, so no one component holds it), else None."""
    raw = identity_spans(classes, path, refs)
    spans = [(s, e, identity_label(cid, path[s:e])) for s, e, cid in merge_spans(raw)]
    seen = collections.Counter(cid for _, _, cid in raw)
    pos = 0
    for comp in path.split('/'):
        if comp:
            for v in text_views(comp)[1:]:
                found = identity_spans(classes, v, refs)
                if found:
                    spans.append((pos, pos + len(comp), identity_label(found[0][2], comp)))
                    seen.update(cid for _, _, cid in found)
                    break
        pos += len(comp) + 1
    for v in text_views(path)[1:]:
        extra = collections.Counter(
            cid for _, _, cid in identity_spans(classes, v, refs)) - seen
        if extra:
            return spans, identity_label(sorted(extra)[0], path)
    return spans, None


# ---------------------------------------------------------------------------
# Allowlist and pragma.
# ---------------------------------------------------------------------------
def glob_to_rx(glob):
    out, i = [], 0
    while i < len(glob):
        if glob.startswith('**/', i):
            out.append('(?:.*/)?')
            i += 3
        elif glob.startswith('**', i):
            out.append('.*')
            i += 2
        elif glob[i] == '*':
            out.append('[^/]*')
            i += 1
        elif glob[i] == '?':
            out.append('[^/]')
            i += 1
        else:
            out.append(re.escape(glob[i]))
            i += 1
    return re.compile(''.join(out) + r'\Z')


class AllowEntry(object):
    __slots__ = ('glob', 'rx', 'cls', 'reason', 'lineno', 'matched_files', 'suppressed')

    def __init__(self, glob, cls, reason, lineno):
        self.glob, self.rx, self.cls, self.reason, self.lineno = (
            glob, glob_to_rx(glob), cls, reason, lineno)
        self.matched_files = 0
        self.suppressed = 0


def parse_allow(text, class_ids, hard_ids):
    """Parse `glob | class | reason` lines. Raises Usage on a malformed entry."""
    entries = []
    for lineno, raw in enumerate(text.split('\n'), 1):
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        fields = [f.strip() for f in line.split('|')]
        if len(fields) != 3:
            raise Usage('allowlist line %d: want exactly `glob | class | reason`' % lineno)
        glob, cls, reason = fields
        if cls.startswith('private'):
            if not (cls.startswith('private@') and cls[8:] in TAGS):
                raise Usage('allowlist line %d: a private waiver must name a category '
                            '(private@<tag>); a bare private waiver is refused' % lineno)
            if cls == 'private@never':
                raise Usage('allowlist line %d: a never entry stands down nowhere, so no '
                            'waiver can name it' % lineno)
        elif cls not in class_ids:
            raise Usage('allowlist line %d: unknown class %s' % (lineno, cls))
        if len(reason) < 12:
            raise Usage('allowlist line %d: the reason must be at least 12 characters' % lineno)
        if not glob:
            raise Usage('allowlist line %d: empty glob' % lineno)
        if glob.strip('*/') == '' and (cls in hard_ids or cls.startswith('private')):
            raise Usage('allowlist line %d: a match-everything glob is refused' % lineno)
        entries.append(AllowEntry(glob, cls, reason, lineno))
    return entries


# ---------------------------------------------------------------------------
# Report and output contract.
# ---------------------------------------------------------------------------
class Hit(object):
    __slots__ = ('cls', 'sev', 'path', 'line', 'text', 'where', 'private', 'ctx')

    def __init__(self, cls, sev, path, line, text, where, private, ctx=None):
        self.cls, self.sev, self.path, self.line = cls, sev, path, line
        self.text, self.where, self.private, self.ctx = text, where, private, ctx


class Stats(object):
    def __init__(self):
        self.files = self.text = self.binary = self.symlink = 0
        self.units = self.json_leaves = self.json_unparsed = 0
        self.oversize = self.skipped = self.pragmas = self.pragmas_refused = 0
        self.commits = self.media = 0
        # Co-author trailer lines let through: on record, no HARD finding left.
        self.coauthors_passed = 0


def gh_escape(s, prop=False):
    s = s.replace('%', '%25').replace('\r', '%0D').replace('\n', '%0A')
    if prop:
        s = s.replace(':', '%3A').replace(',', '%2C')
    return s


class Scanner(object):
    """One scan. The sweep and the self-test both go through this class."""

    def __init__(self, mode, classes, private, allow, out, fmt='text', hard=(), quiet=False,
                 refs=None, skip_code=False, conversation=False):
        self.mode = mode
        # A conversation surface: someone else's issue or comment. See
        # CONVERSATION_HARD for what may be hard there and why.
        self.conversation = conversation
        # Conversation surfaces only: a fenced block or an inline code span is
        # blanked before any class reads the unit. See blank_code.
        self.skip_code = skip_code
        self.classes = classes
        self.private = private
        self.refs = refs
        self.allow = allow
        self.out = out
        self.fmt = fmt
        self.hard = set(hard)
        self.quiet = quiet
        self.hits = []
        self.seen = set()
        self.stats = Stats()
        self.suppressed = 0
        self.all_paths = []
        self.media_kinds = None
        self.sevmode = 'tree' if mode == 'media' else mode
        self.listed = False
        # Every (path, line) a private pattern touched, recorded BEFORE the
        # allowlist and the duplicate check: a generic hit on such a line prints
        # no matched text whatever else happened to the private hit.
        self.private_lines = set()

    # -- recording ---------------------------------------------------------
    def _allowed(self, path, allow_cls):
        if not allow_cls:
            return False
        ok = False
        for e in self.allow:
            if e.cls == allow_cls and e.rx.match(path):
                e.suppressed += 1
                ok = True
        return ok

    def _pragma(self, raw_line, cid):
        m = PRAGMA_RX.search(raw_line)
        if not m or self.mode == 'messages':
            return False
        if m.group(1) != cid and {m.group(1), cid} != REF_PAIR:
            return False
        if cid.startswith('private') or len(m.group(2).strip()) < 12:
            self.stats.pragmas_refused += 1
            return False
        self.stats.pragmas += 1
        return True

    def add(self, cid, sev, path, line, text, where='', private=None, raw_line='',
            ctx=None):
        if (self.conversation and sev == 'HARD' and private is None
                and cid not in CONVERSATION_HARD):
            sev = 'REPORT'
        if cid in self.hard:
            sev = 'HARD'
        if private is not None:
            self.private_lines.add((path, line))
        key = (cid, path, line, where)
        if key in self.seen:
            return
        self.seen.add(key)
        if self._allowed(path, private.allow_class() if private is not None else cid):
            self.suppressed += 1
            return
        if raw_line and self._pragma(raw_line, cid):
            return
        self.hits.append(Hit(cid, sev, path, line, text, where, private, ctx))

    # -- the one line scanner -------------------------------------------------
    def scan_unit(self, path, text, line_base=1, where='', sevpath=None, deep=True,
                  skip_private_tags=(), coauthors=None):
        """Scan one multi-line unit. Line numbers are line_base + index.

        `coauthors` maps a 0-based line index to the span of the name in a
        co-author trailer that names an identity on record (see
        coauthors_on_record). On that line, in the RAW view only, the trailer
        class does not fire and a private pattern tagged @person judges the line
        with the name blanked, the rule an author name already gets; every other
        class and pattern reads the whole line. A derived view of the line that
        differs from the raw one gets no exemption at all."""
        sevpath = sevpath if sevpath is not None else path
        raw_lines = None
        self.stats.units += text.count('\n') + 1
        views = text_views(text) if deep else [text]
        for vi, v in enumerate(views):
            ex = coauthors if (coauthors and vi == 0) else None
            low = v.lower()
            starts = None
            lines = None
            for c in self.classes:
                sev = c.sev(self.sevmode, sevpath)
                if sev is None:
                    continue
                cand = None
                for a in c.anchors:
                    i = low.find(a)
                    while i != -1:
                        if starts is None:
                            starts = _line_starts(low)
                        li = bisect.bisect_right(starts, i) - 1
                        if cand is None:
                            cand = set()
                        cand.add(li)
                        if li + 1 >= len(starts):
                            break
                        i = low.find(a, starts[li + 1])
                if not cand:
                    continue
                if lines is None:
                    lines = v.split('\n')
                for li in sorted(cand):
                    if ex and li in ex and c.id == 'attribution-trailer':
                        continue
                    line = lines[li]
                    for m in c.rx.finditer(line):
                        if c.flt is not None and not c.flt(m, line):
                            continue
                        if raw_lines is None:
                            raw_lines = text.split('\n')
                        raw_line = raw_lines[li] if li < len(raw_lines) else ''
                        self.add(c.id, sev, path, line_base + li, m.group(0), where,
                                 raw_line=raw_line, ctx=(raw_line, line))
                        break
            if self.refs is not None:
                cand = None
                # The code-span exemption belongs to the REFERENCE classes and to
                # nothing else. A hostname, a slug or an address in backticks is
                # as visible to a reader as one in prose, so every other class,
                # and above all the private tier, reads the body whole; only this
                # pass reads it with code blanked. blank_code keeps every offset,
                # so the line numbers below are the ones in the real text.
                rv = blank_code(v) if self.skip_code else v
                rlow = rv.lower() if self.skip_code else low
                rlines = None
                for a in ('#', '://'):
                    i = rlow.find(a)
                    while i != -1:
                        if starts is None:
                            starts = _line_starts(low)
                        li = bisect.bisect_right(starts, i) - 1
                        if cand is None:
                            cand = set()
                        cand.add(li)
                        if li + 1 >= len(starts):
                            break
                        i = rlow.find(a, starts[li + 1])
                if cand:
                    if lines is None:
                        lines = v.split('\n')
                    rlines = rv.split('\n') if self.skip_code else lines
                    for li in sorted(cand):
                        line = rlines[li]
                        for cid, token in self.refs.findings(line):
                            sev = 'HARD' if (cid == REF_DEFECT or self.refs.require) \
                                else 'REPORT'
                            if raw_lines is None:
                                raw_lines = text.split('\n')
                            raw_line = raw_lines[li] if li < len(raw_lines) else ''
                            self.add(cid, sev, path, line_base + li, token, where,
                                     raw_line=raw_line, ctx=(raw_line, line))
            if self.private is None:
                continue
            for p in self.private.fast:
                if p.tag in skip_private_tags:
                    continue
                i = low.find(p.anchor)
                while i != -1:
                    if starts is None:
                        starts = _line_starts(low)
                    if lines is None:
                        lines = v.split('\n')
                    li = bisect.bisect_right(starts, i) - 1
                    if p.rx.search(_judged(lines[li], li, p, ex)):
                        if raw_lines is None:
                            raw_lines = text.split('\n')
                        self.add(p.label(), 'HARD', path, line_base + li, '', where, private=p,
                                 raw_line=raw_lines[li] if li < len(raw_lines) else '')
                    if li + 1 >= len(starts):
                        break
                    i = low.find(p.anchor, starts[li + 1])
            if self.private.slow:
                self._scan_slow(path, v, text, line_base, where, skip_private_tags, ex)

    def _scan_slow(self, path, v, text, line_base, where, skip_private_tags=(), ex=None):
        ps = self.private
        starts = None
        lines = None
        raw_lines = None

        def record(p, li):
            nonlocal raw_lines
            if raw_lines is None:
                raw_lines = text.split('\n')
            self.add(p.label(), 'HARD', path, line_base + li, '', where, private=p,
                     raw_line=raw_lines[li] if li < len(raw_lines) else '')

        if ps.combined is not None and not skip_private_tags:
            done = set()
            for m in ps.combined.finditer(v):
                if starts is None:
                    starts = _line_starts(v)
                    lines = v.split('\n')
                li = bisect.bisect_right(starts, m.start()) - 1
                if li in done:
                    continue
                done.add(li)
                for p in ps.slow:
                    if p.rx.search(_judged(lines[li], li, p, ex)):
                        record(p, li)
            return
        for p in ps.slow:
            if p.tag in skip_private_tags:
                continue
            for m in p.rx.finditer(v):
                if starts is None:
                    starts = _line_starts(v)
                li = bisect.bisect_right(starts, m.start()) - 1
                if ex and li in ex and p.tag == 'person':
                    if lines is None:
                        lines = v.split('\n')
                    if not p.rx.search(_judged(lines[li], li, p, ex)):
                        continue
                record(p, li)

    # -- output ----------------------------------------------------------------
    def redact(self, text):
        return self.private.mask(text) if self.private is not None else text

    def redact_path(self, path):
        """A location as it may be PRINTED. A private match is replaced by its label,
        and wherever a generic identity-bearing VALUE prints as a masked shape
        (`masks_values`) such a value inside the path is masked the same way, so
        the location beside a masked value cannot carry it through a file or
        directory name. Both span sets come from the RAW path and are merged
        before anything is replaced: replacing the private match first can break
        the generic shape around it (a login before a private host) and leave the
        rest in clear. A match found only in a normalised view of one component
        withholds that component; one found only in a view of the whole path
        withholds the whole location."""
        spans = []
        if self.private is not None:
            spans += self.private.path_spans(path)
        if self.masks_values():
            generic, withheld = identity_path_spans(self.classes, path, self.refs)
            if withheld is not None:
                return withheld
            spans += generic
        if spans:
            return mask_spans(path, spans)
        if self.private is not None:
            return self.private.view_label(path) or path
        return path

    def masks_values(self):
        """True when an identity-bearing generic hit prints a masked shape instead
        of its value: no private tier is loaded (the main workflow's lint step,
        a fork pull request), or the output is a CI log (github format)."""
        return self.private is None or self.fmt == 'github'

    def _private_touches(self, h):
        """True when a private pattern touched the line a generic hit sits on, in
        any view of it. Decided on the LINE, never on the extracted match: a
        private name can sit half inside the match, be split by an escape the
        generic class ignored, or be shadowed by a shorter entry."""
        if self.private is None:
            return False
        if (h.path, h.line) in self.private_lines:
            return True
        if h.ctx is None:
            return False
        raw_line, view_line = h.ctx
        return self.private.touches(raw_line) or self.private.touches(view_line)

    def emit_hits(self):
        hard = [h for h in self.hits if h.sev == 'HARD']
        report = [h for h in self.hits if h.sev != 'HARD']
        for h in hard:
            self.out(self._format(h))
        if not self.quiet:
            for h in report[:MAX_REPORT_LINES]:
                self.out(self._format(h))
            if len(report) > MAX_REPORT_LINES:
                self.out('REPORT ... %d more report-only line(s) not shown'
                         % (len(report) - MAX_REPORT_LINES))
        return len(hard), len(report)

    def _format(self, h):
        path = self.redact_path(h.path)
        path_masked = path != h.path
        loc = '%s:%d' % (clean(path), h.line)
        word = 'HIT' if h.sev == 'HARD' else 'REPORT'
        gh = self.fmt == 'github' and h.sev == 'HARD'
        if h.private is not None:
            tail = (' [%s]' % h.where) if h.where in ('name', 'binary', 'symlink', 'metadata',
                                                      'json', 'nested') else ''
            if gh:
                return self._gh_error(h, path_masked, loc, 'private pattern #%d'
                                      % h.private.index, tail if path_masked else '')
            return '%s %s %s%s' % (word, h.cls, loc, tail)
        masked = h.cls in IDENTITY_CLASSES and self.masks_values()
        if self._private_touches(h):
            text = WITHHELD
        elif masked:
            text = mask_shape(h.text)
        else:
            text = clean(self.redact(h.text))[:80]
        where = h.where
        if self.masks_values() and where.startswith('json '):
            # An unlocated JSON leaf's key path can itself be a name, so the
            # context decides whether it prints, not the class of the hit that
            # happened to land on the leaf.
            where = 'json'
        tail = (' [%s]' % clean(self.redact(where))) if where else ''
        if gh:
            return self._gh_error(h, path_masked, loc, h.cls, ': %s%s' % (text, tail))
        return '%s %s %s: %s%s' % (word, h.cls, loc, text, tail)

    def _gh_error(self, h, path_masked, loc, head, rest):
        """One workflow error command. The forge anchors the file property to the
        file, so the property carries the path VERBATIM (escaped), and only when
        nothing in it had to be masked: a masked location names no file and rides
        the message instead, so the log still says where without saying what."""
        if path_masked:
            return '::error ::' + gh_escape('%s %s%s' % (head, loc, rest))
        return '::error file=%s,line=%d::%s' % (gh_escape(h.path, True), max(h.line, 1),
                                                 gh_escape(head + rest))


def _safe_chr(code):
    return ' ' if code < 0x20 or 0xD800 <= code <= 0xDFFF else chr(code)


def _judged(line, li, p, ex):
    """The text private pattern `p` judges on line `li`: the line itself, except
    that a pattern tagged @person reads a co-author trailer on record with the
    name blanked (the span `ex` holds for that line), so the name is exempt from
    exactly the patterns an author name is exempt from and nothing else is."""
    if not ex or li not in ex or p.tag != 'person':
        return line
    start, end = ex[li]
    return line[:start] + ' ' * (end - start) + line[end:]


def _line_starts(text):
    starts = [0]
    i = text.find('\n')
    while i != -1:
        starts.append(i + 1)
        i = text.find('\n', i + 1)
    return starts


# ---------------------------------------------------------------------------
# Git access. Every return code is read; a failure is NoRun, never a zero.
# ---------------------------------------------------------------------------
class Git(object):
    def __init__(self, root, env):
        self.root = root
        self.env = env

    def run(self, args, input_bytes=None, ok_codes=(0,)):
        try:
            p = subprocess.run(['git'] + list(args), cwd=self.root, env=self.env,
                               input=input_bytes, stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE)
        except OSError:
            raise NoRun('git is not available')
        if p.returncode not in ok_codes:
            raise NoRun('git %s failed (rc %d)' % (args[0], p.returncode))
        return p.stdout

    def text(self, args):
        return self.run(args).decode('utf-8', 'replace')

    def commit_exists(self, rev):
        p = subprocess.run(['git', 'cat-file', '-e', rev + '^{commit}'], cwd=self.root,
                           env=self.env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        return p.returncode == 0

    def check_range(self, rng):
        if '..' not in rng:
            raise Usage('a range must be spelled A..B')
        a, b = rng.split('..', 1)
        a, b = a.strip('.'), b.strip('.')
        if not a or not b:
            raise Usage('a range must be spelled A..B')
        for r in (a, b):
            if not self.commit_exists(r):
                raise NoRun('range end %s is not a commit that exists here' % r)
        return a, b

    def merge_base(self, a, b):
        p = subprocess.run(['git', 'merge-base', a, b], cwd=self.root, env=self.env,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        if p.returncode != 0:
            return None
        return p.stdout.decode().strip()

    def blobs(self, shas):
        """Read many blobs through one cat-file process. Returns {sha: bytes}."""
        want = [s for s in dict.fromkeys(shas)]
        if not want:
            return {}
        data = self.run(['cat-file', '--batch'], input_bytes=('\n'.join(want) + '\n').encode())
        out = {}
        pos = 0
        for sha in want:
            nl = data.find(b'\n', pos)
            if nl == -1:
                raise NoRun('git cat-file output ended early')
            header = data[pos:nl].decode('utf-8', 'replace').split()
            pos = nl + 1
            if len(header) == 2 and header[1] == 'missing':
                raise NoRun('git object missing')
            size = int(header[2])
            out[sha] = data[pos:pos + size]
            pos += size + 1
        return out


def split_list(data):
    """A NUL or newline separated list of paths."""
    if isinstance(data, bytes):
        data = data.decode('utf-8', 'replace')
    if '\0' in data:
        items = data.split('\0')
    else:
        items = data.split('\n')
    return [i for i in items if i.strip()]


def unquote_git_path(p):
    if len(p) >= 2 and p[0] == '"' and p[-1] == '"':
        body = p[1:-1]
        try:
            return body.encode('latin-1').decode('unicode_escape').encode('latin-1').decode(
                'utf-8', 'replace')
        except (UnicodeDecodeError, UnicodeEncodeError):
            return body
    return p


class Entry(object):
    """One thing to scan: a path plus a way to get its bytes."""
    __slots__ = ('path', 'kind', 'sha', 'target')

    def __init__(self, path, kind, sha=None, target=None):
        self.path, self.kind, self.sha, self.target = path, kind, sha, target


def enumerate_worktree(git, untracked, files_from=None):
    if files_from is not None:
        paths = files_from
    else:
        paths = split_list(git.run(['ls-files', '-z']))
        if untracked:
            paths += split_list(git.run(['ls-files', '-z', '--others', '--exclude-standard']))
    out = []
    for p in paths:
        full = os.path.join(git.root, p)
        if os.path.islink(full):
            out.append(Entry(p, 'symlink', target=os.readlink(full)))
        elif os.path.isfile(full):
            out.append(Entry(p, 'file'))
        elif os.path.isdir(full):
            continue
        else:
            out.append(Entry(p, 'missing'))
    return out


def enumerate_ref(git, rev):
    if not git.commit_exists(rev):
        raise NoRun('ref %s is not a commit that exists here' % rev)
    data = git.run(['ls-tree', '-r', '-z', rev])
    out = []
    for rec in data.split(b'\0'):
        if not rec:
            continue
        meta, path = rec.split(b'\t', 1)
        mode, typ, sha = meta.decode().split()
        p = path.decode('utf-8', 'replace')
        if typ == 'commit':
            continue
        out.append(Entry(p, 'symlink' if mode == '120000' else 'blob', sha=sha))
    return out


def enumerate_staged(git, files_from=None):
    data = git.run(['ls-files', '-s', '-z'])
    want = set(files_from) if files_from is not None else None
    out = []
    for rec in data.split(b'\0'):
        if not rec:
            continue
        meta, path = rec.split(b'\t', 1)
        mode, sha, _stage = meta.decode().split()
        p = path.decode('utf-8', 'replace')
        if want is not None and p not in want:
            continue
        if mode == '160000':
            continue
        out.append(Entry(p, 'symlink' if mode == '120000' else 'blob', sha=sha))
    return out


def load_entries(git, entries):
    """Yield (entry, bytes_or_None, symlink_target_or_None)."""
    shas = [e.sha for e in entries if e.sha]
    blobs = git.blobs(shas) if shas else {}
    for e in entries:
        if e.kind == 'missing':
            yield e, None, None
        elif e.kind == 'symlink':
            target = e.target if e.target is not None else blobs[e.sha].decode('utf-8',
                                                                                 'replace')
            yield e, None, target
        elif e.kind == 'blob':
            yield e, blobs[e.sha], None
        else:
            full = os.path.join(git.root, e.path)
            try:
                size = os.path.getsize(full)
                if size > TEXT_CAP:
                    yield e, full, None
                    continue
                with open(full, 'rb') as fh:
                    yield e, fh.read(), None
            except OSError:
                raise NoRun('unreadable file in the scan set')


# ---------------------------------------------------------------------------
# Surfaces for one blob: text with views, JSON leaves, data URIs, binary
# strings, container text.
# ---------------------------------------------------------------------------
ASCII_RUN = re.compile(rb'[\x20-\x7e]{6,}')
UTF16_RUN = re.compile(rb'(?:[\x20-\x7e]\x00){6,}')
JSON_EXT = ('.json', '.jsonl', '.ndjson')


def is_binary(data):
    return b'\0' in data[:8192]


def binary_strings(data):
    out = []
    for m in ASCII_RUN.finditer(data):
        out.append(m.group(0).decode('ascii'))
    for m in UTF16_RUN.finditer(data):
        out.append(m.group(0).decode('utf-16-le', 'replace'))
    return out


def inflate_capped(payload, cap=INFLATE_CAP):
    d = zlib.decompressobj()
    try:
        return d.decompress(payload, cap)
    except zlib.error:
        return b''


def png_chunk_text(typ, body):
    """The text of one PNG text chunk, inflated under a cap when compressed."""
    if typ == b'tEXt':
        return body.replace(b'\0', b': ').decode('latin-1')
    if typ == b'zTXt':
        key, _, rest = body.partition(b'\0')
        return key.decode('latin-1') + ': ' + inflate_capped(rest[1:]).decode('latin-1',
                                                                             'replace')
    if typ == b'iTXt':
        key, _, rest = body.partition(b'\0')
        flag = rest[:1]
        rest = rest[2:]
        _lang, _, rest = rest.partition(b'\0')
        _tkey, _, txt = rest.partition(b'\0')
        if flag == b'\1':
            txt = inflate_capped(txt)
        return key.decode('latin-1') + ': ' + txt.decode('utf-8', 'replace')
    return None


def png_texts(data):
    """Text chunks of a PNG, compressed ones inflated under a cap."""
    out = []
    pos = 8
    while pos + 8 <= len(data):
        ln, typ = struct.unpack('>I4s', data[pos:pos + 8])
        text = png_chunk_text(typ, data[pos + 8:pos + 8 + ln])
        if text is not None:
            out.append(text)
        pos += 12 + ln
        if typ == b'IEND':
            break
    return out


def scan_blob(sc, path, data, where=''):
    """Scan one blob's content on every surface it has."""
    if isinstance(data, str):
        # An oversize file: streamed in chunks, raw and ANSI views only.
        sc.stats.oversize += 1
        _scan_stream(sc, path, data)
        return
    if is_binary(data):
        if not where:
            sc.stats.binary += 1
        texts = binary_strings(data)
        if data[:8] == b'\x89PNG\r\n\x1a\n':
            texts += png_texts(data)
        if texts:
            sc.scan_unit(path, '\n'.join(texts), 0, where or 'binary')
        return
    if not where:
        sc.stats.text += 1
    text = data.decode('utf-8', 'replace')
    sc.scan_unit(path, text, 1, where)
    lower = path.lower()
    if lower.endswith(JSON_EXT):
        _scan_json(sc, path, text, lower)
    if 'base64,' in text:
        for m in DATA_URI_RX.finditer(text):
            b64 = re.sub(r'\s+', '', m.group(1))
            try:
                nested = base64.b64decode(b64[:NESTED_CAP * 4 // 3 + 4], validate=False)
            except (binascii.Error, ValueError):
                continue
            if nested:
                scan_blob(sc, path, nested, 'nested')


def _scan_stream(sc, path, full):
    line = 1
    with open(full, 'rb') as fh:
        carry = b''
        while True:
            chunk = fh.read(CHUNK)
            if not chunk:
                break
            buf = carry + chunk
            text = buf.decode('utf-8', 'replace')
            sc.scan_unit(path, text, max(1, line - carry.count(b'\n')), '')
            line += chunk.count(b'\n')
            carry = buf[-OVERLAP:]


def _json_walk(node, path, out):
    if isinstance(node, dict):
        for k, v in node.items():
            out.append((path + '.' + str(k), str(k), None))
            _json_walk(v, path + '.' + str(k), out)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            _json_walk(v, '%s[%d]' % (path, i), out)
    elif isinstance(node, str):
        key = path.rsplit('.', 1)[-1].split('[', 1)[0]
        out.append((path, node, key))


def _scan_json(sc, path, text, lower):
    docs = []
    try:
        if lower.endswith('.json'):
            docs.append(json.loads(text))
        else:
            for ln in text.split('\n'):
                if ln.strip():
                    docs.append(json.loads(ln))
    except (ValueError, RecursionError):
        sc.stats.json_unparsed += 1
        return
    leaves = []
    for d in docs:
        _json_walk(d, '$', leaves)
    sc.stats.json_leaves += len(leaves)
    dropped = False
    for jpath, value, key in leaves:
        unit = ('"%s": "%s"' % (key, value)) if key is not None else value
        before = len(sc.hits)
        sc.scan_unit(path, unit, 0, 'json ' + jpath)
        for h in sc.hits[before:]:
            # Locate the leaf in the raw text so the line number is real when it can be.
            line = _find_line(text, value)
            if line:
                key2 = (h.cls, path, line, '')
                if key2 in sc.seen:
                    h.sev = None
                    dropped = True
                    continue
                sc.seen.add(key2)
                h.line = line
                h.where = ''
            elif h.private is not None:
                h.where = 'json'
    if dropped:
        sc.hits = [h for h in sc.hits if h.sev is not None]


def _find_line(text, value):
    for cand in (json.dumps(value)[1:-1], json.dumps(value, ensure_ascii=False)[1:-1],
                 json.dumps(value)[1:-1].replace('/', BSL + '/')):
        i = text.find(cand)
        if i != -1:
            return text.count('\n', 0, i) + 1
    return 0


def scan_entries(sc, git, entries, sevmode_names=False):
    """Tree surfaces over a set of entries. Path names are line 0 of their own unit."""
    for e, data, target in load_entries(git, entries):
        sc.stats.files += 1
        if e.kind == 'missing':
            sc.stats.skipped += 1
            continue
        sc.all_paths.append(e.path)
        sc.scan_unit(e.path, e.path, 0, 'name')
        if target is not None:
            sc.stats.symlink += 1
            sc.scan_unit(e.path, target, 0, 'symlink')
            continue
        if sevmode_names:
            continue
        scan_blob(sc, e.path, data)


# ---------------------------------------------------------------------------
# Modes.
# ---------------------------------------------------------------------------
def run_tree(sc, git, args):
    files_from = _files_from(args)
    sc.listed = files_from is not None
    if args.ref:
        entries = enumerate_ref(git, args.ref)
        if files_from is not None:
            want = set(files_from)
            entries = [e for e in entries if e.path in want]
    elif args.staged:
        entries = enumerate_staged(git, files_from)
    else:
        entries = enumerate_worktree(git, args.untracked, files_from)
    if files_from is not None and (args.ref or args.staged):
        _note_unlisted(sc, files_from, entries)
    scan_entries(sc, git, entries)
    return files_from is None


def run_names(sc, git, args, env):
    if args.range:
        a, b = git.check_range(args.range)
        base = git.merge_base(a, b) or a
        data = git.run(['diff', '--name-status', '-z', '-M', '--diff-filter=AR', base, b])
        recs = [r for r in data.split(b'\0') if r]
        paths = []
        i = 0
        while i < len(recs):
            status = recs[i].decode('utf-8', 'replace')
            if status.startswith('R'):
                paths.append(recs[i + 2].decode('utf-8', 'replace'))
                i += 3
            else:
                paths.append(recs[i + 1].decode('utf-8', 'replace'))
                i += 2
        entries = [Entry(p, 'missing') for p in paths]
        for e in entries:
            sc.stats.files += 1
            sc.scan_unit(e.path, e.path, 0, 'name')
    else:
        if args.ref:
            entries = enumerate_ref(git, args.ref)
        elif args.staged:
            entries = enumerate_staged(git, getattr(args, 'staged_set', None))
        else:
            entries = enumerate_worktree(git, args.untracked)
        scan_entries(sc, git, entries, sevmode_names=True)
    branch = None
    if args.branch:
        branch = args.branch
    elif args.branch_env:
        branch = env.get(args.branch_env, '')
    if branch:
        sc.scan_unit('branch', branch, 0, 'name')
    return not args.range


def run_diff(sc, git, args):
    if args.staged:
        cmd = ['-c', 'core.quotepath=off', 'diff', '--cached', '-U0', '--no-color',
               '--no-ext-diff']
        newside = None
    else:
        a, b = git.check_range(args.range)
        base = git.merge_base(a, b) or a
        cmd = ['-c', 'core.quotepath=off', 'diff', '-U0', '--no-color', '--no-ext-diff', base,
               b]
        newside = b
    text = git.text(cmd)
    path = None
    line = 0
    added = {}
    binaries = []
    for raw in text.split('\n'):
        if raw.startswith('+++ '):
            p = raw[4:]
            if p == '/dev/null':
                path = None
            else:
                path = unquote_git_path(p[2:] if p.startswith('b/') else p)
                sc.stats.files += 1
                sc.scan_unit(path, path, 0, 'name')
            continue
        if raw.startswith('Binary files ') and raw.endswith(' differ'):
            m = re.match(r'Binary files (?:a/)?(.*?) and (?:b/)?(.*?) differ$', raw)
            if m and m.group(2) != '/dev/null':
                binaries.append(unquote_git_path(m.group(2)))
            continue
        if raw.startswith('@@'):
            m = re.match(r'@@ -\d+(?:,\d+)? \+(\d+)', raw)
            line = int(m.group(1)) if m else 1
            continue
        if path is None:
            continue
        if raw.startswith('+') and not raw.startswith('+++'):
            added.setdefault(path, []).append((line, raw[1:]))
            line += 1
    for p, items in added.items():
        # Consecutive added lines are joined so a multi-line view (ANSI, JSON) sees them together.
        run = []
        for ln, txt in items:
            if run and ln != run[-1][0] + 1:
                _flush_added(sc, p, run)
                run = []
            run.append((ln, txt))
        _flush_added(sc, p, run)
    for p in binaries:
        sc.stats.files += 1
        try:
            if newside is None:
                data = git.run(['show', ':' + p])
            else:
                data = git.run(['show', newside + ':' + p])
        except NoRun:
            continue
        scan_blob(sc, p, data)
    return False


def _flush_added(sc, path, run):
    if not run:
        return
    sc.scan_unit(path, '\n'.join(t for _, t in run), run[0][0], '')


def identity_ok(email, allow_emails):
    e = email.strip().lower()
    if e in allow_emails:
        return True
    if e.endswith('@' + FORGE_NOREPLY) or e == FORGE_WEBFLOW:
        return True
    if e.endswith('@' + PROJECT_DOMAIN):
        local = e.split('@', 1)[0]
        return local in ROLE_LOCAL or local.startswith(ROLE_PREFIXES)
    return False


# The one co-author trailer the guard lets through, spelled exactly the way the
# forge writes one on a squash: the token in that case, one space, a name with no
# control character and no angle bracket, one space, and a forge noreply address
# in its numbered form, `<id>+<login>` for a person or `<id>+<slug>[bot]` for an
# app. Matched in full against one line, so indentation, a second space, a
# trailing character or a longer domain is not this shape.
COAUTHOR_RX = re.compile(
    'Co-' + 'authored-by'
    + r': (?P<name>[^\x00-\x20\x7f-\x9f<>](?:[^\x00-\x1f\x7f-\x9f<>]*[^\x00-\x20\x7f-\x9f<>])?)'
    r' <(?P<addr>[0-9]+\+(?P<login>[A-Za-z0-9][A-Za-z0-9-]{0,38})(?P<bot>\[bot\])?@'
    + re.escape(FORGE_NOREPLY) + r')>')
# A git trailer line as the block test reads it: a token, a colon, one space, a
# value. Strict on purpose: one line git would still parse (a continuation line, a
# missing space) means the paragraph is no trailer block at all, so every trailer
# in it stays a finding.
TRAILER_LINE_RX = re.compile(r'[A-Za-z0-9][A-Za-z0-9-]*: \S')
# What git counts as blank on a line: space, tab, newline and carriage return.
# A vertical tab or a form feed is text to git, so it is text here.
GIT_BLANK = ' \t\n\r'


def trailer_block(lines):
    """The line indices of a message's trailer block: its LAST paragraph, when that
    is not also its first (the subject, which git finds after any leading blank
    lines) and every line in it is a trailer line. Anything else is an empty
    range, so a trailer above a later paragraph, in the subject, or beside a line
    of prose is outside it. Blank means git's blank (GIT_BLANK)."""
    end = len(lines)
    while end and not lines[end - 1].strip(GIT_BLANK):
        end -= 1
    first = 0
    while first < end and not lines[first].strip(GIT_BLANK):
        first += 1
    start = end
    while start and lines[start - 1].strip(GIT_BLANK):
        start -= 1
    if start <= first or not all(TRAILER_LINE_RX.match(lines[i])
                                 for i in range(start, end)):
        return range(0)
    return range(start, end)


def coauthors_on_record(lines, on_record, author):
    """{line index: (name start, name end)} for each co-author trailer the guard
    lets through: inside the trailer block, the exact COAUTHOR_RX shape, and an
    identity on record. A person is on record when the exact name and address
    pair authors a commit in the history the scanned range builds on
    (`on_record`, called only when a line has the shape). An app bot is named by
    its own login and is on record the same way, or when it is the `author`, as
    a (name, address) pair, of the very commit that carries the trailer: the
    forge squashes a bot's pull request under the bot's identity, so its first
    landing has no earlier commit to point at, and the trailer repeats an
    identity the author field already publishes."""
    out = {}
    for i in trailer_block(lines):
        m = COAUTHOR_RX.fullmatch(lines[i])
        if not m:
            continue
        ident = (m.group('name'), m.group('addr'))
        if m.group('bot'):
            if m.group('name') != m.group('login') + '[bot]':
                continue
            if ident == author or on_record(ident):
                out[i] = m.span('name')
        elif on_record(ident):
            out[i] = m.span('name')
    return out


def base_authors(git, base):
    """Every (author name, author address) pair of a commit reachable from `base`,
    raw: no mailmap, which a change could edit. A shallow history yields fewer
    pairs, so a trailer it cannot place stays a finding."""
    data = git.text(['log', '--no-show-signature', '--format=%an%x00%ae', '--end-of-options',
                     base, '--'])
    return frozenset(tuple(ln.split('\x00')) for ln in data.split('\n')
                     if ln.count('\x00') == 1)


SCISSORS_RX = re.compile(r'^\S{1,8} -{24} >8 -{24}$')


def strip_message_file(text, editor_used=False, cleanup='default'):
    """What git will KEEP of a message file, with the dropped lines blanked so
    line numbers stay real.

    Comment lines are dropped only when git will drop them: an editor was used
    (git tells the hook otherwise with GIT_EDITOR=:) and the cleanup mode is the
    default or `strip`. With `-m`, `-F`, or a `whitespace`, `verbatim` or
    `scissors` cleanup, a line starting with `#` is part of the commit and is
    scanned. Text below a scissors line is dropped only when git truncates there
    (an editor was used, or the cleanup mode is `scissors`) AND the block is
    git's own: the marker, then git's comment lines, then the diff that `-v`
    appends. A pasted scissors line followed by anything else is ordinary
    content, and so is the whole file of a `-m` or `-F` commit."""
    lines = text.split('\n')
    keep_comments = not editor_used or cleanup in ('whitespace', 'verbatim', 'scissors')
    cut = None
    for i, ln in enumerate(lines):
        if not (editor_used or cleanup == 'scissors') or not SCISSORS_RX.match(ln):
            continue
        mark = ln[:1]
        j = i + 1
        while j < len(lines) and lines[j].startswith(mark):
            j += 1
        if j > i + 1 and (j >= len(lines) or lines[j].startswith('diff --git ')):
            cut = i
            break
    out = []
    for i, ln in enumerate(lines):
        if cut is not None and i >= cut:
            out.append('')
        elif not keep_comments and ln.startswith('#'):
            out.append('')
        else:
            out.append(ln)
    return '\n'.join(out)


def run_messages(sc, git, args, env):
    allow_emails = set()
    if args.allow_email_file:
        try:
            with open(args.allow_email_file, 'r', encoding='utf-8') as fh:
                allow_emails = set(l.strip().lower() for l in fh if l.strip()
                                   and not l.startswith('#'))
        except OSError:
            raise NoRun('the allow-email file is unreadable')
    sources = 0

    def ident(label, name, email):
        # A commit's author and committer NAME is the person's forge identity and is
        # public by nature, so a private pattern tagged @person does not judge it; every
        # other pattern (a machine name, a login) and every generic class still does.
        sc.scan_unit(label + ' name', name, 1, '', skip_private_tags=('person',))
        sc.scan_unit(label + ' email', email, 1, '')
        if not identity_ok(email, allow_emails):
            sc.add('identity-email', 'HARD', label + ' email', 1,
                   'not a forge noreply, web-flow, project role or allow-listed address')

    if args.range:
        a, b = git.check_range(args.range)
        fmt = '%H%x00%an%x00%ae%x00%cn%x00%ce%x00%B%x01'
        data = git.text(['log', '--no-show-signature', '--format=' + fmt, a + '..' + b])
        recs = [r for r in data.split('\x01') if r.strip()]
        if not recs and args.require_commits:
            raise NoRun('zero commits in the range on a pull request event')
        # The authors of the history the range builds on, read once and only when
        # a message carries a trailer of the one shape that can be let through.
        record = []

        def on_record(ident):
            if not record:
                record.append(base_authors(git, a))
            return ident in record[0]

        for r in recs:
            sha, an, ae, cn, ce, body = r.lstrip('\n').split('\x00', 5)
            sc.stats.commits += 1
            sources += 1
            label = 'commit:' + sha[:12]
            body = body.rstrip('\n')
            # Commit messages of the range are the one surface a trailer can be
            # let through on: never a title, a body or a message file.
            exempt = None
            if ('Co-' + 'authored-by: ') in body:
                exempt = coauthors_on_record(body.split('\n'), on_record, (an, ae))
            before = len(sc.hits)
            sc.scan_unit(label, body, 1, '', coauthors=exempt)
            if exempt:
                # Counted only where the line carries no HARD finding after the
                # scan: an identity on record whose line still fails was not let
                # through, and the count says what was.
                held = set(h.line for h in sc.hits[before:] if h.sev == 'HARD')
                sc.stats.coauthors_passed += sum(1 for li in exempt if li + 1 not in held)
            ident(label + ' author', an, ae)
            ident(label + ' committer', cn, ce)
    if args.message_file:
        try:
            with open(args.message_file, 'r', encoding='utf-8', errors='replace') as fh:
                body = strip_message_file(fh.read(), getattr(args, 'editor_used', False),
                                          getattr(args, 'cleanup', 'default'))
        except OSError:
            raise NoRun('the message file is unreadable')
        sources += 1
        sc.scan_unit('message', body, 1, '')
    if args.ident_from_git:
        for label, var in (('author', 'GIT_AUTHOR_IDENT'), ('committer', 'GIT_COMMITTER_IDENT')):
            raw = git.text(['var', var]).strip()
            m = re.match(r'(.*?)\s*<([^>]*)>', raw)
            if m:
                sources += 1
                ident(label, m.group(1), m.group(2))
    body_label = getattr(args, 'body_label', 'body') or 'body'
    for what, envname, fname in (('pr-title', args.pr_title_env, args.pr_title_file),
                                 ('pr-body', args.pr_body_env, args.pr_body_file),
                                 (body_label, getattr(args, 'body_env', None), None)):
        body = None
        if envname:
            # The workflows set these variables in the step's own shell, so an
            # unset one is a handoff that broke, never an empty body to call clean.
            if envname not in env:
                raise NoRun('the %s variable %s is not set' % (what, envname))
            body = env[envname]
        elif fname:
            try:
                with open(fname, 'r', encoding='utf-8', errors='replace') as fh:
                    body = fh.read()
            except OSError:
                raise NoRun('the %s file is unreadable' % what)
        if body is not None:
            sources += 1
            sc.scan_unit(what, body, 1, '')
    if sources == 0:
        raise NoRun('messages mode was given nothing to scan')
    return False


def _files_from(args):
    """The listed paths. A NUL separated list (git -z) is never quoted, so it is
    taken verbatim; only a newline separated list may carry git's quoting."""
    if not getattr(args, 'files_from', None):
        return None
    if args.files_from == '-':
        data = sys.stdin.buffer.read()
    else:
        try:
            with open(args.files_from, 'rb') as fh:
                data = fh.read()
        except OSError:
            raise NoRun('the files-from list is unreadable')
    paths = split_list(data)
    if b'\0' in data:
        return paths
    return [unquote_git_path(p) for p in paths]


def _note_unlisted(sc, want, entries):
    """Every listed path that the scan source does not hold counts as skipped."""
    found = set(e.path for e in entries)
    sc.stats.skipped += sum(1 for p in dict.fromkeys(want) if p not in found)


# ---------------------------------------------------------------------------
# Media containers. Walkers PARSE the container; nothing here greps bytes.
# A finding is (kind, detail, severity, text_or_None).
# ---------------------------------------------------------------------------
GIF_LOOP_APPS = (b'NETSCAPE2.0', b'ANIMEXTS1.0')
EXIF_TAGS = {0x010F: 'make', 0x0110: 'model', 0x0131: 'software', 0x013B: 'artist',
             0x8298: 'copyright', 0x8825: 'gps-ifd', 0x9C9B: 'xp-title', 0x9C9D: 'xp-author',
             0xA430: 'owner-name', 0xA431: 'body-serial'}
BMFF_CONTAINERS = {b'moov', b'trak', b'mdia', b'minf', b'stbl', b'udta', b'ilst', b'edts',
                   b'meta'}
BMFF_FLAG = {b'\xa9xyz': 'location', b'loci': 'location', b'\xa9mak': 'device-make',
             b'\xa9mod': 'device-model', b'\xa9swr': 'software', b'\xa9nam': 'title',
             b'\xa9cmt': 'comment', b'\xa9aut': 'author', b'Exif': 'exif', b'XMP_': 'xmp',
             b'uuid': 'uuid-box'}
BMFF_KEYWORDS = (b'location', b'.make', b'.model', b'GPS', b'com.android.', b'creationdate')
MEDIA_EXT = {'.png': 'png', '.jpg': 'jpeg', '.jpeg': 'jpeg', '.gif': 'gif', '.webp': 'webp',
             '.mp4': 'bmff', '.mov': 'bmff', '.m4v': 'bmff', '.heic': 'bmff', '.heif': 'bmff',
             '.avif': 'bmff', '.3gp': 'bmff'}
UNPARSED_EXT = ('.pdf', '.tif', '.tiff', '.webm', '.mkv', '.avi', '.zip', '.gz', '.tgz',
                '.tar', '.bz2', '.xz', '.7z', '.rar', '.wav', '.mp3', '.flac', '.ogg', '.bmp',
                '.ico', '.psd', '.doc', '.docx', '.xls', '.xlsx', '.ppt', '.pptx', '.odt')
UNPARSED_MAGIC = ((b'%PDF', 'pdf'), (b'PK\x03\x04', 'zip'), (b'\x1f\x8b', 'gzip'),
                  (b'II*\x00', 'tiff'), (b'MM\x00*', 'tiff'), (b'\x1a\x45\xdf\xa3', 'ebml'),
                  (b'OggS', 'ogg'), (b'fLaC', 'flac'), (b'ID3', 'mp3'), (b'7z\xbc\xaf', '7z'),
                  (b'Rar!', 'rar'), (b'\xfd7zXZ', 'xz'), (b'BZh', 'bzip2'))


def walk_png(d):
    out, pos, chunks = [], 8, 0
    while pos + 8 <= len(d):
        ln, typ = struct.unpack('>I4s', d[pos:pos + 8])
        body = d[pos + 8:pos + 8 + ln]
        chunks += 1
        if typ in (b'tEXt', b'zTXt', b'iTXt', b'eXIf'):
            out.append(('png-' + typ.decode('latin-1'), 'len=%d' % ln, 'HARD',
                        png_chunk_text(typ, body)))
        elif typ == b'tIME':
            out.append(('png-tIME', 'len=%d' % ln, 'REPORT', None))
        pos += 12 + ln
        if typ == b'IEND':
            break
    if pos < len(d):
        out.append(('png-trailing', 'bytes=%d' % (len(d) - pos), 'HARD', None))
    out.append(('png-info', 'chunks=%d' % chunks, 'INFO', None))
    return out


def walk_gif(d):
    out = []
    try:
        pos = 13
        flags = d[10]
        if flags & 0x80:
            pos += 3 * (2 ** ((flags & 7) + 1))
        frames = apps = 0
        ended = False
        while pos < len(d):
            b = d[pos]
            if b == 0x3B:
                pos += 1
                ended = True
                break
            if b == 0x2C:
                frames += 1
                lf = d[pos + 9]
                pos += 10
                if lf & 0x80:
                    pos += 3 * (2 ** ((lf & 7) + 1))
                pos += 1
                while d[pos]:
                    pos += d[pos] + 1
                pos += 1
            elif b == 0x21:
                label = d[pos + 1]
                pos += 2
                first = None
                data = b''
                while d[pos]:
                    blk = d[pos + 1:pos + 1 + d[pos]]
                    if first is None:
                        first = blk
                    else:
                        data += blk
                    pos += d[pos] + 1
                pos += 1
                if label == 0xFE:
                    txt = ((first or b'') + data).decode('latin-1')
                    out.append(('gif-comment', 'len=%d' % len(txt), 'HARD', txt))
                elif label == 0x01:
                    out.append(('gif-plaintext', 'len=%d' % len(data), 'HARD',
                                data.decode('latin-1')))
                elif label == 0xFF:
                    apps += 1
                    if first not in GIF_LOOP_APPS:
                        out.append(('gif-application', 'len=%d' % len(data), 'HARD',
                                    (first or b'').decode('latin-1')))
            else:
                out.append(('gif-parse-error', 'byte 0x%02x at %d' % (b, pos), 'HARD', None))
                return out
        if not ended:
            out.append(('gif-parse-error', 'no trailer', 'HARD', None))
        elif pos < len(d):
            out.append(('gif-trailing', 'bytes=%d' % (len(d) - pos), 'HARD', None))
        out.append(('gif-info', 'frames=%d app_blocks=%d' % (frames, apps), 'INFO', None))
    except IndexError:
        out.append(('gif-parse-error', 'truncated', 'HARD', None))
    return out


def walk_tiff(t):
    out = []
    if t[:2] == b'II':
        e = '<'
    elif t[:2] == b'MM':
        e = '>'
    else:
        return [('exif-parse-error', 'bad byte order', 'HARD', None)]
    if len(t) < 8:
        return [('exif-parse-error', 'truncated', 'HARD', None)]
    off = struct.unpack(e + 'I', t[4:8])[0]
    todo, seen = [off], set()
    while todo:
        off = todo.pop()
        if off in seen or off + 2 > len(t):
            continue
        seen.add(off)
        n = struct.unpack(e + 'H', t[off:off + 2])[0]
        for i in range(n):
            ent = t[off + 2 + 12 * i:off + 14 + 12 * i]
            if len(ent) < 12:
                break
            tag, typ, cnt, val = struct.unpack(e + 'HHII', ent)
            if tag in EXIF_TAGS:
                text = None
                if typ == 2 and cnt > 4 and val + cnt <= len(t):
                    text = t[val:val + cnt].rstrip(b'\0').decode('latin-1', 'replace')
                elif typ == 2:
                    text = ent[8:8 + cnt].rstrip(b'\0').decode('latin-1', 'replace')
                out.append(('exif-' + EXIF_TAGS[tag], 'tag=0x%04x' % tag, 'HARD', text))
            if tag == 0x8769:
                todo.append(val)
    return out


def walk_jpeg(d):
    out, pos, segs = [], 2, 0
    while pos + 4 <= len(d) and d[pos] == 0xFF:
        m = d[pos + 1]
        if m == 0xDA:
            break
        ln = struct.unpack('>H', d[pos + 2:pos + 4])[0]
        body = d[pos + 4:pos + 2 + ln]
        segs += 1
        if m == 0xE1 and body[:6] == b'Exif\0\0':
            out += walk_tiff(body[6:])
        elif m == 0xE1 and body.startswith(b'http://ns.adobe.com/xap'):
            out.append(('jpeg-xmp', 'len=%d' % ln, 'HARD', body.decode('utf-8', 'replace')))
        elif m == 0xFE:
            out.append(('jpeg-comment', 'len=%d' % ln, 'HARD', body.decode('latin-1')))
        elif m == 0xED:
            out.append(('jpeg-iptc', 'len=%d' % ln, 'HARD', None))
        pos += 2 + ln
    end = d.rfind(b'\xff\xd9')
    if end == -1:
        out.append(('jpeg-parse-error', 'no end marker', 'HARD', None))
    elif end + 2 < len(d):
        out.append(('jpeg-trailing', 'bytes=%d' % (len(d) - end - 2), 'HARD', None))
    out.append(('jpeg-info', 'segments=%d' % segs, 'INFO', None))
    return out


def walk_bmff(d, lo=0, hi=None, depth=0, out=None):
    top = out is None
    out = [] if out is None else out
    hi = len(d) if hi is None else hi
    pos = lo
    boxes = 0
    while pos + 8 <= hi and depth < 12:
        sz, typ = struct.unpack('>I4s', d[pos:pos + 8])
        boxes += 1
        hdr = 8
        if sz == 1:
            if pos + 16 > hi:
                break
            sz = struct.unpack('>Q', d[pos + 8:pos + 16])[0]
            hdr = 16
        elif sz == 0:
            sz = hi - pos
        if sz < hdr or pos + sz > hi:
            out.append(('bmff-parse-error', 'box at %d' % pos, 'HARD', None))
            break
        if typ in BMFF_FLAG:
            body = d[pos + hdr:pos + sz]
            text = None
            if typ[:1] == b'\xa9' or typ == b'loci':
                text = body.decode('latin-1', 'replace')
            out.append(('bmff-' + BMFF_FLAG[typ], 'len=%d' % sz, 'HARD', text))
        if typ == b'keys':
            body = d[pos + hdr:pos + sz]
            for kw in BMFF_KEYWORDS:
                if kw in body:
                    out.append(('bmff-keys', 'keyword ' + kw.decode('latin-1'), 'HARD', None))
        if typ in BMFF_CONTAINERS:
            inner = pos + hdr
            if typ == b'meta' and d[inner + 4:inner + 8] != b'hdlr':
                inner += 4
            walk_bmff(d, inner, pos + sz, depth + 1, out)
        pos += sz
    if top:
        out.append(('bmff-info', 'top-level boxes=%d' % boxes, 'INFO', None))
    return out


def walk_webp(d):
    out, pos, chunks = [], 12, 0
    while pos + 8 <= len(d):
        typ, ln = struct.unpack('<4sI', d[pos:pos + 8])
        chunks += 1
        if typ in (b'EXIF', b'XMP '):
            body = d[pos + 8:pos + 8 + ln]
            text = body.decode('utf-8', 'replace') if typ == b'XMP ' else None
            out.append(('webp-' + typ.decode().strip().lower(), 'len=%d' % ln, 'HARD', text))
            if typ == b'EXIF':
                out += walk_tiff(body[6:] if body[:6] == b'Exif\0\0' else body)
        pos += 8 + ln + (ln & 1)
    out.append(('webp-info', 'chunks=%d' % chunks, 'INFO', None))
    return out


def sniff_media(data, path):
    """(kind, walker) for a container, ('unparsed', label) for one with no walker, else None."""
    if data[:8] == b'\x89PNG\r\n\x1a\n':
        return 'png', walk_png
    if data[:6] in (b'GIF87a', b'GIF89a'):
        return 'gif', walk_gif
    if data[:2] == b'\xff\xd8':
        return 'jpeg', walk_jpeg
    if data[:4] == b'RIFF' and data[8:12] == b'WEBP':
        return 'webp', walk_webp
    if data[4:8] in (b'ftyp', b'moov', b'mdat', b'wide', b'free'):
        return 'bmff', walk_bmff
    for magic, label in UNPARSED_MAGIC:
        if data.startswith(magic):
            return 'unparsed', label
    ext = os.path.splitext(path.lower())[1]
    if ext in MEDIA_EXT:
        return 'unparsed', 'declared ' + MEDIA_EXT[ext] + ' with foreign bytes'
    if ext in UNPARSED_EXT:
        return 'unparsed', 'extension ' + ext
    return None


def run_media(sc, git, args):
    files_from = _files_from(args)
    sc.listed = files_from is not None
    if args.ref:
        entries = enumerate_ref(git, args.ref)
        if files_from is not None:
            want = set(files_from)
            entries = [e for e in entries if e.path in want]
    elif args.staged:
        entries = enumerate_staged(git, files_from if files_from is not None
                                   else getattr(args, 'staged_set', None))
    else:
        entries = enumerate_worktree(git, False, files_from)
    if files_from is not None and (args.ref or args.staged):
        _note_unlisted(sc, files_from, entries)
    kinds = {}
    for e, data, target in load_entries(git, entries):
        sc.stats.files += 1
        if e.kind == 'missing':
            sc.stats.skipped += 1
            continue
        sc.all_paths.append(e.path)
        if target is not None or isinstance(data, str):
            continue
        sn = sniff_media(data, e.path)
        if sn is None:
            continue
        kind, walker = sn
        sc.stats.media += 1
        sc.stats.units += 1
        kinds[kind] = kinds.get(kind, 0) + 1
        if kind == 'unparsed':
            sc.add('media-unparsed', 'HARD', e.path, 0, walker, 'container')
            continue
        findings = walker(data)
        detail = []
        info = []
        for fkind, fdetail, fsev, ftext in findings:
            if fsev == 'INFO':
                info.append(fdetail)
                continue
            cid = 'media-time' if fsev == 'REPORT' else 'media-meta'
            sc.add(cid, fsev, e.path, 0, fkind + ' ' + fdetail, 'container')
            detail.append(fkind)
            if ftext:
                sc.scan_unit(e.path, ftext, 0, 'metadata')
        if not sc.quiet:
            sc.out('media %s %s: %s (%s)' % (kind, clean(sc.redact_path(e.path)),
                                             ', '.join(detail) if detail else 'clean',
                                             '; '.join(info) if info else 'no parse stats'))
    sc.media_kinds = kinds
    return files_from is None and not args.staged


# ---------------------------------------------------------------------------
# Controls, driver, CLI.
# ---------------------------------------------------------------------------
REF_SAMPLE_OWNER = 'qz' + 'rkv-labs'
REF_SAMPLE_REPO = 'qz' + 'rkv-closed'
REF_SAMPLES = (
    ('link', 'see https' + '://' + FORGE_HOST + '/' + REF_SAMPLE_OWNER + '/'
     + REF_SAMPLE_REPO + '/issues/945 for the rest'),
    ('slug', 'filed as ' + REF_SAMPLE_OWNER + '/' + REF_SAMPLE_REPO + '#945 last week'),
    ('bare', 'filed as ' + REF_SAMPLE_REPO + '#945 last week'),
    ('tracker', 'tracked at https' + '://' + TRACKER_HOSTS[0] + '/team/ENG/issue/ENG-1'),
)


def run_controls(classes, private_patterns, out, neuter=None, fetch=None):
    """Every generic class must hit its own sample; the private tier must find a
    canary; every reference SHAPE must still produce a candidate. The reference
    control runs offline, so it proves the shapes and never the network: a shape
    that stopped matching would otherwise look exactly like a clean tree."""
    dead = []
    sc = Scanner('tree', classes, None, [], lambda s: None)
    for c in classes:
        before = len(sc.hits)
        sc.scan_unit('control', c.sample, 1, '', sevpath='results/control')
        if not any(h.cls == c.id for h in sc.hits[before:]):
            dead.append(c.id)
    off = RefScan(RefResolver(offline=True), 'nobody', 'nothing')
    for shape, sample in REF_SAMPLES:
        found = off.findings(sample)
        want = REF_DEFECT if shape == 'tracker' else REF_UNVERIFIED
        if not any(cid == want for cid, _ in found):
            dead.append('ref-' + shape)
    canary = 'zq' + binascii.hexlify(os.urandom(6)).decode()
    idx = len(private_patterns) + 1
    canary_pat = parse_private('word:' + canary)[0]
    canary_pat.index = idx
    if neuter == 'private-canary':
        canary_pat.rx = re.compile(r'(?!x)x')
    ps = PrivateSet(list(private_patterns) + [canary_pat])
    sc2 = Scanner('tree', classes, ps, [], lambda s: None)
    sc2.scan_unit('control', 'seen on ' + canary + ' today', 1, '')
    if not any(h.private is not None and h.private.index == idx for h in sc2.hits):
        dead.append('private-canary')
    if dead:
        out('CONTROL FAILED: ' + ', '.join(dead))
        raise NoRun('a built-in control is dead: ' + ', '.join(dead))


def default_allow_path(root):
    return os.path.join(root, 'tools', 'scripts', 'leak_scan_allow.txt')


def load_allow(args, root, classes):
    if getattr(args, 'no_allow', False):
        return []
    path = getattr(args, 'allow', None) or default_allow_path(root)
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            text = fh.read()
    except OSError:
        if getattr(args, 'allow', None):
            raise NoRun('the allowlist file is unreadable')
        return []
    ids = set(c.id for c in classes) | set(s[0] for s in STRUCT_CLASSES + REF_CLASSES)
    hard = set(c.id for c in classes if any(c.sev(m, 'x') == 'HARD' for m in
                                           ('tree', 'diff', 'messages', 'names')))
    hard |= set(s[0] for s in STRUCT_CLASSES + REF_CLASSES if s[1] == 'HARD')
    # ref-unverified's STATIC severity is scoped, but --require-private and
    # --hard both make it HARD at run time, and a match-everything waiver is
    # refused on what a class can be, not on what it happens to be this run:
    # otherwise `** | ref-unverified | <reason>` would switch off the fail-closed
    # half of the reference scan in one line. A path-specific waiver still works.
    hard |= REF_PAIR
    return parse_allow(text, ids, hard)


def check_allow_usage(sc, entries_paths, private_loaded):
    """Full-tree rule: an entry that matched nothing, or excused nothing, fails the
    run. Returns (problems, notes). A private@<tag> waiver whose tag no loaded
    private entry carries cannot be judged on use, and what the secret holds must
    not decide whether a push to main is red, so it is NOTED, not failed; its path
    check still runs, because that depends on the tree alone. A waiver for a
    generic class, and a private waiver whose tag is loaded, keep both checks."""
    problems, notes = [], []
    mode_classes = {'tree': None, 'media': ('media-meta', 'media-time', 'media-unparsed')}
    if sc.mode not in mode_classes:
        return problems, notes
    loaded_tags = set()
    if sc.private is not None:
        loaded_tags = set(p.tag for p in sc.private.patterns if p.tag)
    for e in sc.allow:
        if e.cls.startswith('private'):
            if not private_loaded or sc.mode == 'media':
                continue
        elif sc.mode == 'media' and e.cls not in mode_classes['media']:
            continue
        elif sc.mode == 'tree' and e.cls in mode_classes['media']:
            continue
        e.matched_files = sum(1 for p in entries_paths if e.rx.match(p))
        if e.matched_files == 0:
            problems.append('allowlist line %d matches no file in the tree (stale)' % e.lineno)
        elif e.cls.startswith('private') and e.cls[8:] not in loaded_tags:
            notes.append('allowlist line %d unused: no %s entry loaded' % (e.lineno, e.cls[8:]))
        elif e.suppressed == 0:
            problems.append('allowlist line %d excused nothing (unused)' % e.lineno)
    return problems, notes


def find_root(cwd, env):
    p = subprocess.run(['git', 'rev-parse', '--show-toplevel'], cwd=cwd, env=env,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode != 0:
        raise NoRun('not inside a git worktree')
    return p.stdout.decode('utf-8', 'replace').strip()


def build_parser():
    ap = _Parser(prog='leak_scan.py', add_help=True, allow_abbrev=False,
                 description='the in-tree leak guard')
    ap.add_argument('--self-test', action='store_true')
    ap.add_argument('--list-classes', action='store_true')
    ap.add_argument('--list-lan-values', action='store_true')
    sub = ap.add_subparsers(dest='mode', parser_class=_Parser)

    def common(p):
        p.add_argument('--require-private', action='store_true')
        p.add_argument('--no-private', action='store_true')
        p.add_argument('--hard', action='append', default=[])
        p.add_argument('--format', choices=('text', 'github'), default='text')
        p.add_argument('--allow')
        p.add_argument('--no-allow', action='store_true')
        p.add_argument('--allow-empty', action='store_true')
        p.add_argument('--quiet', action='store_true')
        p.add_argument('--offline', action='store_true')
        p.add_argument('--self-repo')

    t = sub.add_parser('tree', allow_abbrev=False)
    t.add_argument('--ref')
    t.add_argument('--staged', action='store_true')
    t.add_argument('--files-from')
    t.add_argument('--untracked', action='store_true')
    common(t)
    d = sub.add_parser('diff', allow_abbrev=False)
    d.add_argument('--range')
    d.add_argument('--staged', action='store_true')
    common(d)
    m = sub.add_parser('messages', allow_abbrev=False)
    m.add_argument('--range')
    m.add_argument('--message-file')
    m.add_argument('--pr-title-env')
    m.add_argument('--pr-body-env')
    m.add_argument('--pr-title-file')
    m.add_argument('--pr-body-file')
    m.add_argument('--body-env')
    m.add_argument('--body-label', default='body')
    # Conversation surfaces only, and so on the messages parser only: a tree,
    # diff, names or hook run that accepted this flag would quietly stop reading
    # references inside code, which is the opposite of what those modes are for.
    # Spelling it anywhere else is a usage error rather than a silent no-op.
    m.add_argument('--skip-code', action='store_true')
    m.add_argument('--hard-classes-file')
    m.add_argument('--conversation', action='store_true')
    m.add_argument('--allow-email-file')
    m.add_argument('--ident-from-git', action='store_true')
    m.add_argument('--require-commits', action='store_true')
    common(m)
    n = sub.add_parser('names', allow_abbrev=False)
    n.add_argument('--ref')
    n.add_argument('--staged', action='store_true')
    n.add_argument('--range')
    n.add_argument('--branch')
    n.add_argument('--branch-env')
    n.add_argument('--untracked', action='store_true')
    common(n)
    me = sub.add_parser('media', allow_abbrev=False)
    me.add_argument('--ref')
    me.add_argument('--staged', action='store_true')
    me.add_argument('--files-from')
    common(me)
    h = sub.add_parser('hook', allow_abbrev=False)
    h.add_argument('which', choices=('pre-commit', 'commit-msg'))
    h.add_argument('message_file', nargs='?')
    common(h)
    return ap


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise Usage(message)


def parse_args(argv):
    ap = build_parser()
    if argv and argv[0] in ('--self-test', '--list-classes', '--list-lan-values'):
        if len(argv) > 1:
            raise Usage('nothing may follow ' + argv[0])
    args = ap.parse_args(argv)
    if not (args.self_test or args.list_classes or args.list_lan_values) and not args.mode:
        raise Usage('a mode is required (tree, diff, messages, names, media, hook)')
    if args.mode == 'diff' and not (args.range or args.staged):
        raise Usage('diff needs --range A..B or --staged')
    if args.mode in ('tree', 'names', 'media') and getattr(args, 'ref', None) and getattr(
            args, 'staged', False):
        raise Usage('--ref and --staged are exclusive')
    if args.mode == 'hook' and args.which == 'commit-msg' and not args.message_file:
        raise Usage('hook commit-msg needs the message file')
    if getattr(args, 'conversation', False):
        # The flag is scanner wide, not per unit, so a run that mixes a
        # conversation body with a commit message or a pull request title would
        # quietly demote the dash and identity rules on those too. Refusing is
        # the same call --skip-code makes for the same reason.
        # The COMMIT surfaces only. A pull request title and body are text on a
        # public thread like an issue or a comment, and when somebody else has
        # edited them they are judged the same way, so those stay combinable. A
        # commit message and an author identity are this project's own record
        # and keep the full hard set, so mixing them in would demote them by a
        # flag meant for somebody else's prose.
        for name, opt in (('range', '--range'), ('message_file', '--message-file'),
                          ('ident_from_git', '--ident-from-git')):
            if getattr(args, name, None):
                raise Usage('--conversation is the conversation surface alone and cannot be '
                            'combined with ' + opt)
    return args


def run_mode(args, root, env, out, neuter=None, home=None, fetch=None):
    """Runs one mode. Returns the exit code. `out` receives every printed line."""
    classes = build_classes(neuter)
    if args.no_private and args.require_private:
        raise Usage('--no-private and --require-private are exclusive')
    if args.no_private:
        private_patterns, kind, warnings = [], None, []
    else:
        private_patterns, kind, warnings = load_private(env, home)
    for w in warnings:
        out('WARNING: ' + w)
    if args.require_private and not private_patterns:
        out('PRIVATE PATTERNS NOT LOADED and --require-private was given')
        return EXIT_NORUN
    private = PrivateSet(private_patterns) if private_patterns else None
    git = Git(root, env)
    # A hook runs on a laptop, often with no network and always on a keystroke
    # budget, so it never asks: every candidate reads unverified, a warning there.
    # CI asks for real, where a candidate the forge answers is clean or
    # ref-unopenable and one it does not answer makes the run a NON-RUN.
    offline = bool(getattr(args, 'offline', False)) or args.mode == 'hook'
    owner, repo = self_slug(args, env, git)
    # GITHUB_TOKEN, when the environment carries one, buys the forge's
    # authenticated budget for the reachability question and nothing else. It is
    # never printed, never written and never passed on an argument list.
    refs = RefScan(RefResolver(fetch=fetch, offline=offline,
                               token=env.get('GITHUB_TOKEN')), owner, repo,
                   private.tracker_hosts if private is not None else (),
                   require=bool(args.require_private))
    run_controls(classes, private_patterns, out, neuter, fetch=fetch)
    if args.mode == 'hook':
        return run_hook(args, root, env, out, classes, private, kind, refs)
    allow = load_allow(args, root, classes)
    sc = Scanner(args.mode, classes, private, allow, out, args.format, args.hard, args.quiet,
                 refs=refs, skip_code=bool(getattr(args, 'skip_code', False)),
                 conversation=bool(getattr(args, 'conversation', False)))
    t0 = time.time()
    if args.mode == 'messages':
        full_mode = run_messages(sc, git, args, env)
    elif args.mode == 'names':
        full_mode = run_names(sc, git, args, env)
    else:
        full_mode = {'tree': run_tree, 'diff': run_diff, 'media': run_media}[args.mode](
            sc, git, args)
    if sc.listed and sc.stats.skipped:
        sc.emit_hits()
        out('leak_scan %s: NO RUN, %d listed path(s) are not in the scan source (renamed or '
            'deleted since the list was made, or a stale list)' % (args.mode,
                                                                   sc.stats.skipped))
        return EXIT_NORUN
    if sc.stats.units == 0 and not args.allow_empty:
        out('leak_scan %s: NO RUN, zero units scanned' % args.mode)
        return EXIT_NORUN
    hard, report = sc.emit_hits()
    if getattr(args, 'hard_classes_file', None):
        # The distinct HARD class IDS, nothing else: no values, no locations, no
        # counts. A caller that has to choose what to say to an author needs to
        # know WHICH kind of finding fired, and reading that off a summary line
        # meant for a human is how a remediation message ends up describing the
        # wrong defect.
        try:
            with open(args.hard_classes_file, 'w', encoding='utf-8') as fh:
                fh.write(''.join(c + '\n' for c in sorted(
                    set(h.cls for h in sc.hits if h.sev == 'HARD'))))
        except OSError:
            raise NoRun('the hard-classes file could not be written')
    problems = []
    if full_mode:
        problems, notes = check_allow_usage(sc, sc.all_paths, private is not None)
        for n in notes:
            out('ALLOWLIST NOTE: ' + n)
        for p in problems:
            out('ALLOWLIST: ' + p)
    if private is None and not args.quiet:
        out('PRIVATE PATTERNS NOT LOADED: names, devices, people and real LAN addresses were '
            'NOT checked.')
    if refs.res.spent and not args.quiet:
        out('REFERENCE BUDGET SPENT: this run stopped asking the forge, so every reference '
            'after that point is NOT QUERIED and this run asserts nothing about it.')
    by_class = {}
    for h in sc.hits:
        by_class[h.cls] = by_class.get(h.cls, 0) + 1
    status = 'OK' if hard == 0 and not problems else 'FAIL'
    # The hits and this summary come FIRST, and they print whatever the forge did
    # or did not answer: a run that reads FAIL has asserted something on its own
    # evidence, and exiting NON-RUN over an unanswered reference would print "no
    # leak is asserted" across the top of it and drop the FAIL count with it.
    if not (args.quiet and status == 'OK'):
        if by_class:
            out('by-class: ' + ' '.join('%s=%d' % (k, by_class[k]) for k in sorted(by_class)))
        st = sc.stats
        out('leak_scan %s: %s hard=%d report=%d files=%d (text=%d binary=%d symlink=%d) '
            'units=%d json_leaves=%d classes=%d private=%s allowlist=%d pragmas=%d '
            'controls=ok wall=%.1fs%s' % (
                args.mode, status, hard, report, st.files, st.text, st.binary, st.symlink,
                st.units, st.json_leaves, len(classes),
                ('LOADED(%d,%s)' % (len(private), kind)) if private else
                'NOT-LOADED(generic classes only)',
                len(allow), st.pragmas, time.time() - t0,
                _extras(sc)))
    if refs.res.unqueried:
        # No answer is no verdict. Each reference is named the way a finding's
        # value is named, so a log publishes no more here than a row would, and
        # each line carries the status or the error kind the asking last saw, so a
        # stale credential (401) reads as one and a throttle (429) as another.
        for token, why in refs.res.unqueried.values():
            out('NOT QUERIED %s: %s (%s)' % (REF_NOANSWER, _ref_value(sc, token), why))
        tail = ('unqueried=%d reference(s) got no answer (status or transport named per '
                'line)' % len(refs.res.unqueried))
        if status == 'FAIL':
            # This run has already failed on its own evidence, a HARD hit or a
            # waiver that excused nothing, so the exit code stays that failure's.
            # These references are the one thing it does not speak to.
            out('leak_scan %s: %s; nothing is asserted about them, and the FAIL above '
                'stands' % (args.mode, tail))
        else:
            out('leak_scan %s: NON-RUN: %s; no leak is asserted' % (args.mode, tail))
            return EXIT_NORUN
    return EXIT_OK if status == 'OK' else EXIT_HIT


def _ref_value(sc, token):
    """One unqueried reference as it may be PRINTED: the masking an
    identity-bearing finding's value gets, so a NOT QUERIED line publishes no
    more of a slug than a row for it would have."""
    if sc.masks_values():
        return mask_shape(token)
    return clean(sc.redact(token))[:80]


def _extras(sc):
    st = sc.stats
    bits = []
    if st.pragmas_refused:
        bits.append('pragmas_refused=%d' % st.pragmas_refused)
    if st.json_unparsed:
        bits.append('json_unparsed=%d' % st.json_unparsed)
    if st.oversize:
        bits.append('oversize=%d' % st.oversize)
    if st.skipped:
        bits.append('skipped=%d' % st.skipped)
    if st.commits:
        bits.append('commits=%d' % st.commits)
    if st.coauthors_passed:
        bits.append('coauthors_passed=%d' % st.coauthors_passed)
    if sc.suppressed:
        bits.append('suppressed=%d' % sc.suppressed)
    if sc.refs is not None and sc.refs.res.asked:
        bits.append('refs=%d' % sc.refs.res.asked)
    if sc.refs is not None and sc.refs.res.spent:
        bits.append('refs_budget_spent')
    if sc.media_kinds is not None:
        bits.append('media=%d' % st.media)
        for k in sorted(sc.media_kinds):
            bits.append('%s=%d' % (k, sc.media_kinds[k]))
    return (' ' + ' '.join(bits)) if bits else ''


def run_hook(args, root, env, out, classes, private, kind, refs=None):
    """The pre-commit and commit-msg hooks, in one process: three scans, one note."""
    git = Git(root, env)
    allow = load_allow(args, root, classes)
    rc = EXIT_OK
    if private is None:
        out('leak-guard: private patterns NOT loaded, generic classes only')
    if args.which == 'pre-commit':
        branch = git.text(['rev-parse', '--abbrev-ref', 'HEAD']).strip()
        changed = split_list(git.run(['diff', '--cached', '--name-only', '-z',
                                      '--diff-filter=ACMRT']))
        plan = (('diff', {'staged': True, 'range': None}),
                ('names', {'staged': True, 'range': None, 'ref': None, 'branch': branch,
                           'branch_env': None, 'untracked': False, 'staged_set': changed}),
                ('media', {'staged': True, 'ref': None, 'files_from': None,
                           'staged_set': changed}))
    else:
        # git sets GIT_EDITOR=: for the hook when no editor is launched (-m, -F,
        # a script): the message is then kept as written, comment lines included.
        cleanup = git.run(['config', '--get', 'commit.cleanup'], ok_codes=(0, 1)).decode(
            'utf-8', 'replace').strip().lower() or 'default'
        plan = (('messages', {'range': None, 'message_file': args.message_file,
                              'pr_title_env': None, 'pr_body_env': None, 'pr_title_file': None,
                              'pr_body_file': None, 'allow_email_file': None,
                              'body_env': None, 'body_label': 'body',
                              'ident_from_git': True, 'require_commits': False,
                              'editor_used': env.get('GIT_EDITOR') != ':',
                              'cleanup': cleanup}),)
    for mode, extra in plan:
        sc = Scanner(mode, classes, private, allow, out, args.format, args.hard, quiet=True,
                     refs=refs)
        ns = argparse.Namespace(**extra)
        if mode == 'messages':
            run_messages(sc, git, ns, env)
        elif mode == 'diff':
            run_diff(sc, git, ns)
        elif mode == 'names':
            run_names(sc, git, ns, env)
        else:
            run_media(sc, git, ns)
        hard, _ = sc.emit_hits()
        if hard:
            out('leak-guard %s: %d hard hit(s) in %s mode; fix them, or add a reviewed '
                'allowlist entry, or bypass once with --no-verify' % (args.which, hard, mode))
            rc = EXIT_HIT
    if rc == EXIT_OK:
        out('leak-guard %s: OK (private=%s)' % (
            args.which, ('loaded,' + kind) if private else 'not loaded'))
    return rc


def list_classes(out):
    for c in build_classes():
        sevs = ' '.join('%s=%s' % (m, _sev_name(c, m)) for m in
                        ('tree', 'diff', 'messages', 'names'))
        out('%-16s %s  [%s]' % (c.id, sevs, c.what))
    for cid, sev, what in STRUCT_CLASSES + REF_CLASSES:
        out('%-16s %s  [%s]' % (cid, sev, what))
    out('placeholder users: ' + ' '.join(sorted(PH_USER)))
    out('placeholder hosts: ' + ' '.join(sorted(PH_HOST)))
    out('role local parts: ' + ' '.join(sorted(ROLE_LOCAL)) + ' ' + ' '.join(
        p + '*' for p in ROLE_PREFIXES))
    out('lan example values: %d' % len(LAN_EXAMPLES))
    out('private tags: ' + ' '.join(TAGS))


def _sev_name(c, mode):
    s = c._sev.get(mode)
    if callable(s):
        return 'scoped'
    return str(s)


def list_lan_values(root, env, out):
    """Maintenance: the distinct RFC 1918 values in the tree, for reviewing LAN_EXAMPLES."""
    git = Git(root, env)
    rx = re.compile(NB_L + r'(?:10\.' + OCT + r'|192\.168|172\.(?:1[6-9]|2\d|3[01]))\.' + OCT
                    + r'\.' + OCT + NB_R)
    values = {}
    for e, data, target in load_entries(git, enumerate_worktree(git, False)):
        if not isinstance(data, bytes) or is_binary(data):
            continue
        text = data.decode('utf-8', 'replace')
        for m in rx.finditer(text):
            if text[m.end():m.end() + 1] == '/':
                continue
            values[m.group(0)] = values.get(m.group(0), 0) + 1
    for v in sorted(values, key=lambda a: tuple(int(x) for x in a.split('.'))):
        out('%-18s %d%s' % (v, values[v], '' if v in LAN_EXAMPLES else '  NOT in LAN_EXAMPLES'))
    out('%d distinct value(s)' % len(values))


# ---------------------------------------------------------------------------
# Self-test. Every fixture string is ASSEMBLED from fragments and from the
# class definitions at run time, so this file holds no literal leak. The same
# Scanner serves the sweep and these arms.
# ---------------------------------------------------------------------------
PW = STANDIN_WORD            # the private-tier stand-in, spelled joined
SU = STANDIN_USER            # a login and home-segment stand-in
SH = STANDIN_HOST            # a host stand-in
PERSON = 'Orvald' + ' ' + 'Pentwistle'
PLAIN_USER = 'thorn' + 'wick'   # a login NO tier in the self-test knows
RED1 = '<private#1@host>'
# The reference arms drive a CANNED forge through the resolver seam, so the
# self-test asks the network nothing and every verdict is an oracle written
# here rather than a page that can change under it.
RO = REF_SAMPLE_OWNER                    # the stand-in owner
R_SELF = 'qz' + 'rkv-here'               # the repository being scanned
R_PUB = 'qz' + 'rkv-open'                # 200: the forge serves it
R_PRIV = REF_SAMPLE_REPO                 # 404: private
R_GONE = 'qz' + 'rkv-absent'             # 404: never there
R_SLOW = 'qz' + 'rkv-throttled'          # 429: the forge did not answer
R_WITHDRAWN = 'qz' + 'rkv-withdrawn'     # 410: taken down, and still a not-found
R_ONEWORD = 'qz' + 'rkvsolo'             # no separator: the shape cannot see it
CANNED_FORGE = {(RO, R_SELF): 200, (RO, R_PUB): 200, (RO, R_PRIV): 404, (RO, R_GONE): 404,
                (RO, R_SLOW): 429, (RO, R_WITHDRAWN): 410, (RO, R_ONEWORD): 404}
EXPECTED_ARMS = 314


COND_RX = re.compile(r'^  conversation:$.*?^    if: >-\n(.*?)^    runs-on:', re.S | re.M)
ON_RX = re.compile(r'^on:\n((?:[ ].*\n|\n)*)', re.M)
TRIGGER_RX = re.compile(r'^  ([a-z_]+):', re.M)


def _conversation_condition(path):
    """The conversation job's `if:` as one line, read out of the shipped
    workflow. Restating it in the test would let the two drift apart, which is
    the whole point of reading it."""
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            m = COND_RX.search(fh.read())
    except OSError:
        return None
    return ' '.join(m.group(1).split()) if m else None


def _workflow_triggers(path):
    """The event names in that workflow's `on:` block, as a set. None when the
    file or the block cannot be read: the caller fails the arm rather than
    comparing against an empty set."""
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            m = ON_RX.search(fh.read())
    except OSError:
        return None
    return set(TRIGGER_RX.findall(m.group(1))) if m else None


def _workflow_folded_value(path, name):
    """The folded (`>-`) value that workflow gives the key `name`, as YAML
    reads it: the lines under the key joined with single spaces. None when the
    file or the key cannot be read, so the caller fails the arm rather than
    testing a value the workflow does not ship."""
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            lines = fh.read().split('\n')
    except OSError:
        return None
    key = re.compile(r'^( *)' + re.escape(name) + r': >-$')
    for i, line in enumerate(lines):
        m = key.match(line)
        if not m:
            continue
        parts = []
        for nxt in lines[i + 1:]:
            if nxt.strip() and len(nxt) - len(nxt.lstrip(' ')) <= len(m.group(1)):
                break
            if nxt.strip():
                parts.append(nxt.strip())
        return ' '.join(parts) or None
    return None


# Text people write around the repository, as an expression can reach it: a
# body or a title by name in any rendering (`body`, `body_html`, `body_text`;
# property names are not case sensitive), the old text an `edited` event
# carries under `changes`, a whole object that holds such text
# (`toJSON(github.event)`), or index syntax, which this reader cannot follow
# and so counts. A `github` inside a longer name (`steps.github-app`,
# `inputs.github-token`) is not the context, and quoted literals are removed
# before the match, so a compare with `'github-actions[bot]'` reads nothing.
EVENT_TEXT_RX = re.compile(
    r'(?i)(?<![\w.-])github\.event\.(?:(?:comment|issue|pull_request|review|discussion)'
    r'\.(?:body|title)\w*|changes)\b'
    r'|(?<![\w.-])github(?:\.event(?:\.(?:comment|issue|pull_request|review|discussion))?)?'
    r'(?![\w.\[-])'
    r'|(?<![\w.-])github(?:\.event(?:\.\w+)*)?\s*\[')
# One `${{ }}` expression. It ends at the first `}}` outside a quoted literal,
# the way the runner finds the end: a `}}` inside `'...'` is text, and every
# quote opens or closes a literal, so the escaped quote `''` is the close of
# one literal and the open of the next.
EXPR_RX = re.compile(r"\$\{\{((?:'[^']*'|[^'])*?)\}\}", re.S)
QUOTED_RX = re.compile(r"'(?:[^']|'')*'")
BLOCK_KEY_RX = re.compile(r'^(\s*)(?:-\s+)?([A-Za-z_][\w-]*):\s*[|>][-+0-9]*(?:\s+#.*)?\s*$')
# A JOB's condition: four spaces under `jobs: <id>:`, no list dash.
JOB_IF_RX = re.compile(r'^    if:')
# Any other condition: a step's, written with or without `${{ }}`.
STEP_IF_RX = re.compile(r'^(\s*(?:-\s+)?if:\s*)(.*)$')


def _as_expression(value):
    """A condition's text as the `${{ }}` expression it is evaluated as."""
    return value if '${{' in value or not value.strip() else '${{ ' + value + ' }}'


def _printed_event_text(text):
    """The 1-based lines of one workflow where an expression reads text people
    write (see EVENT_TEXT_RX) into a value the run log prints. A step's `env:`
    values, an action's `with:` inputs, a `run:` script and a step's condition
    (traced with its values when a run is debug logged; it is an expression
    with or without `${{ }}`) are printed with every expression already
    expanded, so a copy of the text lands in the public log and outlives an
    edit or a delete of the text itself. Only a JOB's `if:` is evaluated where
    no log prints it: the service evaluates it before a runner takes the job,
    and the job the runner receives carries its steps' conditions but no job
    condition, so nothing the runner logs, debug or not, can trace it. It may
    read the text; so may a YAML comment. A shell comment inside a `run:`
    block is still part of the printed script and counts."""
    lines = text.replace('\r\n', '\n').split('\n')
    printed = []
    block = None  # (column of the key, 'job-if' | 'step-if' | None) inside a block scalar
    for line in lines:
        indent = len(line) - len(line.lstrip(' '))
        if block is not None:
            if line.strip() == '' or indent > block[0]:
                printed.append('' if block[1] == 'job-if'
                               else _as_expression(line) if block[1] == 'step-if' else line)
                continue
            block = None
        if line.strip().startswith('#'):
            printed.append('')
            continue
        m = BLOCK_KEY_RX.match(line)
        job_if = bool(JOB_IF_RX.match(line))
        if m:
            block = (m.start(2), 'job-if' if job_if
                     else 'step-if' if m.group(2) == 'if' else None)
        s = STEP_IF_RX.match(line)
        if job_if:
            printed.append('')
        elif s and not m:
            printed.append(s.group(1) + _as_expression(s.group(2)))
        else:
            printed.append(line)
    joined = '\n'.join(printed)
    return sorted({joined.count('\n', 0, m.start()) + 1
                   for m in EXPR_RX.finditer(joined)
                   if EVENT_TEXT_RX.search(QUOTED_RX.sub("''", m.group(1)))})


def _workflows_printing_event_text(wf_dir):
    """`file:line` for every place a workflow under wf_dir prints text people
    write (see _printed_event_text). None when the folder cannot be read, so
    the caller fails the arm rather than passing on a tree it never saw."""
    try:
        names = sorted(n for n in os.listdir(wf_dir) if n.endswith(('.yml', '.yaml')))
        found = []
        for n in names:
            with open(os.path.join(wf_dir, n), 'r', encoding='utf-8') as fh:
                found += ['%s:%d' % (n, ln) for ln in _printed_event_text(fh.read())]
    except OSError:
        return None
    return found if names else None


def _eval_condition(cond, event, login, body):
    """Evaluate that condition for one synthetic event. Only the operators AND
    the context fields the condition uses are implemented, and anything it grows
    that is not here raises rather than guessing, so the arm fails loudly instead
    of passing on a condition it did not understand: a new field read as empty
    would quietly satisfy every case."""
    if cond is None:
        raise ValueError('no condition')
    ctx = {"github.event_name": event,
           "github.event.comment.user.login": login,
           "github.event.comment.body": body}

    def atom(tok):
        tok = tok.strip()
        if tok.startswith("'") and tok.endswith("'"):
            return tok[1:-1]
        if tok in ctx:
            return ctx[tok]
        raise ValueError('unknown token %r' % tok)

    def expr(t):
        t = t.strip()
        while t.startswith('(') and _matching(t) == len(t) - 1:
            t = t[1:-1].strip()
        for op, fn in (('||', any), ('&&', all)):
            parts = _split_top(t, op)
            if len(parts) > 1:
                return fn(expr(p) for p in parts)
        if t.startswith('!'):
            return not expr(t[1:])
        if t.startswith('contains(') and t.endswith(')'):
            a, b = _split_top(t[len('contains('):-1], ',')
            return atom(b) in atom(a)
        for op in ('==', '!='):
            parts = _split_top(t, op)
            if len(parts) == 2:
                eq = atom(parts[0]) == atom(parts[1])
                return eq if op == '==' else not eq
        raise ValueError('unsupported expression %r' % t)
    return expr(cond)


def _matching(t):
    depth = 0
    for i, ch in enumerate(t):
        depth += (ch == '(') - (ch == ')')
        if depth == 0 and ch == ')':
            return i
    return -1


def _split_top(t, op):
    out, depth, start, quote, i = [], 0, 0, False, 0
    while i < len(t):
        ch = t[i]
        if ch == "'":
            quote = not quote
        elif not quote:
            depth += (ch == '(') - (ch == ')')
            if depth == 0 and t.startswith(op, i):
                out.append(t[start:i])
                i += len(op)
                start = i
                continue
        i += 1
    out.append(t[start:])
    return [o for o in out]


def _png(chunks):
    def chunk(typ, body):
        return struct.pack('>I', len(body)) + typ + body + struct.pack(
            '>I', zlib.crc32(typ + body) & 0xffffffff)
    ihdr = chunk(b'IHDR', struct.pack('>IIBBBBB', 1, 1, 8, 0, 0, 0, 0))
    idat = chunk(b'IDAT', zlib.compress(b'\0\0'))
    return (b'\x89PNG\r\n\x1a\n' + ihdr + b''.join(chunk(t, b) for t, b in chunks) + idat
            + chunk(b'IEND', b''))


def _gif(extra=b''):
    head = b'GIF89a' + struct.pack('<HHBBB', 1, 1, 0x80, 0, 0) + b'\0\0\0\xff\xff\xff'
    img = b'\x2c' + struct.pack('<HHHHB', 0, 0, 1, 1, 0) + b'\x02\x02\x44\x01\x00'
    loop = b'\x21\xff\x0bNETSCAPE2.0\x03\x01\x00\x00\x00'
    return head + loop + extra + img + b'\x3b'


def _gif_comment(text):
    return b'\x21\xfe' + bytes([len(text)]) + text + b'\0'


def _jpeg(tiff):
    app1 = b'Exif\0\0' + tiff
    return (b'\xff\xd8\xff\xe1' + struct.pack('>H', len(app1) + 2) + app1
            + b'\xff\xda\x00\x02\xff\xd9')


def _tiff_gps(make):
    body = make.encode() + b'\0'
    n = 2
    ifd = struct.pack('<H', n)
    ifd += struct.pack('<HHII', 0x010F, 2, len(body), 8 + 2 + 12 * n + 4)
    ifd += struct.pack('<HHII', 0x8825, 4, 1, 38)
    ifd += struct.pack('<I', 0)
    return b'II*\0' + struct.pack('<I', 8) + ifd + body


def _tiff_plain():
    return (b'II*\0' + struct.pack('<I', 8) + struct.pack('<H', 1)
            + struct.pack('<HHII', 0x0112, 3, 1, 1) + struct.pack('<I', 0))


def _box(t, body):
    return struct.pack('>I', len(body) + 8) + t + body


def _mp4(dirty, text=b'+00.0000+000.0000/'):
    ftyp = _box(b'ftyp', b'qt  \0\0\0\0qt  ')
    if dirty:
        return ftyp + _box(b'moov', _box(b'mvhd', b'\0' * 100) + _box(
            b'udta', _box(b'\xa9xyz', b'\0\x12\x15\xc7' + text)))
    return ftyp + _box(b'moov', _box(b'mvhd', b'\0' * 100)) + _box(
        b'mdat', b'\xa9xyz GPS location bytes that live inside media data')


def _fixture_tree():
    """Returns (files, expected) for the tree surfaces. Paths are repo relative."""
    lan_real = _addr(10, 77, 13, 9)
    cg = _addr(100, 64, 0, 1)
    ov = OVERLAY_WORDS[0]
    dns = SU + '.' + DNS_LABEL + '.' + DNS_TLD
    files = {}
    exp = []

    def put(path, text, *classes):
        files[path] = text.encode('utf-8') if isinstance(text, str) else text
        for c in classes:
            exp.append((c, path))

    put('src/lib.rs', '//! crate docs, measured on ' + PW + '\n'
        '/// doc: see ' + P_MAC + SU + '/src for the setup\n'
        '// note: nothing here\n'
        'fn main() { let peer = "' + cg + '"; }\n',
        'home-mac', 'cgnat-addr', 'private#1@host')
    put('tools/gen.py', '# tuned on ' + P_LINUX + SU + '/x by ' + PW + '\n'
        "ap.add_argument('--peer', help='peer at " + lan_real + "')\n"
        '# join the ' + ov + ' first\n',
        'home-linux', 'lan-addr', 'overlay-word', 'private#1@host')
    put('src/x.cpp', '// C:' + BSL + 'Users' + BSL + SU + BSL + 'x\n', 'home-win')
    put('scripts/run.sh', '# temp ' + P_TEMP + 'ab/cdefgh123456/T/ on ' + PW + '\n',
        'temp-root', 'private#1@host')
    put('.github/workflows/x.yml', '# resolve host.' + dns + '\n# owner tag' + ':'
        + 'lab-runner\n# ' + OVERLAY_WORDS[1] + ' up\n',
        'overlay-dns', 'acl-tag', 'overlay-word')
    put('README.md', 'ssh ' + SU + '@' + SH + '\nmail ' + SU + '@gmail' + '.com\n'
        'contact ' + PERSON + ' for access\n',
        'login-at-host', 'email-personal', 'private#3@person')
    put('cfg/x.xml', '<!-- tcp/' + SH + '.local:7447 -->\n', 'mdns-local')
    put('tools/rt4/keys.json', '{"' + lan_real + '": {"cmd": "join the ' + ov + ' '
        + BSL + 'u0026' + BSL + 'u0026 now"}}\n')
    put('results/run.json', '{"invocations": [{"argv": ["' + BSL + '/home' + BSL + '/' + SU
        + BSL + '/bin"], "uname": "Linux ' + SH + ' 5.15"}], "skips": [{"reason": "' + PW
        + ' was busy' + BSL + 'nssh ' + SU + '@' + SH + '"}]}\n',
        'home-linux', 'host-field', 'login-at-host', 'private#1@host')
    put('results/run.log', 'cd ' + TILDE + '/' + SU + '-notes/run\nrobot=' + ESC + '[1m' + PW
        + ESC + '[0m done\n', 'home-tilde', 'private#1@host')
    put('notes/deb.md', 'seen [' + PW[0] + ']' + PW[1:] + ' twice\n', 'private#1@host')
    put('logs/x.log', 'ts=1 body={"path": "' + BSL + '/home' + BSL + '/' + SU + BSL + '/x"}\n',
        'home-linux')
    b64 = base64.b64encode((PW + ' inside the image').encode()).decode()
    put('img/d.svg', '<svg><desc>drawn on ' + PW + '</desc><text>x</text>'
        '<image href="data:image/png;base64,' + b64 + '"/></svg>\n', 'private#1@host')
    put('blob/a.bin', b'\0\0' + PW.encode() + b' here\0' + (P_LINUX + SU + '/x').encode()
        + b'\0', 'private#1@host', 'home-linux')
    put('blob/b.bin', b'\0' + PW.encode('utf-16-le') + b'\0\0', 'private#1@host')
    put('media/t.png', _png([(b'tEXt', b'Comment\0rendered on ' + PW.encode()),
                             (b'zTXt', b'Note\0\0' + zlib.compress(
                                 (P_LINUX + SU + '/run').encode()))]),
        'private#1@host', 'home-linux')
    put('media/c.gif', _gif(_gif_comment(b'made on ' + PW.encode())), 'private#1@host')
    put('media/app.gif', _gif(b'\x21\xff\x0bXMP DataXMP\x03\x01\x00\x00\x00'))
    put('media/g.jpg', _jpeg(_tiff_gps(PW)))
    put('media/l.mp4', _mp4(True))
    put('docs/' + PW + '-notes.md', 'clean body\nrange 3' + DASH_EN + '5\n')
    put(PW + '/x.txt', 'clean\n')
    exp.append(('private#1@host', 'docs/' + RED1 + '-notes.md'))
    exp.append(('private#1@host', RED1 + '/x.txt'))
    put('forms.txt', PW + '\n' + PW[:6] + '-' + PW[6:] + '\n' + PW[:6] + '_' + PW[6:] + '\n'
        + PW.upper() + '\n', 'private#1@host')
    put('tools/hooks/x', 'a guard file with a dash ' + DASH_EM + '\n', 'style-dash')
    put('style.md', 'a report line ' + DASH_EN + '\n')
    put('clean/ok.md', ' '.join((
        _addr(100, 64, 0, 0) + '/10', _addr(100, 64, 0, 0), _addr(100, 127, 255, 255),
        _addr(192, 0, 2, 17), _addr(198, 51, 100, 7), _addr(203, 0, 113, 9),
        _addr(10, 0, 0, 1), _addr(192, 168, 123, 18), _addr(192, 168, 1, 0) + '/24',
        '<name>.local', 'robot-a.local', 'settings.local.json', TILDE + '/service',
        P_MAC + 'dev/x', P_LINUX + 'ubuntu/x', TILDE + '/.config', 'licensing@'
        + PROJECT_DOMAIN, 'x@example.invalid', 'git@' + 'github.com:org/repo',
        'ssh ubuntu@box-x86', '"uname": "Linux box-arm 5.15"', 'tag' + ':' + 'x')) + '\n')
    # identity values in a FILE or DIRECTORY name, none of them known to the tier:
    # the location printed beside a masked value must not carry them, on a name
    # hit, on a content hit inside such a file, and on a media container's line
    put('n/' + lan_real + '.md', 'clean body\n', 'lan-addr')
    put('n/' + PLAIN_USER + '@gmail' + '.com.txt', 'clean body\n', 'email-personal')
    put('n/Users/' + PLAIN_USER + '/notes.md', 'peer ' + cg + '\n', 'home-mac', 'cgnat-addr')
    put('n/' + lan_real + '.png', _png([(b'tEXt', b'Software\0plain')]))
    put('media/clean.png', _png([]))
    put('media/loop.gif', _gif())
    put('media/mdat.mp4', _mp4(False))
    put('media/clean.jpg', _jpeg(_tiff_plain()))
    return files, exp


def _write_files(root, files):
    for path, data in files.items():
        full = os.path.join(root, path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, 'wb') as fh:
            fh.write(data.encode('utf-8') if isinstance(data, str) else data)


def self_test(out, base_env, argv0):
    failures = []
    arms = [0]
    surfaces = set()

    def arm(name, ok, detail=''):
        arms[0] += 1
        if not ok:
            failures.append('%s %s' % (name, detail))

    asked = []
    budgets = []

    def canned(owner, repo, remaining=None):
        """The injected forge. Records every question, and the budget it was
        handed, so an arm can prove which references were resolved, which were
        never asked about at all, and that the time budget reaches the request
        rather than only the decision to start one."""
        asked.append(owner.lower() + '/' + repo.lower())
        budgets.append(remaining)
        return CANNED_FORGE.get((owner.lower(), repo.lower()))

    private_env = ('word:' + PW + ' @host\nword:' + SU + ' @login\nword:' + PERSON
                   + ' @person\n')
    with tempfile.TemporaryDirectory() as tmp:
        home = os.path.join(tmp, 'home')
        os.makedirs(home)
        env = {k: v for k, v in base_env.items() if not k.startswith('LEAK_')}
        env.update({'HOME': home, 'GIT_CONFIG_GLOBAL': os.devnull, 'GIT_CONFIG_NOSYSTEM': '1',
                    'GIT_AUTHOR_NAME': 'Self Test', 'GIT_COMMITTER_NAME': 'Self Test',
                    'GIT_AUTHOR_EMAIL': 'self-test@' + FORGE_NOREPLY,
                    'GIT_COMMITTER_EMAIL': 'self-test@' + FORGE_NOREPLY})
        penv = dict(env, LEAK_PATTERNS=private_env)
        repo = os.path.join(tmp, 'repo')
        os.makedirs(repo)
        git = Git(repo, env)
        git.run(['init', '-q'])
        git.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        files, expected = _fixture_tree()
        _write_files(repo, files)
        os.symlink(P_LINUX + SU + '/target', os.path.join(repo, 'link'))
        expected += [('home-linux', 'link'), ('private#2@login', 'link')]
        git.run(['add', '-A'])
        git.run(['commit', '-q', '-m', 'fixture'])

        def run(argv, e=None, cwd=None, **kwargs):
            lines = []
            rc = main_inner(argv, cwd or repo, e or env, lines.append, argv0,
                            fetch=kwargs.get('fetch', canned))
            return rc, lines

        def hits(lines, word='HIT'):
            found = set()
            for ln in lines:
                m = re.match(word + r' (\S+) (.+?):(\d+)(?=:\s|:$|\s\[|$)', ln)
                if m:
                    found.add((m.group(1), m.group(2), int(m.group(3))))
            return found

        # A commit hit is labelled 'commit:' + sha[:12], and a sha prefix is ALL
        # DIGITS about 0.35 percent of the time. With a non greedy path capture and
        # a bare colon lookahead the parser then stopped at the FIRST colon and read
        # the sha itself as the line number, so every plain commit hit on that commit
        # landed at a bogus line on a path of 'commit'. Identity hits survived it,
        # because their path continues past the sha and backtracking recovers, which
        # is why it surfaced as two body line arms failing at random on a required
        # Lint context rather than as anything legible. Pinned here on a synthetic
        # all digit label so the lookahead cannot be loosened again.
        digit_label = 'commit:' + '1' * 12
        arm('selftest-hits-parses-an-all-digit-commit-label',
            hits(['HIT style-dash ' + digit_label + ':5: a body line',
                  'HIT email-personal ' + digit_label + ' author email:0: a value'])
            == {('style-dash', digit_label, 5),
                ('email-personal', digit_label + ' author email', 0)},
            str(hits(['HIT style-dash ' + digit_label + ':5: a body line'])))

        def bare_private(lines):
            """True when every private HIT line is label, location and an optional
            bracket tag and NOTHING else: no matched text, no surrounding line."""
            mine = [ln for ln in lines if ln.startswith('HIT private#')]
            shape = re.compile(r'^HIT private#\S+ .+:\d+(?: \[[a-z]+\])?$')
            return bool(mine) and all(shape.match(ln) and ': ' not in ln for ln in mine)

        # --- tree: every class on its surface, worktree, ref and staged readers ----
        for label, argv in (('worktree', ['tree', '--no-allow']),
                            ('ref', ['tree', '--ref', 'HEAD', '--no-allow']),
                            ('staged', ['tree', '--staged', '--no-allow'])):
            rc, lines = run(argv, penv)
            got = hits(lines)
            gotcp = set((c, p) for c, p, _ in got)
            missing = [e for e in expected if e not in gotcp]
            arm('tree-%s-expected' % label, rc == EXIT_HIT and not missing,
                'rc=%d missing=%s' % (rc, missing))
            clean_hits = [c for c, p, _ in got if p == 'clean/ok.md']
            arm('tree-%s-negative-controls' % label, not clean_hits, str(clean_hits))
            for c, p in expected:
                surfaces.add(os.path.splitext(p)[1] or p.split('/')[0])
        rc, lines = run(['tree', '--no-allow'], penv)
        got = hits(lines)
        arm('forms-joined-dashed-underscored-upper',
            all(('private#1@host', 'forms.txt', n) in got for n in (1, 2, 3, 4)))
        arm('json-line-number-real', ('host-field', 'results/run.json', 1) in got)
        arm('json-leaf-walk-reaches-an-escaped-newline',
            ('login-at-host', 'results/run.json', 1) in got)
        arm('guard-file-dash-hard', any(ln.startswith('HIT style-dash tools/hooks/x')
                                        for ln in lines))
        arm('report-dash-not-hard', any(ln.startswith('REPORT style-dash style.md')
                                        for ln in lines)
            and any(ln.startswith('REPORT home-tilde clean/ok.md') for ln in lines))
        # contract 1: no private text anywhere in the output
        arm('private-output-redacted', not any(PW.lower() in ln.lower() or SU in ln
                                               or home in ln for ln in lines))
        # contract 1b: a private hit line carries no text at all, not even the
        # surrounding line with the match redacted
        arm('private-hit-line-carries-no-text', bare_private(lines))
        # contract 1c: an identity-bearing generic hit prints its VALUE only where
        # the private tier is loaded and the output is a terminal (text format).
        # With no tier (the lint step, a fork pull request) or in a CI log (github
        # format) it prints a masked shape; style-dash and overlay-word keep their
        # text everywhere. `clear` holds every identity value the fixture plants.
        lan_real, cg = _addr(10, 77, 13, 9), _addr(100, 64, 0, 1)
        clear = (SU, SH, lan_real, cg, 'cdefgh123456', 'lab-runner', PLAIN_USER)

        def value_free(lines):
            return not any(ln.startswith(('HIT', 'REPORT', '::error'))
                           and any(v in ln for v in clear) for ln in lines)

        home_mac = P_MAC + SU + '/'
        masked_mac = '(value masked, %d chars: %s)' % (len(home_mac),
                                                       MASK_RX.sub('x', home_mac))
        ov = OVERLAY_WORDS[0]
        rc, lines_nt = run(['tree', '--no-allow'])
        arm('b1-no-tier-text-format-masks-identity-values', value_free(lines_nt)
            and any(ln == 'HIT home-mac src/lib.rs:2: ' + masked_mac for ln in lines_nt)
            and any(ln.startswith('HIT overlay-word tools/gen.py:3: ' + ov) for ln in lines_nt)
            and any(ln.startswith('REPORT style-dash style.md:1: ' + DASH_EN) for ln in lines_nt),
            str([ln for ln in lines_nt if not value_free([ln])][:3]))
        rc, lines_nt = run(['tree', '--no-allow', '--format', 'github'])
        arm('b1-no-tier-github-format-masks-identity-values', value_free(lines_nt)
            and any(ln == '::error file=src/lib.rs,line=2::home-mac: ' + gh_escape(masked_mac)
                    for ln in lines_nt)
            and any(ln.startswith('::error file=tools/gen.py,line=3::overlay-word: ' + ov)
                    for ln in lines_nt),
            str([ln for ln in lines_nt if not value_free([ln])][:3]))
        arm('b1-mask-shape-oracle', mask_shape(P_MAC + 'ab1/x') == '(value masked, 12 chars: '
            '/xxxxx/xxx/x)' and mask_shape('r' + chr(0xE9) + 's-9@h.ts') == '(value masked, '
            '10 chars: xxx-x@x.xx)')
        # contract 1e: the key path of an unlocated JSON leaf is a location that can
        # carry a name, so it prints only where a value would (tier loaded, text),
        # whatever the class of the hit that landed on the leaf.
        rc, lines_jt = run(['tree', '--no-allow'])
        rc, lines_jg = run(['tree', '--no-allow', '--format', 'github'])
        arm('b1-json-key-path-tail-follows-the-context-not-the-hit-class',
            any(ln == 'HIT overlay-word tools/rt4/keys.json:0: ' + ov + ' [json]'
                for ln in lines_jt)
            and any(ln.startswith('::error file=tools/rt4/keys.json,line=1::overlay-word: ' + ov)
                    and ln.endswith(' [json]') for ln in lines_jg)
            and not any(lan_real in ln for ln in lines_jt + lines_jg)
            and any(ln == 'HIT overlay-word tools/rt4/keys.json:0: ' + ov + ' [json $.'
                    + lan_real + '.cmd]' for ln in lines),
            str([ln for ln in lines_jt + lines_jg + lines if 'keys.json' in ln][:4]))
        # contract 1d: a value in a FILE or DIRECTORY name prints in the location
        # only where the value itself would (tier loaded, text); everywhere else
        # the location carries <class:shape> in its place, on the name hit, on a
        # content hit inside that file, and in a CI log where the masked location
        # rides the message (a file property names a file the forge anchors to)
        home_plain = P_MAC + PLAIN_USER + '/'
        mail_plain = PLAIN_USER + '@gmail' + '.com'
        masked_lan_md = 'n/<lan-addr:' + shape_of(lan_real) + '>.md'
        masked_mail_txt = 'n/<email-personal:' + shape_of(mail_plain) + '>.txt'
        masked_home_dir = 'n<home-mac:' + shape_of(home_plain) + '>notes.md'
        arm('b1-tier-loaded-text-shows-a-file-name-control',
            any(ln == 'HIT lan-addr n/' + lan_real + '.md:0: ' + lan_real + ' [name]'
                for ln in lines)
            and any(ln == 'HIT cgnat-addr n/Users/' + PLAIN_USER + '/notes.md:1: ' + cg
                    for ln in lines))
        rc, lines_nt = run(['tree', '--no-allow'])
        arm('b1-no-tier-text-masks-a-value-in-a-file-or-directory-name',
            any(ln == 'HIT lan-addr ' + masked_lan_md + ':0: ' + mask_shape(lan_real)
                + ' [name]' for ln in lines_nt)
            and any(ln == 'HIT email-personal ' + masked_mail_txt + ':0: '
                    + mask_shape(mail_plain) + ' [name]' for ln in lines_nt)
            and any(ln == 'HIT home-mac ' + masked_home_dir + ':0: ' + mask_shape(home_plain)
                    + ' [name]' for ln in lines_nt)
            and not any(lan_real in ln or PLAIN_USER in ln for ln in lines_nt),
            str([ln for ln in lines_nt if ln.startswith('HIT') and 'n/' in ln][:4]))
        arm('b1-no-tier-a-content-hit-location-is-masked-too',
            any(ln == 'HIT cgnat-addr ' + masked_home_dir + ':1: ' + mask_shape(cg)
                for ln in lines_nt))
        rc, lines_nt = run(['tree', '--no-allow', '--format', 'github'])
        arm('b1-no-tier-github-a-masked-location-rides-the-message-not-the-file-property',
            any(ln == '::error ::lan-addr ' + masked_lan_md + ':0: ' + mask_shape(lan_real)
                + ' [name]' for ln in lines_nt)
            and any(ln == '::error ::cgnat-addr ' + masked_home_dir + ':1: ' + mask_shape(cg)
                    for ln in lines_nt)
            and not any(ln.startswith('::error file=n/') or lan_real in ln or PLAIN_USER in ln
                        for ln in lines_nt),
            str([ln for ln in lines_nt if 'n/' in ln or 'n<' in ln][:4]))
        # contract 2: a private match inside a path is redacted on every printed line
        arm('private-path-redacted', any(ln.startswith('REPORT style-dash docs/' + RED1
                                                       + '-notes.md:2') for ln in lines)
            and any(ln.startswith('HIT private#1@host docs/' + RED1 + '-notes.md:0 [name]')
                    for ln in lines)
            and not any(PW in ln for ln in lines))
        rc, lines = run(['tree', '--no-allow', '--format', 'github'], penv)
        arm('github-format-private', any(
            ln == '::error ::private pattern #1 docs/' + RED1 + '-notes.md:0 [name]'
            for ln in lines)
            and any('::error file=src/lib.rs,line=1::private pattern #1' == ln
                    for ln in lines) and not any(PW in ln for ln in lines))
        arm('b1-tier-loaded-github-masks-a-file-name-the-tier-does-not-know',
            any(ln == '::error ::lan-addr ' + masked_lan_md + ':0: ' + mask_shape(lan_real)
                + ' [name]' for ln in lines)
            and not any(lan_real in ln or PLAIN_USER in ln for ln in lines),
            str([ln for ln in lines if 'n/' in ln or 'n<' in ln][:4]))
        # contract 3: missing private source
        rc, lines = run(['tree', '--no-allow'])
        arm('private-missing-loud', rc == EXIT_HIT and any(
            ln.startswith('PRIVATE PATTERNS NOT LOADED') for ln in lines))
        rc, lines = run(['tree', '--no-allow', '--require-private'])
        arm('require-private-norun', rc == EXIT_NORUN)
        rc, lines = run(['tree', '--no-allow', '--no-private'], penv)
        arm('no-private-ignores-loaded-patterns', not any(ln.startswith('HIT private')
                                                          for ln in lines)
            and any('private=NOT-LOADED' in ln for ln in lines))
        arm('no-private-and-require-usage', run(['tree', '--no-private', '--require-private'])[0]
            == EXIT_USAGE)
        rc, lines = run(['tree', '--no-allow', '--require-private'],
                        dict(env, LEAK_PATTERNS_FILE=os.path.join(tmp, 'absent')))
        arm('private-file-env-missing-norun', rc == EXIT_NORUN)
        # contract 4: malformed pattern names the index only
        bad = 'word:' + PW + '\n[[:alpha:]]\n'
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS=bad))
        arm('private-malformed-index-only', rc == EXIT_NORUN and any(
            'private pattern #2 does not compile' in ln for ln in lines)
            and not any('alpha' in ln for ln in lines))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='(a|\n'))
        arm('private-unbalanced-norun', rc == EXIT_NORUN)
        # a tagged hit reports its category, an untagged one does not
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='word:' + PW))
        arm('private-untagged-label', any(ln.startswith('HIT private#1 src/lib.rs:1')
                                          for ln in lines))
        # the default file under the home directory is the third source
        cfg = os.path.join(home, '.config', 'cerulion')
        os.makedirs(cfg)
        with open(os.path.join(cfg, 'leak-patterns.txt'), 'w') as fh:
            fh.write('word:' + PW + ' @device\n')
        os.chmod(os.path.join(cfg, 'leak-patterns.txt'), 0o644)
        rc, lines = run(['tree', '--no-allow'])
        arm('private-default-file-and-mode-warning',
            any('private=LOADED(1,default-file)' in ln for ln in lines)
            and any(ln.startswith('WARNING') and 'chmod 600' in ln for ln in lines)
            and not any(home in ln for ln in lines))
        os.remove(os.path.join(cfg, 'leak-patterns.txt'))
        # contract 5: bad ref, zero units
        rc, lines = run(['tree', '--ref', 'no-such-ref', '--no-allow'])
        arm('bad-ref-norun', rc == EXIT_NORUN)
        with open(os.path.join(tmp, 'list'), 'w') as fh:
            fh.write('absent/file.txt\n')
        rc, lines = run(['tree', '--files-from', os.path.join(tmp, 'list'), '--no-allow'])
        arm('zero-units-norun', rc == EXIT_NORUN)
        rc, lines = run(['tree', '--no-allow'], cwd=tmp)
        arm('outside-worktree-norun', rc == EXIT_NORUN)
        # contract 6: unknown argument, anything after --self-test
        arm('unknown-arg-usage', run(['tree', '--bogus'])[0] == EXIT_USAGE)
        arm('unknown-mode-usage', run(['sweep'])[0] == EXIT_USAGE)
        arm('self-test-trailing-usage', run(['--self-test', 'x'])[0] == EXIT_USAGE)
        arm('no-mode-usage', run([])[0] == EXIT_USAGE)
        # contract 7: a dead control exits 3
        lines = []
        rc = main_inner(['tree', '--no-allow'], repo, env, lines.append, argv0,
                        neuter='home-mac', fetch=canned)
        arm('dead-control-norun', rc == EXIT_NORUN and any('CONTROL FAILED' in ln and
                                                          'home-mac' in ln for ln in lines))
        lines = []
        rc = main_inner(['tree', '--no-allow'], repo, penv, lines.append, argv0,
                        neuter='private-canary', fetch=canned)
        arm('dead-private-canary-norun', rc == EXIT_NORUN and any(
            'CONTROL FAILED' in ln and 'private-canary' in ln for ln in lines))
        # --- untracked -------------------------------------------------------------
        with open(os.path.join(repo, 'untracked.md'), 'w') as fh:
            fh.write('scratch on ' + PW + '\n')
        got0 = hits(run(['tree', '--no-allow'], penv)[1])
        got1 = hits(run(['tree', '--no-allow', '--untracked'], penv)[1])
        arm('untracked-only-with-flag', ('private#1@host', 'untracked.md', 1) in got1
            and not any(p == 'untracked.md' for _, p, _ in got0))
        surfaces.add('untracked')
        os.remove(os.path.join(repo, 'untracked.md'))
        # --- diff: staged added line, new-side line number; range ---------------------
        with open(os.path.join(repo, 'src/lib.rs'), 'a') as fh:
            fh.write('// later: measured on ' + PW + '\n')
        git.run(['add', 'src/lib.rs'])
        got = hits(run(['diff', '--staged', '--no-allow'], penv)[1])
        arm('diff-staged-added-line', ('private#1@host', 'src/lib.rs', 5) in got
            and not any(p == 'README.md' for _, p, _ in got))
        surfaces.add('staged')
        git.run(['commit', '-q', '-m', 'second'])
        git.run(['checkout', '-q', '-b', 'feature'])
        with open(os.path.join(repo, 'new.md'), 'w') as fh:
            fh.write('line one\nsee ' + P_MAC + SU + '/x\n')
        with open(os.path.join(repo, 'blob/c.bin'), 'wb') as fh:
            fh.write(b'\0' + PW.encode() + b' in a new blob\0')
        git.run(['add', '-A'])
        git.run(['commit', '-q', '-m', 'feature work'])
        got = hits(run(['diff', '--range', 'main..feature', '--no-allow'], penv)[1])
        arm('diff-range-added-lines', ('home-mac', 'new.md', 2) in got
            and ('private#1@host', 'blob/c.bin', 0) in got
            and not any(p == 'src/lib.rs' for _, p, _ in got))
        rc, lines = run(['diff', '--no-allow'])
        arm('diff-needs-selector-usage', rc == EXIT_USAGE)
        # --- names: paths, symlink target, branch, range -----------------------------
        rc, lines = run(['names', '--no-allow', '--branch', 'fix/' + PW + '-thing'], penv)
        got = hits(lines)
        arm('names-path-dir-branch', ('private#1@host', 'docs/' + RED1 + '-notes.md', 0) in got
            and ('private#1@host', RED1 + '/x.txt', 0) in got
            and ('private#1@host', 'branch', 0) in got
            and ('private#2@login', 'link', 0) in got)
        arm('names-content-not-scanned', not any(p == 'README.md' for _, p, _ in got))
        surfaces.update(('file-name', 'dir-name', 'symlink', 'branch'))
        with open(os.path.join(repo, PW + '-b.txt'), 'w') as fh:
            fh.write('x\n')
        with open(os.path.join(repo, 'n', cg + '-b.md'), 'w') as fh:
            fh.write('x\n')
        git.run(['add', '-A'])
        git.run(['commit', '-q', '-m', 'add a file'])
        got = hits(run(['names', '--range', 'main..feature', '--no-allow'], penv)[1])
        arm('names-range-added-paths', ('private#1@host', RED1 + '-b.txt', 0) in got
            and not any(p == 'docs/' + RED1 + '-notes.md' for _, p, _ in got))
        rc, lines = run(['names', '--range', 'main..feature', '--no-allow', '--format',
                         'github'])
        arm('b1-names-range-github-masks-an-added-file-name-without-the-tier',
            rc == EXIT_HIT
            and any(ln == '::error ::cgnat-addr n/<cgnat-addr:' + shape_of(cg) + '>-b.md:0: '
                    + mask_shape(cg) + ' [name]' for ln in lines)
            and not any(cg in ln for ln in lines), str(lines[:4]))
        rc, lines = run(['names', '--no-allow', '--branch-env', 'LG_BRANCH'],
                        dict(penv, LG_BRANCH='topic/' + PW))
        arm('names-branch-env', ('private#1@host', 'branch', 0) in hits(lines))
        # --- messages: subject, body with a pasted log line, identities ---------------
        mail_env = dict(env, GIT_AUTHOR_EMAIL=SU + '@gmail' + '.com',
                        GIT_AUTHOR_NAME=PERSON,
                        GIT_COMMITTER_EMAIL=PERSON.lower().replace(' ', '.') + '@'
                        + PROJECT_DOMAIN)
        Git(repo, mail_env).run(['commit', '-q', '--allow-empty', '-m',
                                 'perf: measured on ' + PW + '\n\nSquashed:\n\n* fix '
                                 + DASH_EM + ' thing\n* log: robot=' + ESC + '[1m' + SH + '.local'
                                 + ESC + '[0m ok\n* path ' + TILDE + '/' + SU + '-notes\n'
                                 '* reviewed with ' + PERSON + '\n'])
        rc, lines = run(['messages', '--range', 'main..feature', '--no-allow'], penv)
        got = hits(lines)
        arm('messages-subject-body', any(c == 'private#1@host' and p.startswith('commit:')
                                         and n == 1 for c, p, n in got)
            and any(c == 'style-dash' and n == 5 for c, p, n in got)
            and any(c == 'mdns-local' and n == 6 for c, p, n in got)
            and any(c == 'home-tilde' and n == 7 for c, p, n in got))
        arm('messages-identity-policy', any(c == 'email-personal' and p.endswith('author email')
                                            for c, p, n in got)
            and any(c == 'email-personal' and p.endswith('committer email') for c, p, n in got)
            and any(c == 'identity-email' and p.endswith('author email') for c, p, n in got)
            and any(c == 'private#3@person' and p.endswith('committer email')
                    for c, p, n in got))
        arm('messages-author-name-is-not-a-person-leak', not any(
            c == 'private#3@person' and p.endswith(' name') for c, p, n in got)
            and any(c == 'private#3@person' and n == 8 and p.startswith('commit:')
                    and ' ' not in p for c, p, n in got))
        ident_hits = set(p for c, p, n in got if c == 'identity-email')
        arm('messages-noreply-identity-passes', len(ident_hits) == 2 and all(
            p.split()[0] == sorted(ident_hits)[0].split()[0] for p in ident_hits),
            str(ident_hits))
        surfaces.update(('commit-subject', 'commit-body', 'author-email', 'committer-email'))
        # --- private entry FORMS: every arm above loads word: entries only, while a real
        # list is mostly text: and regex entries. A second scratch repository drives
        # both forms through the tree scan (the combined slow regex) and through the
        # identity name scan (the per-pattern slow loop, which skips person entries).
        repo2 = os.path.join(tmp, 'repo2')
        os.makedirs(repo2)
        opt = SL + 'opt' + SL + SU
        _write_files(repo2, {
            't.md': ('cd ' + opt + '-scratch\nx' + opt + 'y\nnothing here\n').encode('utf-8'),
            'r.md': ('ssh ' + SU + '@' + SH + '\nwarning: rmw_' + SU + '@0.1.0: text\n'
                     + SU + '@0.2.0\n' + SU + '@' + _addr(10, 77, 13, 9) + '\n').encode('utf-8')})
        name_env = dict(env, GIT_AUTHOR_NAME=PERSON)
        git2 = Git(repo2, name_env)
        git2.run(['init', '-q'])
        git2.run(['add', '-A'])
        git2.run(['commit', '-q', '-m', 'one'])
        git2.run(['commit', '-q', '--allow-empty', '-m', 'two'])
        forms_env = dict(env, LEAK_PATTERNS=(
            'text:' + opt + ' @login\n'
            + '(?<![A-Za-z0-9_-])' + SU + '@(?![0-9]+[.][0-9]+[.][0-9]+(?![0-9.])) @login\n'
            + '(?<![a-z])' + PERSON.split()[0] + '(?![a-z]) @host\n'))
        rc, lines = run(['tree', '--no-allow'], forms_env, repo2)
        got = hits(lines)
        arm('private-text-entry-substring', rc == EXIT_HIT
            and ('private#1@login', 't.md', 1) in got and ('private#1@login', 't.md', 2) in got
            and ('private#1@login', 't.md', 3) not in got)
        arm('private-regex-entry-bounded-login', ('private#2@login', 'r.md', 1) in got
            and ('private#2@login', 'r.md', 4) in got
            and ('private#2@login', 'r.md', 2) not in got
            and ('private#2@login', 'r.md', 3) not in got)
        arm('private-text-regex-output-redacted', not any(
            opt in ln or (SU + '@' + SH) in ln for ln in lines)
            and any(ln.startswith('HIT login-at-host r.md:1: ' + WITHHELD) for ln in lines))
        tree_bare = bare_private(lines)
        rc, lines = run(['messages', '--range', 'HEAD~1..HEAD', '--no-allow'], forms_env, repo2)
        arm('private-text-regex-hit-line-carries-no-text', tree_bare and bare_private(lines))
        arm('private-regex-entry-in-identity-name', rc == EXIT_HIT and any(
            c == 'private#3@host' and p.endswith('author name') for c, p, n in hits(lines))
            and not any(PERSON.split()[0] in ln for ln in lines))
        with open(os.path.join(tmp, 'allow-mail'), 'w') as fh:
            fh.write(SU + '@gmail' + '.com\n')
        got2 = hits(run(['messages', '--range', 'main..feature', '--no-allow',
                         '--allow-email-file', os.path.join(tmp, 'allow-mail')], penv)[1])
        arm('messages-allow-email-file', not any(
            c == 'identity-email' and p.endswith('author email') for c, p, n in got2))
        rc, lines = run(['messages', '--range', 'main..feature', '--pr-title-env', 'T',
                         '--pr-body-env', 'B', '--no-allow'],
                        dict(penv, T='fix on ' + PW, B='body\nbox ' + P_LINUX + SU + '/z\n'))
        got = hits(lines)
        arm('messages-pr-title-body-env', ('private#1@host', 'pr-title', 1) in got
            and ('home-linux', 'pr-body', 2) in got)
        surfaces.update(('pr-title', 'pr-body'))
        with open(os.path.join(tmp, 'msg'), 'w') as fh:
            fh.write('# comment with ' + PW + '\nfeat: ok\n\nbody ' + PW + '\n'
                     '# ------------------------ >8 ------------------------\n'
                     'diff ' + P_MAC + SU + '/x\n')
        rc, lines = run(['messages', '--message-file', os.path.join(tmp, 'msg'), '--no-allow'],
                        penv)
        got = hits(lines)
        # a message FILE outside the hook has no editor signal: it is scanned as
        # written, comment lines included, and a pasted scissors line followed by
        # anything but git's own block is ordinary content
        arm('messages-file-verbatim-comments-and-pasted-scissors',
            ('private#1@host', 'message', 1) in got and ('private#1@host', 'message', 4) in got
            and ('home-mac', 'message', 6) in got and ('private#2@login', 'message', 6) in got
            and len(got) == 4)
        rc, lines = run(['messages', '--no-allow'])
        arm('messages-nothing-norun', rc == EXIT_NORUN)
        rc, lines = run(['messages', '--range', 'feature..feature', '--require-commits',
                         '--no-allow'])
        arm('messages-zero-commits-norun', rc == EXIT_NORUN)
        rc, lines = run(['messages', '--range', 'main..nowhere', '--no-allow'])
        arm('messages-bad-range-norun', rc == EXIT_NORUN)
        rc, lines = run(['messages', '--range', 'main..feature', '--no-allow'],
                        dict(penv, LEAK_PATTERNS=private_env))
        arm('messages-private-redacted', not any(PW.lower() in ln.lower() for ln in lines))
        # --- messages: the one co-author trailer that passes ----------------------------
        # A scratch repository whose base history puts eleven identities on record.
        # Each case is one commit on top of `base`, scanned as `base..<commit>` with the
        # tier loaded, so PERSON is a @person name, SU a @login and PW a @host the
        # tier knows. The bot `keeper` authors the LAST base commit, which is the one
        # a depth-one clone keeps.
        tr = 'Co-' + 'authored-by: '
        co_a = '4242+' + PLAIN_USER + '@' + FORGE_NOREPLY       # PERSON, on record
        second = 'Ysolde' + ' ' + 'Brackwater'
        co_b = '5150+' + 'ybrack' + '@' + FORGE_NOREPLY          # second, on record
        co_login = '4243+' + SU + '@' + FORGE_NOREPLY            # PERSON again, a tier login
        co_named = '4245+' + PERSON.lower().replace(' ', '-') + '@' + FORGE_NOREPLY  # second
        co_evil = co_a + '.evil'                                 # PERSON, a longer domain
        pct_name = PERSON.replace(' ', '%20')
        co_pct = '4244+' + 'pctname' + '@' + FORGE_NOREPLY      # pct_name, on record
        ops_name = PW + ' Ops'                                   # a @host entry in a name
        co_ops = '4246+' + 'opsdesk' + '@' + FORGE_NOREPLY
        dash_name = 'Ysolde ' + DASH_EM + ' Ops'                 # a dash in a name
        co_dash = '4247+' + 'dashname' + '@' + FORGE_NOREPLY
        never_name = 'Quillon' + ' ' + 'Varr'                    # a @never entry below
        co_never = '4248+' + 'qvarr' + '@' + FORGE_NOREPLY
        ov_name = 'Ysolde ' + OVERLAY_WORDS[1].capitalize()      # a REPORT-only word
        co_ov = '4249+' + 'ovname' + '@' + FORGE_NOREPLY
        mapped = '9999+' + 'mapped' + '@' + FORGE_NOREPLY        # only a mailmap says so
        keeper = 'keeper' + '[bot]'
        keeper_addr = '99+' + keeper + '@' + FORGE_NOREPLY       # a bot on record
        fixer = 'fixer' + '[bot]'
        fixer_addr = '88+' + fixer + '@' + FORGE_NOREPLY         # a bot NOT on record
        newcomer = 'Tamsin' + ' ' + 'Oakhurst'
        new_addr = '6060+' + 'tamoak' + '@' + FORGE_NOREPLY      # a person NOT on record
        repo_co = os.path.join(tmp, 'repo-co')
        os.makedirs(repo_co)
        gco = Git(repo_co, env)
        gco.run(['init', '-q'])
        gco.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        for who, addr in ((PERSON, co_a), (second, co_b), (PERSON, co_login),
                          (second, co_named), (PERSON, co_evil), (pct_name, co_pct),
                          (ops_name, co_ops), (dash_name, co_dash), (never_name, co_never),
                          (ov_name, co_ov), (keeper, keeper_addr)):
            Git(repo_co, dict(env, GIT_AUTHOR_NAME=who, GIT_AUTHOR_EMAIL=addr)).run(
                ['commit', '-q', '--allow-empty', '-m', 'feat: from ' + addr.split('+')[0]])
        gco.run(['tag', 'base'])
        # untracked, so it binds every git log in this repository and changes no tree
        with open(os.path.join(repo_co, '.mailmap'), 'w') as fh:
            fh.write(PERSON + ' <' + mapped + '> <' + co_b + '>\n')
        never_env = dict(penv, LEAK_PATTERNS=private_env + 'word:' + never_name + ' @never\n')

        def co_commit(msg, who='Self Test', addr='self-test@' + FORGE_NOREPLY):
            return Git(repo_co, dict(env, GIT_AUTHOR_NAME=who, GIT_AUTHOR_EMAIL=addr)).text(
                ['commit-tree', 'base^{tree}', '-p', 'base', '-m', msg]).strip()

        def co_scan(msg, who='Self Test', addr='self-test@' + FORGE_NOREPLY, e=None):
            return run(['messages', '--range', 'base..' + co_commit(msg, who, addr),
                        '--no-allow'], e or penv, repo_co)

        def body_hits(lines):
            return set((c, n) for c, p, n in hits(lines)
                       if p.startswith('commit:') and ' ' not in p)

        def summary(lines):
            return [ln for ln in lines if ln.startswith('leak_scan messages:')]

        def counted(lines, n):
            """The summary's let-through count is exactly n (absent means 0)."""
            want = 'coauthors_passed=%d' % n
            return any((want in ln) if n else ('coauthors_passed=' not in ln)
                       for ln in summary(lines))

        line_a = tr + PERSON + ' <' + co_a + '>'
        line_b = tr + second + ' <' + co_b + '>'
        line_keeper = tr + keeper + ' <' + keeper_addr + '>'
        squash = 'fix: a change worth making (#12)\n\n' + line_a + '\n' + line_b + '\n'
        rc, lines = co_scan(squash)
        arm('coauthor-collaborator-noreply-trailers-in-a-squash-pass',
            rc == EXIT_OK and not hits(lines) and counted(lines, 2),
            'rc=%d %s %s' % (rc, sorted(body_hits(lines)), summary(lines)))
        rc, lines = co_scan('fix: x (#3)\n\nSigned-off-by: ' + second + ' <' + co_b + '>\n'
                            + line_keeper + '\n')
        arm('coauthor-a-bot-on-record-beside-another-trailer-passes',
            rc == EXIT_OK and not hits(lines) and counted(lines, 1),
            'rc=%d %s' % (rc, sorted(body_hits(lines))))
        rc, lines = co_scan('build(deps): bump (#7)\n\nSigned-off-by: ' + fixer + ' <support@'
                            + FORGE_HOST + '>\n' + tr + fixer + ' <' + fixer_addr + '>\n',
                            fixer, fixer_addr)
        arm('coauthor-a-bot-naming-itself-on-its-own-commit-passes',
            rc == EXIT_OK and not hits(lines) and counted(lines, 1),
            'rc=%d %s' % (rc, sorted(body_hits(lines))))
        # still HARD, each with exactly the findings named on line 3, and nothing let
        # through by the count
        personal = PLAIN_USER + '@gmail' + '.com'
        hard_cases = (
            ('a-personal-address', tr + PERSON + ' <' + personal + '>',
             {'attribution-trailer', 'private#3@person', 'email-personal'}, None),
            ('an-unknown-login', tr + PERSON + ' <7777+stranger@' + FORGE_NOREPLY + '>',
             {'attribution-trailer', 'private#3@person'}, None),
            ('an-on-record-address-under-another-name', tr + second + ' <' + co_a + '>',
             {'attribution-trailer'}, None),
            ('a-lookalike-domain-even-on-record', tr + PERSON + ' <' + co_evil + '>',
             {'attribution-trailer', 'private#3@person'}, None),
            ('an-identity-only-a-mailmap-names', tr + PERSON + ' <' + mapped + '>',
             {'attribution-trailer', 'private#3@person'}, None),
            ('an-unknown-bot', tr + fixer + ' <' + fixer_addr + '>',
             {'attribution-trailer'}, None),
            ('a-bot-address-under-a-person-name-on-its-own-commit',
             tr + PERSON + ' <' + fixer_addr + '>',
             {'attribution-trailer', 'private#3@person'}, (PERSON, fixer_addr)),
            ('a-person-naming-themself-off-record', tr + newcomer + ' <' + new_addr + '>',
             {'attribution-trailer'}, (newcomer, new_addr)),
            # on record, so the trailer class stands down, and the rest of the line
            # is still read: a host entry in the name, a dash in the name
            ('a-host-entry-in-an-on-record-name', tr + ops_name + ' <' + co_ops + '>',
             {'private#1@host'}, None),
            ('a-dash-in-an-on-record-name', tr + dash_name + ' <' + co_dash + '>',
             {'style-dash'}, None),
        )
        for tag, line, want, author in hard_cases:
            rc, lines = co_scan('fix: x\n\n' + line + '\n', *(author or ()))
            got = set(c for c, n in body_hits(lines) if n == 3)
            arm('coauthor-still-hard-' + tag, rc == EXIT_HIT and got == want
                and counted(lines, 0), 'rc=%d got=%s %s' % (rc, sorted(got), summary(lines)))
        # a near miss of the one shape is the trailer class on that line, every time
        near = [ln.replace(tr, 'co-authored-by: ') for ln in (line_a,)] + [
            line_a.replace('Co-', 'Co'), line_a.replace('-by', '-By'), '  ' + line_a,
            line_a.replace(': ', ':  '), line_a + ' ', line_a.replace(' <', '  <'),
            tr + PERSON + ' <' + PLAIN_USER + '@' + FORGE_NOREPLY + '>',
            tr + PERSON + ' <' + co_a.replace('users.', 'xusers.') + '>',
            tr + PERSON + ' <' + co_a.upper() + '>']
        missed = []
        for line in near:
            rc, lines = co_scan('fix: x\n\n' + line + '\n')
            if rc != EXIT_HIT or ('attribution-trailer', 3) not in body_hits(lines):
                missed.append(near.index(line))
        arm('coauthor-every-near-miss-of-the-shape-is-hard', not missed, str(missed))
        # outside the trailer block: above a later paragraph, beside a prose line in
        # the last paragraph, as the subject, and as the subject after blank lines
        rc1, l1 = co_scan('fix: x\n\n' + line_a + '\n\nmore words after it\n')
        rc2, l2 = co_scan('fix: x\n\n' + line_a + '\nplain words beside it\n')
        rc3, l3 = co_scan(line_a + '\n')
        rc4, l4 = co_scan('\n\n' + line_a + '\n')
        arm('coauthor-a-trailer-outside-the-trailer-block-is-hard',
            rc1 == rc2 == rc3 == rc4 == EXIT_HIT
            and ('attribution-trailer', 3) in body_hits(l1)
            and ('attribution-trailer', 3) in body_hits(l2)
            and ('attribution-trailer', 1) in body_hits(l3)
            and ('attribution-trailer', 3) in body_hits(l4),
            '%d %d %d %d' % (rc1, rc2, rc3, rc4))
        # the collaborator's name on an ordinary line of the same message stays hard
        rc, lines = co_scan('fix: x\n\nreviewed with ' + PERSON + '\n\n' + line_a + '\n')
        arm('coauthor-the-name-on-a-prose-line-is-still-hard',
            rc == EXIT_HIT and body_hits(lines) == {('private#3@person', 3)},
            'rc=%d %s' % (rc, sorted(body_hits(lines))))
        # the exemption covers the NAME: a login the tier knows in the address fires,
        # and so does a person entry the address spells, as both do on an author email
        rc, lines = co_scan('fix: x\n\n' + tr + PERSON + ' <' + co_login + '>\n')
        rc2, l2 = co_scan('fix: x\n\n' + tr + second + ' <' + co_named + '>\n')
        arm('coauthor-the-exemption-covers-the-name-and-not-the-address',
            rc == rc2 == EXIT_HIT and body_hits(lines) == {('private#2@login', 3)}
            and body_hits(l2) == {('private#3@person', 3)}
            and counted(lines, 0) and counted(l2, 0),
            'rc=%d %s %s' % (rc, sorted(body_hits(lines)), sorted(body_hits(l2))))
        # the count names only what passed: one trailer through, one held on its line
        rc, lines = co_scan('fix: x\n\n' + line_a + '\n' + tr + ops_name + ' <' + co_ops
                            + '>\n')
        arm('coauthor-the-count-names-only-the-trailers-that-passed',
            rc == EXIT_HIT and body_hits(lines) == {('private#1@host', 4)}
            and counted(lines, 1), 'rc=%d %s %s' % (rc, sorted(body_hits(lines)),
                                                   summary(lines)))
        # a REPORT-only finding on a trailer that passed leaves it counted: only a
        # HARD finding holds a trailer back
        rc, lines = co_scan('fix: x\n\n' + tr + ov_name + ' <' + co_ov + '>\n')
        arm('coauthor-a-report-on-a-passed-trailer-keeps-it-counted',
            rc == EXIT_OK and not hits(lines) and counted(lines, 1)
            and any(c == 'overlay-word' and p.startswith('commit:') and n == 3
                    for c, p, n in hits(lines, 'REPORT')),
            'rc=%d %s' % (rc, summary(lines)))
        # on record in the raw text, and a person in the decoded view: judged in full
        rc, lines = co_scan('fix: x\n\n' + tr + pct_name + ' <' + co_pct + '>\n')
        arm('coauthor-a-line-another-view-reads-differently-is-judged-in-full',
            rc == EXIT_HIT and {('attribution-trailer', 3), ('private#3@person', 3)}
            <= body_hits(lines) and counted(lines, 0),
            'rc=%d %s' % (rc, sorted(body_hits(lines))))
        # a @never entry stands down nowhere: not in a trailer on record, and not in
        # the author name a @person entry leaves alone
        rc, lines = co_scan('fix: x\n\n' + tr + never_name + ' <' + co_never + '>\n',
                            e=never_env)
        rc2, l2 = co_scan('fix: x\n', never_name, co_never, never_env)
        arm('coauthor-a-never-entry-reads-an-on-record-trailer-and-an-author-name',
            rc == rc2 == EXIT_HIT and body_hits(lines) == {('private#4@never', 3)}
            and any(c == 'private#4@never' and p.endswith('author name')
                    for c, p, n in hits(l2)),
            'rc=%d %s %s' % (rc, sorted(body_hits(lines)), sorted(hits(l2))))
        # `never` is also an ordinary word, so it is a tag only as the `@never`
        # suffix: an entry ending in the bare word, or in it glued after an at
        # sign, loads as before, as a literal
        word_never = never_name.split()[0] + ' Never'
        try:
            loads = parse_private('text:now or never\nword:' + word_never + '\nword:'
                                  + never_name + ' @never\nword:' + never_name + ' @NEVER\n'
                                  + 'text:x@never\n')
        except NoRun:
            loads = []
        try:
            parse_private('word:' + never_name + ' person\n')
            bare_person = 'loaded'
        except NoRun:
            bare_person = 'refused'
        arm('private-a-word-tag-counts-only-as-its-suffix',
            [p.tag for p in loads] == [None, None, 'never', 'never', None]
            and loads[0].rx.search('it is now or never') is not None
            and loads[4].rx.search('mail x@never here') is not None
            and loads[1].rx.search('met ' + word_never.lower() + ' today') is not None
            and bare_person == 'refused', '%s %s' % ([p.tag for p in loads], bare_person))
        # a waiver cannot name a @never entry, which stands down nowhere
        ids = set(c.id for c in build_classes())
        try:
            parse_allow('docs/x.md | private@never | a reason long enough\n', ids, set())
            never_waiver = 'accepted'
        except Usage:
            never_waiver = 'refused'
        arm('allow-a-never-waiver-is-refused-and-a-person-waiver-is-not',
            never_waiver == 'refused' and len(parse_allow(
                'docs/x.md | private@person | a reason long enough\n', ids, set())) == 1,
            never_waiver)
        # a depth-one clone holds the last base commit only: what it holds is on
        # record, and what only the deeper history held stays a finding
        shallow = os.path.join(tmp, 'repo-co-shallow')
        git.run(['clone', '-q', '--depth', '1', 'file://' + repo_co, shallow])
        gsh = Git(shallow, dict(env, GIT_AUTHOR_NAME='Self Test',
                                GIT_AUTHOR_EMAIL='self-test@' + FORGE_NOREPLY))
        sha_s = gsh.text(['commit-tree', 'HEAD^{tree}', '-p', 'HEAD', '-m',
                          'fix: x\n\n' + line_a + '\n' + line_keeper + '\n']).strip()
        rc, lines = run(['messages', '--range', 'HEAD..' + sha_s, '--no-allow'], penv, shallow)
        arm('coauthor-a-shallow-history-places-only-what-it-holds',
            rc == EXIT_HIT and gsh.text(['rev-parse', '--is-shallow-repository']).strip()
            == 'true' and body_hits(lines) == {('attribution-trailer', 3),
                                               ('private#3@person', 3)}
            and counted(lines, 1), 'rc=%d %s' % (rc, sorted(body_hits(lines))))
        # never on a surface other than a commit message of the range
        rc, lines = run(['messages', '--conversation', '--skip-code', '--pr-body-env', 'B',
                         '--no-allow'], dict(penv, B=squash), repo_co)
        arm('coauthor-a-pull-request-body-is-never-let-through',
            rc == EXIT_HIT and {('attribution-trailer', 'pr-body', 3),
                                ('attribution-trailer', 'pr-body', 4),
                                ('private#3@person', 'pr-body', 3)} <= hits(lines),
            'rc=%d %s' % (rc, sorted(hits(lines))))
        with open(os.path.join(tmp, 'co-msg'), 'w') as fh:
            fh.write(squash)
        rc_f, lf = run(['messages', '--message-file', os.path.join(tmp, 'co-msg'), '--no-allow'],
                       penv, repo_co)
        rc_t, lt = run(['messages', '--pr-title-env', 'T', '--no-allow'],
                       dict(penv, T=line_a), repo_co)
        arm('coauthor-a-message-file-or-a-title-is-never-let-through',
            rc_f == rc_t == EXIT_HIT and ('attribution-trailer', 'message', 3) in hits(lf)
            and ('attribution-trailer', 'pr-title', 1) in hits(lt), '%d %d' % (rc_f, rc_t))
        # determinism: the same range reads the same in this process and in two fresh
        # ones under different hash seeds, wall clock aside
        sha_m = co_commit('fix: x\n\nreviewed with ' + PERSON + '\n\n' + line_a + '\n'
                          + line_b + '\n')
        argv_m = ['messages', '--range', 'base..' + sha_m, '--no-allow']
        reads = [run(argv_m, penv, repo_co)[1]]
        for seed in ('1', '2'):
            p = subprocess.run([sys.executable, '-B', os.path.abspath(argv0)] + argv_m,
                               cwd=repo_co, env=dict(penv, PYTHONHASHSEED=seed),
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            reads.append(p.stdout.decode('utf-8', 'replace').splitlines())
        reads = [[re.sub(r' wall=\S+', '', ln) for ln in r] for r in reads]
        arm('coauthor-runs-read-identically-across-processes-and-hash-seeds',
            reads[0] == reads[1] == reads[2] and counted(reads[0], 2)
            and ('HIT private#3@person commit:' + sha_m[:12] + ':3') in reads[0],
            str([r[-2:] for r in reads]))
        # the two pure decisions, on hand-written vectors
        tl = 'Signed-off-by: x'
        arm('coauthor-only-the-last-all-trailer-paragraph-after-the-subject-is-the-block',
            trailer_block(['s', '', tl, line_a]) == range(2, 4)
            and trailer_block(['s', '', tl, '', '']) == range(2, 3)
            and trailer_block(['s', 'body', '', tl, line_a]) == range(3, 5)
            and trailer_block(['', 's', '', line_a]) == range(3, 4)
            and trailer_block([tl]) == range(0)
            and trailer_block(['', '', tl]) == range(0)
            and trailer_block(['s', '', tl, 'prose']) == range(0)
            and trailer_block(['s', '', tl, ' continued']) == range(0)
            and trailer_block(['s', '', 'Note:x', line_a]) == range(0)
            and trailer_block(['s', chr(0xA0), tl]) == range(0)
            and trailer_block(['s', '', line_a, chr(0xA0)]) == range(0)
            and trailer_block(['s', chr(0x0B), line_a]) == range(0)
            and trailer_block(['s', chr(0x0C), line_a]) == range(0)
            and trailer_block(['s', ' ' + chr(0x09) + chr(0x0D), line_a]) == range(2, 3)
            and trailer_block(['s', '', line_a, chr(0x0C)]) == range(0)
            and trailer_block([]) == range(0) and trailer_block(['', '']) == range(0))
        rec = {(PERSON, co_a), (keeper, keeper_addr)}.__contains__
        name_at = (len(tr), len(tr) + len(PERSON))
        arm('coauthor-only-the-exact-shape-naming-an-identity-on-record-passes',
            coauthors_on_record(['s', '', line_a], rec, None) == {2: name_at}
            and coauthors_on_record(['s', '', line_a, line_keeper], rec, None)
            == {2: name_at, 3: (len(tr), len(tr) + len(keeper))}
            and coauthors_on_record(['s', '', line_b], rec, None) == {}
            and coauthors_on_record(['s', '', line_b], rec, (second, co_b)) == {}
            and coauthors_on_record(['s', '', tr + fixer + ' <' + fixer_addr + '>'], rec,
                                    (fixer, fixer_addr)) == {2: (len(tr), len(tr) + len(fixer))}
            and coauthors_on_record(['s', '', tr + fixer + ' <' + fixer_addr + '>'], rec,
                                    ('Someone Else', fixer_addr)) == {}
            and coauthors_on_record(['s', '', tr + 'fixer <' + fixer_addr + '>'], rec,
                                    ('fixer', fixer_addr)) == {}
            and coauthors_on_record([line_a], rec, None) == {})
        # the SHAPE alone, with every identity counted as on record: only the exact
        # spelling passes, so a case, a space, an id, a domain or a bot name that is
        # off by anything reads as no trailer at all
        anyone = (lambda ident: True)
        off_shape = [
            tr + PERSON + ' <' + co_evil + '>',
            tr + PERSON + ' <' + PLAIN_USER + '@' + FORGE_NOREPLY + '>',
            tr + PERSON + ' <4242+' + PLAIN_USER + '@'
            + FORGE_NOREPLY.replace('.' + FORGE_HOST, 'X' + FORGE_HOST) + '>',
            tr + PERSON + ' <4242+' + PLAIN_USER + '@example.org>',
            tr + PERSON + ' <' + co_a.upper() + '>',
            tr + PERSON + ' <' + co_a + '>x',
            tr + PERSON + ' <' + co_a + '> ',
            line_a.replace(' <', '  <'),
            line_a.replace(tr, 'co-authored-by: '),
            line_a.replace('-by', '-By'),
            tr + 'Keeper <' + keeper_addr + '>',
            tr + PERSON + ESC + ' <' + co_a + '>',
            tr + PERSON.replace(' ', ESC) + ' <' + co_a + '>']
        arm('coauthor-only-the-exact-forge-shape-passes-whoever-is-on-record',
            coauthors_on_record(['s', '', line_a], anyone, None) == {2: name_at}
            and [i for i, ln in enumerate(off_shape)
                 if coauthors_on_record(['s', '', ln], anyone, None)] == [],
            str([i for i, ln in enumerate(off_shape)
                 if coauthors_on_record(['s', '', ln], anyone, None)]))
        # a REGEX entry reads through the slow path, in both of its branches (the
        # combined candidate finder, and the per-pattern walk it falls back to), and
        # follows the same rule there: the name is exempt, the address and every
        # other line are not
        rx_person = parse_private('(?<![a-z])' + PERSON.split()[0] + '[ -]'
                                  + PERSON.split()[1] + '(?![a-z]) @person\n')
        slow_seen = []
        for drop_combined in (False, True):
            ps_slow = PrivateSet(rx_person)
            if drop_combined:
                ps_slow.combined = None
            sc_slow = Scanner('messages', build_classes(), ps_slow, [], lambda s: None)
            sc_slow.scan_unit('c', 's\n\n' + line_a, 1, '', coauthors={2: name_at})
            sc_slow.scan_unit('d', 's\n\n' + tr + second + ' <' + co_named + '>', 1, '',
                              coauthors={2: (len(tr), len(tr) + len(second))})
            sc_slow.scan_unit('e', 's\n\nwith ' + PERSON + '\n\n' + line_a, 1, '',
                              coauthors={4: name_at})
            slow_seen.append(sorted((h.cls, h.path, h.line) for h in sc_slow.hits))
        slow_want = [('private#1@person', 'd', 3), ('private#1@person', 'e', 3)]
        arm('coauthor-a-regex-person-entry-follows-the-rule-on-both-slow-paths',
            slow_seen == [slow_want, slow_want], str(slow_seen))
        surfaces.add('coauthor-trailer')
        # --- media -----------------------------------------------------------------------
        git.run(['checkout', '-q', 'main'])
        rc, lines = run(['media', '--no-allow'], penv)
        got = hits(lines)
        want = {('media-meta', 'media/t.png'), ('media-meta', 'media/c.gif'),
                ('media-meta', 'media/app.gif'),
                ('media-meta', 'media/g.jpg'), ('media-meta', 'media/l.mp4'),
                ('private#1@host', 'media/t.png'), ('private#1@host', 'media/c.gif'),
                ('private#1@host', 'media/g.jpg')}
        gotcp = set((c, p) for c, p, _ in got)
        arm('media-walkers-find-metadata', rc == EXIT_HIT and want <= gotcp,
            str(want - gotcp))
        arm('media-clean-controls', not any(p in ('media/clean.png', 'media/loop.gif',
                                                  'media/mdat.mp4', 'media/clean.jpg')
                                            for _, p, _ in got))
        arm('media-summary-counts', any('media=10' in ln and 'gif=3' in ln and 'png=3' in ln
                                        and 'jpeg=2' in ln and 'bmff=2' in ln for ln in lines))
        surfaces.update(('png-text', 'gif-comment', 'jpeg-exif', 'mp4-box'))
        # a container's info line and its hit both name the file: masked without
        # the tier and in a CI log, in clear on a terminal with the tier loaded
        masked_png = 'n/<lan-addr:' + shape_of(lan_real) + '>.png'
        arm('b1-media-tier-loaded-text-shows-the-container-name-control',
            any(ln.startswith('media png n/' + lan_real + '.png: png-tEXt') for ln in lines)
            and ('media-meta', 'n/' + lan_real + '.png', 0) in got
            and rc == EXIT_HIT)
        rc, lines_m = run(['media', '--no-allow'])
        arm('b1-media-info-line-and-hit-location-mask-a-name-without-the-tier',
            any(ln.startswith('media png ' + masked_png + ': png-tEXt') for ln in lines_m)
            and any(ln == 'HIT media-meta ' + masked_png + ':0: png-tEXt len=14 [container]'
                    for ln in lines_m)
            and not any(lan_real in ln for ln in lines_m), str(lines_m[:6]))
        rc, lines_m = run(['media', '--no-allow', '--format', 'github'])
        arm('b1-media-github-a-masked-container-location-rides-the-message',
            any(ln == '::error ::media-meta ' + masked_png + ':0: png-tEXt len=14 [container]'
                for ln in lines_m)
            and not any(ln.startswith('::error file=n/') or lan_real in ln for ln in lines_m),
            str(lines_m[:6]))
        with open(os.path.join(repo, 'media/x.pdf'), 'wb') as fh:
            fh.write(b'%PDF-1.4 fake\n')
        with open(os.path.join(repo, 'media/bad.png'), 'wb') as fh:
            fh.write(b'not a png at all')
        git.run(['add', '-A'])
        rc, lines = run(['media', '--staged', '--no-allow'])
        got = hits(lines)
        arm('media-unparsed-inventory', ('media-unparsed', 'media/x.pdf', 0) in got
            and ('media-unparsed', 'media/bad.png', 0) in got)
        git.run(['rm', '-q', '--cached', 'media/x.pdf', 'media/bad.png'])
        os.remove(os.path.join(repo, 'media/x.pdf'))
        os.remove(os.path.join(repo, 'media/bad.png'))
        # --- allowlist and pragma ------------------------------------------------------
        def allow_run(text, extra=(), e=None):
            with open(os.path.join(tmp, 'allow'), 'w') as fh:
                fh.write(text)
            return run(['tree', '--allow', os.path.join(tmp, 'allow')] + list(extra), e or env)

        rc, lines = allow_run('cfg/x.xml | mdns-local\n')
        arm('allow-two-fields-refused', rc == EXIT_USAGE)
        rc, lines = allow_run('cfg/x.xml | mdns-local | short\n')
        arm('allow-short-reason-refused', rc == EXIT_USAGE)
        rc, lines = allow_run('cfg/x.xml | no-such-class | a long enough reason\n')
        arm('allow-unknown-class-refused', rc == EXIT_USAGE)
        rc, lines = allow_run('cfg/x.xml | private | a long enough reason\n')
        arm('allow-bare-private-refused', rc == EXIT_USAGE)
        rc, lines = allow_run('** | home-mac | a long enough reason\n')
        arm('allow-match-all-refused', rc == EXIT_USAGE)
        # Both reference classes too. ref-unverified's static severity is scoped,
        # so a rule that reads the static table alone would accept a waiver that
        # switches off the whole fail-closed half of the reference scan the moment
        # --require-private or --hard makes it HARD. A path-specific waiver for it
        # is still accepted, which is what keeps this a refusal and not a ban.
        rc, lines = allow_run('** | ' + REF_UNVERIFIED + ' | a long enough reason\n')
        rc2, lines2 = allow_run('*/*.xml | ' + REF_UNVERIFIED + ' | a long enough reason\n')
        rc3, lines3 = allow_run('** | ' + REF_DEFECT + ' | a long enough reason\n')
        arm('allow-match-all-refused-for-either-reference-class',
            rc == EXIT_USAGE and rc3 == EXIT_USAGE and rc2 != EXIT_USAGE,
            'all=%d defect=%d scoped-path=%d' % (rc, rc3, rc2))
        rc, lines = allow_run('cfg/x.xml | mdns-local | a test fixture host name\n')
        arm('allow-suppresses', not any(p == 'cfg/x.xml' for _, p, _ in hits(lines))
            and any('allowlist=1' in ln and 'suppressed=1' in ln for ln in lines))
        rc, lines = allow_run('gone/*.xml | mdns-local | a test fixture host name\n')
        arm('allow-stale-fails', any('(stale)' in ln for ln in lines) and rc == EXIT_HIT)
        rc, lines = allow_run('README.md | mdns-local | a test fixture host name\n')
        arm('allow-unused-fails', any('(unused)' in ln for ln in lines))
        rc, lines = allow_run('README.md | private@person | the names stay by ruling\n', (),
                              penv)
        arm('allow-private-category', not any(c == 'private#3@person' for c, _, _ in hits(lines))
            and any(c == 'private#2@login' and p == 'README.md' for c, p, _ in hits(lines)))
        rc, lines = allow_run('README.md | private@person | the names stay by ruling\n')
        arm('allow-private-entry-inert-without-patterns', not any('(unused)' in ln
                                                                for ln in lines))
        rc, lines = allow_run('README.md | private@person | the names stay by ruling\n',
                              (), penv)
        arm('allow-private-entry-not-judged-in-media', not any('(unused)' in ln for ln in run(
            ['media', '--allow', os.path.join(tmp, 'allow')], penv)[1]))
        # --- a private@<tag> waiver whose tag no loaded entry carries cannot be
        # judged unused: what the secret holds must not decide whether every push
        # to main is red. Its path check still runs (it depends on the tree, not
        # on the secret); a waiver for a generic class, and a private waiver whose
        # tag IS loaded, keep both checks. A clean scratch repository, so rc is exact.
        repo4 = os.path.join(tmp, 'repo4')
        os.makedirs(repo4)
        _write_files(repo4, {'README.md': 'contact the maintainers\n', 'ok.md': 'clean\n'})
        git4 = Git(repo4, env)
        git4.run(['init', '-q'])
        git4.run(['add', '-A'])
        git4.run(['commit', '-q', '-m', 'one'])
        host_only = dict(env, LEAK_PATTERNS='word:' + PW + ' @host\n')

        def allow_run4(text, e):
            with open(os.path.join(tmp, 'allow4'), 'w') as fh:
                fh.write(text)
            return run(['tree', '--allow', os.path.join(tmp, 'allow4')], e, repo4)

        person_waiver = 'README.md | private@person | the names stay by ruling\n'
        rc, lines = allow_run4(person_waiver, host_only)
        arm('n1-private-waiver-with-no-entry-of-its-tag-is-a-note-not-a-failure',
            rc == EXIT_OK
            and any(ln == 'ALLOWLIST NOTE: allowlist line 1 unused: no person entry loaded'
                    for ln in lines)
            and not any(ln.startswith('ALLOWLIST:') for ln in lines),
            'rc=%d %s' % (rc, [ln for ln in lines if 'ALLOWLIST' in ln]))
        rc, lines = allow_run4(person_waiver, penv)
        arm('n1-private-waiver-whose-tag-is-loaded-and-excused-nothing-still-fails',
            rc == EXIT_HIT and any('allowlist line 1 excused nothing (unused)' in ln
                                   for ln in lines))
        rc, lines = allow_run4(person_waiver + 'ok.md | mdns-local | a test fixture host name\n',
                               host_only)
        arm('n1-generic-waiver-keeps-the-unused-check-beside-a-noted-private-one',
            rc == EXIT_HIT
            and any('allowlist line 2 excused nothing (unused)' in ln for ln in lines)
            and any('allowlist line 1 unused: no person entry loaded' in ln for ln in lines))
        rc, lines = allow_run4('gone.md | private@person | the names stay by ruling\n',
                               host_only)
        arm('n1-private-waiver-for-a-missing-file-is-still-stale', rc == EXIT_HIT
            and any('allowlist line 1 matches no file in the tree (stale)' in ln
                    for ln in lines))
        with open(os.path.join(repo, 'prag.md'), 'w') as fh:
            fh.write('a ' + P_MAC + SU + '/x  <!-- ' + PRAGMA_WORD + ' allow home-mac a doc'
                     ' example path -->\n'
                     'b ' + P_MAC + SU + '/y  <!-- ' + PRAGMA_WORD + ' allow home-mac short -->\n'
                     'c ' + PW + ' <!-- ' + PRAGMA_WORD + ' allow private#1@host a doc example'
                     ' path -->\n'
                     'd ' + P_MAC + SU + '/z  <!-- ' + PRAGMA_WORD + ' allow lan-addr a doc'
                     ' example path -->\n')
        git.run(['add', 'prag.md'])
        rc, lines = run(['tree', '--no-allow'], penv)
        got = hits(lines)
        arm('pragma-valid-suppresses', ('home-mac', 'prag.md', 1) not in got
            and ('home-mac', 'prag.md', 2) in got and ('home-mac', 'prag.md', 4) in got
            and any('pragmas=1' in ln and 'pragmas_refused=2' in ln for ln in lines))
        arm('pragma-private-refused', ('private#1@host', 'prag.md', 3) in got)
        Git(repo, env).run(['commit', '-q', '-m', 'pragma ' + P_MAC + SU + '/x <!-- '
                            + PRAGMA_WORD + ' allow home-mac a long enough reason -->'])
        got = hits(run(['messages', '--range', 'main~1..main', '--no-allow'])[1])
        arm('pragma-ignored-in-messages', any(c == 'home-mac' for c, _, _ in got))
        # --hard escalates a report class
        rc, lines = run(['tree', '--no-allow', '--hard', 'style-dash'])
        arm('hard-escalation', any(ln.startswith('HIT style-dash style.md') for ln in lines))
        # --- oversize stream --------------------------------------------------------------
        global TEXT_CAP
        saved_cap = TEXT_CAP
        TEXT_CAP = 64
        try:
            rc, lines = run(['tree', '--no-allow'], penv)
            got = hits(lines)
            arm('oversize-stream-raw-view', ('private#1@host', 'forms.txt', 1) in got
                and any('oversize=' in ln for ln in lines))
        finally:
            TEXT_CAP = saved_cap
        # --- hook mode ----------------------------------------------------------------------
        with open(os.path.join(repo, 'hooked.md'), 'w') as fh:
            fh.write('on ' + PW + '\n')
        git.run(['add', 'hooked.md'])
        rc, lines = run(['hook', 'pre-commit', '--no-allow'], penv)
        arm('hook-pre-commit-blocks', rc == EXIT_HIT and any(
            ln.startswith('HIT private#1@host hooked.md:1') for ln in lines))
        git.run(['reset', '-q', 'hooked.md'])
        os.remove(os.path.join(repo, 'hooked.md'))
        with open(os.path.join(repo, 'clean2.md'), 'w') as fh:
            fh.write('clean\n')
        git.run(['add', 'clean2.md'])
        rc, lines = run(['hook', 'pre-commit', '--no-allow'], penv)
        arm('hook-pre-commit-passes', rc == EXIT_OK and any('leak-guard pre-commit: OK' in ln
                                                            for ln in lines))
        rc, lines = run(['hook', 'pre-commit', '--no-allow'])
        arm('hook-note-when-private-missing', rc == EXIT_OK and any(
            'private patterns NOT loaded' in ln for ln in lines))
        # a staged file whose NAME is a value, through the hook with no list installed
        with open(os.path.join(repo, 'n', cg + '-staged.md'), 'w') as fh:
            fh.write('clean\n')
        git.run(['add', 'n/' + cg + '-staged.md'])
        rc, lines = run(['hook', 'pre-commit', '--no-allow'])
        arm('b1-hook-pre-commit-masks-a-staged-file-name-without-the-tier', rc == EXIT_HIT
            and any(ln == 'HIT cgnat-addr n/<cgnat-addr:' + shape_of(cg) + '>-staged.md:0: '
                    + mask_shape(cg) + ' [name]' for ln in lines)
            and not any(cg in ln for ln in lines), str(lines[:4]))
        git.run(['reset', '-q', 'n/' + cg + '-staged.md'])
        os.remove(os.path.join(repo, 'n', cg + '-staged.md'))
        rc, lines = run(['hook', 'commit-msg', os.path.join(tmp, 'msg'), '--no-allow'], penv)
        arm('hook-commit-msg-blocks', rc == EXIT_HIT)
        with open(os.path.join(tmp, 'msg2'), 'w') as fh:
            fh.write('feat: clean message\n')
        rc, lines = run(['hook', 'commit-msg', os.path.join(tmp, 'msg2'), '--no-allow'], penv)
        arm('hook-commit-msg-passes', rc == EXIT_OK)
        rc, lines = run(['hook', 'commit-msg', os.path.join(tmp, 'msg2'), '--no-allow'],
                        dict(penv, GIT_AUTHOR_EMAIL=SU + '@gmail' + '.com'))
        arm('hook-commit-msg-identity', rc == EXIT_HIT and any(
            ln.startswith('HIT identity-email author email:1') for ln in lines))
        guard_root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(argv0)),
                                                   '..', '..'))
        # --- redaction is decided on the LINE, escapes and format characters are
        # decoded, the message hook mirrors git, lists and printed lines are safe ----
        OV_SHORT = 'vex' + 'moor'
        OV_LONG = OV_SHORT + '-' + 'kessel4'
        PLAIN = PLAIN_USER
        ZWSP, SHY, WJ = chr(0x200B), chr(0xAD), chr(0x2060)
        repo3 = os.path.join(tmp, 'repo3')
        os.makedirs(repo3)
        penv3 = dict(env, LEAK_PATTERNS=private_env + 'word:' + OV_SHORT + ' @host\nword:'
                     + OV_LONG + ' @host\n')
        ansi_mac = 'path=' + P_MAC + ESC + '[1m' + SU + ESC + '[0m/run'
        pct_users = '%2F' + 'Users' + '%2F'
        _write_files(repo3, {
            'r1/ansi-mac.log': ansi_mac + '\n',
            'r1/ansi-linux.log': 'cwd=' + P_LINUX + ESC + '[32m' + SU + ESC + '[0m/work\n',
            'r1/ansi-win.txt': 'C:' + BSL + 'Users' + BSL + ESC + '[1m' + SU + ESC + '[0m' + BSL
                               + 'x\n',
            'r1/overlap.md': 'run: ssh qzop@' + OV_LONG + ' uptime\n',
            'r1/person.md': 'path=' + P_LINUX + PERSON + '/run\n',
            'r1/bracket.md': 'ping [' + SH[0] + ']' + SH[1:] + '.local\n',
            'r1/plain.md': 'see ' + P_MAC + PLAIN + '/src\n',
            'r1/email.md': 'mail ' + ESC + '[4m' + SU + '.thandry' + '@gmail' + '.com\n',
            OV_LONG + '/notes.md': 'clean\n',
            'r1/' + PW[:3] + ZWSP + PW[3:] + '.md': 'clean\n',
            'r2/lit.rs': 'pub const M: &str = "measured on:' + BSL + 'n' + PW + ' overnight";\n',
            'r2/tab.py': "x = 'a" + BSL + 't' + PW + "'\n",
            'r2/color.sh': 'printf "' + BSL + '033[1m' + PW + BSL + '033[0m"\n',
            'r2/hex.rs': 'let s = "' + BSL + 'x1b[32m' + PW + '";\n',
            'r2/pct.md': '?path=' + pct_users + SU + '%2Fwork\n',
            'r2/url.md': 'x%20' + PW + '%20y\n',
            'r2/boot.log': '{"msg":"boot ok' + BSL + 'n' + PW + '"}\n',
            'r2/rx.rs': 'let r = Regex::new(r"' + BSL + 'b' + PW + BSL + 'b").unwrap();\n',
            'r2/nested.log': 'j={"a":"' + BSL + BSL + 'n' + PW + '"}\n',
            'r2/glued.txt': 'q' + PW + '\n',
            'r3/zwsp.md': 'Measured on ' + PW[:3] + ZWSP + PW[3:] + ' overnight.\n',
            'r3/shy.md': 'Measured on ' + PW[:3] + SHY + PW[3:] + ' overnight.\n',
            'r3/wj.md': 'Measured on ' + PW[:3] + WJ + PW[3:] + ' overnight.\n',
            'r3/home.md': 'see ' + P_MAC + SU[:2] + ZWSP + SU[2:] + '/x\n',
        })
        git3 = Git(repo3, env)
        git3.run(['init', '-q'])
        git3.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        git3.run(['add', '-A'])
        git3.run(['commit', '-q', '-m', 'fixture'])
        rc, lines = run(['tree', '--no-allow'], penv3, repo3)
        got = hits(lines)
        leaked = [ln for ln in lines if SU in ln or PW.lower() in ln.lower()
                  or PERSON.split()[0] in ln or 'kessel4' in ln or SH[1:] in ln
                  or ESC in ln or ZWSP in ln or SHY in ln or WJ in ln]
        arm('r1-no-private-text-on-any-line', not leaked, str(leaked[:3]))

        def withheld(cls, path, n=1):
            return any(ln.startswith('HIT %s %s:%d: %s' % (cls, path, n, WITHHELD))
                       for ln in lines)

        arm('r1-ansi-inside-home-segment-withheld',
            withheld('home-mac', 'r1/ansi-mac.log') and withheld('home-linux', 'r1/ansi-linux.log')
            and withheld('home-win', 'r1/ansi-win.txt')
            and all(('private#2@login', p, 1) in got for p in (
                'r1/ansi-mac.log', 'r1/ansi-linux.log', 'r1/ansi-win.txt')))
        arm('r1-overlapping-entries-shorter-first-withheld',
            withheld('login-at-host', 'r1/overlap.md')
            and ('private#5@host', 'r1/overlap.md', 1) in got)
        arm('r1-multi-token-entry-cut-by-match-withheld',
            withheld('home-linux', 'r1/person.md') and ('private#3@person', 'r1/person.md', 1)
            in got)
        arm('r1-bracket-spelling-inside-match-withheld',
            withheld('mdns-local', 'r1/bracket.md') and ('private#1@host', 'r1/bracket.md', 1)
            in got)
        arm('r1-email-with-escape-withheld', withheld('email-personal', 'r1/email.md'))
        arm('r1-generic-text-still-shown-when-nothing-private-touches-the-line',
            any(ln.startswith('HIT home-mac r1/plain.md:1: ' + P_MAC + PLAIN + '/')
                for ln in lines))
        arm('r1-path-masked-by-merged-spans-not-entry-order',
            ('private#5@host', '<private#5@host>/notes.md', 0) in got)
        arm('r1-path-split-by-format-character-withheld-per-component',
            ('private#1@host', 'r1/' + RED1, 0) in got)
        rc, lines_gh = run(['tree', '--no-allow', '--format', 'github'], penv3, repo3)
        arm('r1-github-format-withheld', any(
            ln == '::error file=r1/ansi-mac.log,line=1::home-mac: ' + gh_escape(WITHHELD)
            for ln in lines_gh) and not any(SU in ln or ESC in ln for ln in lines_gh))
        # contract 1c over a line NO private pattern touches: a CI log masks the
        # value even with the tier loaded, and the negative control shows that the
        # same detector sees the value where it is allowed (tier loaded, text)
        plain_mac = P_MAC + PLAIN + '/'
        masked_plain = mask_shape(plain_mac)
        arm('b1-tier-loaded-github-format-masks-identity-values', any(
            ln == '::error file=r1/plain.md,line=1::home-mac: ' + gh_escape(masked_plain)
            for ln in lines_gh) and not any(PLAIN in ln for ln in lines_gh))
        arm('b1-tier-loaded-text-format-shows-the-value-control', any(
            ln == 'HIT home-mac r1/plain.md:1: ' + plain_mac for ln in lines)
            and any(PLAIN in ln for ln in lines)
            and not any(masked_plain in ln for ln in lines))
        arm('r2-literal-escape-before-name-is-a-boundary', all(
            ('private#1@host', 'r2/' + f, 1) in got for f in (
                'lit.rs', 'tab.py', 'color.sh', 'hex.rs', 'url.md', 'boot.log', 'rx.rs',
                'nested.log')))
        arm('r2-percent-encoded-home-path', ('private#2@login', 'r2/pct.md', 1) in got
            and withheld('home-mac', 'r2/pct.md'))
        arm('r2-name-glued-to-a-letter-is-still-no-word',
            not any(p == 'r2/glued.txt' for _, p, _ in got))
        arm('r3-format-characters-do-not-split-a-name', all(
            ('private#1@host', 'r3/' + f, 1) in got for f in ('zwsp.md', 'shy.md', 'wj.md')))
        arm('r3-format-character-inside-a-home-segment',
            ('private#2@login', 'r3/home.md', 1) in got and withheld('home-mac', 'r3/home.md'))
        # the same shapes through the hook's diff mode and through messages
        with open(os.path.join(repo3, 'staged.log'), 'w') as fh:
            fh.write(ansi_mac + '\n' + 'seen ' + BSL + 'n' + PW + '\n')
        git3.run(['add', 'staged.log'])
        rc, lines = run(['hook', 'pre-commit', '--no-allow'], penv3, repo3)
        arm('r1-r2-hook-diff-withheld-and-decoded', rc == EXIT_HIT
            and any(ln.startswith('HIT home-mac staged.log:1: ' + WITHHELD) for ln in lines)
            and ('private#1@host', 'staged.log', 2) in hits(lines)
            and not any(SU in ln or ESC in ln for ln in lines))
        git3.run(['reset', '-q', 'staged.log'])
        os.remove(os.path.join(repo3, 'staged.log'))
        git3.run(['commit', '-q', '--allow-empty', '-m',
                  'chore: x\n\n' + ansi_mac + '\nlog: a' + BSL + 't' + PW + '\n'])
        rc, lines = run(['messages', '--range', 'HEAD~1..HEAD', '--pr-body-env', 'B',
                         '--no-allow'],
                        dict(penv3, B='body\n' + ansi_mac + '\nseen ' + PW[:3] + ZWSP + PW[3:]
                             + '\n'), repo3)
        got = hits(lines)
        arm('r1-r2-r3-messages-withheld-decoded-unsplit', rc == EXIT_HIT
            and any(ln.startswith('HIT home-mac commit:') and ln.endswith(':3: ' + WITHHELD)
                    for ln in lines)
            and any(c == 'private#1@host' and p.startswith('commit:') and n == 4
                    for c, p, n in got)
            and any(ln.startswith('HIT home-mac pr-body:2: ' + WITHHELD) for ln in lines)
            and ('private#1@host', 'pr-body', 3) in got
            and not any(SU in ln or ESC in ln or ZWSP in ln for ln in lines))
        # --- the commit-msg hook mirrors what git keeps of the message file ---------
        hash_only = os.path.join(tmp, 'msg-hash')
        with open(hash_only, 'w') as fh:
            fh.write('chore: add a file\n\n# Measured on ' + PW + '\n')
        no_editor = dict(penv, GIT_EDITOR=':')
        rc_m, lines = run(['hook', 'commit-msg', hash_only, '--no-allow'], no_editor)
        rc_e, _ = run(['hook', 'commit-msg', hash_only, '--no-allow'], penv)
        arm('r4-hash-line-scanned-when-git-keeps-it', rc_m == EXIT_HIT
            and ('private#1@host', 'message', 3) in hits(lines))
        arm('r4-hash-line-dropped-when-the-editor-strips-it', rc_e == EXIT_OK)
        git.run(['config', 'commit.cleanup', 'whitespace'])
        rc_w, _ = run(['hook', 'commit-msg', hash_only, '--no-allow'], penv)
        git.run(['config', '--unset', 'commit.cleanup'])
        arm('r4-hash-line-scanned-under-a-keeping-cleanup', rc_w == EXIT_HIT)
        scissors = '# ------------------------ >8 ------------------------\n'
        own_block = os.path.join(tmp, 'msg-own')
        with open(own_block, 'w') as fh:
            fh.write('chore: ok\n\n' + scissors + '# Do not modify or remove the line above.\n'
                     '# Everything below it will be ignored.\ndiff --git a/x b/x\n+see '
                     + P_MAC + SU + '/x\n')
        rc_own_e, _ = run(['hook', 'commit-msg', own_block, '--no-allow'], penv)
        rc_own_m, _ = run(['hook', 'commit-msg', own_block, '--no-allow'], no_editor)
        arm('r4-below-gits-own-scissors-block-dropped-in-the-editor', rc_own_e == EXIT_OK)
        arm('r4-below-scissors-scanned-when-git-keeps-it', rc_own_m == EXIT_HIT)
        pasted = os.path.join(tmp, 'msg-pasted')
        with open(pasted, 'w') as fh:
            fh.write('chore: ok\n\n' + scissors + 'notes from ' + P_MAC + SU + '/x\n')
        rc_p, lines = run(['hook', 'commit-msg', pasted, '--no-allow'], penv)
        arm('r4-pasted-scissors-then-prose-is-content', rc_p == EXIT_HIT
            and ('home-mac', 'message', 4) in hits(lines))
        # --- a private list that is malformed at the entry level fails closed ------
        docs_style = ('word:' + PW + ' @host          # case-insensitive, alphanumeric\n'
                      '                                # boundaries\n'
                      'text:' + P_LINUX + SU + ' @login  # substring, no boundaries\n'
                      '(?<![a-z])lab[0-9] @device      # anything else is a regex\n')
        rc, lines = run(['tree', '--no-allow', '--require-private'],
                        dict(env, LEAK_PATTERNS=docs_style))
        got = hits(lines)
        arm('f1-inline-comments-are-not-part-of-the-entry', rc == EXIT_HIT
            and ('private#1@host', 'src/lib.rs', 1) in got
            and ('private#2@login', 'tools/gen.py', 1) in got
            and any('private=LOADED(3,env)' in ln for ln in lines))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='word:' + PW
                                                       + ' @hots\n'))
        arm('f1-tag-outside-the-vocabulary-is-a-no-run-naming-the-index', rc == EXIT_NORUN
            and any('private pattern #1 ends in a tag outside the vocabulary' in ln
                    for ln in lines) and not any('hots' in ln or PW in ln for ln in lines))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='word:' + PW
                                                       + ' @Host\n'))
        arm('f1-capitalised-tag-is-the-tag', ('private#1@host', 'src/lib.rs', 1)
            in hits(lines))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='﻿word:' + PW
                                                       + ' @host\n'))
        arm('f1-byte-order-mark-does-not-kill-the-first-entry',
            ('private#1@host', 'src/lib.rs', 1) in hits(lines))
        with open(os.path.join(tmp, 'latin'), 'wb') as fh:
            fh.write(b'word:' + PW.encode() + b' @host \xe9\n')
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS_FILE=os.path.join(
            tmp, 'latin')))
        arm('f1-non-utf8-list-is-a-clean-no-run', rc == EXIT_NORUN
            and any('is not UTF-8' in ln for ln in lines))
        doc = os.path.join(guard_root, 'docs', 'leak_guard.md')
        doc_ok = True
        if os.path.isfile(doc):
            with open(doc, 'r', encoding='utf-8') as fh:
                body = fh.read()
            m = re.search(r'One entry per line.*?```\n(.*?)```', body, re.S)
            plants = ('on examplebox7 today\n', 'cd ' + P_LINUX + 'examplelogin/run\n',
                      'device lab4 up\n')
            with open(os.path.join(tmp, 'docs-list'), 'w') as fh:
                fh.write(m.group(1) if m else '')
            with open(os.path.join(repo3, 'docs-plants.md'), 'w') as fh:
                fh.write(''.join(plants))
            git3.run(['add', 'docs-plants.md'])
            rc, lines = run(['tree', '--no-allow', '--require-private'],
                            dict(env, LEAK_PATTERNS_FILE=os.path.join(tmp, 'docs-list')),
                            repo3)
            got = hits(lines)
            doc_ok = m is not None and rc == EXIT_HIT and all(
                (c, 'docs-plants.md', n) in got for c, n in (
                    ('private#1@host', 1), ('private#2@login', 2), ('private#3@device', 3)))
            git3.run(['rm', '-q', '--cached', 'docs-plants.md'])
            os.remove(os.path.join(repo3, 'docs-plants.md'))
        arm('f1-the-docs-example-list-loads-and-finds-its-own-stand-ins', doc_ok)
        # --- the entry grammar is strict: a line that is not blank, a comment or an
        # exactly well-formed entry refuses the load naming the entry index, the
        # list line and the accepted forms, never the line. Every shape rides
        # SECOND behind a well-formed entry, because a good neighbour used to mask
        # a dead one as LOADED(2), and the plants must appear on no printed line.
        good = 'word:' + PW + ' @host'
        plants = (PW, SU, 'lab[0-9]', 'the lab box', 'extra words')
        shapes = (
            ('words-after-the-tag-word', 'word:' + PW + ' @host the lab box'),
            ('comment-without-a-space-word', 'word:' + PW + ' #lab'),
            ('tag-glued-word', 'word:' + PW + '@host'),
            ('slash-comment-word', 'word:' + PW + ' // lab'),
            ('words-after-the-tag-text', 'text:' + P_LINUX + SU + ' @login extra words'),
            ('comment-without-a-space-text', 'text:' + P_LINUX + SU + ' #lab'),
            ('words-after-the-tag-regex', '(?<![a-z])lab[0-9] @device extra words'),
            ('comment-without-a-space-regex', '(?<![a-z])lab[0-9] #lab'),
            ('prefix-case', 'Word:' + PW + ' @host'),
            ('whitespace-after-the-colon', 'word: ' + PW + ' @host'),
            ('tag-without-its-at', 'word:' + PW + ' host'),
            ('carriage-return', 'word:' + PW + ' @host\r'),
            ('tag-glued-text', 'text:' + P_LINUX + SU + '@login'),
            ('tag-glued-regex', '(?<![a-z])lab[0-9]@device'),
            ('two-tags', 'word:' + PW + ' @host @device'),
            ('tab-inside-the-literal', 'word:' + PW[:3] + '\t' + PW[3:] + ' @host'),
            ('at-inside-a-word-literal', 'word:' + PW + '@x'),
        )

        def refused(lines):
            said = any('private pattern #2 is malformed' in ln and 'list line 2' in ln
                       and 'accepted forms' in ln for ln in lines)
            return said and not any(p in ln for ln in lines for p in plants)

        for name, shape in shapes:
            rc, lines = run(['tree', '--no-allow', '--require-private'],
                            dict(env, LEAK_PATTERNS=good + '\n' + shape + '\n'))
            arm('f2-entry-shape-refused-' + name, rc == EXIT_NORUN and refused(lines),
                'rc=%d %s' % (rc, [ln for ln in lines if ln.startswith('leak_scan')][:1]))
        with open(os.path.join(tmp, 'shape-file'), 'w') as fh:
            fh.write(good + '\n' + shapes[0][1] + '\n')
        rc, lines = run(['tree', '--no-allow', '--require-private'],
                        dict(env, LEAK_PATTERNS_FILE=os.path.join(tmp, 'shape-file')))
        arm('f2-entry-shape-refused-through-the-file-source', rc == EXIT_NORUN
            and refused(lines))
        with open(os.path.join(repo, 'shape.md'), 'w') as fh:
            fh.write('on ' + PW + '\n')
        git.run(['add', 'shape.md'])
        rc, lines = run(['hook', 'pre-commit', '--no-allow'],
                        dict(env, LEAK_PATTERNS=good + '\n' + shapes[0][1] + '\n'))
        arm('f2-entry-shape-refused-in-the-hook', rc == EXIT_NORUN and refused(lines))
        git.run(['reset', '-q', 'shape.md'])
        os.remove(os.path.join(repo, 'shape.md'))
        # the control: every accepted form loads, counts and finds its plant, with
        # and without a tag, with a trailing comment, leading whitespace, a tab
        # before the tag, blank and comment lines between
        forms = ('# a comment line\n\n   \n'
                 'word:' + PW + ' @host    # a comment after the tag\n'
                 '  text:' + P_LINUX + SU + '\t@login\n'
                 'contact\\s+' + PERSON.split()[0] + ' @person\n'
                 'word:' + SH + '\n'
                 'text:' + P_TEMP + 'ab/ # a comment after a body with no tag\n'
                 '(?<![a-z])lab-runner(?![a-z])\n')
        rc, lines = run(['tree', '--no-allow', '--require-private'],
                        dict(env, LEAK_PATTERNS=forms))
        got = hits(lines)
        arm('f2-every-accepted-form-loads-and-matches', rc == EXIT_HIT
            and any('private=LOADED(6,env)' in ln for ln in lines)
            and all(e in got for e in (
                ('private#1@host', 'src/lib.rs', 1), ('private#2@login', 'tools/gen.py', 1),
                ('private#3@person', 'README.md', 3), ('private#4', 'README.md', 1),
                ('private#4', 'cfg/x.xml', 1), ('private#5', 'scripts/run.sh', 1),
                ('private#6', '.github/workflows/x.yml', 2))),
            'rc=%d got=%s' % (rc, sorted(g for g in got if g[0].startswith('private'))))
        # --- a listed path that the scan source does not hold is a NO RUN, and a
        # NUL separated list is never unquoted ----------------------------------------
        quoted = '"n.md"'
        with open(os.path.join(repo3, quoted), 'w') as fh:
            fh.write('measured at ' + P_MAC + SU + '/bench on ' + PW + '\n')
        git3.run(['add', quoted])
        git3.run(['commit', '-q', '-m', 'quoted name'])
        with open(os.path.join(tmp, 'zlist'), 'wb') as fh:
            fh.write(quoted.encode() + b'\0')
        rc, lines = run(['tree', '--files-from', os.path.join(tmp, 'zlist'), '--no-allow'],
                        penv3, repo3)
        arm('w3-nul-list-is-taken-verbatim', rc == EXIT_HIT
            and ('private#2@login', quoted, 1) in hits(lines)
            and not any('skipped=' in ln for ln in lines))
        rc, lines = run(['tree', '--ref', 'HEAD', '--files-from', os.path.join(tmp, 'zlist'),
                         '--no-allow'], penv3, repo3)
        arm('w3-nul-list-against-a-ref', rc == EXIT_HIT
            and ('private#2@login', quoted, 1) in hits(lines))
        with open(os.path.join(tmp, 'zlist2'), 'wb') as fh:
            fh.write(quoted.encode() + b'\0gone/away.md\0')
        for extra in ([], ['--ref', 'HEAD'], ['--staged']):
            rc, lines = run(['tree'] + extra + ['--files-from', os.path.join(tmp, 'zlist2'),
                                                '--no-allow', '--allow-empty'], penv3, repo3)
            arm('w3-listed-path-missing-is-a-no-run%s' % ''.join(extra), rc == EXIT_NORUN
                and any('1 listed path(s) are not in the scan source' in ln for ln in lines)
                and ('private#2@login', quoted, 1) in hits(lines))
        rc, lines = run(['media', '--files-from', os.path.join(tmp, 'zlist2'), '--no-allow',
                         '--allow-empty'], penv3, repo3)
        arm('w3-media-listed-path-missing-is-a-no-run', rc == EXIT_NORUN)
        # --- no printed line can start a workflow command ----------------------------
        forged = 'w2/p\n::warning::forged from a file name\n.png'
        forged2 = 'w2/a' + DASH_EM + 'b\n::notice::forged notice\n.txt'
        forged3 = 'w2/x##[warning]y' + DASH_EM + '.txt'
        forged4 = 'w2' + P_MAC + PLAIN + '/p\n::warning::forged\n.txt'
        forged5 = 'w2/q\n::warning::forged\n.md'
        _write_files(repo3, {forged: _png([]), forged2: b'clean\n', forged3: b'clean\n',
                             forged4: b'clean\n',
                             forged5: ('see ' + P_MAC + PLAIN + '/src\n').encode('utf-8')})
        git3.run(['add', '-A'])
        git3.run(['commit', '-q', '-m', 'forged names'])
        rc, lines = run(['media', '--no-allow'], penv3, repo3)
        rc2, lines2 = run(['names', '--no-allow', '--format', 'github'], penv3, repo3)
        rc3, lines3 = run(['tree', '--no-allow', '--format', 'github'], penv3, repo3)
        every = lines + lines2 + lines3
        arm('w2-no-line-break-and-no-command-marker-in-any-printed-line',
            not any('\n' in ln or '\r' in ln or ln.lstrip().startswith('::warning')
                    or ln.lstrip().startswith('::notice') or '##[' in ln for ln in every)
            and any('forged from a file name' in ln for ln in lines)
            and any('forged notice' in ln for ln in lines2)
            and any('# #[warning]' in ln for ln in lines2))
        arm('w2-own-error-lines-keep-their-escaped-file-property', any(
            ln == '::error file=w2/q%0A%3A%3Awarning%3A%3Aforged%0A.md,line=1::home-mac: '
            + mask_shape(P_MAC + PLAIN + '/') for ln in lines3))
        # a masked location leaves the file property and rides the message, where
        # the line breaks in it are already gone and the marker cannot start a line
        arm('w2-a-masked-location-in-an-error-line-names-no-file-and-cannot-break-the-line',
            any(ln == '::error ::home-mac w2<home-mac:' + shape_of(P_MAC + PLAIN + '/')
                + '>p?::warning::forged?.txt:0: ' + mask_shape(P_MAC + PLAIN + '/') + ' [name]'
                for ln in lines3)
            and not any(ln.startswith('::error file=w2' + P_MAC) for ln in lines3),
            str([ln for ln in lines3 if 'w2' in ln][:4]))
        # the two sanitisers as pure oracles: every printed fragment goes through
        # clean() and every printed line through safe_line(), and each must hold on
        # its own (the surfaces above cannot tell which of the two did the work)
        hostile = 'a\n::warning::x\r##[error]y' + ESC + '[1m' + ZWSP + 'z'
        arm('w2-sanitiser-oracles', safe_line(hostile) == 'a?::warning::x?# #[error]y?[1mz'
            and clean(hostile) == 'a?::warning::x?# #[error]yz')
        # the private masker as a pure oracle: merged spans of every entry (the
        # shorter entry first cannot leave the tail of the longer one in clear) and
        # a match found only in a normalised view withholds the whole string
        ps = PrivateSet(parse_private('word:' + OV_SHORT + ' @host\nword:' + OV_LONG + ' @host\n'
                                      'word:' + PW + ' @host\n'))
        arm('r1-masker-oracles', ps.mask('ssh qzop@' + OV_LONG + ' up')
            == 'ssh qzop@<private#2@host> up'
            and ps.mask('[' + PW[0] + ']' + PW[1:]) == '<private#3@host>'
            and ps.mask('nothing here') == 'nothing here'
            and ps.mask_path('docs/' + OV_LONG + '/' + PW[:3] + ZWSP + PW[3:] + '.md')
            == 'docs/<private#2@host>/<private#3@host>')
        # the location masker as a pure oracle: a value in a name is masked per span
        # with no tier; a published example is not a value; a match found only in
        # a view of one component withholds the component, one found only in a
        # view of the whole path withholds the path (counted per class, so a
        # second encoded home path beside a plain one is not explained away by
        # the first); two home paths sharing a slash are both masked, as one
        # span whose shape covers both; with a tier in a CI log the
        # private and generic spans are merged on the RAW path, so a login before
        # a private host cannot ride out in clear; the same path on a terminal
        # with the tier carries the private label only
        cls_all = build_classes()
        tier1 = PrivateSet(parse_private('word:' + PW + ' @host\n'))
        sc_nt = Scanner('tree', cls_all, None, [], lambda s: None)
        sc_gh = Scanner('tree', cls_all, tier1, [], lambda s: None, fmt='github')
        sc_tx = Scanner('tree', cls_all, tier1, [], lambda s: None)
        lan_real = _addr(10, 77, 13, 9)
        bracket = '[1]' + lan_real[1:] + '.md'
        encoded = 'docs/Users%2F' + PLAIN + '%2Fx.md'
        twice = 'docs' + P_MAC + PLAIN + '/Users%2F' + PLAIN + '%2Fx.md'
        double = 'docs' + P_MAC + PLAIN + P_MAC + 'ab1/x.md'
        login_name = 'n/ssh ' + PLAIN + '@' + SH + '.md'
        arm('b1-location-masker-oracles',
            sc_nt.redact_path('docs/' + lan_real + '.md')
            == 'docs/<lan-addr:' + shape_of(lan_real) + '>.md'
            and sc_nt.redact_path('docs/' + _addr(10, 0, 0, 1) + '.md')
            == 'docs/' + _addr(10, 0, 0, 1) + '.md'
            and sc_nt.redact_path('docs/' + bracket) == 'docs/<lan-addr:' + shape_of(bracket) + '>'
            and sc_nt.redact_path(encoded) == '<home-mac:' + shape_of(encoded) + '>'
            and sc_nt.redact_path(twice) == '<home-mac:' + shape_of(twice) + '>'
            and sc_nt.redact_path(double)
            == 'docs<home-mac:' + shape_of(P_MAC + PLAIN + P_MAC + 'ab1/') + '>x.md'
            and sc_gh.redact_path(login_name)
            == 'n/<login-at-host:' + shape_of('ssh ' + PLAIN + '@' + SH + '.md') + '>'
            and sc_tx.redact_path(login_name) == 'n/ssh ' + PLAIN + '@' + RED1 + '.md'
            and sc_nt.redact_path('docs/plain.md') == 'docs/plain.md',
            str([sc_nt.redact_path('docs/' + bracket), sc_nt.redact_path(encoded),
                 sc_nt.redact_path(twice), sc_nt.redact_path(double),
                 sc_gh.redact_path(login_name),
                 sc_tx.redact_path(login_name)]))
        # --- references a stranger cannot open ------------------------------------------
        # Every verdict here comes from CANNED_FORGE through the injected
        # resolver, never from the network, and every arm reads a line number
        # planted below, so the oracle is this table and not another run of the
        # scanner. `canned` records each question, which is how the arms that
        # assert nothing was asked are decided.
        HTTPS = 'https' + '://'
        FORGE = HTTPS + FORGE_HOST + '/'
        repo_ref = os.path.join(tmp, 'repo-ref')
        os.makedirs(repo_ref)
        ref_lines = [
            FORGE + RO + '/' + R_PUB + '/issues/7 is open to anyone',          # 1 public
            'see ' + FORGE + RO + '/' + R_PRIV + '/issues/945 for the rest',   # 2 private
            'see ' + FORGE + RO + '/' + R_GONE,                                # 3 never there
            'tracked at ' + HTTPS + TRACKER_HOSTS[0] + '/team/ENG/issue/E-1',  # 4 tracker
            'this repository: ' + FORGE + RO + '/' + R_SELF + '/pull/12',      # 5 own repo
            'fixed in #945 last week',                                         # 6 bare number
            'filed as ' + RO + '/' + R_PRIV + '#945 upstream',                 # 7 slug shorthand
            'filed as ' + R_PRIV + '#945 upstream',                            # 8 bare shorthand
            'filed as ' + R_SELF + '#945 here',                                # 9 own repo bare
            'sign in at ' + FORGE + 'login/oauth/authorize now',               # 10 forge word
            'clone ' + FORGE + RO + '/' + R_PUB + '.git today',                # 11 .git suffix
            'see ' + FORGE + RO + '/' + R_WITHDRAWN + '/issues/1',             # 12 taken down
            'issue#5 and demand#1 and Alive#2 and rclcpp#2335 are prose',      # 13 prose
            'filed as ' + R_ONEWORD + '#945 upstream',                         # 14 one word
        ]
        _write_files(repo_ref, {'refs.md': ('\n'.join(ref_lines) + '\n').encode('utf-8')})
        # the tier is loaded for these arms so a terminal run prints the
        # reference in clear and the arms can read it; the CI-log arm below
        # proves the same run masks it in a log.
        refenv = dict(env, LEAK_PATTERNS='word:' + PW + ' @host\n')
        gitr = Git(repo_ref, env)
        gitr.run(['init', '-q'])
        gitr.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        gitr.run(['add', '-A'])
        gitr.run(['commit', '-q', '-m', 'refs'])
        mine = ['--self-repo', RO + '/' + R_SELF]
        del asked[:]
        rc, lines = run(['tree', '--no-allow'] + mine, refenv, repo_ref)
        got = hits(lines)
        rep = hits(lines, 'REPORT')
        hard_lines = set(n for c, p, n in got if c == REF_DEFECT and p == 'refs.md')
        soft_lines = set(n for c, p, n in rep if c == REF_UNVERIFIED and p == 'refs.md')
        every = hard_lines | soft_lines
        arm('ref-public-link-passes', rc == EXIT_HIT and 1 not in every, str(sorted(every)))
        arm('ref-private-link-fails', 2 in hard_lines)
        arm('ref-nonexistent-link-fails', 3 in hard_lines)
        arm('ref-tracker-link-fails', 4 in hard_lines and any(
            ln.startswith('HIT ' + REF_DEFECT + ' refs.md:4: ' + TRACKER_HOSTS[0])
            for ln in lines), str([ln for ln in lines if 'refs.md:4' in ln]))
        arm('ref-own-repository-link-passes',
            5 not in every and (RO + '/' + R_SELF.lower()) not in asked, str(asked))
        arm('ref-bare-number-passes', 6 not in every)
        arm('ref-owner-repo-shorthand-fails', 7 in hard_lines)
        arm('ref-bare-shorthand-resolves-in-the-owner-namespace', 8 in hard_lines and any(
            ln.startswith('HIT ' + REF_DEFECT + ' refs.md:8: ' + R_PRIV + '#945')
            for ln in lines), str([ln for ln in lines if 'refs.md:8' in ln]))
        arm('ref-bare-shorthand-of-this-repository-passes', 9 not in every)
        arm('ref-forge-reserved-first-segment-passes',
            10 not in every and not any(a.startswith('login/') for a in asked))
        arm('ref-dot-git-suffix-is-not-part-of-the-name',
            11 not in every and (RO + '/' + R_PUB.lower() + '.git') not in asked, str(asked))
        arm('ref-410-is-a-not-found-and-fails', 12 in hard_lines and 12 not in soft_lines,
            str([ln for ln in lines if 'refs.md:12' in ln]))
        arm('ref-prose-before-a-number-sign-is-not-a-reference', 13 not in every)
        arm('ref-a-one-word-repository-name-is-invisible-to-the-shape', 14 not in every)
        arm('ref-one-question-per-repository-per-run',
            asked.count(RO + '/' + R_PRIV.lower()) == 1, str(asked))
        # OFFLINE is where ref-unverified still lives: the operator said not to
        # ask, so every candidate is a scoped note there and --require-private
        # raises it. Online the class carries no row for either flag to raise.
        del asked[:]
        rc, lines = run(['tree', '--no-allow', '--offline', '--require-private'] + mine,
                        refenv, repo_ref)
        got = hits(lines)
        arm('ref-unverified-offline-with-require-is-a-finding', rc == EXIT_HIT and not asked
            and {1, 2, 3, 7, 8, 11, 12} <= set(
                n for c, p, n in got if c == REF_UNVERIFIED and p == 'refs.md'),
            'asked=%s rc=%d' % (asked, rc))
        del asked[:]
        rc, lines = run(['tree', '--no-allow', '--offline'] + mine, refenv, repo_ref)
        rep = hits(lines, 'REPORT')
        soft_off = set(n for c, p, n in rep if c == REF_UNVERIFIED and p == 'refs.md')
        arm('ref-offline-asks-nothing-and-reports-every-candidate',
            rc == EXIT_HIT and not asked and soft_off >= {1, 2, 3, 7, 8, 11, 12},
            'asked=%s rc=%d' % (asked, rc))
        arm('ref-unverified-offline-without-require-is-a-warning',
            soft_off >= {1, 2, 3, 7, 8, 11, 12} and not any(
                c == REF_UNVERIFIED for c, p, n in hits(lines)), str(sorted(soft_off)))
        arm('ref-offline-still-refuses-a-tracker-link', any(
            ln.startswith('HIT ' + REF_DEFECT + ' refs.md:4') for ln in lines))
        rc, lines = run(['tree', '--no-allow', '--format', 'github'] + mine, refenv, repo_ref)
        arm('ref-a-ci-log-carries-a-masked-shape-not-the-slug',
            not any(R_PRIV in ln or R_GONE in ln for ln in lines)
            and any(ln == '::error file=refs.md,line=2::' + REF_DEFECT + ': '
                    + gh_escape(mask_shape(RO + '/' + R_PRIV)) for ln in lines),
            str([ln for ln in lines if 'refs.md,line=2' in ln]))
        # the MUTANT: a forge that answers 200 for everything. The private-link
        # arm must go green, or the arm is not testing the forge at all.
        rc, lines = run(['tree', '--no-allow'] + mine, refenv, repo_ref,
                        fetch=lambda o, r, *_: 200)
        arm('ref-mutant-a-forge-that-answers-200-for-everything-passes-the-private-link',
            not any(ln.startswith('HIT ' + REF_DEFECT + ' refs.md:2') for ln in lines)
            and any(ln.startswith('HIT ' + REF_DEFECT + ' refs.md:4') for ln in lines),
            str([ln for ln in lines if ln.startswith('HIT')][:3]))
        # NO ANSWER IS NOT A FINDING. One reference, three forges: one that
        # throttles it, one that cannot be reached at all, and one that confirms
        # it. The first two must say so and assert nothing; the third must be
        # clean. This is the defect the split exists for, so it is planted whole
        # rather than read off the shape fixture above.
        repo_noans = os.path.join(tmp, 'repo-noans')
        os.makedirs(repo_noans)
        _write_files(repo_noans, {'throttle.md': (
            'see ' + FORGE + RO + '/' + R_SLOW + '/issues/1\n').encode('utf-8')})
        gitn = Git(repo_noans, env)
        gitn.run(['init', '-q'])
        gitn.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        gitn.run(['add', '-A'])
        gitn.run(['commit', '-q', '-m', 'throttle'])
        norun_head = ('leak_scan tree: NON-RUN: unqueried=1 reference(s) got no answer '
                      '(status or transport named per line); no leak is asserted')
        rc, lines = run(['tree', '--no-allow'] + mine, refenv, repo_noans)
        ref_rows = [ln for ln in lines if ln.startswith(('HIT ' + REF_UNVERIFIED,
                                                         'REPORT ' + REF_UNVERIFIED,
                                                         'HIT ' + REF_DEFECT))]
        arm('ref-a-throttled-reference-is-a-non-run-and-not-a-finding',
            rc == EXIT_NORUN and norun_head in lines and not ref_rows
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ') and R_SLOW in ln
                    and ln.endswith(' (status 429)') for ln in lines),
            'rc=%d rows=%s %s' % (rc, ref_rows, [ln for ln in lines if 'QUERIED' in ln
                                                 or 'NON-RUN' in ln]))
        # A forge that answers nothing at all, which is what a transport error and
        # a timeout reach the resolver as.
        rc_t, lines_t = run(['tree', '--no-allow'] + mine, refenv, repo_noans,
                            fetch=lambda o, r, *_: None)
        arm('ref-a-reference-the-network-never-reached-is-a-non-run-not-a-finding',
            rc_t == EXIT_NORUN and norun_head in lines_t
            and not any(ln.startswith(('HIT ' + REF_UNVERIFIED, 'REPORT ' + REF_UNVERIFIED))
                        for ln in lines_t), 'rc=%d' % rc_t)
        # The escalation flags cannot turn a tool failure back into a finding: the
        # class has no row online for either of them to raise.
        rc_h, lines_h = run(['tree', '--no-allow', '--hard', REF_UNVERIFIED,
                             '--require-private'] + mine, refenv, repo_noans)
        arm('ref-the-escalation-flags-raise-nothing-for-a-reference-nobody-answered-about',
            rc_h == EXIT_NORUN and norun_head in lines_h
            and not any(ln.startswith('HIT ' + REF_UNVERIFIED) for ln in lines_h),
            'rc=%d' % rc_h)
        # the clean control beside the two failures: the same tree, a forge that
        # confirms the reference, no NON-RUN and nothing to report.
        rc_c, lines_c = run(['tree', '--no-allow'] + mine, refenv, repo_noans,
                            fetch=lambda o, r, *_: 200)
        arm('ref-a-confirmed-reference-is-clean-and-no-non-run',
            rc_c == EXIT_OK and not any('NON-RUN' in ln or 'NOT QUERIED' in ln
                                        for ln in lines_c),
            'rc=%d %s' % (rc_c, [ln for ln in lines_c if 'leak_scan' in ln]))
        # A NON-RUN line is a printed line like any other, so a CI log gets the
        # masked shape and not the slug. The tier is loaded for every run here, so
        # the terminal arms above read the value in clear and this one proves the
        # same content masks it where the format says to.
        rc_g, lines_g = run(['tree', '--no-allow', '--format', 'github'] + mine,
                            refenv, repo_noans)
        notq = [ln for ln in lines_g if ln.startswith('NOT QUERIED ')]
        arm('ref-a-ci-log-carries-a-masked-shape-for-a-reference-nobody-answered-about',
            rc_g == EXIT_NORUN and len(notq) == 1 and R_SLOW not in notq[0]
            and notq[0] == 'NOT QUERIED ' + REF_NOANSWER + ': '
            + mask_shape(RO + '/' + R_SLOW) + ' (status 429)',
            'rc=%d %s' % (rc_g, notq))
        # OFFLINE over the same tree is the operator's choice not to ask: a scoped
        # note, no question, and no NON-RUN.
        del asked[:]
        rc_o, lines_o = run(['tree', '--no-allow', '--offline'] + mine, refenv, repo_noans)
        arm('ref-offline-over-the-same-tree-reports-a-scoped-note-and-asks-nothing',
            rc_o == EXIT_OK and not asked
            and any(ln.startswith('REPORT ' + REF_UNVERIFIED + ' throttle.md:1')
                    for ln in lines_o)
            and not any('NON-RUN' in ln for ln in lines_o),
            'rc=%d asked=%s' % (rc_o, asked))
        # A LEAK AND A LOST QUESTION AT ONCE. A hard hit is an assertion this run
        # made and the unanswered reference is the one thing it does not speak to,
        # so the FAIL summary and the exit code stay the hit's and the NOT QUERIED
        # lines print beside them. Exiting NON-RUN here would print "no leak is
        # asserted" over an asserted leak and drop the count with it.
        repo_both = os.path.join(tmp, 'repo-both')
        os.makedirs(repo_both)
        _write_files(repo_both, {'both.md': (
            'tracked at ' + HTTPS + TRACKER_HOSTS[0] + '/team/ENG/issue/E-2\n'
            + 'see ' + FORGE + RO + '/' + R_SLOW + '/issues/1\n').encode('utf-8')})
        gitb = Git(repo_both, env)
        gitb.run(['init', '-q'])
        gitb.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        gitb.run(['add', '-A'])
        gitb.run(['commit', '-q', '-m', 'both'])
        rc_bo, lines_bo = run(['tree', '--no-allow'] + mine, refenv, repo_both)
        unq_tail = ('leak_scan tree: unqueried=1 reference(s) got no answer (status or '
                    'transport named per line); nothing is asserted about them, and the '
                    'FAIL above stands')
        arm('ref-a-hard-hit-beside-an-unanswered-reference-fails-and-reports-both',
            rc_bo == EXIT_HIT
            and any(ln.startswith('HIT ' + REF_DEFECT + ' both.md:1') for ln in lines_bo)
            and any(ln.startswith('leak_scan tree: FAIL hard=1 ') for ln in lines_bo)
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                    and ln.endswith(' (status 429)') for ln in lines_bo)
            and unq_tail in lines_bo
            and not any('NON-RUN' in ln for ln in lines_bo),
            'rc=%d %s' % (rc_bo, [ln for ln in lines_bo
                                  if ln.startswith(('leak_scan', 'NOT QUERIED'))]))
        # The same rule over the OTHER thing that reads FAIL: a waiver that
        # matched no file. It is not a leak, but it is this run's own verdict on
        # its own evidence, and a NON-RUN over an unanswered reference would
        # replace it with "no leak is asserted" and take the FAIL line with it.
        # The throttled tree from above, so hard is 0 and the stale row alone
        # carries the failure.
        stale_allow = os.path.join(tmp, 'noans-allow')
        with open(stale_allow, 'w') as fh:
            fh.write('gone/*.md | mdns-local | a test fixture host name\n')
        rc_st, lines_st = run(['tree', '--allow', stale_allow] + mine, refenv, repo_noans)
        arm('ref-a-stale-waiver-beside-an-unanswered-reference-fails-and-reports-both',
            rc_st == EXIT_HIT
            and any(ln == 'ALLOWLIST: allowlist line 1 matches no file in the tree (stale)'
                    for ln in lines_st)
            and any(ln.startswith('leak_scan tree: FAIL hard=0 ') for ln in lines_st)
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                    and ln.endswith(' (status 429)') for ln in lines_st)
            and unq_tail in lines_st
            and not any('NON-RUN' in ln for ln in lines_st),
            'rc=%d %s' % (rc_st, [ln for ln in lines_st
                                  if ln.startswith(('leak_scan', 'NOT QUERIED',
                                                    'ALLOWLIST'))]))
        # the private tier keys: a tracker host and a repository slug the shape
        # cannot see. Neither value is in the tree and neither ever prints.
        tracker = 'tickets.' + SH + '.example'
        keyenv = dict(env, LEAK_PATTERNS='tracker-host:' + tracker + '\nrepo-slug:'
                      + R_ONEWORD + '\n')
        _write_files(repo_ref, {'keys.md': ('a ' + HTTPS + tracker + '/issue/9\n'
                                            'b ' + R_ONEWORD + '#945\n').encode('utf-8')})
        gitr.run(['add', '-A'])
        gitr.run(['commit', '-q', '-m', 'keys'])
        rc, lines = run(['tree', '--no-allow', '--require-private'] + mine, keyenv, repo_ref)
        got = hits(lines)
        arm('ref-private-tier-tracker-host-key-refuses-a-link-to-it',
            rc == EXIT_HIT and any(c == REF_DEFECT and p == 'keys.md' and n == 1
                                   for c, p, n in got)
            and not any(tracker in ln for ln in lines),
            str([ln for ln in lines if 'keys.md' in ln]))
        arm('ref-private-tier-repo-slug-key-refuses-the-bare-name',
            any(c == 'private#2@slug' and p == 'keys.md' and n == 2 for c, p, n in got)
            and not any(R_ONEWORD in ln for ln in lines),
            str([ln for ln in lines if 'keys.md' in ln]))
        # a pragma judges the REFERENCE, so either verdict's name excuses the
        # other on that line; a pragma for an unrelated class still does not
        pragma_line = ('let bad = "' + RO + '/' + R_GONE + '#945"; // '
                       + PRAGMA_WORD + ' allow %s a fixture value, not a reference')
        _write_files(repo_ref, {
            'p1.rs': (pragma_line % REF_DEFECT + '\n').encode('utf-8'),
            'p2.rs': (pragma_line % REF_UNVERIFIED + '\n').encode('utf-8'),
            'p3.rs': (pragma_line % 'style-dash' + '\n').encode('utf-8')})
        gitr.run(['add', '-A'])
        gitr.run(['commit', '-q', '-m', 'pragmas'])
        pf = os.path.join(tmp, 'pragma-list')
        with open(pf, 'w') as fh:
            fh.write('p1.rs\np2.rs\np3.rs\n')
        for label, extra in (('online-404', []), ('offline-unverified', ['--offline'])):
            rc, lines = run(['tree', '--no-allow', '--files-from', pf, '--hard',
                             REF_UNVERIFIED] + extra + mine, refenv, repo_ref)
            got = set(p for c, p, n in hits(lines) if c in REF_PAIR)
            arm('ref-either-verdict-pragma-excuses-the-other-' + label,
                rc == EXIT_HIT and got == {'p3.rs'}, 'rc=%d got=%s' % (rc, sorted(got)))
        arm('ref-key-lines-carry-their-own-category',
            len(parse_private('tracker-host:' + tracker + '\n')) == 1
            and parse_private('tracker-host:' + tracker + '\n')[0].tag == 'host'
            and parse_private('repo-slug:' + R_ONEWORD + '\n')[0].tag == 'slug'
            and PrivateSet(parse_private('tracker-host:' + tracker
                                         + '\n')).tracker_hosts == (tracker,))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='repo-slug:x @slug\n'),
                        repo_ref)
        arm('ref-a-key-line-with-a-tag-refuses-the-run', rc == EXIT_NORUN and any(
            'takes no tag' in ln for ln in lines), str(lines[:2]))
        rc, lines = run(['tree', '--no-allow'], dict(env, LEAK_PATTERNS='repo-slug: x\n'),
                        repo_ref)
        arm('ref-a-key-line-with-whitespace-refuses-the-run', rc == EXIT_NORUN)
        # the NAME surface, in a scratch repository of its own so no other arm
        # has to read a path that carries a slug
        repo_refname = os.path.join(tmp, 'repo-refname')
        os.makedirs(repo_refname)
        _write_files(repo_refname, {RO + '/' + R_PRIV + '#945.md': b'clean body\n'})
        gitn = Git(repo_refname, env)
        gitn.run(['init', '-q'])
        gitn.run(['add', '-A'])
        gitn.run(['commit', '-q', '-m', 'name'])
        rc, lines = run(['names', '--no-allow'] + mine, refenv, repo_refname)
        arm('ref-a-shorthand-in-a-file-name-is-a-finding', rc == EXIT_HIT and any(
            c == REF_DEFECT and p.endswith('#945.md') and n == 0
            for c, p, n in hits(lines)), str([ln for ln in lines if 'HIT' in ln][:3]))
        # ... and in a CI log the location itself is masked, or the file property
        # would publish the closed slug the value beside it was masked to hide.
        slug_name = RO + '/' + R_PRIV + '#945'
        rc, lines = run(['names', '--no-allow', '--format', 'github'] + mine, refenv,
                        repo_refname)
        arm('ref-a-slug-in-a-file-name-is-masked-in-a-ci-log', rc == EXIT_HIT
            and not any(R_PRIV in ln for ln in lines)
            and any(ln == '::error ::' + REF_DEFECT + ' <' + REF_DEFECT + ':'
                    + shape_of(slug_name) + '>.md:0: '
                    + mask_shape(slug_name) + ' [name]' for ln in lines),
            str([ln for ln in lines if '::error' in ln][:3]))
        # the message surfaces: a commit body, and the issue or comment body the
        # conversation job feeds through --body-env
        gitr.run(['commit', '-q', '--allow-empty', '-m',
                  'fix: rolled up\n\n* see ' + RO + '/' + R_PRIV + '#945\n'])
        rc, lines = run(['messages', '--range', 'HEAD~1..HEAD', '--no-allow'] + mine,
                        refenv, repo_ref)
        arm('ref-a-commit-message-is-a-surface', any(
            c == REF_DEFECT and p.startswith('commit:') and n == 3
            for c, p, n in hits(lines)), str([ln for ln in lines if 'HIT' in ln][:3]))
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--no-allow'] + mine,
                        dict(env, LG_BODY='hi\nthis is ' + RO + '/' + R_PRIV + '#945\n'),
                        repo_ref)
        arm('ref-an-issue-body-is-a-surface', rc == EXIT_HIT and any(
            c == REF_DEFECT and p == 'issue-body' and n == 2 for c, p, n in hits(lines))
            and not any(R_PRIV in ln for ln in lines),
            str([ln for ln in lines if 'HIT' in ln][:3]))
        surfaces.update(('issue-body', 'forge-link', 'shorthand', 'tracker-link'))
        # the resolver and the shape finder as pure oracles
        # --skip-code: a reference a reader can follow is a finding; the same
        # text inside a fenced block or a code span is a quotation of one, which
        # the forge does not autolink either. Both are planted on their own line
        # so the arm reads line numbers, and the blanker is pinned as a pure
        # function beside it because length and line count must not move.
        tick = chr(96)
        code_body = ('plain ' + RO + '/' + R_PRIV + '#945 here\n'
                     + tick + RO + '/' + R_GONE + '#12' + tick + ' quoted\n'
                     + tick * 3 + '\n' + RO + '/' + R_GONE + '#13\n' + tick * 3 + '\n')
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--no-allow'] + mine, dict(env, LG_BODY=code_body), repo_ref)
        every = set((c, n) for c, p, n in hits(lines) if p == 'issue-body')
        rc2, lines2 = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                           '--skip-code', '--no-allow'] + mine,
                          dict(env, LG_BODY=code_body), repo_ref)
        kept = set((c, n) for c, p, n in hits(lines2) if p == 'issue-body')
        arm('ref-without-skip-code-a-quoted-example-is-a-finding',
            rc == EXIT_HIT and {(REF_DEFECT, 1), (REF_DEFECT, 2), (REF_DEFECT, 4)} <= every,
            str(sorted(every)))
        arm('ref-with-skip-code-only-the-followable-reference-is-a-finding',
            rc2 == EXIT_HIT and kept == {(REF_DEFECT, 1)}, str(sorted(kept)))
        # Masking needs EVERY occurrence. A name carrying the same slug twice
        # would otherwise keep the second copy in clear, right beside a masked
        # first one, which is the worst possible half measure.
        # Comma separated: a hyphen before the second one would put it inside the
        # left boundary of the first and there would be nothing to find twice.
        twice = RO + '/' + R_GONE + '#1,' + RO + '/' + R_GONE + '#1.md'
        off2 = RefScan(RefResolver(offline=True), RO, R_SELF)
        sc_tw = Scanner('names', build_classes(), None, [], lambda s: None, fmt='github',
                        refs=RefScan(RefResolver(fetch=canned), RO, R_SELF))
        arm('ref-every-occurrence-is-masked-not-only-the-first',
            len(off2.matches(twice)) == 2 and len(off2.findings(twice)) == 1
            and R_GONE not in sc_tw.redact_path(twice)
            and sc_tw.redact_path(twice).endswith('.md'),
            '%d matches, path=%s' % (len(off2.matches(twice)), sc_tw.redact_path(twice)))
        # ... and one finding per distinct token stays one finding
        same = RO + '/' + R_GONE + '#1 and ' + RO + '/' + R_GONE + '#1 again'
        distinct = RO + '/' + R_GONE + '#1,' + RO + '/' + R_GONE + '#2'
        arm('ref-a-repeated-token-is-still-one-finding-and-two-spans',
            len(off2.findings(same)) == 1 and len(off2.matches(same)) == 2
            and len(off2.findings(distinct)) == 2 and len(off2.matches(distinct)) == 2,
            '%d findings %d spans' % (len(off2.findings(same)), len(off2.matches(same))))
        arm('ref-skip-code-is-a-usage-error-outside-the-conversation-surface',
            run(['tree', '--skip-code', '--no-allow'], refenv, repo_ref)[0] == EXIT_USAGE
            and run(['names', '--skip-code', '--no-allow'], refenv, repo_ref)[0] == EXIT_USAGE
            and run(['diff', '--staged', '--skip-code', '--no-allow'],
                    refenv, repo_ref)[0] == EXIT_USAGE)
        hcf = os.path.join(tmp, 'hard-classes')
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--skip-code', '--hard-classes-file', hcf, '--no-allow'] + mine,
                        dict(refenv, LG_BODY='a ' + P_MAC + PLAIN_USER + '/x\nb '
                             + RO + '/' + R_GONE + '#9\n'), repo_ref)
        try:
            with open(hcf) as fh:
                body = fh.read()
        except OSError:
            body = None
        fired = set(l.strip() for l in (body or '').split('\n') if l.strip())
        arm('ref-the-hard-classes-file-names-the-kinds-that-fired-and-no-values',
            rc == EXIT_HIT and body is not None and fired == {'home-mac', REF_DEFECT}
            and PLAIN_USER not in body and R_GONE not in body,
            'written=%s fired=%s' % (body is not None, sorted(fired)))
        # The CONVERSATION surface. A body of nothing but dashes must produce no
        # finding at all, because a label, an ask and a red run on a
        # contributor's thread over house style is the guard crying wolf. The
        # same body still reports, so nothing is hidden, and the same run still
        # goes hard on a value a reader should not have been shown. The commit
        # and pull request surfaces are NOT conversation surfaces and keep the
        # dash rule, which the control below pins.
        dash_body = 'a range 3' + DASH_EN + '5 and an aside ' + DASH_EM + ' here\n'
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--conversation', '--no-allow'] + mine,
                        dict(refenv, LG_BODY=dash_body), repo_ref)
        hcf2 = os.path.join(tmp, 'hard-classes-dash')
        rc2, lines2 = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                           '--conversation', '--hard-classes-file', hcf2, '--no-allow'] + mine,
                          dict(refenv, LG_BODY=dash_body), repo_ref)
        with open(hcf2) as fh:
            dash_fired = [l.strip() for l in fh if l.strip()]
        arm('conversation-a-dash-only-body-is-no-finding-no-label-no-ask',
            rc == EXIT_OK and rc2 == EXIT_OK and not hits(lines)
            and dash_fired == []
            and any(ln.startswith('REPORT style-dash issue-body') for ln in lines),
            'rc=%d fired=%s' % (rc, dash_fired))
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--no-allow'] + mine, dict(refenv, LG_BODY=dash_body), repo_ref)
        arm('conversation-the-same-body-is-still-hard-on-a-commit-surface',
            rc == EXIT_HIT and any(c == 'style-dash' for c, p, n in hits(lines)),
            'rc=%d' % rc)
        # An attribution trailer is an identity statement, so a pull request BODY,
        # which is scanned as a conversation, is still refused for one; a trailer
        # with no author after the colon is a worked example of the format.
        trailer_body = 'a change worth making\n\n' + 'Co-' + 'authored-by' + ': A Contributor\n'
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'pr-body',
                         '--conversation', '--no-allow'] + mine,
                        dict(refenv, LG_BODY=trailer_body), repo_ref)
        arm('conversation-an-attribution-trailer-is-still-hard',
            rc == EXIT_HIT and any(c == 'attribution-trailer' for c, p, n in hits(lines)),
            'rc=%d' % rc)
        empty_body = 'the format is ' + 'Co-' + 'authored-by' + ': followed by a name\n'
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'pr-body',
                         '--conversation', '--no-allow'] + mine,
                        dict(refenv, LG_BODY=empty_body), repo_ref)
        arm('conversation-an-authorless-trailer-example-is-not-a-finding',
            not any(c == 'attribution-trailer' for c, p, n in hits(lines)), 'rc=%d' % rc)
        # ... and a value in the same body is still hard WITH --conversation
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--conversation', '--no-allow'] + mine,
                        dict(refenv, LG_BODY=dash_body + 'b ' + P_MAC + PLAIN_USER + '/x\n'
                             + 'c ' + RO + '/' + R_GONE + '#9\n'), repo_ref)
        got = set(c for c, p, n in hits(lines))
        arm('conversation-keeps-the-identity-and-reference-classes-hard',
            rc == EXIT_HIT and {'home-mac', REF_DEFECT} <= got and 'style-dash' not in got,
            str(sorted(got)))
        arm('conversation-hard-set-is-the-identity-classes-and-the-trailer',
            CONVERSATION_HARD == IDENTITY_CLASSES
            and 'attribution-trailer' in CONVERSATION_HARD
            and 'style-dash' not in CONVERSATION_HARD
            and 'overlay-word' not in CONVERSATION_HARD
            and REF_DEFECT in CONVERSATION_HARD and REF_UNVERIFIED in CONVERSATION_HARD)
        # Who wrote a conversation body changes nothing about what the scan
        # finds in it: the scanner is handed text and has no author input at
        # all, which is the property the workflow relies on when it stopped
        # skipping bots. These plant the four bodies that decide the surface.
        home_in_bot = 'a review app wrote this\n' + P_MAC + PLAIN_USER + '/x\n'
        rc_b, lines_b = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'comment-body',
                             '--conversation', '--skip-code', '--no-allow'] + mine,
                            dict(refenv, LG_BODY=home_in_bot), repo_ref)
        rc_d, lines_d = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'comment-body',
                             '--conversation', '--skip-code', '--no-allow'] + mine,
                            dict(refenv, LG_BODY='a review app wrote this ' + DASH_EM + ' twice '
                                 + DASH_EN + '\n'), repo_ref)
        rc_h, lines_h = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'comment-body',
                             '--conversation', '--skip-code', '--no-allow'] + mine,
                            dict(refenv, LG_BODY='a person wrote ' + RO + '/' + R_GONE + '#9 and '
                                 + DASH_EM + '\n'), repo_ref)
        arm('conversation-a-home-path-is-hard-whoever-wrote-the-body',
            rc_b == EXIT_HIT and any(c == 'home-mac' for c, p, n in hits(lines_b)),
            'rc=%d' % rc_b)
        arm('conversation-a-dash-only-body-is-nothing-whoever-wrote-it',
            rc_d == EXIT_OK and not hits(lines_d), 'rc=%d' % rc_d)
        arm('conversation-a-reference-beside-dashes-is-hard-and-the-dash-is-not',
            rc_h == EXIT_HIT and REF_DEFECT in set(c for c, p, n in hits(lines_h))
            and 'style-dash' not in set(c for c, p, n in hits(lines_h)),
            str(sorted(set(c for c, p, n in hits(lines_h)))))
        # The private tier is the highest value tier and the conversation job
        # always loads it, so the one condition that keeps it hard on a
        # conversation body gets an arm of its own: without it every private hit
        # on an issue or a comment demotes to REPORT and the run goes green.
        rc_p, lines_p = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'comment-body',
                             '--conversation', '--require-private', '--no-allow'] + mine,
                            dict(refenv, LG_BODY='seen on ' + PW + ' today\n'), repo_ref)
        arm('conversation-keeps-the-private-tier-hard',
            rc_p == EXIT_HIT and any(c.startswith('private#') for c, p, n in hits(lines_p))
            and not any(PW.lower() in ln.lower() for ln in lines_p),
            'rc=%d %s' % (rc_p, sorted(set(c for c, p, n in hits(lines_p)))))
        # The flag is scanner wide, so a run that mixes the conversation surface
        # with a commit message or a title must refuse rather than demote both.
        arm('conversation-cannot-be-mixed-with-another-surface',
            all(run(['messages', '--conversation'] + extra + ['--no-allow'],
                    refenv, repo_ref)[0] == EXIT_USAGE
                for extra in (['--range', 'HEAD~1..HEAD'], ['--message-file', pf],
                              ['--ident-from-git']))
            # ... and the two combinations the workflow SHIPS are accepted and
            # behave: the pull request body run and the conversation job's run,
            # each with the code-span exemption beside the flag. Pinning a
            # combination nothing ships would pin nothing.
            and run(['messages', '--conversation', '--skip-code', '--pr-body-env', 'B',
                     '--hard', REF_UNVERIFIED, '--no-allow'] + mine,
                    dict(refenv, B='a body ' + P_MAC + PLAIN_USER + '/x and ' + DASH_EM
                         + '\n'), repo_ref)[0] == EXIT_HIT
            and run(['messages', '--conversation', '--skip-code', '--body-env', 'B',
                     '--body-label', 'comment-body', '--no-allow'] + mine,
                    dict(refenv, B='a comment ' + DASH_EM + '\n'), repo_ref)[0] == EXIT_OK)
        # The one body the workflow never reads is the guard's own ask. That is
        # a condition in the shipped YAML, so it is read OUT of the shipped YAML
        # and evaluated, rather than restated here where it could drift.
        wf = os.path.join(os.path.normpath(os.path.join(
            os.path.dirname(os.path.abspath(argv0)), '..', '..')),
            '.github', 'workflows', 'leak-guard-conversation.yml')
        cond = _conversation_condition(wf) if os.path.isfile(wf) else None
        # The events reach the job through the workflow's TRIGGERS, so the set
        # is read beside the condition and compared whole: an event added here
        # runs the job, and an event dropped stops it.
        triggers = _workflow_triggers(wf) if os.path.isfile(wf) else None
        want_triggers = {'issues', 'issue_comment', 'pull_request_review_comment'}
        cases = [
            ('the guard reading its own ask', 'issue_comment', 'github-actions[bot]',
             'please edit\n<!--leak-guard:issue_comment:1:abc-->', False),
            ('a review app comment', 'issue_comment', 'someapp[bot]', 'a summary ' + DASH_EM,
             True),
            ('an app whose login carries no suffix', 'issue_comment', 'someapp',
             'a summary ' + DASH_EM, True),
            ('the guard on a body with no marker', 'issue_comment', 'github-actions[bot]',
             'an ordinary comment ' + DASH_EM, True),
            ('a person quoting the marker', 'issue_comment', 'someone',
             'why did it say <!--leak-guard:issue_comment:1:abc-->', True),
            ('an issue body', 'issues', '', '', True),
        ]
        try:
            got = [(n, _eval_condition(cond, ev, lg, b)) for n, ev, lg, b, _ in cases]
            why = ''
        except Exception as exc:
            # An operator the evaluator does not implement is a condition this
            # arm cannot vouch for, so it fails and says which, rather than
            # passing on a reading it did not make or killing the whole suite.
            got, why = [], 'the condition uses something this arm cannot evaluate: %s' % exc
        if triggers is None:
            detail = 'the `on:` block of %s could not be read' % os.path.basename(wf)
        elif triggers != want_triggers:
            detail = 'triggers %s' % sorted(triggers)
        else:
            detail = why or str(got)
        arm('conversation-the-workflow-reads-every-author-but-never-its-own-ask',
            cond is not None and not why and triggers == want_triggers
            and got == [(n, want) for n, ev, lg, b, want in cases],
            detail)
        # The run log prints a step's `env:` values, an action's `with:` inputs,
        # the `run:` script and (debug logged) a step's condition with every
        # expression expanded, so a body or a title interpolated there is copied
        # into a public log that outlives an edit or a delete of it, the guard's
        # own delete included. The reader is pinned on hand-written workflow
        # text first: each line says whether the log prints the text on it.
        e = '${{ github.event.'
        rows = [
            ('on: issue_comment', False),
            ('jobs:', False),
            ('  a:', False),
            ('    if: >-', False),                                  # a job's condition
            ('      contains(' + e + 'comment.body }}, \'x\')', False),
            ('    steps:', False),
            ('      # ' + e + 'issue.body }} in a YAML comment', False),
            ('      - if: ' + e + 'pull_request.title }} != \'\'', True),  # a step's condition
            ('        env:', False),
            ('          B: ' + e + 'comment.body || github.event.issue.body }}', True),
            ('          N: ' + e + 'comment.id }}', False),
            ('          J: ${{ toJSON(github.event) }}', True),
            ('          O: ' + e + 'changes.body.from }}', True),
            ('          I: ${{ github.event[\'comment\'][\'body\'] }}', True),
            ('          C: ' + e + 'Comment.Body }}', True),
            ('          K: ${{ github.event_name }} ${{ secrets.GITHUB_TOKEN }}', False),
            ('          A: ${{ github.actor == \'github-actions[bot]\' }}', False),  # a literal
            ('          L: ${{ format(\'{0} on github\', github.run_id) }}', False),  # a literal
            ('          T: ${{ steps.github-app.outputs.token }} ${{ inputs.github-token }}', False),
            # A `}}` inside a quoted literal does not end the expression ...
            ('          Q: ${{ \'}}\' && github.event.comment.body }}', True),
            ('          F: ${{ format(\'{0}}}\', github.run_id) }}', False),  # ... nor start one
            # The other renderings of a body or a title are the same text.
            ('          H: ' + e + 'comment.body_html }} ' + e + 'issue.body_text }}', True),
            ('        run: |', False),
            ('          # ' + e + 'review.body }}', True),           # a shell comment is printed
            ('          echo "$B"', False),
            ('      - uses: some/action@v1', False),
            ('        with:', False),
            ('          t: ${{', True),
            ('            github.event.pull_request.title }}', False),
            ('      - run: echo ' + e + 'pull_request.head.ref }}', False),
            ('      - if: >-', False),                                # a block condition first ...
            ('          always()', False),
            ('        run: echo ' + e + 'issue.title }}', True),     # ... ends at its sibling key
            ('      - run: | # a note', False),
            ('          # ' + e + 'discussion.body }}', True),
            ('        # ' + e + 'issue.body }} beside the step keys', False),  # the block ended
            ('      - if: contains(github.event.comment.body, \'x\')', True),  # no braces
            ('        run: echo hi', False),
            ('      - if: >-', False),
            ('          success() &&', False),
            ('          github.event.issue.title != \'\'', True),     # a block condition, no braces
            ('        run: echo hi', False),
        ]
        sample = '\n'.join(r for r, _ in rows) + '\n'
        want = [i + 1 for i, (_, hit) in enumerate(rows) if hit]
        got = _printed_event_text(sample)
        arm('workflow-text-reader-finds-what-the-run-log-prints',
            got == want and _printed_event_text(sample.replace('\n', '\r\n')) == want,
            'got %s, want %s' % (got, want))
        found = _workflows_printing_event_text(os.path.dirname(wf))
        arm('workflows-never-print-a-body-or-title-into-the-run-log', found == [],
            'unreadable workflow folder' if found is None else ', '.join(found))
        # So the workflows read the text out of the event payload file with jq.
        # Those filters are read OUT of the shipped YAML and run, with the flags
        # the workflows pass, on hand-written payloads. A body the forge sends
        # as `null`, an issue or a pull request opened with no description, is
        # an empty body. A body that is absent, a comment with no text, an
        # unreadable payload, is a read that failed, never an empty body to
        # call clean, and the comment's own text is never swapped for the
        # issue's.
        main_wf = os.path.join(os.path.dirname(wf), 'leak-guard.yml')
        filters = {name: _workflow_folded_value(path, name)
                   for path, name in ((wf, 'LG_BODY_JQ'), (main_wf, 'LG_PR_TITLE_JQ'),
                                      (main_wf, 'LG_PR_BODY_JQ'))}
        comment = '{"action":"%s","comment":%s,"issue":{"body":"the issue"}}'
        pr = '{"pull_request":%s}'
        jq_rows = [
            ('LG_BODY_JQ', comment % ('created', '{"body":"a comment"}'), 'a comment'),
            ('LG_BODY_JQ', comment % ('deleted', '{"body":"a comment"}'), 'a comment'),
            ('LG_BODY_JQ', comment % ('edited', '{"body":""}'), ''),
            ('LG_BODY_JQ', comment % ('edited', '{"body":null}'), None),
            ('LG_BODY_JQ', comment % ('edited', '{"id":7}'), None),
            ('LG_BODY_JQ', comment % ('edited', 'null'), None),
            ('LG_BODY_JQ', '{"comment":{"body":"a review note"},"pull_request":{}}',
             'a review note'),
            ('LG_BODY_JQ', '{"issue":{"body":"line one\\r\\nline two \\u00e9"}}',
             'line one\r\nline two é'),
            ('LG_BODY_JQ', '{"issue":{"title":"t","body":null}}', ''),
            ('LG_BODY_JQ', '{"issue":{"title":"t"}}', None),
            ('LG_BODY_JQ', '{"issue":null}', None),
            ('LG_BODY_JQ', '{}', None),
            ('LG_BODY_JQ', 'null', None),
            ('LG_BODY_JQ', '', None),
            ('LG_PR_TITLE_JQ', pr % '{"title":"fix: a title","body":null}', 'fix: a title'),
            ('LG_PR_TITLE_JQ', pr % '{"title":null,"body":"b"}', None),
            ('LG_PR_TITLE_JQ', pr % '{"body":"b"}', None),
            ('LG_PR_TITLE_JQ', pr % 'null', None),
            ('LG_PR_TITLE_JQ', '{"merge_group":{"head_sha":"a"}}', ''),
            ('LG_PR_TITLE_JQ', '{"before":"a","after":"b"}', ''),
            ('LG_PR_TITLE_JQ', 'null', None),
            ('LG_PR_TITLE_JQ', '', None),
            ('LG_PR_BODY_JQ', pr % '{"title":"t","body":"a body\\n"}', 'a body\n'),
            ('LG_PR_BODY_JQ', pr % '{"title":"t","body":null}', ''),
            ('LG_PR_BODY_JQ', pr % '{"title":"t"}', None),
            ('LG_PR_BODY_JQ', pr % 'null', None),
            ('LG_PR_BODY_JQ', '{"merge_group":{"head_sha":"a"}}', ''),
            ('LG_PR_BODY_JQ', '{"before":"a","after":"b"}', ''),
            ('LG_PR_BODY_JQ', 'null', None),
            ('LG_PR_BODY_JQ', '', None),
        ]
        payload = os.path.join(tmp, 'event.json')
        jq_bad = [n for n, f in sorted(filters.items()) if f is None]
        for i, (name, text, want) in enumerate(jq_rows if not jq_bad else []):
            with open(payload, 'w', encoding='utf-8') as fh:
                fh.write(text)
            try:
                p = subprocess.run(['jq', '-e', '-j', filters[name], payload],
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                got = p.stdout.decode('utf-8') if p.returncode == 0 else None
            except OSError as exc:
                jq_bad.append('jq could not run: %s' % exc)
                break
            if got != want:
                jq_bad.append('row %d %s: got %r, want %r' % (i, name, got, want))
        arm('workflows-read-the-payload-text-and-fail-closed-on-a-missing-body',
            not jq_bad, 'unreadable or wrong: ' + '; '.join(jq_bad))
        # The workflows set the body variables in the step's own shell, so
        # a variable the flag names but nobody set is a broken handoff: the run
        # must not happen, never scan an empty body and call it clean.
        unset_env = {k: v for k, v in refenv.items() if k != 'LG_UNSET_PROBE'}
        arm('messages-an-unset-body-variable-is-no-run-never-a-clean-body',
            all(run(['messages', flag, 'LG_UNSET_PROBE', '--no-allow'] + extra + mine,
                    unset_env, repo_ref)[0] == EXIT_NORUN
                for flag, extra in (('--body-env', ['--body-label', 'comment-body']),
                                    ('--pr-title-env', []), ('--pr-body-env', []))))
        # The code-span exemption is the REFERENCE classes' alone. A host, a
        # login, an address or a private-tier name is as visible to a reader in
        # backticks as in prose, so every other class still reads the body whole.
        # Planted one per line, each inside a code span, and every one must still
        # be found with --skip-code on.
        sens = ('a ' + tick + P_MAC + PLAIN_USER + '/x' + tick + '\n'
                + 'b ' + tick + _addr(10, 77, 13, 9) + tick + '\n'
                + 'c ' + tick + 'ssh ' + PLAIN_USER + '@' + SH + tick + '\n'
                + 'd ' + tick + PW + tick + '\n'
                + 'e ' + tick + RO + '/' + R_GONE + '#7' + tick + '\n')
        rc, lines = run(['messages', '--body-env', 'LG_BODY', '--body-label', 'issue-body',
                         '--skip-code', '--no-allow'] + mine,
                        dict(refenv, LG_BODY=sens), repo_ref)
        got = set((c, n) for c, p, n in hits(lines) if p == 'issue-body')
        arm('ref-skip-code-exempts-references-only-never-a-sensitive-value',
            rc == EXIT_HIT
            and {('home-mac', 1), ('lan-addr', 2), ('login-at-host', 3),
                 ('private#1@host', 4)} <= got
            and not any(c in REF_PAIR for c, _ in got), str(sorted(got)))
        arm('ref-a-longer-closing-fence-closes-the-block',
            blank_code(tick * 3 + '\nhidden ' + RO + '/' + R_GONE + '#1\n' + tick * 4
                       + '\nvisible ' + RO + '/' + R_GONE + '#2\n')
            == '   \n' + ' ' * len('hidden ' + RO + '/' + R_GONE + '#1') + '\n    \n'
               + 'visible ' + RO + '/' + R_GONE + '#2\n',
            repr(blank_code(tick * 3 + '\nx\n' + tick * 4 + '\nvisible\n')))
        arm('ref-an-unclosed-fence-runs-to-the-end',
            blank_code(tick * 3 + '\na\nb\n') == '   \n \n \n'
            and blank_code(tick * 3 + 'rust\na\n' + tick * 3 + '\nb\n')
            == '       \n \n   \nb\n')
        arm('ref-blank-code-oracles',
            blank_code('a ' + tick + 'x' + tick + ' b') == 'a     b'
            and blank_code(tick * 3 + '\nq\n' + tick * 3 + '\nz\n')
            == '   \n \n   \nz\n'
            and blank_code(tick * 2 + 'a' + tick + 'b' + tick * 2) == ' ' * 7
            and blank_code('no code here') == 'no code here'
            and len(blank_code(code_body)) == len(code_body)
            and blank_code(code_body).count('\n') == code_body.count('\n'),
            repr(blank_code(tick * 2 + 'a' + tick + 'b' + tick * 2)))
        # the deadline reaches the request in flight, not only the decision to
        # start the next one: the budget handed to the fetch shrinks as the run
        # spends its clock
        ticks2 = [0.0]
        seen = []

        def spend(owner, repo, remaining=None):
            seen.append(remaining)
            ticks2[0] += 40.0
            return 404

        rr = RefResolver(fetch=spend, deadline=100.0, clock=lambda: ticks2[0])
        rr.verdict(RO, R_PRIV)
        rr.verdict(RO, R_GONE)
        rr.verdict(RO, R_PUB)
        spent_now = rr.verdict(RO, R_SLOW)
        arm('ref-the-fetch-is-handed-what-is-left-of-the-budget',
            seen == [100.0, 60.0, 20.0] and rr.asked == 3
            and spent_now == 'unqueried' and rr.spent and len(seen) == 3,
            'seen=%s asked=%d spent=%s' % (seen, rr.asked, rr.spent))
        # What the budget does to a request is observed AT THE BOUNDARY: the
        # timeout the socket was actually handed, and whether a retry was
        # attempted at all. Restating the clamp would test nothing. The opener
        # and the sleep are replaced for the length of this arm only.
        class _Seated(object):
            """An opener whose `open` is one function, seated in FORGE_OPENER for
            the length of one arm: the seam every question goes out through, so an
            arm answers one without a socket. Nothing of the real chain runs here,
            which is why the redirect arms further down build a real opener around
            a canned transport instead of seating a function."""

            def __init__(self, fn):
                self.open = fn

        seen_timeouts, slept = [], []

        def fake_open(req, timeout=None):
            seen_timeouts.append(timeout)
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        real_open, real_sleep = FORGE_OPENER[0], time.sleep
        FORGE_OPENER[0] = _Seated(fake_open)
        time.sleep = lambda s: slept.append(s)
        try:
            plain = forge_status(RO, R_PRIV)
            full = list(seen_timeouts), list(slept)
            del seen_timeouts[:]
            del slept[:]
            starved = forge_status(RO, R_PRIV, 0.05)
            tight = list(seen_timeouts), list(slept)
        finally:
            FORGE_OPENER[0], time.sleep = real_open, real_sleep
        arm('ref-an-exhausted-budget-caps-the-request-timeout-and-kills-the-retry',
            plain is None and full == ([REF_TIMEOUT] * REF_ATTEMPTS,
                                       [REF_BACKOFF, REF_BACKOFF * 2])
            and starved is None and tight == ([0.1], []),
            'full=%s tight=%s' % (full, tight))
        # A budget that can pay for one attempt but not for a second plus the
        # backoff must not spend the backoff and must not run past the deadline.
        # 7.6 seconds is the case that does it: a 6 second attempt, a 1.5 second
        # sleep and a second 6 second attempt would be 13.5.
        spent_clock, seen_t, slept_t = [0.0], [], []

        def timed_open(req, timeout=None):
            seen_t.append(timeout)
            spent_clock[0] += REF_TIMEOUT
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        real_open, real_sleep = FORGE_OPENER[0], time.sleep
        FORGE_OPENER[0] = _Seated(timed_open)
        time.sleep = lambda s: (slept_t.append(s),
                                spent_clock.__setitem__(0, spent_clock[0] + s))
        try:
            code = forge_status(RO, R_PRIV, 7.6, clock=lambda: spent_clock[0])
        finally:
            FORGE_OPENER[0], time.sleep = real_open, real_sleep
        arm('ref-a-budget-that-cannot-pay-for-a-retry-does-not-spend-the-backoff',
            code is None and seen_t == [REF_TIMEOUT] and slept_t == []
            and spent_clock[0] <= 7.6,
            'seen=%s slept=%s spent=%s' % (seen_t, slept_t, spent_clock[0]))
        # The backoff can cost far more than it asked for: a descheduled process
        # wakes late, and a suspended one wakes much later. The budget is priced
        # again after the sleep on what the clock actually says, so a retry that
        # was affordable when it was decided on is dropped when it no longer is.
        # Without the second pricing the run would go on to spend another whole
        # request past its deadline.
        slow_clock, seen_s, slept_s = [0.0], [], []

        def slow_open(req, timeout=None):
            seen_s.append(timeout)
            slow_clock[0] += 1.0
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        real_open, real_sleep = FORGE_OPENER[0], time.sleep
        FORGE_OPENER[0] = _Seated(slow_open)
        # the sleep is asked for REF_BACKOFF and takes thirty seconds
        time.sleep = lambda s: (slept_s.append(s),
                                slow_clock.__setitem__(0, slow_clock[0] + 30.0))
        try:
            late = forge_status(RO, R_PRIV, 20.0, clock=lambda: slow_clock[0])
        finally:
            FORGE_OPENER[0], time.sleep = real_open, real_sleep
        arm('ref-a-backoff-that-overran-cancels-the-retry-it-had-earned',
            late is None and slept_s == [REF_BACKOFF] and len(seen_s) == 1,
            'seen=%s slept=%s' % (seen_s, slept_s))
        # THE RETRY PATH ITSELF, at the boundary: how many attempts one reference
        # costs, how the waits between them grow, and that a retry can succeed. A
        # bounded retry nobody counted is one attempt again the next time somebody
        # edits the loop, and that is the shape that read a rate limit as a leak.
        def _patched(opener, call):
            """Run `call` with `opener` as the only way out of this process, and
            with every wait recorded instead of taken. Returns (what `call`
            returned, the timeouts the socket was handed, the waits asked for)."""
            timeouts, waits = [], []

            def wrapped(req, timeout=None):
                timeouts.append(timeout)
                return opener(req)

            real_open, real_sleep = FORGE_OPENER[0], time.sleep
            FORGE_OPENER[0] = _Seated(wrapped)
            time.sleep = waits.append
            try:
                return (call(), timeouts, waits)
            finally:
                FORGE_OPENER[0], time.sleep = real_open, real_sleep

        def _throttled(headers):
            def opener(req):
                raise urllib.error.HTTPError(req.full_url, 429, 'slow down', headers, None)
            return opener

        code429, tries429, waits429 = _patched(
            _throttled({'X-RateLimit-Remaining': '0'}), lambda: forge_status(RO, R_SLOW))
        arm('ref-a-throttle-is-retried-a-bounded-number-of-times-with-a-growing-wait',
            code429 is None and REF_ATTEMPTS >= 3 and len(tries429) == REF_ATTEMPTS
            and waits429 == [REF_BACKOFF, REF_BACKOFF * 2]
            and waits429 == sorted(waits429) and len(set(waits429)) == len(waits429),
            'rc=%s attempts=%d waits=%s' % (code429, len(tries429), waits429))

        def _dead(req):
            raise OSError('connection reset by peer')

        codetx, triestx, waitstx = _patched(_dead, lambda: forge_status(RO, R_SLOW))
        arm('ref-a-transport-error-is-retried-the-same-bounded-number-of-times',
            codetx is None and len(triestx) == REF_ATTEMPTS
            and waitstx == [REF_BACKOFF, REF_BACKOFF * 2],
            'rc=%s attempts=%d waits=%s' % (codetx, len(triestx), waitstx))

        class _Answer(object):
            status = 200

            def __enter__(self):
                return self

            def __exit__(self, *a):
                return False

        healed = [0]

        def _once_then_answered(req):
            healed[0] += 1
            if healed[0] == 1:
                raise urllib.error.HTTPError(req.full_url, 429, 'slow down', {}, None)
            return _Answer()

        codeok, triesok, waitsok = _patched(_once_then_answered,
                                            lambda: forge_status(RO, R_SLOW))
        arm('ref-a-throttle-that-clears-on-the-retry-is-answered-and-clean',
            codeok == 200 and healed[0] == 2 and len(triesok) == 2
            and waitsok == [REF_BACKOFF],
            'rc=%s attempts=%d waits=%s' % (codeok, healed[0], waitsok))
        short, tries_s, waits_s = _patched(_throttled({'Retry-After': '2'}),
                                           lambda: forge_status(RO, R_SLOW))
        arm('ref-a-short-retry-after-is-waited-out-as-the-forge-asked',
            short is None and waits_s == [2.0, 2.0] and len(tries_s) == REF_ATTEMPTS,
            'waits=%s attempts=%d' % (waits_s, len(tries_s)))
        longa, tries_l, waits_l = _patched(
            _throttled({'Retry-After': str(int(REF_RETRY_AFTER_MAX) + 600)}),
            lambda: forge_status(RO, R_SLOW))
        arm('ref-a-retry-after-longer-than-the-cap-stops-the-asking-rather-than-shortening-it',
            longa is None and waits_l == [] and len(tries_l) == 1,
            'waits=%s attempts=%d' % (waits_l, len(tries_l)))
        arm('ref-no-answer-oracles',
            _no_answer(429, {}) and _no_answer(500, {}) and _no_answer(503, {})
            and not _no_answer(200, {}) and not _no_answer(404, {})
            and not _no_answer(410, {}) and not _no_answer(301, {})
            and not _no_answer(403, {}) and _no_answer(403, {'Retry-After': '30'})
            and _no_answer(403, {'X-RateLimit-Remaining': '0'})
            and not _no_answer(403, {'X-RateLimit-Remaining': '42'}))
        arm('ref-retry-wait-oracles',
            _retry_wait({}, 0) == REF_BACKOFF and _retry_wait({}, 1) == REF_BACKOFF * 2
            and _retry_wait({'Retry-After': '2'}, 0) == 2.0
            and _retry_wait({'Retry-After': str(int(REF_RETRY_AFTER_MAX) + 1)}, 0) is None
            and _retry_wait({'Retry-After': 'Wed, 21 Oct 2026 07:28:00 GMT'}, 0)
            == REF_BACKOFF,
            str(_retry_wait({'Retry-After': '2'}, 0)))
        # WHERE the question goes and WHAT it carries, read off the request object:
        # a probe that drifted to another host, or that dropped the credential the
        # budget rides on, is invisible in a status code.
        sent = []

        def _record(req):
            sent.append((req.full_url, req.get_method(), dict(req.header_items())))
            raise urllib.error.HTTPError(req.full_url, 404, 'nope', {}, None)

        anon = _patched(_record, lambda: forge_status(RO, R_PRIV))[0]
        with_token = _patched(_record,
                              lambda: forge_status(RO, R_PRIV, token='tok' + 'en'))[0]
        arm('ref-the-probe-asks-the-api-repository-endpoint-and-carries-a-token-only-'
            'when-there-is-one',
            anon == 404 and with_token == 404 and len(sent) == 2
            and sent[0][1] == 'HEAD'
            and sent[0][0] == 'https' + '://' + FORGE_API_HOST + '/repos/' + RO + '/' + R_PRIV
            and not any(k.lower() == 'authorization' for k in sent[0][2])
            and sent[1][2].get('Authorization') == 'Bearer ' + 'tok' + 'en',
            str([sent[0][0], sent[0][1], sorted(sent[0][2]), sorted(sent[1][2])]))
        del sent[:]
        tok_verdict = _patched(_record,
                               lambda: RefResolver(token='tok' + 'en').verdict(RO, R_PRIV))[0]
        arm('ref-the-resolver-hands-its-token-to-the-default-probe',
            tok_verdict == 'closed' and len(sent) == 1
            and sent[0][2].get('Authorization') == 'Bearer ' + 'tok' + 'en',
            str([sorted(h) for _, _, h in sent]))
        # WHERE A REDIRECT TAKES THE CREDENTIAL. urllib's own redirect handler
        # copies the Authorization header onto a hop to any host that answers, so
        # the three arms below run the SHIPPED handler inside a real opener and
        # answer each hop from a canned table: what they read is the handler's own
        # decision, and the requests that did and did not leave this process.
        tok = 'tok' + 'en'
        api = 'https' + '://' + FORGE_API_HOST
        # A host in the reserved domain that can never resolve, so an arm that
        # somehow does open a socket reaches nothing.
        foreign = 'qz' + 'rkv-mirror' + '.invalid'
        r_old = 'qz' + 'rkv-renamed-from'     # the name a rename left behind: 301
        r_new = 'qz' + 'rkv-renamed-to'       # the name the forge moved it to: 200

        class _Hdrs(dict):
            """Canned response headers, answering a name in whatever case the
            reader spells it the way a live response's do."""

            def __contains__(self, k):
                return dict.__contains__(self, k.lower())

            def __getitem__(self, k):
                return dict.__getitem__(self, k.lower())

            def get(self, k, default=None):
                return dict.get(self, k.lower(), default)

        class _Canned(object):
            """One canned response: the attributes the opener's own chain reads off
            a live one, and a body nobody looks at."""

            def __init__(self, url, code, headers):
                self.url, self.code, self.status, self.msg = url, code, code, 'canned'
                self.hdrs = _Hdrs((k.lower(), v) for k, v in headers.items())

            def info(self):
                return self.hdrs

            def read(self, *a):
                return b''

            def close(self):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *a):
                return False

        class _CannedHost(urllib.request.HTTPSHandler):
            """The transport UNDER the shipped redirect handler: the opener's error
            processor, that handler and the default error handler all run, and this
            answers each hop out of `table` instead of opening a socket. Every
            request it is handed is recorded, so an arm reads which hosts were
            reached and what each hop carried."""

            def __init__(self, table, seen):
                urllib.request.HTTPSHandler.__init__(self)
                self.table, self.seen = table, seen

            def https_open(self, req):
                self.seen.append((req.full_url, req.get_method(),
                                  dict(req.header_items())))
                code, headers = self.table(req.full_url)
                return _Canned(req.full_url, code, headers)

        def _through(table, call):
            """Run `call` with a real opener whose redirect policy is
            ApiHostRedirects and whose only transport is `table`. Returns (what
            `call` gave back, every request the transport was handed)."""
            seen = []
            was = FORGE_OPENER[0]
            FORGE_OPENER[0] = urllib.request.build_opener(_CannedHost(table, seen),
                                                          ApiHostRedirects())
            try:
                return call(), seen
            finally:
                FORGE_OPENER[0] = was

        away = 'https' + '://' + foreign + '/repos/' + RO + '/' + R_PRIV

        def _elsewhere(u):
            """301 off the API host, and a SERVED answer at the host it points at:
            a handler that follows it reads the reference clean off a host it has
            just handed the credential to."""
            return (301, {'Location': away}) if u.startswith(api) else (200, {})

        why_f = []
        code_f, hops_f = _through(_elsewhere, lambda: forge_status(
            RO, R_PRIV, token=tok, note=why_f.append))
        res_f = RefResolver(token=tok)
        verdict_f, hops_r = _through(_elsewhere, lambda: res_f.verdict(RO, R_PRIV))
        (rc_fr, lines_fr), hops_run = _through(_elsewhere, lambda: run(
            ['tree', '--no-allow'] + mine, dict(refenv, GITHUB_TOKEN=tok), repo_noans,
            fetch=None))
        every_hop = hops_f + hops_r + hops_run
        arm('ref-a-redirect-to-another-host-is-not-followed-and-the-credential-stays-here',
            code_f is None and why_f == ['status 301 foreign redirect']
            and verdict_f == 'unqueried'
            and list(res_f.unqueried.values()) == [(RO + '/' + R_PRIV,
                                                    'status 301 foreign redirect')]
            and rc_fr == EXIT_NORUN and norun_head in lines_fr
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                    and ln.endswith(' (status 301 foreign redirect)') for ln in lines_fr)
            # one request per drive, every one of them to the API host and carrying
            # the credential: nothing was sent to the host the Location named, and
            # no second request was built to carry the credential there.
            and len(every_hop) == 3
            and [u for u, _, h in every_hop if h.get('Authorization') == 'Bearer ' + tok]
            == [u for u, _, _ in every_hop]
            and all(u.startswith(api + '/repos/' + RO + '/') for u, _, _ in every_hop)
            and not any(foreign in u for u, _, _ in every_hop),
            'rc=%s code=%s why=%s hops=%s' % (rc_fr, code_f, why_f,
                                              [(u, m) for u, m, _ in every_hop]))

        def _renamed(u):
            """The rename the forge answers for real: 301 at the old name, served at
            the new one, both on the API host."""
            return ((301, {'Location': api + '/repos/' + RO + '/' + r_new})
                    if u.endswith('/' + r_old) else (200, {}))

        res_b = RefResolver(token=tok)
        verdict_b, hops_b = _through(_renamed, lambda: res_b.verdict(RO, r_old))
        arm('ref-a-rename-on-the-api-host-is-followed-and-the-new-answer-is-the-verdict',
            verdict_b == 'public' and not res_b.unqueried
            and [u for u, _, _ in hops_b] == [api + '/repos/' + RO + '/' + r_old,
                                              api + '/repos/' + RO + '/' + r_new]
            and [m for _, m, _ in hops_b] == ['HEAD', 'HEAD']
            and all(h.get('Authorization') == 'Bearer ' + tok for _, _, h in hops_b),
            'verdict=%s hops=%s' % (verdict_b, [(u, m) for u, m, _ in hops_b]))

        def _renamed_gone(u):
            """A 302 on the API host onto a repository a stranger is given nothing
            about: the verdict is the LAST response's, not the redirect's."""
            return ((302, {'Location': api + '/repos/' + RO + '/' + R_GONE})
                    if u.endswith('/' + r_old) else (404, {}))

        hard_c, hops_c = _through(_renamed_gone, lambda: RefScan(
            RefResolver(token=tok), RO, R_SELF).findings(
                FORGE + RO + '/' + r_old + '/issues/1'))
        arm('ref-a-same-host-redirect-that-lands-on-a-not-found-is-the-unopenable-verdict',
            hard_c == [(REF_DEFECT, RO + '/' + r_old)]
            and [u for u, _, _ in hops_c] == [api + '/repos/' + RO + '/' + r_old,
                                              api + '/repos/' + RO + '/' + R_GONE],
            'found=%s hops=%s' % (hard_c, [u for u, _, _ in hops_c]))
        # the deadline: a count alone is not a bound, so an injected clock proves
        # the run stops asking and reports unverified instead of running long
        ticks = [0.0]
        slow = RefResolver(fetch=lambda o, r, *_: 404, deadline=5.0, clock=lambda: ticks[0])
        first = slow.verdict(RO, R_PRIV)
        ticks[0] = 9.0
        arm('ref-probing-stops-at-the-deadline',
            first == 'closed' and slow.verdict(RO, R_GONE) == 'unqueried'
            and slow.asked == 1 and slow.spent
            and slow.verdict(RO, R_PRIV) == 'closed',
            'asked=%d spent=%s' % (slow.asked, slow.spent))
        # A SPENT BUDGET IS READ OFF A RUN, not off the stats object: the marker
        # rides the verdict summary, which a run that stops asking must still
        # print. One more repository than the budget allows, every answer served,
        # and a tracker link for the hard hit that keeps the summary from being
        # the NON-RUN's.
        repo_bulk = os.path.join(tmp, 'repo-bulk')
        os.makedirs(repo_bulk)
        bulk = ['tracked at ' + HTTPS + TRACKER_HOSTS[0] + '/team/ENG/issue/E-3']
        bulk += [FORGE + RO + '/qz' + 'rkv-bulk-%04d/issues/1' % i
                 for i in range(REF_BUDGET + 1)]
        _write_files(repo_bulk, {'bulk.md': ('\n'.join(bulk) + '\n').encode('utf-8')})
        gitk = Git(repo_bulk, env)
        gitk.run(['init', '-q'])
        gitk.run(['symbolic-ref', 'HEAD', 'refs/heads/main'])
        gitk.run(['add', '-A'])
        gitk.run(['commit', '-q', '-m', 'bulk'])
        rc_k, lines_k = run(['tree', '--no-allow'] + mine, refenv, repo_bulk,
                            fetch=lambda o, r, *_: 200)
        arm('ref-a-spent-budget-is-reported-not-hidden',
            rc_k == EXIT_HIT
            and any(ln.startswith('REFERENCE BUDGET SPENT: ') for ln in lines_k)
            and any(ln.startswith('leak_scan tree: FAIL hard=1 ')
                    and ('refs=%d' % REF_BUDGET) in ln and 'refs_budget_spent' in ln
                    for ln in lines_k)
            and [ln for ln in lines_k if ln.startswith('NOT QUERIED ')]
            == ['NOT QUERIED ' + REF_NOANSWER + ': ' + RO + '/qz' + 'rkv-bulk-%04d'
                % REF_BUDGET + ' (budget spent)'],
            'rc=%d %s' % (rc_k, [ln for ln in lines_k
                                 if ln.startswith(('leak_scan tree:', 'NOT QUERIED'))]))
        res = RefResolver(fetch=lambda o, r, *_: {R_PUB: 200, R_PRIV: 404, R_SLOW: 429,
                                                  R_WITHDRAWN: 410}.get(r))
        arm('ref-resolver-oracles',
            res.verdict(RO, R_PUB) == 'public' and res.verdict(RO, R_PRIV) == 'closed'
            and res.verdict(RO, R_WITHDRAWN) == 'closed'
            and res.verdict(RO, R_SLOW) == 'unqueried'
            and res.verdict(RO, 'nothing-known') == 'unqueried' and res.asked == 5
            and res.verdict(RO, R_PUB.upper()) == 'public' and res.asked == 5
            and list(res.unqueried.values()) == [(RO + '/' + R_SLOW, 'status 429'),
                                                 (RO + '/nothing-known', 'no answer')],
            str(list(res.unqueried.values())))
        off = RefScan(RefResolver(offline=True), RO, R_SELF)
        arm('ref-shape-oracles',
            [t for _, t in off.findings(FORGE + RO + '/' + R_PUB + '/tree/main/x.rs')]
            == [RO + '/' + R_PUB]
            and off.findings(FORGE + RO + '/' + R_SELF) == []
            and off.findings('see #12 and issue#12 and a.b/c') == []
            and [t for _, t in off.findings('a-b' + '#12')] == ['a-b' + '#12']
            and [c for c, _ in off.findings(HTTPS + 'sub.' + TRACKER_HOSTS[0] + '/x')]
            == [REF_DEFECT],
            str(off.findings('see #12 and issue#12 and a.b/c')))
        arm('ref-self-slug-oracles',
            self_slug(argparse.Namespace(self_repo=None), {'GITHUB_REPOSITORY': RO + '/'
                                                           + R_SELF}, None) == (RO, R_SELF)
            and self_slug(argparse.Namespace(self_repo=RO + '/' + R_PUB), {}, None)
            == (RO, R_PUB)
            and self_slug(argparse.Namespace(self_repo=None), {}, None) == (None, None))
        # --- attachments: github.com/user-attachments/assets/<uuid> ---------------------
        # Canned answers only, keyed by the UUID the attachment question carries in
        # place of a repository. No arm here reaches the network.
        A_OPEN = 'a1b2c3d4-0000-4000-8000-00000000aaaa'    # 302: a stranger is served it
        A_GONE = 'a1b2c3d4-0000-4000-8000-00000000bbbb'    # 404: missing or closed
        A_SLOW = 'a1b2c3d4-0000-4000-8000-00000000cccc'    # 429: no answer
        A_QUIET = 'a1b2c3d4-0000-4000-8000-00000000dddd'   # the forge says nothing
        ATTACH_ANSWERS = {A_OPEN: 302, A_GONE: 404, A_SLOW: 429, A_QUIET: None}
        a_asked = []

        def a_canned(owner, repo, remaining=None):
            if owner.lower() == ATTACH_OWNER and repo.lower() in ATTACH_ANSWERS:
                a_asked.append(repo.lower())
                return ATTACH_ANSWERS[repo.lower()]
            if owner.lower() == ATTACH_OWNER:
                a_asked.append(owner.lower() + '/' + repo.lower())
                return 404 if repo.lower() in (ATTACH_REPO, 'files') else 302
            return canned(owner, repo, remaining)

        def a_url(uuid, prefix='https://' + FORGE_HOST + '/user-attachments/assets/'):
            return prefix + uuid

        def a_body(text, extra=(), e=None, fetch=a_canned):
            f = os.path.join(tmp, 'attach-body.md')
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(text + '\n')
            del a_asked[:]
            return run(['messages', '--conversation', '--skip-code', '--pr-body-file', f,
                        '--hard', REF_UNVERIFIED, '--no-allow'] + mine + list(extra),
                       e or refenv, repo_ref, fetch=fetch)

        def a_hard(lines):
            return [ln for ln in lines if 'ref-unopenable' in ln and 'by-class' not in ln]

        rc, lines = a_body('walkthrough: ' + a_url(A_OPEN))
        arm('ref-an-attachment-a-stranger-can-open-is-clean',
            rc == EXIT_OK and not a_hard(lines) and a_asked == [A_OPEN],
            'rc=%d asked=%s %s' % (rc, a_asked, lines[-3:]))
        rc, lines = a_body('walkthrough: ' + a_url(A_OPEN) + '?raw=1 and again '
                           + a_url(A_OPEN.upper()) + '.')
        arm('ref-an-attachment-with-a-query-or-in-upper-case-is-the-same-attachment',
            rc == EXIT_OK and a_asked == [A_OPEN], 'rc=%d asked=%s' % (rc, a_asked))
        rc, lines = a_body('walkthrough: ' + a_url(A_GONE))
        arm('ref-an-attachment-that-answers-404-still-fails',
            rc == EXIT_HIT and len(a_hard(lines)) == 1 and a_asked == [A_GONE],
            'rc=%d asked=%s %s' % (rc, a_asked, lines[-3:]))
        rc, lines = a_body('see ' + FORGE + RO + '/' + R_PRIV + '/issues/945')
        arm('ref-an-ordinary-private-repository-still-fails-beside-the-attachment-rule',
            rc == EXIT_HIT and len(a_hard(lines)) == 1, 'rc=%d %s' % (rc, lines[-3:]))
        rc, lines = a_body('walkthrough: ' + a_url(A_SLOW))
        arm('ref-a-throttled-attachment-is-a-non-run-and-not-a-finding',
            rc == EXIT_NORUN and not a_hard(lines)
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                    and ln.endswith(' (status 429)') for ln in lines),
            'rc=%d %s' % (rc, lines[-4:]))
        rc, lines = a_body('walkthrough: ' + a_url(A_QUIET))
        arm('ref-an-attachment-the-forge-never-answered-about-is-a-non-run',
            rc == EXIT_NORUN and not a_hard(lines)
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ') for ln in lines),
            'rc=%d %s' % (rc, lines[-4:]))
        rc, lines = a_body('walkthrough: ' + a_url(A_OPEN), ['--offline'])
        arm('ref-offline-asks-nothing-about-an-attachment-and-reports-it-unverified',
            rc == EXIT_HIT and not a_asked
            and any(REF_UNVERIFIED in ln for ln in lines),
            'rc=%d asked=%s %s' % (rc, a_asked, lines[-4:]))
        # Every other spelling under that path stays the repository reference it
        # was, asked of the API as user-attachments/assets and answered 404.
        others = [
            a_url(A_OPEN, 'http://' + FORGE_HOST + '/user-attachments/assets/'),
            a_url(A_OPEN, 'https://www.' + FORGE_HOST + '/user-attachments/assets/'),
            a_url(A_OPEN, 'https://' + FORGE_HOST + '/User-Attachments/assets/'),
            a_url('a1b2c3d4-0000-4000-8000-00000000'),
            a_url(A_OPEN) + '/extra',
            a_url(A_OPEN) + '.png',
            'https://' + FORGE_HOST + '/user-attachments/files/1/' + A_OPEN,
            'https://' + FORGE_HOST + '/user-attachments/assets',
        ]
        other_bad = []
        for o in others:
            rc, lines = a_body('see ' + o)
            if (rc != EXIT_HIT or len(a_hard(lines)) != 1 or len(a_asked) != 1
                    or not a_asked[0].startswith(ATTACH_OWNER + '/')):
                other_bad.append((o, rc, a_asked))
        arm('ref-any-other-user-attachments-path-gains-no-exemption', not other_bad,
            str(other_bad))
        # The shipped probe, driven through a canned transport seated under the
        # real no-redirect opener: method, URL, headers, and the hop not taken.
        a_seen = []
        s3 = 'https://' + 'github-production-user-asset-6210df.s3.amazonaws.com' + '/1/2-asset.mp4'

        def a_table(u):
            if u.endswith(A_OPEN):
                return (302, {'Location': s3})
            if u.endswith(A_GONE):
                return (404, {})
            if u.endswith(A_SLOW):
                return (429, {})
            return (302, {})

        class _AttachHost(urllib.request.HTTPSHandler):
            def https_open(self, req):
                a_seen.append((req.full_url, req.get_method(), dict(req.header_items())))
                code, headers = a_table(req.full_url)
                if 'storage-' in req.full_url:
                    return _Canned(req.full_url, 206, {'Content-Type': 'video/mp4'})
                return _Canned(req.full_url, code, headers)

        def a_through(call):
            del a_seen[:]
            was, was_env = ATTACH_OPENER[0], os.environ.get('GITHUB_TOKEN')
            was_sleep = time.sleep
            ATTACH_OPENER[0] = urllib.request.build_opener(_AttachHost(), NoRedirects())
            os.environ['GITHUB_TOKEN'] = tok
            time.sleep = lambda s: None
            try:
                return call()
            finally:
                ATTACH_OPENER[0] = was
                time.sleep = was_sleep
                if was_env is None:
                    os.environ.pop('GITHUB_TOKEN', None)
                else:
                    os.environ['GITHUB_TOKEN'] = was_env

        a_codes = a_through(lambda: [attachment_status(A_OPEN), attachment_status(A_GONE),
                                     attachment_status(A_OPEN[:-1] + 'e')])
        a_reqs = list(a_seen)
        arm('ref-the-attachment-probe-is-an-anonymous-get-that-follows-no-redirect',
            a_codes == [302, 404, None]
            and len(a_reqs) == 3
            and all(mth == 'GET' for _, mth, _ in a_reqs)
            and all(u.startswith('https://' + FORGE_HOST + '/user-attachments/assets/')
                    for u, _, _ in a_reqs)
            and not any(k.lower() == 'authorization' for _, _, h in a_reqs for k in h)
            and not any('github-production-user-asset-6210df.s3.amazonaws.com' in u for u, _, _ in a_reqs),
            'codes=%s reqs=%s' % (a_codes, [(u, mth, sorted(h)) for u, mth, h in a_reqs]))
        # A whole body scan through the default probes, with a token in the
        # environment: the attachment question carries none of it.
        a_body_file = os.path.join(tmp, 'attach-live-body.md')
        with open(a_body_file, 'w', encoding='utf-8') as fh:
            fh.write('walkthrough: ' + a_url(A_OPEN) + '\n')
        (rc, lines) = a_through(lambda: run(
            ['messages', '--conversation', '--skip-code', '--pr-body-file', a_body_file,
             '--hard', REF_UNVERIFIED, '--no-allow'] + mine,
            dict(refenv, GITHUB_TOKEN=tok), repo_ref, fetch=None))
        arm('ref-a-body-scan-asks-about-an-attachment-with-no-credential',
            rc == EXIT_OK and len(a_seen) == 1
            and not any(k.lower() == 'authorization' for _, _, h in a_seen for k in h),
            'rc=%d reqs=%s' % (rc, [(u, mth, sorted(h)) for u, mth, h in a_seen]))
        rc_slow = a_through(lambda: attachment_status(A_SLOW))
        slow_seen = len(a_seen)
        rc_noloc = a_through(lambda: attachment_status(A_OPEN[:-1] + 'e'))
        arm('ref-a-302-with-no-location-is-no-answer-and-a-throttle-is-retried-bounded',
            rc_slow is None and slow_seen == REF_ATTEMPTS
            and rc_noloc is None and len(a_seen) == 1,
            'slow=%s seen=%d' % (rc_slow, len(a_seen)))

        # WHERE A 302 POINTS. Only an absolute https Location on the storage host
        # GitHub serves attachments from is the served verdict. Anything else a
        # 302 can name is unchecked: no answer, never clean.
        A_ELSE = 'a1b2c3d4-0000-4000-8000-00000000eeee'
        store = 'https://' + 'github-production-user-asset-6210df.s3.amazonaws.com'
        redirects = [
            ('a-sign-in-page', {'Location': 'https://' + FORGE_HOST + '/login?return_to=x'}),
            ('a-relative-location', {'Location': '/login'}),
            ('an-http-location', {'Location': 'http://' + 'github-production-user-asset-6210df.s3.amazonaws.com' + '/1/2-asset.mp4'}),
            ('another-host', {'Location': 'https://' + 'storage-' + 'stand' + '.invalid/a'}),
            ('a-suffixed-lookalike', {'Location': store + '.evil.example/a'}),
            ('a-prefixed-lookalike', {'Location': 'https://evil-' + 'github-production-user-asset-6210df.s3.amazonaws.com' + '/a'}),
            ('userinfo', {'Location': 'https://' + 'github-production-user-asset-6210df.s3.amazonaws.com' + '@evil.example/a'}),
            ('an-unexpected-port', {'Location': store + ':8443/a'}),
            ('a-malformed-location', {'Location': 'https://[' + 'github-production-user-asset-6210df.s3.amazonaws.com' + '/a'}),
            ('a-uri-header-and-no-location', {'URI': s3}),
        ]
        redirect_table = {}

        class _RedirectHost(_AttachHost):
            def https_open(self, req):
                a_seen.append((req.full_url, req.get_method(), dict(req.header_items())))
                if req.full_url in redirect_table:
                    return _Canned(req.full_url, 302, redirect_table[req.full_url])
                return _Canned(req.full_url, 206, {'Content-Type': 'video/mp4'})

        def r_through(call):
            del a_seen[:]
            was, was_sleep = ATTACH_OPENER[0], time.sleep
            ATTACH_OPENER[0] = urllib.request.build_opener(_RedirectHost(), NoRedirects())
            time.sleep = lambda s: None
            try:
                return call()
            finally:
                ATTACH_OPENER[0], time.sleep = was, was_sleep

        bad_redirects = []
        for i, (label, headers) in enumerate(redirects):
            uid = A_ELSE[:-1] + '%x' % i
            url = 'https://' + FORGE_HOST + '/' + ATTACH_OWNER + '/' + ATTACH_REPO + '/' + uid
            redirect_table[url] = headers
            f = os.path.join(tmp, 'attach-redirect-body.md')
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write('walkthrough: ' + url + '\n')
            try:
                code = r_through(lambda: attachment_status(uid))
                rc, lines = r_through(lambda: run(
                    ['messages', '--conversation', '--skip-code', '--pr-body-file', f,
                     '--hard', REF_UNVERIFIED, '--no-allow'] + mine,
                    refenv, repo_ref, fetch=None))
            except Exception as e:
                code, rc, lines = 'crash ' + type(e).__name__, None, []
            if not (code is None and rc == EXIT_NORUN
                    and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                            for ln in lines)):
                bad_redirects.append((label, code, rc))
        arm('ref-an-attachment-302-that-does-not-name-the-storage-host-is-unchecked',
            not bad_redirects, str(bad_redirects))
        ok_ports = []
        for loc in (store + ':443/a', 'HTTPS://' + 'github-production-user-asset-6210df.s3.amazonaws.com'.upper() + '/a'):
            uid = A_ELSE[:-1] + 'f'
            redirect_table['https://' + FORGE_HOST + '/' + ATTACH_OWNER + '/' + ATTACH_REPO
                           + '/' + uid] = {'Location': loc}
            ok_ports.append(r_through(lambda: attachment_status(uid)))
        arm('ref-an-attachment-302-to-the-storage-host-is-served-with-default-port-or-case',
            ok_ports == [302, 302] and a_through(lambda: attachment_status(A_OPEN)) == 302,
            str(ok_ports))
        # ONE CACHE, TWO KINDS OF REFERENCE. A served attachment must not clear
        # the repository reference github.com/user-attachments/<same uuid>, in
        # either order.
        # Driven through the default probes: the attachment opener answers the
        # attachment, the API opener answers 404 for the repository.
        def c_through(call):
            was_a, was_f = ATTACH_OPENER[0], FORGE_OPENER[0]
            api_seen = []
            ATTACH_OPENER[0] = urllib.request.build_opener(_AttachHost(), NoRedirects())
            FORGE_OPENER[0] = urllib.request.build_opener(
                _CannedHost(lambda u: (404, {}), api_seen), ApiHostRedirects())
            try:
                return call(), api_seen
            finally:
                ATTACH_OPENER[0], FORGE_OPENER[0] = was_a, was_f

        cache_bad = []
        for order in ('attachment-first', 'repository-first'):
            att = a_url(A_OPEN)
            repo_ref_url = 'https://' + FORGE_HOST + '/' + ATTACH_OWNER + '/' + A_OPEN
            text = (att + ' then ' + repo_ref_url if order == 'attachment-first'
                    else repo_ref_url + ' then ' + att)
            f = os.path.join(tmp, 'attach-cache-body.md')
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(text + '\n')
            (rc, lines), api_seen = c_through(lambda: run(
                ['messages', '--conversation', '--skip-code', '--pr-body-file', f,
                 '--hard', REF_UNVERIFIED, '--no-allow'] + mine,
                refenv, repo_ref, fetch=None))
            if not (rc == EXIT_HIT and len(a_hard(lines)) == 1):
                cache_bad.append((order, rc, len(a_hard(lines)), len(api_seen)))
        arm('ref-a-served-attachment-does-not-clear-a-repository-named-by-the-same-uuid',
            not cache_bad, str(cache_bad))

        # THE SHIPPED OPENER'S OWN REDIRECT POLICY. The arms above seat
        # NoRedirects themselves, so this one keeps whatever redirect handler
        # ATTACH_OPENER was built with and swaps only the transport under it.
        def s_through(call):
            del a_seen[:]
            was = ATTACH_OPENER[0]
            keep = [h for h in was.handlers
                    if not isinstance(h, urllib.request.HTTPSHandler)]
            ATTACH_OPENER[0] = urllib.request.build_opener(_AttachHost(), *keep)
            try:
                return call()
            finally:
                ATTACH_OPENER[0] = was

        s_code = s_through(lambda: attachment_status(A_OPEN))
        s_seen = list(a_seen)
        arm('ref-the-shipped-attachment-opener-follows-no-redirect',
            s_code == 302 and len(s_seen) == 1
            and not any('github-production-user-asset-6210df.s3.amazonaws.com' in u for u, _, _ in s_seen),
            'code=%s reqs=%s' % (s_code, [u for u, _, _ in s_seen]))

        # The attachment probe's error arms, through a function seated in
        # ATTACH_OPENER: transport errors, timeouts, and the deadline around a retry.
        def a_seat(fn, call):
            timeouts, waits = [], []

            def wrapped(req, timeout=None):
                timeouts.append(timeout)
                return fn(req)

            was, was_sleep = ATTACH_OPENER[0], time.sleep
            ATTACH_OPENER[0] = _Seated(wrapped)
            time.sleep = waits.append
            try:
                got = call()
            finally:
                ATTACH_OPENER[0], time.sleep = was, was_sleep
            return got, timeouts, waits

        def a_raise(exc):
            def fn(req):
                raise exc
            return fn

        down, down_t, down_w = a_seat(a_raise(urllib.error.URLError('down')),
                                      lambda: attachment_status(A_OPEN))
        quiet, quiet_t, quiet_w = a_seat(a_raise(TimeoutError('quiet')),
                                         lambda: attachment_status(A_OPEN))
        arm('ref-an-attachment-transport-error-or-timeout-is-retried-bounded-then-no-answer',
            down is None and quiet is None
            and len(down_t) == REF_ATTEMPTS and len(quiet_t) == REF_ATTEMPTS
            and down_w == [REF_BACKOFF, REF_BACKOFF * 2]
            and quiet_w == [REF_BACKOFF, REF_BACKOFF * 2],
            'down=%s %s %s quiet=%s %s %s' % (down, down_t, down_w, quiet, quiet_t, quiet_w))

        def a_busy(req):
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        busy, busy_t, busy_w = a_seat(a_busy, lambda: attachment_status(A_OPEN))
        starved, starved_t, starved_w = a_seat(a_busy, lambda: attachment_status(A_OPEN, 0.05))
        arm('ref-an-attachment-deadline-caps-the-request-timeout-and-stops-the-retry',
            busy is None and len(busy_t) == REF_ATTEMPTS
            and starved is None and len(starved_t) == 1 and not starved_w
            and starved_t == [0.1],
            'busy=%s %s %s starved=%s %s %s' % (busy, busy_t, busy_w,
                                                starved, starved_t, starved_w))
        # Clock driven: each attempt costs the full request timeout on a fake
        # clock, so a budget of 7.6 s pays for one attempt and not for the
        # backoff plus a second one.
        a_clock, a_seen_t, a_slept = [0.0], [], []

        def a_timed(req, timeout=None):
            a_seen_t.append(timeout)
            a_clock[0] += REF_TIMEOUT
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        was, was_sleep = ATTACH_OPENER[0], time.sleep
        ATTACH_OPENER[0] = _Seated(a_timed)
        time.sleep = lambda s: (a_slept.append(s),
                                a_clock.__setitem__(0, a_clock[0] + s))
        try:
            a_short = attachment_status(A_OPEN, 7.6, clock=lambda: a_clock[0])
        finally:
            ATTACH_OPENER[0], time.sleep = was, was_sleep
        arm('ref-an-attachment-budget-that-cannot-pay-for-a-retry-spends-no-backoff',
            a_short is None and a_seen_t == [REF_TIMEOUT] and a_slept == []
            and a_clock[0] <= 7.6,
            'code=%s seen=%s slept=%s spent=%s' % (a_short, a_seen_t, a_slept, a_clock[0]))
        # A backoff that overruns its wait: priced again after the sleep, the
        # retry it had earned is dropped.
        a_late, a_seen_l, a_slept_l = [0.0], [], []

        def a_slow(req, timeout=None):
            a_seen_l.append(timeout)
            a_late[0] += 1.0
            raise urllib.error.HTTPError(req.full_url, 503, 'busy', {}, None)

        ATTACH_OPENER[0] = _Seated(a_slow)
        time.sleep = lambda s: (a_slept_l.append(s),
                                a_late.__setitem__(0, a_late[0] + 30.0))
        try:
            a_over = attachment_status(A_OPEN, 20.0, clock=lambda: a_late[0])
        finally:
            ATTACH_OPENER[0], time.sleep = was, was_sleep
        arm('ref-an-attachment-backoff-that-overran-cancels-the-retry-it-had-earned',
            a_over is None and a_slept_l == [REF_BACKOFF] and len(a_seen_l) == 1,
            'code=%s seen=%s slept=%s' % (a_over, a_seen_l, a_slept_l))
        # And the run's own verdict on an attachment nobody could reach.
        res_down = RefResolver()
        v_down = a_seat(a_raise(urllib.error.URLError('down')),
                        lambda: res_down.attachment_verdict(A_OPEN))[0]
        (rc_down, lines_down) = a_seat(
            a_raise(TimeoutError('quiet')),
            lambda: a_body('walkthrough: ' + a_url(A_OPEN), fetch=None))[0]
        arm('ref-an-attachment-nobody-could-reach-is-unqueried-and-a-non-run',
            v_down == 'unqueried'
            and list(res_down.unqueried.values()) == [
                (ATTACH_OWNER + '/' + ATTACH_REPO + '/' + A_OPEN, 'transport URLError')]
            and rc_down == EXIT_NORUN
            and any(ln.startswith('NOT QUERIED ' + REF_NOANSWER + ': ')
                    and ln.endswith(' (transport TimeoutError)') for ln in lines_down),
            'verdict=%s %s rc=%s %s' % (v_down, list(res_down.unqueried.values()), rc_down,
                                       [ln for ln in lines_down if 'QUERIED' in ln]))

        # --- contract 9: the guard's own files scan clean; the control does not ----------
        guard_root = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(argv0)),
                                                   '..', '..'))
        own = [p for p in sorted(GUARD_FILES) if os.path.isfile(os.path.join(guard_root, p))]
        hooks_dir = os.path.join(guard_root, 'tools', 'hooks')
        if os.path.isdir(hooks_dir):
            own += ['tools/hooks/' + f for f in sorted(os.listdir(hooks_dir))
                    if os.path.isfile(os.path.join(hooks_dir, f))]
        if not own:
            own_root = os.path.dirname(os.path.abspath(argv0))
            own = [os.path.basename(argv0)]
        else:
            own_root = guard_root
        with open(os.path.join(tmp, 'own'), 'w') as fh:
            fh.write('\n'.join(own) + '\n')
        lines = []
        rc = main_inner(['tree', '--files-from', os.path.join(tmp, 'own'), '--no-allow',
                         '--hard', 'style-dash', '--hard', 'overlay-word'], own_root, penv,
                        lines.append, argv0, root_override=own_root, fetch=canned)
        own_hits = [ln for ln in lines if ln.startswith('HIT')]
        arm('self-scan-clean', rc == EXIT_OK and not own_hits,
            'rc=%d files=%s hits=%s' % (rc, own, own_hits[:5]))
        ctrl_dir = os.path.join(tmp, 'ctrl')
        os.makedirs(ctrl_dir)
        with open(os.path.abspath(argv0), 'rb') as fh:
            src = fh.read()
        with open(os.path.join(ctrl_dir, 'joined.py'), 'wb') as fh:
            fh.write(src + b'\n# ' + '\n# '.join(c.sample for c in build_classes()).encode(
                'utf-8') + b'\n')
        with open(os.path.join(tmp, 'ctrl-list'), 'w') as fh:
            fh.write('joined.py\n')
        lines = []
        rc = main_inner(['tree', '--files-from', os.path.join(tmp, 'ctrl-list'), '--no-allow'],
                        ctrl_dir, penv, lines.append, argv0, root_override=ctrl_dir,
                        fetch=canned)
        arm('self-scan-control-hits', rc == EXIT_HIT and sum(
            1 for ln in lines if ln.startswith('HIT')) >= CLASS_FLOOR - 2)
        # --- contract 10 and 11 -------------------------------------------------------------
        classes = build_classes()
        arm('class-floor', len(classes) >= CLASS_FLOOR, str(len(classes)))
        arm('list-classes-runs', run(['--list-classes'])[0] == EXIT_OK)
        arm('list-lan-values-runs', run(['--list-lan-values'])[0] == EXIT_OK)
        standins = {PW, SU, SH, SH.replace('-', ''), PERSON.lower(), PLAIN_USER}
        arm('standins-disjoint-from-vocabularies',
            not (standins & (PH_USER | PH_HOST | ROLE_LOCAL))
            and not any(s.startswith(('example', 'your', 'my', 'robot-', 'box-', 'mac-'))
                        for s in standins))
        arm('word-expansion-shapes', all(
            re.compile(_expand_word(PW)[0], re.I).search(s) for s in (
                PW, PW[:6] + '-' + PW[6:], PW[:6] + '_' + PW[6:], PW.upper(), PW[:6] + ' '
                + PW[6:])) and not re.compile(_expand_word(PW)[0], re.I).search('x' + PW))
        arm('word-expansion-address', _expand_word(_addr(10, 1, 1, 1))[0].startswith(NB_L))
        arm('network-definition-rule', _network_definition('x/24 y', 1, _addr(10, 1, 2, 0))
            and not _network_definition('x/24 y', 1, _addr(10, 1, 2, 3))
            and not _network_definition('x/32', 1, _addr(10, 1, 2, 3)))
        arm('glob-rules', glob_to_rx('docs/**/*.md').match('docs/a/b/c.md') is not None
            and glob_to_rx('docs/*.md').match('docs/a/b.md') is None
            and glob_to_rx('**/x.txt').match('x.txt') is not None)
    arm('arm-count-pin', arms[0] == EXPECTED_ARMS, 'arms=%d expected=%d' % (arms[0],
                                                                           EXPECTED_ARMS))
    for f in failures:
        out('SELF-TEST FAILED: ' + f)
    if failures:
        return EXIT_NORUN
    out('leak_scan --self-test: OK (classes=%d arms=%d surfaces=%d)' % (
        len(build_classes()), arms[0], len(surfaces)))
    return EXIT_OK


# ---------------------------------------------------------------------------
# Entry.
# ---------------------------------------------------------------------------
def main_inner(argv, cwd, env, raw_out, argv0, neuter=None, root_override=None, fetch=None):
    def out(line):
        raw_out(safe_line(line))

    try:
        args = parse_args(argv)
        if args.self_test:
            return self_test(out, env, argv0)
        if args.list_classes:
            list_classes(out)
            return EXIT_OK
        root = root_override or find_root(cwd, env)
        if args.list_lan_values:
            list_lan_values(root, env, out)
            return EXIT_OK
        return run_mode(args, root, env, out, neuter=neuter, home=env.get('HOME'), fetch=fetch)
    except Usage as e:
        out('leak_scan: usage error: %s' % e)
        return EXIT_USAGE
    except NoRun as e:
        out('leak_scan: NO RUN: %s' % e)
        return EXIT_NORUN
    except Exception as e:  # never a traceback: it could carry a private match
        out('leak_scan: internal error (%s)' % type(e).__name__)
        if env.get('LEAK_SCAN_DEBUG'):
            import traceback
            traceback.print_exc()
        return EXIT_NORUN


def main():
    def out(line):
        sys.stdout.buffer.write(line.encode('utf-8', 'replace') + b'\n')
        sys.stdout.buffer.flush()
    return main_inner(sys.argv[1:], os.getcwd(), dict(os.environ), out, sys.argv[0])


if __name__ == '__main__':
    sys.exit(main())
