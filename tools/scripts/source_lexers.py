import re
from bisect import bisect_right

RUST_PART = re.compile(r'''//[^\n]*|/\*|(?:[bc]?r)(?P<hash>\#*)"|(?:[bc])?"|b?'(?:\\(?:u\{[\da-fA-F_]+\}|x[\da-fA-F]{2}|[^\n])|[^'\\\n])'|r\#(?=[^\W\d])|\w+|[^\s]''')
RUST_EDGE = re.compile(r"/\*|\*/")
RUST_STRING_END = re.compile(r'(?:\\[\s\S]|[^"\\])*"')
SHELL_WORD = re.compile(r"[A-Za-z_][A-Za-z_0-9]*")
SHELL_WORD_END = " \t\r\n;|&()<>"
SHELL_REDIRECT = re.compile(r"&>>?|[0-9]*(?:<<<|<>|<&|>>|>&|>\||>|<(?!<))")
PARAMETER_PATTERN = re.compile(r"(?:[A-Za-z_][A-Za-z_0-9]*(?:\[[^\n\]]*\])?|[0-9]+|[?*@!#$-])[#%/]")
HEREDOC_WORD = re.compile(r"""(?:'[^']*'|"(?:\\.|[^"\\])*"|\\[^\n]|[^\s'"`\\|&;()< >])+""")
TOML_PART = re.compile(r"#[^\n]*|" + "|".join(map(re.escape, (chr(39) * 3, chr(34) * 3, chr(39), chr(34)))))


def rust_lex(source):
    cursor = 0
    while match := RUST_PART.search(source, cursor):
        token = match[0]
        start, cursor = match.span()
        if token.startswith("//"):
            yield "comment", token, start
        elif token == "/*":
            depth = 1
            while depth:
                edge = RUST_EDGE.search(source, cursor)
                if edge is None:
                    cursor = len(source)
                    break
                depth += 1 if edge[0] == "/*" else -1
                cursor = edge.end()
            yield "comment", source[start:cursor], start
        elif match["hash"] is not None:
            end = '"' + match["hash"]
            close = source.find(end, cursor)
            cursor = len(source) if close < 0 else close + len(end)
            yield "literal", source[start:cursor], start
        elif token.endswith('"'):
            close = RUST_STRING_END.match(source, cursor)
            cursor = len(source) if close is None else close.end()
            yield "literal", source[start:cursor], start
        elif token.endswith("'") and len(token) >= 3:
            yield "literal", token, start
        elif token != "r#":
            yield "token", token, start


class ShellLexer:
    def __init__(self, source, *, capture=False):
        self.source = source
        self.cursor = 0
        self.limit = len(source)
        self.capture = capture
        self.comments = []
        self.continuations = []
        self.commands = []
        self.substitutions = []
        self.redirections = []
        self.heredocs = []

    def quoted(self, end, *, interpolate=False, escape=False):
        while self.cursor < self.limit:
            pos = self.cursor
            char = self.source[pos]
            self.cursor += 1
            if char == end:
                return
            if char == "\\" and escape:
                if end == '"' and self.source[self.cursor:self.cursor + 1] == "\n":
                    self.continuations.append((pos, self.cursor + 1))
                self.cursor += 1
            elif interpolate:
                self.expansion(pos, in_double_quotes=end == '"')

    def expansion(self, pos, *, in_double_quotes=False):
        source = self.source
        if source.startswith("$((", pos):
            self.cursor = pos + 3
            self.shell(")", arithmetic=True)
            if source[self.cursor:self.cursor + 1] == ")":
                self.cursor += 1
        elif source.startswith("$(", pos):
            self.cursor = pos + 2
            self.shell(")", capture=self.capture)
            if self.capture:
                self.substitutions.append((pos, self.cursor))
        elif source.startswith("${", pos):
            self.cursor = pos + 2
            self.parameter(in_double_quotes=in_double_quotes)
        elif source[pos] == "`":
            self.shell("`", capture=self.capture)
            if self.capture:
                self.substitutions.append((pos, self.cursor))
        else:
            return False
        return True

    def parameter(self, *, in_double_quotes):
        source = self.source
        single_quotes = not in_double_quotes or PARAMETER_PATTERN.match(source, self.cursor, self.limit)
        while self.cursor < self.limit:
            pos = self.cursor
            char = source[pos]
            self.cursor += 1
            if char == "}":
                return
            if char == "\\":
                self.cursor += 1
            elif single_quotes and source.startswith("$'", pos):
                self.cursor += 1
                self.quoted("'", escape=True)
            elif single_quotes and char == "'":
                self.quoted("'")
            elif char == '"':
                self.quoted('"', interpolate=True, escape=True)
            else:
                self.expansion(pos, in_double_quotes=in_double_quotes)

    def redirect(self, match):
        source = self.source
        start = match.end()
        while start < self.limit and source[start] in " \t":
            start += 1
        if start == self.limit or source[start] in SHELL_WORD_END + "#":
            return False
        self.cursor = start
        while self.cursor < self.limit:
            pos = self.cursor
            char = source[pos]
            if char in SHELL_WORD_END:
                break
            self.cursor += 1
            if char == "\\":
                self.cursor += 1
            elif source.startswith("$'", pos):
                self.cursor += 1
                self.quoted("'", escape=True)
            elif char == "'":
                self.quoted("'")
            elif char == '"':
                self.quoted('"', interpolate=True, escape=True)
            else:
                self.expansion(pos)
        self.redirections.append((match.start(), self.cursor))
        return True

    def heredoc(self, pending):
        source = self.source
        for delimiter, quoted, tabs in pending:
            start = self.cursor
            end = self.limit
            while self.cursor < self.limit:
                nl = source.find("\n", self.cursor, self.limit)
                if nl == -1:
                    nl = self.limit
                line = source[self.cursor:nl]
                stop = self.cursor
                self.cursor = min(nl + 1, self.limit)
                if (line.lstrip("\t") if tabs else line) == delimiter:
                    end = stop
                    break
            if not quoted:
                resume, limit = self.cursor, self.limit
                self.cursor, self.limit = start, end
                self.quoted(None, interpolate=True, escape=True)
                self.cursor, self.limit = resume, limit
        pending.clear()

    def shell(self, close=None, *, arithmetic=False, capture=False):
        source = self.source
        root, start = self.cursor == 0, self.cursor
        boundary, command = True, True
        pending, cases = [], []

        def split(end):
            nonlocal start
            if capture and start < end:
                self.commands.append((start, end))
            start = self.cursor

        while self.cursor < self.limit:
            pos = self.cursor
            char = source[pos]
            self.cursor += 1
            if char == close and not (char == ")" and cases and cases[-1] == "pattern"):
                split(pos)
                return
            if char == "#" and boundary and not arithmetic:
                nl = source.find("\n", pos, self.limit)
                self.cursor = self.limit if nl < 0 else nl
                self.comments.append((pos, self.cursor))
                continue
            if char in " \t\r\n":
                boundary = True
                if char == "\n":
                    command = True
                    split(pos)
                    self.heredoc(pending)
                    start = self.cursor
                continue
            if char == "\\":
                if source[self.cursor:self.cursor + 1] != "\n":
                    boundary = command = False
                else:
                    self.continuations.append((pos, self.cursor + 1))
                self.cursor += 1
                continue
            if source.startswith("$'", pos):
                self.cursor += 1
                self.quoted("'", escape=True)
            elif char == "'":
                self.quoted("'")
            elif char == '"':
                self.quoted('"', interpolate=True, escape=True)
            elif self.expansion(pos):
                pass
            elif capture and not arithmetic and (boundary or char in "<>") and (
                redirect := SHELL_REDIRECT.match(source, pos, self.limit)
            ) and self.redirect(redirect):
                boundary = True
                continue
            elif source.startswith("<<", pos) and not arithmetic and not source.startswith("<<<", pos) and source[pos - 1:pos] != "<":
                self.cursor += 1
                tabs = source[self.cursor:self.cursor + 1] == "-"
                self.cursor += tabs
                while self.cursor < self.limit and source[self.cursor] in " \t":
                    self.cursor += 1
                if word := HEREDOC_WORD.match(source, self.cursor, self.limit):
                    raw = word[0]
                    delimiter = re.sub(r"""'([^']*)'|"((?:\\.|[^"\\])*)"|\\(.)""",
                                       lambda part: next(x for x in part.groups() if x is not None), raw)
                    pending.append((delimiter, raw != delimiter, tabs))
                    if root:
                        self.heredocs.append((delimiter, tabs))
                    self.cursor = word.end()
                    split(pos)
            elif char == "(":
                if not cases or cases[-1] != "pattern":
                    group_arithmetic = arithmetic or source.startswith("((", pos)
                    split(pos)
                    self.shell(")", arithmetic=group_arithmetic, capture=capture and not group_arithmetic)
                    start = self.cursor
                boundary = command = True
                continue
            elif char == ")" and cases and cases[-1] == "pattern":
                cases[-1] = "body"
                split(pos)
                boundary = command = True
                continue
            elif char in ";|&<>":
                if char == ";" and cases and cases[-1] == "body" and source[self.cursor:self.cursor + 1] in (";", "&"):
                    self.cursor += 1
                    if source[self.cursor:self.cursor + 1] == "&":
                        self.cursor += 1
                    cases[-1] = "pattern"
                split(pos)
                boundary = True
                command = char in ";|&"
                continue
            elif boundary and command and char in "{!" and (
                self.cursor == self.limit or source[self.cursor] in SHELL_WORD_END
            ):
                continue
            elif boundary and (word := SHELL_WORD.match(source, pos, self.limit)):
                stop = word.end()
                if stop == self.limit or source[stop] in SHELL_WORD_END:
                    if command and word[0] == "case":
                        cases.append("subject")
                    elif cases and cases[-1] == "subject" and word[0] == "in":
                        cases[-1] = "pattern"
                    elif cases and word[0] == "esac" and (command or cases[-1] == "pattern"):
                        cases.pop()
                    elif command and word[0] in ("then", "do", "else", "elif", "if", "while", "until", "time"):
                        self.cursor = stop
                        continue
                self.cursor = stop
            boundary = command = False
        split(self.limit)


def shell_comments(source):
    lexer = ShellLexer(source)
    lexer.shell()
    return sorted(lexer.comments)


def toml_comments(source):
    cursor = 0
    while match := TOML_PART.search(source, cursor):
        token = match[0]
        cursor = match.end()
        if token.startswith("#"):
            yield match.span()
        elif token.startswith("'"):
            close = source.find(token, cursor)
            cursor = len(source) if close < 0 else close + len(token)
            while len(token) == 3 and source[cursor:cursor + 1] == "'":
                cursor += 1
        else:
            stop = re.compile(r'\\[\s\S]|' + token)
            for end in stop.finditer(source, cursor):
                if end[0] == token:
                    cursor = end.end()
                    break
            else:
                cursor = len(source)
            while len(token) == 3 and source[cursor:cursor + 1] == '"':
                cursor += 1


def yaml_comments(source):
    quote, block, cursor = None, None, 0
    for line in source.splitlines(keepends=True):
        indent = len(line) - len(line.lstrip(" "))
        if block is not None:
            minimum, infer = block
            if not line.strip():
                cursor += len(line)
                continue
            if indent >= minimum:
                if infer:
                    block = (indent, False)
                cursor += len(line)
                continue
            block = None
        i, scalar = 0, True
        while i < len(line):
            char = line[i]
            i += 1
            if quote:
                if (quote == '"' and char == "\\") or (quote == char == "'" and line[i:i + 1] == "'"):
                    i += 1
                elif char == quote:
                    quote = None
            elif char == "#" and (i == 1 or line[i - 2].isspace()):
                yield cursor + i - 1, cursor + len(line.rstrip("\r\n"))
                break
            elif scalar and char in "'\"":
                quote = char
                scalar = False
            elif scalar and char in "|>":
                marker = re.match(r"(?P<mods>[+-]?[1-9]?|[1-9][+-]?)(?=\s|$)", line[i:])
                if marker:
                    parent = indent
                    while (entry := re.match(r"- +", line[parent:i - 1])) and parent + entry.end() < i - 1:
                        parent += entry.end()
                    digits = re.search(r"\d", marker["mods"])
                    block = (parent + (int(digits[0]) if digits else 1), digits is None)
                scalar = False
            elif char in "[{," or (char in ":-?" and (not line[i:i + 1] or line[i].isspace())):
                scalar = True
            elif not char.isspace():
                scalar = False
        cursor += len(line)


def line_resolver(source):
    breaks = [m.start() for m in re.finditer("\n", source)]
    return lambda offset: bisect_right(breaks, offset - 1) + 1
