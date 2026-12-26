#!/usr/bin/env python3
"""Generate NimBLE's syscfg.h, in place of Mynewt's newt.

Usage: gen_syscfg.py <nimble_root> <overrides.yml> <out/syscfg.h> [NAME=VALUE ...]

Priority of the values, lowest first:
  1. syscfg.defs, the overrides file's own included, and syscfg.vals of the
     NimBLE packages, with their conditional blocks (syscfg.vals.'EXPR')
  2. syscfg.vals of the overrides file, then the NAME=VALUE arguments
  3. the conditional syscfg.vals.EXPR blocks of the overrides file
The conditions are evaluated again until no value changes.

Settings of mynewt-core (OS_*, MSYS_*, ...) are not defined in any NimBLE yml.
Their defaults come from porting/nimble/include/syscfg/syscfg.h.

Exit code 1 without writing the header if a restriction is violated. The header
is rewritten only when its text changes.
"""
import re
import sys
from pathlib import Path

import yaml

PACKAGES = [
    "nimble",
    "nimble/controller",
    "nimble/host",
    "nimble/transport",
    "nimble/host/services/gap",
    "nimble/host/services/gatt",
    "nimble/host/store/config",
]

MV_RE = re.compile(r"MYNEWT_VAL\((\w+)\)")


def load(path):
    with open(path) as f:
        return yaml.safe_load(f) or {}


def norm_def(v):
    """Normalise a definition: a plain value, or a dict with value / choices / restrictions."""
    if isinstance(v, dict):
        return {"value": v.get("value"), "choices": v.get("choices"),
                "restrictions": v.get("restrictions") or []}
    return {"value": v, "choices": None, "restrictions": []}


def to_text(v):
    if v is None:
        return None
    if isinstance(v, bool):
        return "1" if v else "0"
    return str(v)


class Cfg:
    def __init__(self, root, overrides_path, cli=None):
        self.root = Path(root)
        self.defs, self.cond_defs, self.vals, self.restr = {}, [], [], []
        for pkg in PACKAGES:
            y = load(self.root / pkg / "syscfg.yml")
            for key, block in y.items():
                if key == "syscfg.defs":
                    for n, d in block.items():
                        self.defs[n] = norm_def(d)
                elif key.startswith("syscfg.defs."):
                    self.cond_defs.append((key[len("syscfg.defs."):].strip("'"), block))
                elif key == "syscfg.vals":
                    self.vals.append((None, block))
                elif key.startswith("syscfg.vals."):
                    self.vals.append((key[len("syscfg.vals."):].strip("'"), block))
                elif key == "syscfg.restrictions":
                    self.restr += [(pkg, r) for r in block]
        ov = load(overrides_path)
        # the project's own settings
        for n, d in (ov.get("syscfg.defs", {}) or {}).items():
            self.defs[n] = norm_def(d)
        self.ours = dict(ov.get("syscfg.vals", {}) or {})
        self.ours_cond = [(k[len("syscfg.vals."):].strip("'"), b or {}) for k, b in ov.items()
                          if k.startswith("syscfg.vals.")]
        # NAME=VALUE arguments; a conditional block above still wins over them
        self.ours.update(cli or {})
        self.kernel = self.load_kernel_defaults()

    def load_kernel_defaults(self):
        txt = (self.root / "porting/nimble/include/syscfg/syscfg.h").read_text()
        out = {}
        for m in re.finditer(r"#ifndef MYNEWT_VAL_(\w+)\n#define MYNEWT_VAL_\1 (.*)\n#endif", txt):
            name, val = m.group(1), m.group(2).strip()
            if "__" in name or name.startswith("PKG_"):
                continue
            if val.startswith("(") and val.endswith(")"):
                val = val[1:-1]
            out[name] = val
        return out

    # ---- evaluation ----
    def num(self, name, s, depth=0):
        if depth > 30:
            return 0
        if name not in s:
            return 0
        d = s[name]
        v = d["value"]
        if d["choices"]:
            return 1 if v not in (None, "", 0, "0") else 0
        return self.eval_text(to_text(v), s, depth + 1)

    def eval_text(self, t, s, depth=0):
        if t is None or t == "":
            return 0
        t = t.strip()
        if t.startswith('"'):
            return 1
        t = MV_RE.sub(lambda m: str(self.num(m.group(1), s, depth)), t)
        return self.eval_expr(t, s, depth)

    TOK = re.compile(r'\s*(?:(?P<str>"[^"]*")|(?P<num>0[xX][0-9a-fA-F]+|\d+)|(?P<id>[A-Za-z_]\w*)'
                     r'|(?P<op>&&|\|\||==|!=|<=|>=|<<|>>|[-+*/%()<>!?:~&|^]))')

    def eval_expr(self, e, s, depth=0):
        """Evaluate a newt expression (C syntax) with the settings s; 0 if it cannot be parsed.

        Single quotes only group sub-expressions and are dropped.
        """
        e = e.replace("'", " ")
        out, pos = [], 0
        while pos < len(e):
            m = self.TOK.match(e, pos)
            if not m or m.end() == pos:
                if e[pos:].strip() == "":
                    break
                return 0
            pos = m.end()
            if m.group("str"):
                out.append(repr(m.group("str")[1:-1]))
            elif m.group("num"):
                out.append(str(int(m.group("num"), 0)))
            elif m.group("id"):
                w = m.group("id")
                if w in s and s[w]["choices"]:
                    out.append(repr(to_text(s[w]["value"]) or ""))
                else:
                    out.append(str(self.num(w, s, depth)))
            else:
                op = m.group("op")
                out.append({"&&": " and ", "||": " or ", "!": " not "}.get(op, op))
        py = " ".join(out)
        try:
            r = eval(py, {"__builtins__": {}}, {})
        except Exception:
            return 0
        if isinstance(r, bool):
            return int(r)
        if isinstance(r, str):
            return 1 if r else 0
        return int(r) if isinstance(r, (int, float)) else 0

    def resolve(self):
        prev = None
        s = {}
        for _ in range(30):
            s = {n: dict(d) for n, d in self.defs.items()}
            for n, v in self.kernel.items():
                s.setdefault(n, {"value": v, "choices": None, "restrictions": []})
            base = prev or s
            for expr, block in self.cond_defs:
                if self.eval_expr(expr, base):
                    for n, d in block.items():
                        s[n] = norm_def(d)
            for expr, block in self.vals:
                if expr is None or self.eval_expr(expr, base):
                    for n, v in block.items():
                        if n in s:
                            s[n]["value"] = v
            ours = dict(self.ours)
            for expr, block in self.ours_cond:
                if self.eval_expr(expr, base):
                    ours.update(block)
            for n, v in ours.items():
                if n not in s:
                    s[n] = {"value": v, "choices": None, "restrictions": []}
                else:
                    s[n]["value"] = v
            snap = {n: to_text(d["value"]) for n, d in s.items()}
            if snap == prev_snap if prev else False:
                break
            prev, prev_snap = s, snap
        names = set(self.ours).union(*(b for _, b in self.ours_cond))
        unknown = [n for n in names if n not in self.defs and n not in self.kernel]
        return s, unknown

    def has_value(self, n, want, s):
        """Whether setting n has the value want.

        As in newt, only MYNEWT_VAL(X) is a reference. A raw MYNEWT_VAL_X is text, equal to no number.
        """
        if re.search(r"\bMYNEWT_VAL_\w", to_text(s[n]["value"]) or ""):
            return False
        return self.num(n, s) == self.eval_text(want, s)

    def check(self, s):
        warns = []
        for n, d in s.items():
            for r in d["restrictions"]:
                if r == "$notnull":
                    if d["value"] in (None, ""):
                        warns.append(f"{n}: must not be null")
                    continue
                m = re.match(r"^(.*)\s+if\s+(\S+)$", r)
                if m:
                    if self.has_value(n, m.group(2), s) and not self.eval_expr(m.group(1), s):
                        warns.append(f"{n}: '{r}' violated")
                elif not self.eval_expr(r, s):
                    if self.num(n, s):
                        warns.append(f"{n}: '{r}' violated")
        for pkg, r in self.restr:
            if not self.eval_expr(r, s):
                warns.append(f"{pkg}: '{r}' violated")
        return warns


def render(s):
    lines = [
        "/* GENERATED by tools/gen_syscfg.py from the NimBLE syscfg.yml files and",
        " * syscfg.yml (our overrides). Do not edit: edit syscfg.yml and rebuild. */",
        "#ifndef H_MYNEWT_SYSCFG_",
        "#define H_MYNEWT_SYSCFG_",
        "",
        "#define MYNEWT_VAL(_name)                       MYNEWT_VAL_ ## _name",
        "#define MYNEWT_VAL_CHOICE(_name, _val)          MYNEWT_VAL_ ## _name ## __ ## _val",
        "",
    ]
    for n in sorted(s):
        d = s[n]
        v = to_text(d["value"])
        if d["choices"]:
            for c in d["choices"]:
                on = 1 if v == str(c) else 0
                lines += [f"#ifndef MYNEWT_VAL_{n}__{c}", f"#define MYNEWT_VAL_{n}__{c} ({on})", "#endif"]
            lines += [f"#ifndef MYNEWT_VAL_{n}", f"#define MYNEWT_VAL_{n} ({1 if v not in (None, '') else 0})", "#endif"]
            continue
        if v is None or v == "":
            lines += [f"#undef MYNEWT_VAL_{n}"]
            continue
        # MYNEWT_VAL(X) becomes MYNEWT_VAL_X, as in newt, because the preprocessor does not expand
        # MYNEWT_VAL() again inside its own expansion
        v = MV_RE.sub(lambda m: "MYNEWT_VAL_" + m.group(1), v)
        rv = v if v.startswith('"') else f"({v})"
        lines += [f"#ifndef MYNEWT_VAL_{n}", f"#define MYNEWT_VAL_{n} {rv}", "#endif"]
    lines += ["", "#endif", ""]
    return "\n".join(lines)


def main():
    root, ov, out = sys.argv[1:4]
    cli = dict(a.split("=", 1) for a in sys.argv[4:])
    cfg = Cfg(root, ov, cli)
    s, unknown = cfg.resolve()
    for n in unknown:
        print(f"gen_syscfg: warning: override {n} is not a known setting", file=sys.stderr)
    violated = cfg.check(s)
    for w in violated:
        print(f"gen_syscfg: restriction: {w}", file=sys.stderr)
    if violated:
        sys.exit(1)
    text = render(s)
    p = Path(out)
    if not p.exists() or p.read_text() != text:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)
        print(f"gen_syscfg: wrote {out} ({len(s)} settings)")


if __name__ == "__main__":
    main()
