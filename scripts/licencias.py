#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""License audit for the TerraCorsa packages.

Reads `cargo metadata` for the workspace, checks the license expression of every
dependency (the ones in Cargo.lock, not the workspace crates) against
scripts/licencias-permitidas.txt and writes the notice file that ships inside the
package: the component list plus the license texts found next to each crate's
Cargo.toml.

Exit codes: 0 when every component may travel inside an AGPL-3.0-or-later
package, 1 when at least one may not (or has no license at all), 2 when the
audit itself could not run.

Only stdlib, no network: the metadata comes from the local Cargo.lock and the
texts from the local cargo registry. Running it twice on the same tree produces
the same bytes, which is what keeps the packages reproducible.
"""

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys

TOKEN = re.compile(r"\(|\)|\bWITH\b|\bAND\b|\bOR\b|/|[A-Za-z0-9][A-Za-z0-9.+-]*")
TEXT_NAME = re.compile(r"^(licen[cs]e|copying|notice|unlicense)", re.IGNORECASE)
MAX_TEXT_BYTES = 256 * 1024


class LicenseError(Exception):
    pass


# --- SPF expression parsing -------------------------------------------------
# Not a full SPDX implementation: the subset that crates.io actually uses,
# including the old `MIT/Apache-2.0` syntax, where '/' means OR.


def tokenize(expr):
    tokens = []
    pos = 0
    while pos < len(expr):
        if expr[pos].isspace():
            pos += 1
            continue
        match = TOKEN.match(expr, pos)
        if not match:
            raise LicenseError("no entiendo %r a partir de %r" % (expr, expr[pos:]))
        tokens.append(match.group(0))
        pos = match.end()
    if not tokens:
        raise LicenseError("expresion vacia")
    return tokens


class Parser:
    def __init__(self, tokens):
        self.tokens = tokens
        self.pos = 0

    def peek(self):
        return self.tokens[self.pos] if self.pos < len(self.tokens) else None

    def take(self):
        token = self.peek()
        if token is None:
            raise LicenseError("se acaba la expresion antes de tiempo")
        self.pos += 1
        return token

    def parse(self):
        node = self.parse_or()
        if self.peek() is not None:
            raise LicenseError("sobra %r" % (self.peek(),))
        return node

    def parse_or(self):
        node = self.parse_and()
        while self.peek() in ("OR", "/"):
            self.take()
            node = ("or", node, self.parse_and())
        return node

    def parse_and(self):
        node = self.parse_atom()
        while self.peek() == "AND":
            self.take()
            node = ("and", node, self.parse_atom())
        return node

    def parse_atom(self):
        token = self.take()
        if token == "(":
            node = self.parse_or()
            if self.take() != ")":
                raise LicenseError("falta un parentesis de cierre")
            return node
        if token in ("OR", "AND", "WITH", "/", ")"):
            raise LicenseError("%r no puede empezar una licencia" % (token,))
        if self.peek() == "WITH":
            self.take()
            return ("with", token, self.take())
        return ("id", token)


def evaluate(node, allowed, exceptions):
    kind = node[0]
    if kind == "id":
        return node[1] in allowed
    if kind == "or":
        return evaluate(node[1], allowed, exceptions) or evaluate(node[2], allowed, exceptions)
    if kind == "and":
        return evaluate(node[1], allowed, exceptions) and evaluate(node[2], allowed, exceptions)
    if kind == "with":
        return node[1] in allowed and node[2] in exceptions
    raise LicenseError("nodo desconocido %r" % (kind,))


def atom_names(node, out=None):
    """Every identifier used by the expression, for the error messages."""
    if out is None:
        out = []
    if node[0] in ("id", "with"):
        out.append(node[1])
        if node[0] == "with":
            out.append("WITH " + node[2])
    else:
        atom_names(node[1], out)
        atom_names(node[2], out)
    return out


def read_allowlist(path):
    allowed, exceptions = set(), set()
    try:
        with open(path, "r", encoding="utf-8") as handle:
            for line in handle:
                line = line.split("#", 1)[0].strip()
                if not line:
                    continue
                if line.startswith("exc "):
                    exceptions.add(line[4:].strip())
                else:
                    allowed.add(line)
    except OSError as error:
        raise LicenseError("no puedo leer %s: %s" % (path, error))
    if not allowed:
        raise LicenseError("%s no permite ninguna licencia" % (path,))
    return allowed, exceptions


def cargo_metadata(cargo, root, offline):
    command = [cargo, "metadata", "--format-version", "1", "--locked"]
    if offline:
        command.append("--offline")
    try:
        done = subprocess.run(
            command, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.PIPE, encoding="utf-8",
            check=False,
        )
    except OSError as error:
        raise LicenseError("no puedo ejecutar %s: %s" % (cargo, error))
    if done.returncode != 0:
        raise LicenseError("`%s` fallo:\n%s" % (" ".join(command), done.stderr.strip()))
    try:
        return json.loads(done.stdout)
    except ValueError as error:
        raise LicenseError("`cargo metadata` no dio JSON: %s" % (error,))


def license_texts(component):
    """License texts that ship next to the crate's Cargo.toml, deduplicated later."""
    folder = os.path.dirname(component["manifest_path"])
    found = []
    try:
        entries = sorted(os.listdir(folder))
    except OSError:
        return found
    # A declared license-file wins over the conventional names.
    preferred = component.get("license_file")
    if preferred:
        entries.sort(key=lambda name: (name != preferred, name))
    for name in entries:
        if preferred and name != preferred and not TEXT_NAME.match(name):
            continue
        if not preferred and not TEXT_NAME.match(name):
            continue
        path = os.path.join(folder, name)
        if not os.path.isfile(path) or os.path.getsize(path) > MAX_TEXT_BYTES:
            continue
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as handle:
                text = handle.read()
        except OSError:
            continue
        if text.strip():
            found.append((name, text))
    return found


def build_notice(version, members, components, allowed, exceptions, texts_missing):
    lines = []
    add = lines.append
    add("TerraCorsa %s: licencias de terceros" % version)
    add("=" * (len("TerraCorsa %s: licencias de terceros" % version)))
    add("")
    add("Este paquete incluye TerraCorsa, distribuido bajo la GNU Affero General")
    add("Public License v3.0 o posterior (AGPL-3.0-or-later; el texto completo esta en")
    add("LICENSE), junto con las bibliotecas de terceros que enumera este fichero.")
    add("Cada una conserva su licencia, que se reproduce al final.")
    add("")
    add("This package bundles TerraCorsa, released under the GNU Affero General Public")
    add("License v3.0 or later (AGPL-3.0-or-later; see LICENSE), together with the")
    add("third-party libraries listed below. Each one keeps its own license, whose full")
    add("text is reproduced at the end of this file.")
    add("")
    add("- Generado con scripts/licencias.py a partir de `cargo metadata` sobre")
    add("  Cargo.lock, sin red y sin depender del sistema operativo: la lista de")
    add("  componentes es la misma en el paquete de Windows y en el de Linux.")
    add("- Solo se admiten licencias compatibles con AGPL-3.0-or-later; la lista esta")
    add("  en scripts/licencias-permitidas.txt y la comprobacion la hace el propio")
    add("  script, que aborta el empaquetado si aparece una que no encaja.")
    add("")
    add("Veredicto: %d componentes, todas las licencias compatibles con AGPL-3.0-or-later."
        % len(components))
    add("")
    add("Componentes de TerraCorsa, nuestro codigo (AGPL-3.0-or-later):")
    for member in sorted(members):
        add("  - %s" % member)
    add("")
    add("Resumen por licencia")
    add("--------------------")
    counts = {}
    for component in components:
        counts[component["license"]] = counts.get(component["license"], 0) + 1
    for expression, count in sorted(counts.items(), key=lambda item: (-item[1], item[0])):
        add("%5d  %s" % (count, expression))
    add("")
    add("Componentes (%d)" % len(components))
    add("-" * (14 + len(str(len(components)))))
    width = max(len(component["name"]) + len(component["version"]) + 1 for component in components)
    for component in components:
        ident = "%s %s" % (component["name"], component["version"])
        add("%-*s  %s" % (width, ident, component["license"]))
        if component["origin"]:
            add("%-*s  %s" % (width, "", component["origin"]))
    add("")
    add("Textos completos")
    add("----------------")
    if texts_missing:
        add("De %d componentes se reproduce el texto de %d: los otros no traen fichero"
            % (len(components), len(components) - texts_missing))
        add("de licencia junto al Cargo.toml en el arbol de esta compilacion. Su licencia")
        add("exacta es la de la lista de arriba y el texto esta en el repositorio de cada")
        add("componente.")
        add("")
    grouped = {}
    for component in components:
        for name, text in component["texts"]:
            digest = hashlib.sha256(text.encode("utf-8", "replace")).hexdigest()
            entry = grouped.setdefault(digest, {"texts": set(), "used_by": []})
            entry["texts"].add(text)
            label = "%s %s" % (component["name"], component["version"])
            if name not in ("LICENSE", "LICENCE", "COPYING", "NOTICE"):
                label += " (%s)" % name
            entry["used_by"].append(label)
    for index, digest in enumerate(sorted(grouped, key=lambda key: grouped[key]["used_by"][0]), 1):
        entry = grouped[digest]
        add("")
        add("[%d] %s" % (index, ", ".join(sorted(entry["used_by"]))))
        add("")
        for text in sorted(entry["texts"]):
            for line in text.replace("\r\n", "\n").rstrip().split("\n"):
                add(line)
    return "\n".join(lines) + "\n"


def main(argv):
    parser = argparse.ArgumentParser(
        description="Comprueba las licencias de las dependencias y escribe el aviso de terceros.")
    parser.add_argument("--out", required=True,
                        help="fichero de aviso que se escribe (LICENCIAS-TERCEROS.txt)")
    parser.add_argument("--version", default="",
                        help="version de TerraCorsa que encabeza el aviso")
    parser.add_argument("--allow-file", default="",
                        help="lista de licencias permitidas (por defecto la de scripts/)")
    parser.add_argument("--cargo", default=os.environ.get("CARGO_FOR_METADATA", "cargo"),
                        help="orden de cargo a usar para leer los metadatos")
    parser.add_argument("--root", default="", help="raiz del workspace (por defecto, este repo)")
    parser.add_argument("--offline", action="store_true",
                        help="no dejar que cargo descargue nada")
    options = parser.parse_args(argv)

    here = os.path.dirname(os.path.abspath(__file__))
    root = options.root or os.path.dirname(here)
    allow_file = options.allow_file or os.path.join(here, "licencias-permitidas.txt")
    version = options.version or "0.1.0"

    try:
        allowed, exceptions = read_allowlist(allow_file)
        metadata = cargo_metadata(options.cargo, root, options.offline)
    except LicenseError as error:
        print("licencias: %s" % error, file=sys.stderr)
        return 2

    member_ids = set(metadata["workspace_members"])
    members = [package["name"] for package in metadata["packages"] if package["id"] in member_ids]
    components = []
    rejected = []
    for package in metadata["packages"]:
        if package["source"] is None:
            continue
        expression = (package.get("license") or "").strip()
        origin = (package.get("repository") or package.get("homepage") or "").strip()
        record = {
            "name": package["name"],
            "version": package["version"],
            "license": expression or "SIN LICENCIA DECLARADA",
            "origin": origin,
            "manifest_path": package["manifest_path"],
            "texts": [],
        }
        if not expression:
            rejected.append((record, "no declara licencia"))
        else:
            try:
                tree = Parser(tokenize(expression)).parse()
                if not evaluate(tree, allowed, exceptions):
                    rejected.append((record, "necesita %s" % ", ".join(atom_names(tree))))
            except LicenseError as error:
                rejected.append((record, "no entiendo la expresion: %s" % (error,)))
        record["texts"] = license_texts(record)
        components.append(record)

    components.sort(key=lambda component: (component["name"].lower(), component["version"]))
    if not components:
        print("licencias: no encuentro dependencias externas; ¿es un arbol de cargo?", file=sys.stderr)
        return 2

    if rejected:
        print("licencias: %d de %d componentes no valen para AGPL-3.0-or-later:"
              % (len(rejected), len(components)), file=sys.stderr)
        for record, reason in rejected:
            print("  %s %s: %s (%s)" % (record["name"], record["version"], record["license"], reason),
                  file=sys.stderr)
        print("licencias: si de verdad son compatibles, anadelas a %s" % allow_file,
              file=sys.stderr)
        return 1

    texts_missing = sum(1 for component in components if not component["texts"])
    notice = build_notice(version, members, components, allowed, exceptions, texts_missing)
    out = os.path.abspath(options.out)
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="\n") as handle:
        handle.write(notice)

    print("licencias: %d componentes, todas compatibles con AGPL-3.0-or-later (%d sin texto)"
          % (len(components), texts_missing))
    print("licencias: aviso escrito en %s (%d bytes)" % (out, len(notice.encode("utf-8"))))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
