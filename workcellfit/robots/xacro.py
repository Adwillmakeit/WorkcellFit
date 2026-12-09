"""Expander for the xacro subset the UR description packages actually use.

The project keeps its dependency list closed, so instead of depending on
``xacro`` this module implements the handful of features the UR10e description
needs: ``include``, ``arg``, ``property`` (with ``default`` and ``scope``),
``macro`` (with defaults, ``^`` forwarding and ``*block`` parameters), ``if``,
``unless``, ``insert_block``, ``${...}`` Python expressions, ``$(arg ...)``,
``$(find ...)`` and a YAML loader that understands ``!degrees``.

Anything outside that subset raises :class:`XacroError` rather than being
passed through. A silently unexpanded expression would produce a URDF that
still parses but describes the wrong robot, which is exactly the kind of error
the datasheet checks exist to catch.
"""

from __future__ import annotations

import copy
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import yaml

_DOLLAR_RE = re.compile(r"\$\((find|arg)\s+([^()]*)\)")

# Names available inside ${...} besides the properties in scope. `pi` and
# `xacro.load_yaml` are what the UR files use; the rest cost nothing and keep
# ordinary arithmetic readable.
_EXPRESSIONS = {
    "pi": math.pi,
    "dict": dict,
    "float": float,
    "int": int,
    "str": str,
    "len": len,
    "abs": abs,
    "min": min,
    "max": max,
    "round": round,
}


class XacroError(ValueError):
    """Raised when a file uses xacro beyond the supported subset."""


def _local(tag: str) -> str:
    """Tag without its namespace, re-prefixing the xacro namespace.

    ``xmlns:xacro`` is a real XML namespace, so ElementTree reports
    ``{http://wiki.ros.org/xacro}macro`` rather than ``xacro:macro``.
    """
    if not tag.startswith("{"):
        return tag
    uri, _, name = tag[1:].partition("}")
    return f"xacro:{name}" if "xacro" in uri else name


def _degrees(loader: yaml.SafeLoader, node: yaml.Node) -> float:
    return math.radians(float(loader.construct_scalar(node)))


def _radians(loader: yaml.SafeLoader, node: yaml.Node) -> float:
    return float(loader.construct_scalar(node))


class _DescriptionYaml(yaml.SafeLoader):
    """SafeLoader that understands the UR description's numeric tags."""


_DescriptionYaml.add_constructor("!degrees", _degrees)
_DescriptionYaml.add_constructor("!radians", _radians)


def read_yaml(path: str | Path) -> dict:
    """Load a UR description YAML file, converting ``!degrees`` to radians."""
    with open(path, encoding="utf-8") as handle:
        return yaml.load(handle, Loader=_DescriptionYaml)


class _Scope:
    """A chain of xacro property scopes."""

    __slots__ = ("parent", "vars", "blocks")

    def __init__(self, parent: "_Scope | None" = None) -> None:
        self.parent = parent
        self.vars: dict[str, object] = {}
        self.blocks: dict[str, list[ET.Element]] | None = None

    def lookup(self, name: str):
        scope: _Scope | None = self
        while scope is not None:
            if name in scope.vars:
                return scope.vars[name]
            scope = scope.parent
        raise KeyError(name)

    def define(self, name: str, value, where: str = "local") -> None:
        if where == "local":
            self.vars[name] = value
        elif where == "parent":
            (self.parent or self).vars[name] = value
        else:
            raise XacroError(f"property scope {where!r} is not supported")

    def find_block(self, name: str) -> list[ET.Element]:
        scope: _Scope | None = self
        while scope is not None:
            if scope.blocks and name in scope.blocks:
                return scope.blocks[name]
            scope = scope.parent
        raise XacroError(f"insert_block refers to unknown block {name!r}")


def _split_expressions(text: str) -> list[tuple[int, int]]:
    """Spans of ``${...}`` in ``text``, honouring quotes and nested braces."""
    spans: list[tuple[int, int]] = []
    index = 0
    while True:
        start = text.find("${", index)
        if start < 0:
            return spans
        depth = 0
        quote: str | None = None
        cursor = start + 1
        while cursor < len(text):
            char = text[cursor]
            if quote is not None:
                if char == quote:
                    quote = None
            elif char in "'\"":
                quote = char
            elif char == "{":
                depth += 1
            elif char == "}":
                depth -= 1
                if depth == 0:
                    break
            cursor += 1
        else:
            raise XacroError(f"unterminated ${{...}} in {text!r}")
        spans.append((start, cursor + 1))
        index = cursor + 1


def _split_params(spec: str) -> list[str]:
    """Split a macro ``params`` list on whitespace outside ``${...}``."""
    tokens: list[str] = []
    buffer: list[str] = []
    depth = 0
    quote: str | None = None
    for char in spec:
        if quote is not None:
            buffer.append(char)
            if char == quote:
                quote = None
            continue
        if char in "'\"":
            quote = char
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
        elif char.isspace() and depth == 0:
            if buffer:
                tokens.append("".join(buffer))
                buffer = []
            continue
        buffer.append(char)
    if buffer:
        tokens.append("".join(buffer))
    return tokens


def _as_bool(value, context: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    text = str(value).strip().lower()
    if text in ("true", "1"):
        return True
    if text in ("false", "0", ""):
        return False
    raise XacroError(f"{context}: expected a boolean, got {value!r}")


def _to_text(value) -> str:
    if isinstance(value, str):
        return value
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


class _Processor:
    def __init__(self, mappings: dict | None, args: dict | None, base_dir: Path) -> None:
        self.mappings = {key: str(value) for key, value in (mappings or {}).items()}
        self.overrides = dict(args or {})
        self.base_dir = Path(base_dir)
        self.defaults: dict[str, str] = {}
        self._arg_cache: dict[str, str] = {}
        self._resolving: set[str] = set()
        self.macros: dict[str, ET.Element] = {}
        self.root_scope = _Scope()
        self.globals: dict[str, object] = {
            **_EXPRESSIONS,
            "xacro": SimpleNamespace(load_yaml=self.load_yaml),
        }

    # -- substitutions ---------------------------------------------------

    def _arg(self, name: str) -> str:
        if name in self.overrides:
            return _to_text(self.overrides[name])
        if name in self._arg_cache:
            return self._arg_cache[name]
        if name not in self.defaults:
            raise XacroError(f"undeclared xacro argument {name!r}")
        if name in self._resolving:
            raise XacroError(f"xacro argument {name!r} refers to itself")
        self._resolving.add(name)
        try:
            value = self._subst(self.defaults[name], self.root_scope)
        finally:
            self._resolving.discard(name)
        self._arg_cache[name] = _to_text(value)
        return self._arg_cache[name]

    def _dollar(self, text: str) -> str:
        """Replace ``$(arg ...)`` and ``$(find ...)``.

        One pass is enough: ``${...}`` has already been evaluated and argument
        defaults are resolved recursively, so a replacement never introduces a
        new ``$(...)``. Anything still left is a form this expander does not
        handle, and is reported instead of shipped into the URDF.
        """

        def replace(match: re.Match) -> str:
            kind, argument = match.group(1), match.group(2).strip()
            if kind == "arg":
                return self._arg(argument)
            if argument not in self.mappings:
                raise XacroError(f"$(find {argument}) has no package mapping")
            return self.mappings[argument]

        result = _DOLLAR_RE.sub(replace, text)
        if "$(" in result:
            raise XacroError(f"unsupported or recursive substitution in {result!r}")
        return result

    def evaluate(self, expression: str, scope: _Scope):
        environment = dict(self.globals)
        chain: list[_Scope] = []
        node: _Scope | None = scope
        while node is not None:
            chain.append(node)
            node = node.parent
        for item in reversed(chain):
            environment.update(item.vars)
        try:
            return eval(expression, {"__builtins__": {}}, environment)
        except XacroError:
            raise
        except Exception as exc:  # noqa: BLE001 - reported with the expression
            raise XacroError(f"cannot evaluate ${{{expression}}}: {exc}") from exc

    def _subst(self, text, scope: _Scope):
        if not isinstance(text, str):
            return text
        spans = _split_expressions(text)
        if not spans:
            return self._dollar(text)
        if len(spans) == 1 and spans[0] == (0, len(text)):
            return self.evaluate(text[2:-1], scope)
        pieces: list[str] = []
        cursor = 0
        for start, end in spans:
            pieces.append(text[cursor:start])
            pieces.append(_to_text(self.evaluate(text[start + 2 : end - 1], scope)))
            cursor = end
        pieces.append(text[cursor:])
        return self._dollar("".join(pieces))

    def load_yaml(self, path) -> dict:
        resolved = Path(self._dollar(_to_text(path)))
        if not resolved.is_absolute():
            resolved = self.base_dir / resolved
        return read_yaml(resolved)

    # -- document loading ------------------------------------------------

    def load(self, path: Path, stack: frozenset[Path]) -> ET.Element:
        """Parse ``path`` and splice every include in place, at any depth.

        Includes appear inside macro bodies too (``ur_macro.xacro`` pulls in
        ``ur.ros2_control.xacro`` that way), so this recurses into elements
        rather than only walking the document's top level.
        """
        path = Path(path).resolve()
        if path in stack:
            raise XacroError(f"include cycle at {path}")
        root = ET.fromstring(path.read_text(encoding="utf-8"))
        self._inline(root, stack | {path}, path)
        return root

    def _inline(self, parent: ET.Element, stack: frozenset[Path], origin: Path) -> None:
        children = list(parent)
        if not children:
            return
        resolved: list[ET.Element] = []
        for child in children:
            if _local(child.tag) != "xacro:include":
                self._inline(child, stack, origin)
                resolved.append(child)
                continue
            filename = child.get("filename")
            if not filename:
                raise XacroError("<xacro:include> without a filename")
            target = Path(self._dollar(filename))
            if not target.is_absolute():
                target = Path(origin).parent / target
            resolved.extend(list(self.load(target, stack)))
        for child in children:
            parent.remove(child)
        for element in resolved:
            parent.append(element)

    def collect_args(self, elements) -> None:
        """Register ``<xacro:arg>`` defaults before anything is evaluated.

        xacro is order-sensitive here; this file set declares arguments before
        use, so gathering them up front only removes a dependency on ordering.
        """
        for element in elements:
            if _local(element.tag) == "xacro:arg":
                name = element.get("name")
                if name:
                    self.defaults.setdefault(name, element.get("default", ""))
            else:
                self.collect_args(list(element))

    # -- element processing ----------------------------------------------

    def process(self, elements, scope: _Scope, out: list[ET.Element]) -> None:
        for element in elements:
            self._process(element, scope, out)

    def _process(self, element: ET.Element, scope: _Scope, out: list[ET.Element]) -> None:
        tag = _local(element.tag)
        if tag == "xacro:arg":
            return
        if tag == "xacro:include":
            raise XacroError("include survived inlining; this is a bug in the expander")
        if tag == "xacro:macro":
            name = element.get("name")
            if not name:
                raise XacroError("<xacro:macro> without a name")
            self.macros[name] = element
            return
        if tag == "xacro:property":
            self._property(element, scope)
            return
        if tag in ("xacro:if", "xacro:unless"):
            raw = element.get("value")
            if raw is None:
                raise XacroError(f"<{tag}> without a value")
            condition = _as_bool(self._subst(raw, scope), tag)
            if tag == "xacro:unless":
                condition = not condition
            if condition:
                self.process(list(element), scope, out)
            return
        if tag == "xacro:insert_block":
            name = element.get("name")
            if not name:
                raise XacroError("<xacro:insert_block> without a name")
            self.process(scope.find_block(name), scope, out)
            return
        if tag.startswith("xacro:"):
            self._invoke(element, scope, out)
            return
        built = ET.Element(
            tag, {key: _to_text(self._subst(value, scope)) for key, value in element.attrib.items()}
        )
        if element.text:
            built.text = (
                _to_text(self._subst(element.text, scope))
                if "${" in element.text
                else element.text
            )
        children: list[ET.Element] = []
        self.process(list(element), scope, children)
        for child in children:
            built.append(child)
        out.append(built)

    def _property(self, element: ET.Element, scope: _Scope) -> None:
        name = element.get("name")
        if not name:
            raise XacroError("<xacro:property> without a name")
        if element.get("value") is not None:
            value = self._subst(element.get("value"), scope)
        elif element.get("default") is not None:
            try:
                scope.lookup(name)
            except KeyError:
                pass
            else:
                return
            value = self._subst(element.get("default"), scope)
        else:
            raise XacroError(f"property {name!r} has neither a value nor a default")
        scope.define(name, value, element.get("scope", "local"))

    def _invoke(self, element: ET.Element, scope: _Scope, out: list[ET.Element]) -> None:
        name = _local(element.tag)[len("xacro:") :]
        macro = self.macros.get(name)
        if macro is None:
            raise XacroError(f"unknown macro {name!r}")
        local, blocks = self._bind(macro.get("params", ""), element, scope)
        local.blocks = blocks
        self.process(list(macro), local, out)

    def _bind(
        self, spec: str, element: ET.Element, caller: _Scope
    ) -> tuple[_Scope, dict[str, list[ET.Element]]]:
        local = _Scope(caller)
        blocks: dict[str, list[ET.Element]] = {}
        for token in _split_params(spec):
            if token.startswith("**"):
                raise XacroError("block-list macro parameters are not supported")
            if token.startswith("*"):
                blocks[token[1:]] = [copy.deepcopy(child) for child in element]
                continue
            if ":=" in token:
                name, default = token.split(":=", 1)
                given = element.get(name)
                if given is not None:
                    value = self._subst(given, caller)
                elif default.strip() == "^":
                    try:
                        value = caller.lookup(name)
                    except KeyError as exc:
                        raise XacroError(
                            f"macro {element.tag!r}: {name!r} is not defined in the calling scope"
                        ) from exc
                else:
                    value = self._subst(default, local)
            else:
                name = token
                given = element.get(name)
                if given is None:
                    raise XacroError(f"macro {element.tag!r}: missing parameter {name!r}")
                value = self._subst(given, caller)
            local.vars[name] = value
        return local, blocks


def expand(path: str | Path, *, mappings: dict | None = None, args: dict | None = None) -> str:
    """Expand a ``.xacro`` file into plain URDF text.

    ``mappings`` supplies ``$(find <package>)`` roots and ``args`` overrides
    ``<xacro:arg>`` defaults.
    """
    target = Path(path)
    processor = _Processor(mappings, args, base_dir=target.parent)
    source = processor.load(target, frozenset())
    processor.collect_args(list(source))

    root = ET.Element(
        _local(source.tag),
        {
            key: _to_text(processor._subst(value, processor.root_scope))
            for key, value in source.attrib.items()
        },
    )
    children: list[ET.Element] = []
    processor.process(list(source), processor.root_scope, children)
    for child in children:
        root.append(child)
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode")
