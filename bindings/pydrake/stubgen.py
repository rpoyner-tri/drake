"""Command-line tool to generate Drake's Python Interface files (.pyi)."""

import importlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


def _pydrake_modules():
    """Returns the list[str] of all pydrake module names."""
    # This import should (as a side effect) load all pydrake modules. We have
    # it as a function-local import because we don't want `_wrapper_main` to
    # pay the expense of importing this.
    importlib.__import__("pydrake._all_everything")

    # Scrape sys.modules for pydrake modules, but excluding private modules.
    result = [
        "pydrake",
    ]
    for name in sys.modules:
        if not name.startswith("pydrake."):
            continue
        if "._" in name:
            continue
        result.append(name)

    # Return a deterministic order to our caller.
    return sorted(result)


_EQ_NE_RE = re.compile(
    r"^(?P<indent> *)def (?P<name>__eq__|__ne__)\(self, (?P<arg>\w+): "
    r"(?P<type>[^,]+), /\) -> bool: \.\.\.$"
)


def _widen_eq_ne(content):
    """Widens the parameter of __eq__ and __ne__ stubs to `object`.

    Python calls these methods with arguments of any type, and the bindings
    return NotImplemented (so the result is False for ==) when the argument is
    not one they accept. The generated signatures name only the accepted types,
    which type checkers reject as an incompatible override of `object.__eq__`.
    A lone signature is widened in place. A set of overloads gets a final
    overload that takes `object`.
    """
    lines = content.split("\n")
    out = []
    for i, line in enumerate(lines):
        match = _EQ_NE_RE.match(line)
        if match is None:
            out.append(line)
            continue
        indent, name, arg = match["indent"], match["name"], match["arg"]
        widened = f"{indent}def {name}(self, {arg}: object, /) -> bool: ..."
        # Look back and ahead (skipping blank lines) for neighboring overloads.
        before = next((x for x in reversed(lines[:i]) if x.strip()), "")
        after = [x for x in lines[i + 1 : i + 4] if x.strip()]
        is_overload = before.strip() == "@overload"
        if not is_overload:
            out.append(widened)
            continue
        out.append(line)
        continues = (
            len(after) >= 2
            and after[0].strip() == "@overload"
            and after[1].startswith(f"{indent}def {name}(")
        )
        if not continues:
            out.extend(["", f"{indent}@overload", widened])
    return "\n".join(out)


def _pyi_generated(directory: Path):
    """Returns a list[Path] of all *.pyi files in the given directory and its
    subdirectories. The directory should only contains *.pyi files; anything
    else is an error.
    """
    result = []
    for dirpath, dirnames, filenames in os.walk(directory):
        for one_filename in filenames:
            assert Path(one_filename).suffix == ".pyi"
            full = Path(dirpath) / one_filename
            result.append(full.relative_to(directory))

    # Return a deterministic order to our caller.
    return sorted(result)


def _copy_pyi(pyi_generated, output_root, pyi_outputs):
    """Copies pyi_generated to pyi_outputs, with cross-checking."""
    # Check for too few *.pyi files.
    missing_pyi = [x for x in pyi_outputs if x not in pyi_generated]
    if missing_pyi:
        raise RuntimeError(
            "The PYI_FILES = ... in the BUILD.bazel file specified that the "
            f"{missing_pyi} should have been created, but they were not. "
            "Possibly PYI_FILES should not have listed those items, or there "
            "are missing imports in all.py or _all_everything.py."
        )

    # Check for too many *.pyi files.
    extra_pyi = [x for x in pyi_generated if x not in pyi_outputs]
    if extra_pyi:
        raise RuntimeError(
            "The PYI_FILES = ... in the BUILD.bazel file did not specify "
            f"that {extra_pyi} would be created, but they were. "
            "Possibly PYI_FILES should list those items."
        )

    # Just right. The lists are identical.
    for pyi in pyi_outputs:
        shutil.copyfile(pyi, output_root / pyi)


def _drop_dunder_imports(content):
    """Removes imports of special methods (e.g., `__init__`) from other
    modules.

    When a class is re-exported by a module other than the one that bound it,
    nanobind's stubgen sees that its methods belong to a different module, so
    it imports them (as if they were module-level aliases) instead of writing
    them out. Importing special methods as module-level names is never
    meaningful, so we drop those imports.
    """
    name = r"__\w+__ as __\w+__"
    content = re.sub(
        rf"^from [\w.]+ import \(\n(?: +{name},?\n)+\)\n",
        "",
        content,
        flags=re.MULTILINE,
    )
    return re.sub(
        rf"^from [\w.]+ import {name}\n", "", content, flags=re.MULTILINE
    )


def _split_top_level(text):
    """Splits `text` at the commas that are not nested in brackets or quotes."""
    parts = []
    depth = 0
    quote = None
    start = 0
    for i, c in enumerate(text):
        if quote:
            if c == quote:
                quote = None
        elif c in "'\"":
            quote = c
        elif c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == "," and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
    parts.append(text[start:].strip())
    return parts


def _respell_union_types(content):
    """Nanobind spells a PEP 604 union (`X | Y`) that appears in the
    annotations of a Python-defined function as `types.UnionType[X, Y]`, which
    is not a valid type. Respells such unions as `X | Y`.
    """
    marker = "types.UnionType["
    while True:
        begin = content.find(marker)
        if begin < 0:
            return content
        # Find the matching close bracket.
        depth = 1
        quote = None
        end = begin + len(marker)
        while depth > 0:
            c = content[end]
            if quote:
                if c == quote:
                    quote = None
            elif c in "'\"":
                quote = c
            elif c == "[":
                depth += 1
            elif c == "]":
                depth -= 1
            end += 1
        args = _split_top_level(content[begin + len(marker) : end - 1])
        content = content[:begin] + " | ".join(args) + content[end:]


def _elide_self_referencing_values(content):
    """Within a class body, the class's own name is not yet bound, so a class
    attribute whose value refers to the class itself (as nanobind emits for
    the values of a nested enum that is exported into the class, e.g.,
    `kFoo: Outer.Mode = Outer.Mode.kFoo`) cannot be resolved by a type checker.
    Replaces the value of such an attribute with `...`.
    """
    attribute = re.compile(r"^(\s+)(\w+): ([\w.]+) = ([\w.]+)$")
    class_def = re.compile(r"^(\s*)class (\w+)")
    enclosing = []  # Stack of (indent, class name).
    result = []
    for line in content.split("\n"):
        m = class_def.match(line)
        if m:
            indent = len(m.group(1))
            while enclosing and enclosing[-1][0] >= indent:
                enclosing.pop()
            enclosing.append((indent, m.group(2)))
        elif line.strip():
            indent = len(line) - len(line.lstrip())
            while enclosing and enclosing[-1][0] >= indent:
                enclosing.pop()
            m = attribute.match(line)
            if m and enclosing:
                _, name, annotation, value = m.groups()
                class_name = enclosing[-1][1]
                if annotation.split(".")[0] == class_name and (
                    value.startswith(annotation + ".")
                ):
                    line = f"{m.group(1)}{name}: {annotation} = ..."
        result.append(line)
    return "\n".join(result)


def _actual_main():
    # Our arguments are the list of *.pyi outputs wanted from stubgen.bzl
    # (which currently come from the `PYI_FILES = ...` defined in BUILD.bazel).
    # They are probably relative paths, which we'll convert to an absolute
    # output_root path for where "pydrake/foo.pyi" should appear, and then a
    # list of relative paths under that. We must use rsplit because "pydrake"
    # might appear multiple times and we want to match the final one.
    output_root_str = sys.argv[1].rsplit("/pydrake/", maxsplit=1)[0]
    output_root = Path(output_root_str).absolute()
    pyi_outputs = sorted(
        [
            Path(path).absolute().relative_to(output_root)
            for path in sys.argv[1:]
        ]
    )

    # Find all native modules in pydrake (i.e., excluding pure python modules).
    native_modules = _pydrake_modules()
    for name in native_modules[:]:
        source = getattr(sys.modules[name], "__file__", "")
        if source.endswith(".py"):
            native_modules.remove(name)

    binder = sys.modules["pydrake.common"]._binder
    if binder == "pybind11":
        from mypy import stubgen

        # Run MyPy stubgen. It writes junk in the current directory, so we need
        # to run it from a safe place.
        with tempfile.TemporaryDirectory(prefix="drake_stubgen_") as temp:
            os.chdir(temp)
            args = ["--output=."] + [
                f"--module={name}" for name in native_modules
            ]
            returncode = stubgen.main(args=args) or 0
            assert returncode == 0, returncode

            # The generation was successful. Copy the *.pyi files to output.
            pyi_generated = _pyi_generated(Path(temp))
            _copy_pyi(pyi_generated, output_root, pyi_outputs)
    else:
        from nanobind.stubgen import StubGen as _NanobindStubGen

        class StubGen(_NanobindStubGen):
            """Keeps public names that end in an underscore.

            Nanobind's stubgen treats a trailing underscore as a sign that a
            name is private and omits it. Drake uses a trailing underscore to
            avoid Python keywords (e.g., `Formula.True_`) and for some public
            attributes, so those names must remain in the stubs.
            """

            def put(self, value, name=None, parent=None):
                keep = (
                    name is not None
                    and len(name) > 1
                    and name[-1] == "_"
                    and name[-2] != "_"
                    and name[0] != "_"
                    # The template classes (e.g., `SceneGraph_`) are described
                    # by their instantiations, not by their own names.
                    and type(value).__module__ != "pydrake.common.cpp_template"
                )
                if not keep:
                    return super().put(value, name, parent)
                saved = self.include_private
                self.include_private = True
                try:
                    return super().put(value, name, parent)
                finally:
                    self.include_private = saved

        # Run Nanobind stubgen. For consistency with _copy_pyi, it's easiest
        # to use a temp directory. After we drop pybind11 we can simplify this.
        with tempfile.TemporaryDirectory(prefix="drake_stubgen_") as temp:
            for name in native_modules:
                module = sys.modules[name]
                stubgen = StubGen(module=module)
                stubgen.put(module)
                content = _drop_dunder_imports(stubgen.get())
                # Nanobind spells the object dtype as `numpy.object`, which
                # NumPy removed in version 1.24. Respell it as `numpy.object_`
                # so that static type checkers can resolve the name.
                content = re.sub(r"\bnumpy\.object\b", "numpy.object_", content)
                # Drake assigns some `__repr__` implementations from Python
                # helper functions, which nanobind copies into the stub as
                # `__repr__ = helper_name` even though the helper is not
                # defined in the stub. Declare a plain `__repr__` instead.
                content = re.sub(
                    r"^(\s+)__repr__ = [A-Za-z_]\w*$",
                    r"\1def __repr__(self) -> str: ...",
                    content,
                    flags=re.MULTILINE,
                )
                # The `_InvalidVariantSelection*` types are bound privately and
                # are not defined in the stub, so drop them from the unions.
                content = re.sub(
                    r" \| _InvalidVariantSelection\w+", "", content
                )
                content = _respell_union_types(content)
                content = _elide_self_referencing_values(content)
                # Nanobind emits an otherwise unused `_TemporaryName_*` alias
                # for each instance of a private class template (e.g.,
                # `_Serializer_[...]`), but the private class itself is not
                # defined in the stub. Drop those aliases.
                content = re.sub(
                    r"^_TemporaryName_\w+: TypeAlias = _[^\n]*\n+",
                    "",
                    content,
                    flags=re.MULTILINE,
                )
                content = _widen_eq_ne(content)
                if name in {
                    "pydrake.common",
                    "pydrake.geometry",
                    "pydrake.multibody.benchmarks",
                    "pydrake.planning",
                }:
                    relative_path = name.replace(".", "/") + "/__init__.pyi"
                else:
                    relative_path = name.replace(".", "/") + ".pyi"
                print(f"Creating at {relative_path}")
                output_path = Path(temp) / relative_path
                output_path.parent.mkdir(parents=True, exist_ok=True)
                output_path.write_text(content, encoding="utf-8")

            # The generation was successful. Copy the *.pyi files to output.
            os.chdir(temp)
            pyi_generated = _pyi_generated(Path(temp))
            _copy_pyi(pyi_generated, output_root, pyi_outputs)


def _wrapper_main():
    # By default, any console output from build actions is passed along to the
    # user (in contrast with tests, whose output is muted when they succeed).
    # However, it's difficult to teach mypy how to be quiet when successful, so
    # we'll use a subprocess to buffer the output until we know whether or not
    # there's been an error.
    hint = "--inner_process"
    if hint not in sys.argv:
        # Call ourself again with a new argument as a hint.
        env = dict(os.environ)
        env["PYTHONPATH"] = ":".join(sys.path)
        completed = subprocess.run(
            [sys.executable, "-B"] + sys.argv + [hint],
            encoding="utf-8",
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            env=env,
            check=False,
        )
        if completed.returncode != 0:
            sys.stderr.write(completed.stdout)
        return completed.returncode
    else:
        # We're the inner process. Ditch the argument hint and proceed.
        sys.argv.remove(hint)
        return _actual_main()


if __name__ == "__main__":
    sys.exit(_wrapper_main())
