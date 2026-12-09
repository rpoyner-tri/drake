# See `ExecuteExtraPythonCode` in `pydrake_pybind.h` for usage details and
# rationale.

# ruff: noqa: F821 (undefined-name). This file is only a fragment.

from pydrake.common.cpp_param import List


def _AbstractValue_Make(value: object) -> AbstractValue:
    """Returns an AbstractValue containing the given ``value``.
    The factory method ``AbstractValue.Make(value)`` and the constructor
    ``Value(value)`` are equivalent."""
    if isinstance(value, list) and len(value) > 0:
        inner_cls = type(value[0])
        cls = List[inner_cls]
    else:
        cls = type(value)
    value_cls, _ = Value.get_instantiation(cls, throw_error=False)
    if value_cls is None:
        value_cls = Value[object]
    return value_cls(value)


# Present the function as a method named `Make`, so that it is described that
# way in the generated stubs.
_AbstractValue_Make.__name__ = "Make"
_AbstractValue_Make.__qualname__ = "AbstractValue.Make"
AbstractValue.Make = staticmethod(_AbstractValue_Make)

# Adjust how type inference works for Value(some_value). We want to use the
# precise semantics of AbstractValue.Make, not the anything-goes TemplateBase.
Value._call_internal = _AbstractValue_Make
