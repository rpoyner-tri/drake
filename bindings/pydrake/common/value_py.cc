#include <memory>
#include <string>

#include "drake/bindings/generated_docstrings/common.h"
#include "drake/bindings/pydrake/common/cpp_param_pybind.h"
#include "drake/bindings/pydrake/common/submodules_py.h"
#include "drake/bindings/pydrake/common/value_pybind.h"
#include "drake/bindings/pydrake/pydrake_pybind.h"

namespace drake {
namespace pydrake {
namespace internal {

namespace {

// Local specialization of C++ implementation for `Value[object]`
// instantiation.
// TODO(eric.cousineau): Per discussion in #18655, should consider enforcing
// value semantics (always deepcopy, even on `set_value()`).
class PyObjectValue : public drake::Value<Object> {
 public:
  using Base = Value<Object>;
  using Base::Base;

  // Override `Clone()` to perform a deep copy on the object.
  std::unique_ptr<AbstractValue> Clone() const override {
    py::gil_scoped_acquire guard;
    return std::make_unique<PyObjectValue>(get_value().Clone());
  }

  // Override `SetFrom()` to perform a deep copy on the object.
  void SetFrom(const AbstractValue& other) override {
    py::gil_scoped_acquire guard;
    get_mutable_value() = other.get_value<Object>().Clone();
  }
};

// Add instantiations of primitive types on an as-needed basis; please be
// conservative.
void AddPrimitiveValueInstantiations(py::module_ m) {
  AddValueInstantiation<std::string>(m);            // Value[str]
  AddValueInstantiation<bool>(m);                   // Value[bool]
  AddValueInstantiation<double>(m);                 // Value[float]
  AddValueInstantiation<Object, PyObjectValue>(m);  // Value[object]
}

}  // namespace

void DefineModuleValue(py::module_ m) {
  constexpr auto& doc = pydrake_doc_common.drake;

  // `AddValueInstantiation` will define methods specific to `T` for
  // `Value<T>`. Since Python is nominally dynamic, these methods are
  // effectively "virtual".
  auto make_message = [](const AbstractValue& self, const std::string& method) {
    return fmt::format(
        "This C++ derived class of `AbstractValue`, `{}`, is not known to "
        "Python, so `AbstractValue.{}` cannot be called. One likely source "
        "of this problem is a missing `import` statement. Or, if the binding "
        "truly doesn't exist in any module, see `AddValueInstantiation` for "
        "how to bind it.",
        NiceTypeName::Get(self), method);
  };
  auto abstract_stub = [make_message](const std::string& method) {
    return [make_message, method](
               const AbstractValue* self, py::args, py::kwargs) {
      throw std::runtime_error(make_message(*self, method));
    };
  };
  // The getters are declared to return `Any` so that the stubs for `Value[T]`
  // overrides (which return a specific type) are compatible with this base.
  auto abstract_getter_stub = [make_message](const std::string& method) {
    return [make_message, method](
               const AbstractValue* self, py::args, py::kwargs) -> PyAny {
      throw std::runtime_error(make_message(*self, method));
    };
  };

  class_<AbstractValue> abstract_value(m, "AbstractValue");
  DefClone(&abstract_value);
  abstract_value  // BR
      .def("SetFrom", &AbstractValue::SetFrom, doc.AbstractValue.SetFrom.doc)
      .def("get_value", abstract_getter_stub("get_value"),
          doc.AbstractValue.get_value.doc)
      .def("get_mutable_value", abstract_getter_stub("get_mutable_value"),
          doc.AbstractValue.get_mutable_value.doc)
      .def("set_value", abstract_stub("set_value"),
          doc.AbstractValue.set_value.doc);

  // Add value instantiations for nominal data types.
  AddPrimitiveValueInstantiations(m);

  ExecuteExtraPythonCode(m);
}

}  // namespace internal
}  // namespace pydrake
}  // namespace drake
