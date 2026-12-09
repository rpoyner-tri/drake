def __getattr__(name):
    """Rewrites requests for Foo[bar] into their mangled form, for backwards
    compatibility with unpickling.
    """
    # Import here, rather than at module scope, so that the (private) name does
    # not become an attribute of this module.
    from pydrake.common import _MangledName

    return _MangledName.module_getattr(
        module_name=__name__, module_globals=globals(), name=name
    )
