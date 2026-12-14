# Coding standards

* **C++20**, standard library only in the framework. No exceptions on the per-frame path;
  `Status` / `Result<T>` for set-up code.
* **Formatting:** `.clang-format` (Google base, 120 columns). **Static analysis:** `.clang-tidy`
  (bugprone, performance, clang-analyzer) and cppcheck.
* **Naming:** types `PascalCase`; functions, variables and files `snake_case`; private members
  end in `_`; constants `kName`. Namespaces: `fd` (core, skeleton) and `fd::anim`, `fd::attach`,
  `fd::ik`, `fd::proc`, `fd::phys`, `fd::interact`, `fd::retarget`, `fd::mm`, `fd::rigs`.
* **Headers** carry the documentation: a block comment on what the module is for and the
  trade-offs, and a comment on every non-obvious function. Comments say *why*, not *what*.
* **Per-frame code does not allocate** after warm-up (keep scratch buffers as members and
  `resize`, never `push_back` per frame). The `alloc/` test enforces this for the full pipeline.
* **Determinism:** no fast-math, no unordered containers on the frame path, stable sorts only
  (`fd::insertion_sort` for small arrays).
* **Rig independence:** never assume identity bind rotations, bone names or bone counts in the
  framework. New features get tests on both `BindStyle`s.
* **Tests:** every change ships with tests in the matching suite (`tests/test_<module>.cpp`,
  names `suite/what it checks`). A new check should fail when the behaviour is broken — add a
  line to `tools/mutation_check.py` for important invariants.
* **Warnings:** `-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast -Wdouble-promotion ...`
  (GCC/Clang) and `/W4 /permissive-` (MSVC) must stay clean with warnings as errors.
