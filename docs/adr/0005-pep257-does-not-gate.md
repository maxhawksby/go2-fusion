# pep257 does not gate, flake8 does

Date: 2026-12-07

## Context

The build check (`.github/workflows/ros_build.yaml`) skipped the flake8 and pep257 tests, so the auto mapper's lint tests failed on `master` while the check stayed green (#123). On 2026-12-07, run from each package folder in `ros:humble-ros-base`:

- flake8 found 2 errors in the whole repo: a merge left `SHUTDOWN_ACCEPT_WAIT_SEC` twice in `src/go2_auto_mapper/go2_auto_mapper/explorer.py`, and `src/front_leg_controller/setup.py` had one bad indent.
- pep257 found errors only in `go2_auto_mapper`: about 340 of them, all about docstring shape. The rule with the most hits, D213, wants the summary on the line after the opening quotes. The team writes it on the same line.

Eight open pull requests change `explorer.py` or `recovery.py`. Reshaping every docstring in those files would give each of them merge conflicts and would not change what Oak does.

## Decision

flake8 gates again: the build check runs it on every Python package that has a `test_flake8.py`. pep257 does not gate. The build check skips it, and `go2_auto_mapper` has no pep257 test. uncrustify (C++) stays skipped until the C++ packages are cleaned up.

## Consequences

flake8 catches leftovers like the duplicated constant before they merge. An open pull request that adds a flake8 error now fails the build check until it fixes that error. Docstring style is up to the author. To make pep257 gate later, fix one package and add its test back in a branch nobody else is editing.
