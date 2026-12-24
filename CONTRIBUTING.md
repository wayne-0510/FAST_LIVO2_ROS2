# Contributing

Issues and pull requests are welcome, in English or Traditional Chinese.

Build as described in the [README](README.md#build). Run the tests listed in the
[development guide](docs/development.md#tests) before opening a pull request.

- Keep `fast_livo_core` free of ROS headers.
- Run `regression/run.sh` if you touch the core and have the datasets. CI cannot do it, so say in the pull
  request whether you ran it.
- Changes that alter the estimator's results must be off by default and come with an ATE comparison.
- Do not build with `-march=native` on x86_64; the [guide](docs/development.md#compiler-flags) explains why.
- Start new source files with `SPDX-License-Identifier: GPL-2.0-only`. Never remove an upstream notice; if you change
  such a file, extend the note below it.
- Add user-visible changes to the [changelog](CHANGELOG.md).

By contributing you agree that your work is licensed under GPL-2.0.
