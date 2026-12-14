# Building

To use the ARM compiler, "/opt/arm-gnu/bin" needs to be added to PATH. The firmware can then be built with
"cmake --build fw-f103/build-release". Host unit tests are built with "cmake --build fw-f103/build-host" and run with
"./fw-f103/build-host/tests". `fw-u5g9/` uses the same presets; its host tests run with
"ctest --test-dir fw-u5g9/build-host". `fw-esp32s3/` builds with ESP-IDF v6.1 (see its README).

Further project notes live in `rules/`.

# Git workflow

- Do work on feature branches off `master`, not on `master` directly.
- Keep history linear: rebase onto `master` and merge with fast-forward only. No merge commits.

# Commits

- Commits should be atomic: one logical change per commit.
- The subject starts with the component being changed, e.g. "bms: Change foo", "front: Implement bar",
  "hal/can: Fix baz". Use "*:" for changes spanning many components. See `git log` for examples.
- Commits updating `.claude/` use the "claude:" prefix.
- The body may be omitted entirely for trivial commits. Keep it terse for bigger commits.

# Comments and prose

- Use British English.
- Use ASCII only: no em-dashes, arrows, emojis, or other non-ASCII characters.
- Be terse and assume a technical audience. Don't state the obvious and avoid repetition.
