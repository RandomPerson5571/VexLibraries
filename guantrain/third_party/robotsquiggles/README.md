# Robot Squiggles

Vendored from https://github.com/baylessj/robotsquiggles at commit
`d512114a6d33857ce5bbcc4b51e0018f076e9ca3` (MIT; see `LICENSE`).

The headers are under `include/guantrain/detail/squiggles`, and the library
sources are under `src/guantrain/squiggles`. The upstream demo, tests,
visualization tools and CMake files are excluded. The template compiles the
sources directly.

Local patches:

- Add missing standard library includes to `constraints.hpp` and `math/utils.hpp`.
- Initialize gradient-descent maximum values for builds with `-Werror`.
- Include the final segment endpoint in `_generate`; upstream drops the final
  point as though another segment always follows.
- Use `ceil` for the final resampling step so fractional durations reach the
  exact, stationary endpoint through `get_point_at_time`'s endpoint clamp.

- Namespace symbols, header guards and include paths for library coexistence.
- Use C++20's standard interpolation function and give the polymorphic
  physical model a virtual destructor.
