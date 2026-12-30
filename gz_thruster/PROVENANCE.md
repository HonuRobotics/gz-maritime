`src/Thruster.cc` and `src/Thruster.hh` are vendored from gz-sim:

    https://github.com/gazebosim/gz-sim
    tag gz-sim10_10.5.0, path src/systems/thruster/

Vendored verbatim in the commit that added them, so `git log -p src/` shows
our delta and nothing else. To see it against a newer upstream:

    curl -sSL https://raw.githubusercontent.com/gazebosim/gz-sim/<newtag>/src/systems/thruster/Thruster.cc \
      | diff -u - src/Thruster.cc

Keep the delta small and additive. It is intended to go upstream, and the
file has been nearly static across releases — one line changed between
10.4.0 and 10.5.0.

Deltas:

1. `<i_gain>` and `<d_gain>` were read only when the element was absent
   (`if (!_sdf->HasElement("i_gain"))`), so a value given in SDF was
   ignored. The two conditions lost their `!`. gz-sim `main` has the same
   fix.
2. The class comment in `Thruster.hh` is the reference for the parameters,
   so it was completed and corrected against the code: the sign in the
   formula for `Kt`, what the deadband topic does, clamping, the defaults,
   and `<power_load>` and `<battery_name>`. Comments only.
