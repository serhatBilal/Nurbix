<!-- Thank you! Please fill this in; CONTRIBUTING.md has the details. -->

## What this changes and why


## Checks
- [ ] `cargo fmt --all`, `cargo clippy --workspace --all-targets -- -D warnings` and
      `cargo test --workspace --release` pass
- [ ] a test that fails without this change (where that is possible)
- [ ] a line under "Unreleased" in `CHANGELOG.md` (for changes users notice)
- [ ] new interface strings go through `tr()`, with their Turkish in `crates/app/src/i18n_tr.rs`
- [ ] kernel changes: the sweeps in `crates/step/examples/exact_sweep.rs` are no worse (say what they gave)

## Licence
<!-- Keep this line: pull requests cannot be merged without it. -->
I agree to the Nurbix contributor licence agreement in CONTRIBUTING.md.
