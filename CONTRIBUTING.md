# Contributing to Nurbix

Thank you for wanting to help. Bug reports, models that break something, translations and
code are all welcome.

## Reporting a problem
**Help ▸ Report a problem…** in the program prepares a report with your version and system.
Attach the model (or the smallest one that shows the problem) when you can.

## Changing the code
- Build and test: `cargo test --workspace --release`. Keep `cargo fmt --all` and
  `cargo clippy --workspace --all-targets --release -- -D warnings` clean.
- One change per pull request, with a test that fails without it where that is possible.
  Kernel changes (booleans, fillets, shells, tessellation) should also leave the sweeps in
  `crates/step/examples/exact_sweep.rs` no worse; say what they gave.
- New user-facing strings go through `tr()`, with their Turkish in `crates/app/src/i18n_tr.rs`.
- The README's translations (`docs/readme`) and its gallery are generated: change the tables
  in `scripts/readme_i18n.py` and run it (CI checks they are up to date). Better wording in
  your language is a welcome contribution.
- After changing dependencies run `python3 scripts/notices.py` (CI checks
  `THIRD-PARTY-NOTICES.txt`). Dependencies must be under licences compatible with the GNU GPL
  version 3.
- Do not copy code from other projects unless its licence allows it under the GPL version 3,
  and then say where it comes from in the module's documentation.

## Licence of contributions (contributor licence agreement)
Nurbix is published under the GNU General Public License, version 3 or later. So that the
project can also be offered under other terms later (for example a commercial licence next
to the GPL), every contribution is made under the agreement below. A pull request whose
description contains the line

    I agree to the Nurbix contributor licence agreement in CONTRIBUTING.md.

is taken as your acceptance, for that and your later contributions.

> **DRAFT** — to be reviewed by a lawyer before the first outside contribution is accepted.

1. *Definitions.* "You" is the person or entity making a contribution. "Contribution" is any
   work (code, documentation, translation, data, artwork) you submit to the Nurbix project.
   "The maintainer" is Serhat Bilal, the copyright holder of Nurbix, and anyone the
   maintainer transfers the project to.
2. *Copyright licence.* You keep the copyright in your contribution. You grant the maintainer
   a perpetual, worldwide, non-exclusive, no-charge, royalty-free, irrevocable licence to use,
   reproduce, modify, prepare derivative works of, publicly display, sublicense and
   distribute your contribution and such derivative works, under the GNU GPL and under any
   other terms, including proprietary ones.
3. *Patent licence.* You grant the maintainer and every recipient of Nurbix a perpetual,
   worldwide, non-exclusive, no-charge, royalty-free, irrevocable licence under your patent
   claims that your contribution necessarily infringes, alone or combined with Nurbix, to
   make, use, sell, offer for sale, import and otherwise transfer it.
4. *Your rights to contribute.* You confirm that the contribution is your own original work
   or that you have the right to submit it under these terms (and, where your employer has
   rights in it, that you have their permission), and you identify in the contribution any
   part that comes from elsewhere, with its licence.
5. *No warranty.* Unless you say otherwise in writing, your contribution is provided as is,
   without warranties or conditions of any kind.
6. *Open source stays.* Every version of Nurbix that includes your contribution and is
   published by the maintainer as open source remains available under the GNU GPL version 3
   or later.

---

## Katkı (Türkçe özet)
Hata bildirimleri, sorun çıkaran modeller, çeviriler ve kod memnuniyetle karşılanır. Nurbix
GNU GPL sürüm 3 ya da sonrası altında yayımlanır. İleride GPL'nin yanında başka koşullarla
(örneğin ticari lisansla) da sunulabilmesi için katkılar yukarıdaki katkı sözleşmesiyle
alınır: katkının telifi sizde kalır, proje sahibine onu GPL ve başka koşullarla dağıtma izni
verirsiniz. Çekme isteğinin açıklamasına yukarıdaki satırı eklemeniz kabul sayılır. Metin
taslaktır; ilk dış katkı kabul edilmeden önce avukata incelettirilecektir.
