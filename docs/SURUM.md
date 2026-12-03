# Sürüm çıkarma kontrol listesi

Her sürüm bu adımlardan geçer. Sürüm adları [Semantic Versioning](https://semver.org)'e
uyar: ilk genel sürüm `0.1.0-beta.1`, düzeltmeler `0.1.0-beta.2`, … Tire içeren bir sürüm
GitHub'da "ön sürüm" olarak yayımlanır.

## 1. Hazırlık
- [ ] `master` temiz ve güncel: `git status`, `git pull`.
- [ ] Bağımlılık değiştiyse üçüncü taraf bildirimi: `python3 scripts/notices.py`
      (CI `--check` ile denetler; eskiyse CI kırılır).
- [ ] Demolar değiştiyse örnek projeler: `cargo build --release -p nurbix && sh scripts/samples.sh`.
- [ ] `CHANGELOG.md`'nin "Unreleased" bölümü bu sürümde değişenleri doğru ve okunur anlatıyor
      (kullanıcının anlayacağı dille; gerekirse en üste kısa bir "öne çıkanlar" paragrafı).

## 2. Sürüm numarası ve tarih
```sh
python3 scripts/release.py prepare 0.1.0-beta.1
```
Cargo.toml'a sürümü yazar, değişiklik günlüğünde "Unreleased"ı `## 0.1.0-beta.1 (tarih)`
yapar ve üstüne yeni, boş bir "Unreleased" açar.

## 3. Denetimler (yerelde)
- [ ] `cargo fmt --all -- --check`
- [ ] `cargo clippy --workspace --all-targets -- -D warnings`
- [ ] `cargo test --workspace --release`
- [ ] `sh crates/py/tests/run.sh` (Python modülü)
- [ ] `python3 scripts/release.py notes 0.1.0-beta.1` metni okunur mu?
- [ ] Kalite turu: `sh scripts/qa.sh` (bütün demolar iki dil ve iki temada, dosya derlemi,
      Türkçe karakterli yollar, küçük pencere, büyük ölçek; hata yoksa çıkış 0). Ardından
      `target/qa/sheet-*.png` temas sayfalarına göz atılır: kesik, taşan ya da çevrilmemiş metin.

## 4. Etiket ve derleme
```sh
git commit -am "Release 0.1.0-beta.1"
git tag v0.1.0-beta.1
git push origin master v0.1.0-beta.1
```
Etiket `.github/workflows/release.yml`'yi başlatır: Linux (Ubuntu 22.04 tabanlı ikili ve
AppImage), Windows (taşınabilir zip ve kurulum programı) ve macOS (evrensel `.app`) derlenir,
her dosyanın `.sha256` özeti çıkar ve sürüm, değişiklik günlüğündeki metniyle yayımlanır.

## 5. Yayımlamadan önce
- [ ] **VirusTotal:** depoda `VT_API_KEY` sırrı tanımlıysa iş akışı her paketi gönderir ve
      rapor bağlantılarını yazar; değilse dosyalar virustotal.com'a elle yüklenir. İmzasız
      programlarda bir iki antivirüsün yanlış alarm vermesi olağandır; çoğunluk işaretliyorsa
      yayımlamadan önce incelenir (gerekirse ilgili firmaya yanlış alarm bildirilir).
- [ ] **Gerçek makinelerde deneme** (en az): Windows 10 ya da 11 (kurulum programı ve zip),
      macOS (Apple Silicon ve mümkünse Intel), Ubuntu 22.04 ya da 24.04 (AppImage). Her birinde:
      açılış, karşılama kartı, bir örnek açma, kaydetme ve yeniden açma, STEP içe aktarma ve
      dışa aktarma, Yardım ▸ Kullanım kılavuzu.
- [ ] Bir şey bozuksa: düzelt, `0.1.0-beta.2` ile 2. adımdan yeniden.

## 6. Yayından sonra
- [ ] Web sitesinin indirme sayfası ve `latest.json` (güncelleme bildirimi) yeni sürümü
      gösteriyor (site açıldıktan sonra, kalem 144 ve 151).
- [ ] Duyuru (lansman sürümlerinde, kalem 156).
- [ ] Gelen sorun bildirimleri ve çökme raporları izlenir; gerekirse hızlı bir düzeltme sürümü.
