# Dağıtım, lisanslama ve tersine mühendisliğe karşı koruma

Bu rapor Nurbix'in son kullanıcıya nasıl ulaştırılacağını, hangi lisans durumunda
olduğunu ve derlenmiş uygulamanın kopyalanmaya / tersine çevrilmeye karşı ne kadar
korunabileceğini inceler. Ölçümler 2026-11-26 tarihli `master` dalında alınmıştır.

> **Güncel durum (2026-12-03):** Karar değişti: Nurbix **özgür ve açık kaynak, GPL-3.0-or-later**
> olarak yayımlanır (PLAN 169); herkese açık depo tek temiz commit'le başlar. Aşağıdaki
> kapalı kaynak/EULA notları ve bu belgedeki gizleme önerileri artık geçerli değildir;
> tarihçe olarak duruyor.
>
> **Eski durum (2026-11-26):** Karar: ilk aşamada **kapalı kaynak,
> ücretsiz erken erişim (freeware)**; ücretli lisans ileride, ayrı bir sürümle. Yapılanlar:
> `LICENSE` (İngilizce + Türkçe son kullanıcı lisansı taslağı; avukata inceletilmeli),
> paketlerde `license = "LicenseRef-Nurbix-EULA"` ve `publish = false`,
> `THIRD-PARTY-NOTICES.txt` (401 bileşen, `scripts/notices.py` ile üretilir, CI denetler),
> sürüm paketinde ikisi de var; güncelleme bildirimi (GitHub, günde bir, kapatılabilir);
> Hakkında ve karşılama kartında "Beta" etiketi. §2.1'deki çelişki bu kararla kapandı.
> Not: güncelleme bildirimi GitHub'ın herkese açık sürüm listesini okur; depo özel kaldıkça
> cevap alamaz ve sessiz kalır (sürümleri yayımlarken sürümlerin açık olduğu bir depo gerekir).

---

## 1. Özet ve öncelik sırası

Nurbix teknik olarak kapalı kaynak dağıtıma çok uygun: **saf Rust, tek bir statik
çalıştırılabilir dosya, hiçbir GPL/LGPL çalışma-zamanı bağımlılığı ya da yerel (C/C++)
kütüphane bağı yok** (OCCT'ye bağlanmıyoruz; `occt.rs` yalnızca OCCT'nin `.brep` metin
formatını *okuyan* bir ayrıştırıcı). Yani bir GPL bulaşması riski yok ve ikili dosya tek
başına taşınabiliyor.

İki açık var, ikisi de kolay kapatılır:

| # | Konu | Durum | Öncelik |
|---|------|-------|---------|
| 1 | **Lisans çelişkisi**: tüm paketler `Cargo.toml`'da `MIT OR Apache-2.0` ilan ediyor ama depoda LICENSE dosyası yok | Kapalı kaynak istemekle çelişiyor | **Yüksek** — karar gerekiyor |
| 2 | **Sertleştirilmemiş ikili**: `release.yml` düz `cargo build --release` yapıyor → 41 MB, strip edilmemiş, ev dizini yolları ve tüm sembol adları sızıyor | Düzeltilmedi | **Yüksek** — tek seferlik |
| 3 | Üçüncü taraf lisans bildirimi (NOTICE) yok | Yok | Orta |
| 4 | Gerçek sembol/mantık gizleme (obfuscation / DRM) | Yok | Düşük (değer/maliyet dengesine bağlı) |

Önerilen sıra: önce (1) lisans kararını ver, sonra (2) sertleştirilmiş derleme
ayarlarını kalıcı yap, sonra (3) NOTICE üret, en sona (4).

---

## 2. Lisans durumu

### 2.1 Projenin kendi ilanı — çelişki

Tüm 14 workspace paketi `Cargo.toml`'da şunu ilan ediyor:

```toml
license = "MIT OR Apache-2.0"
```

Ama depoda `LICENSE`, `LICENSE-MIT`, `LICENSE-APACHE` ya da `COPYING` **yok**. Bu iki
sorun doğuruyor:

- **Niyetle çelişiyor.** MIT/Apache, herkesin kaynağı alıp değiştirip (kapalı kaynak
  dahil) yeniden dağıtmasına izin veren izin-verici (permissive) lisanslardır. "Tersine
  çevrilmeye karşı koruma" ve kapalı dağıtım istiyorsan, projenin kendisini izin-verici
  ilan etmek bu hedefin tam tersidir. Depo şu an özel (serhatBilal/Nurbix), yani kaynak
  görünmüyor; ama birine ikili + bir kopya verdiğinde `Cargo.toml`'daki bu satır "bu yazılım
  MIT/Apache" demeye devam eder.
- **Eksik.** `license = "MIT OR Apache-2.0"` denip metin konmazsa lisans zaten geçersiz /
  belirsizdir.

**Karar verilmesi gereken:** Nurbix nasıl lisanslanacak?

1. **Tescilli / kapalı (öneri, "koruma" hedefine uyan tek seçenek).** `Cargo.toml`'daki
   `license = "MIT OR Apache-2.0"` satırlarını kaldırıp yerine
   `license = "LicenseRef-Proprietary"` (ya da `publish = false` + lisanssız) koy, köke
   kendi son-kullanıcı lisans sözleşmeni (EULA) yazan bir `LICENSE` dosyası ekle. Kaynağı
   kimseye verme; yalnızca ikili dağıt.
2. **Açık kaynak.** Gerçekten MIT/Apache istiyorsan LICENSE-MIT ve LICENSE-APACHE
   dosyalarını ekle — ama o zaman tersine mühendislik koruması konusu anlamsızlaşır (kaynak
   zaten herkese açık olur).

Bu iki yol birbirini dışlıyor. Hafızadaki not da bu çelişkiyi işaret ediyordu; rapor onu
burada resmî olarak koyuyor. **Bu benim tek başıma vereceğim bir karar değil — senin
tercihini bekliyorum.**

### 2.2 Üçüncü taraf bağımlılıkların lisansları — temiz

416 üçüncü taraf paketi tarandı. Hepsi izin-verici ve kapalı dağıtımla uyumlu:

- Çoğunluk `MIT OR Apache-2.0`, `MIT`, `Apache-2.0`, `BSD`, `Zlib`, `Unicode-3.0`,
  `Unlicense`.
- İçinde kopyalı (copyleft) seçenek barındıran **çift lisanslı** iki paket var ve ikisinde
  de izin-verici kolu seçmek serbest, yani risk yok:
  - `self_cell` — `Apache-2.0 OR GPL-2.0-only` → Apache-2.0 kolunu alıyoruz (egui/epaint
    getiriyor).
  - `r-efi` — `MIT OR Apache-2.0 OR LGPL-2.1-or-later` → yalnızca UEFI hedeflerinde,
    normal derlemenin bağımlılık ağacında yok.
- **Saf GPL/LGPL/MPL bağımlılığı yok. Yerel C/C++ bağı, kripto (ring/openssl) bağı yok.**
  Workspace paketlerinin hiçbirinde `build.rs` ile `cc`/`pkg-config`/`links` kullanımı yok.

Sonuç: İkiliyi kapalı dağıtmanın önünde bağımlılık kaynaklı hiçbir lisans engeli yok.
Yalnızca izin-verici lisansların istediği **atıf (attribution)** yükümlülüğü var — bunu
(3)'teki NOTICE dosyası karşılar.

### 2.3 Yapılacaklar (lisans)

- [ ] Projenin lisansına karar ver (§2.1). Kapalıysa `Cargo.toml` satırlarını değiştir ve
      EULA ekle.
- [ ] `cargo install cargo-about` ile üçüncü taraf lisans metinlerini toplayıp bir
      `THIRD-PARTY-NOTICES.md` üret; dağıtım paketine ekle (izin-verici lisansların atıf
      şartı). `cargo about generate` bunu tek komutla yapar.
- [ ] İsteğe bağlı: `cargo deny` ile bir lisans beyaz-listesi tanımla, ileride kopyalı bir
      bağımlılık sızarsa CI'da yakalansın.

---

## 3. Dağıtım

### 3.1 Bugünkü durum

- `.github/workflows/release.yml` bir `vX.Y.Z` etiketinde Linux (x86_64), Windows
  (x86_64) ve macOS (arm64) için derliyor ve GitHub release olarak yayımlıyor.
- Derleme komutu düz `cargo build --release -p nurbix`. Ek sertleştirme yok.
- Tek dosya: statik Rust ikilisi, yanında yerel kütüphane gerektirmiyor (pencere/GPU için
  işletim sisteminin kendi sürücüleri yeterli).

### 3.2 Sorun: ikili fazladan bilgi sızdırıyor ve büyük

Mevcut `target/release/nurbix` (Linux) üzerinde ölçüldü:

- **41 MB**, **strip edilmemiş** (`not stripped`).
- İçinde **715** adet `/home/serhat/...` yolu (panik mesajları ve `file!()` makroları),
  derleyeni yapan makinenin dizin yapısını açık ediyor.
- **3698** adet `nurbix_brep::...` sembol adı — iç modül/fonksiyon isimleri (`fillet`,
  `chain_of`, `rolled_chain`...) okunabiliyor; tersine çeviren için yol haritası.

### 3.3 Sertleştirilmiş derleme (ölçülmüş sonuç)

Şu ortam değişkenleriyle yeniden derlendi:

```
CARGO_PROFILE_RELEASE_STRIP=symbols
CARGO_PROFILE_RELEASE_LTO=fat
CARGO_PROFILE_RELEASE_CODEGEN_UNITS=1
RUSTFLAGS="--remap-path-prefix=$HOME=~ --remap-path-prefix=$PWD=nurbix"
```

Sonuç:

| | Önce | Sonra |
|---|---|---|
| Boyut | 41 MB | **26 MB** |
| Strip | hayır | **evet** |
| `/home/serhat` yolu | 715 | **0** |
| `nurbix_brep::` sembolü | 3698 | **0** |

Bunu kalıcı yapmak için en temizi `Cargo.toml`'a bir release profili eklemek:

```toml
[profile.release]
strip = "symbols"      # sembol adlarını ve ev-dizini yollarını kaldırır
lto = "fat"            # bağlantı-zamanı optimizasyon: daha küçük, modül sınırlarını siler
codegen-units = 1      # biraz daha küçük/hızlı, derleme yavaşlar
panic = "abort"        # panik iz-sürme kodunu atar (binaları küçültür; ister kullan)
```

Kaynak yollarının panik mesajlarında kalanları için `release.yml`'de global
`RUSTFLAGS: "--remap-path-prefix=..."` da eklenmeli (CI'da `$HOME` runner'a göre değişir;
`--remap-path-prefix=${{ github.workspace }}=nurbix` ve `$HOME` eşlemesi).

> Not: `panic = "abort"` kullanırsan, ileride bir yerde `catch_unwind` ile panik yakalamak
> isteyeceksen (ör. eklenti/плugin çökmesini izole etmek) uyumsuz olur. Şu an workspace'te
> `catch_unwind` kullanımı yok, yani güvenli; ama bir karar noktası.

### 3.4 Yapılacaklar (dağıtım)

- [ ] `Cargo.toml`'a sertleştirilmiş `[profile.release]` ekle (§3.3).
- [ ] `release.yml`'ye `--remap-path-prefix` içeren `RUSTFLAGS` ekle.
- [ ] Release paketine `THIRD-PARTY-NOTICES.md` ve (kapalıysa) `LICENSE`/EULA koy.
- [ ] İsteğe bağlı: her platform ikilisinin SHA-256 özetini release notuna ekle (bütünlük).
- [ ] İsteğe bağlı: imzalama — Windows için Authenticode, macOS için `codesign` +
      notarization. İmzasız ikili macOS'ta Gatekeeper, Windows'ta SmartScreen uyarısı
      verir; son kullanıcı deneyimi için önemli (korumadan çok güven meselesi).

---

## 4. Tersine mühendisliğe karşı koruma

### 4.1 Rust ne kadar korur, ne kadar korumaz

- **İyi haber:** Rust yerel makine koduna derlenir; .NET/Java gibi bytecode ya da Python
  gibi kaynak/bytecode taşımaz. Yani "decompile edip neredeyse kaynağı geri al" mümkün
  değildir; elde edilen şey disassembly'dir, okuması çok daha zordur. Strip edilince
  fonksiyon adları da gider (§3.3).
- **Kötü haber:** Hiçbir yerel ikili %100 korunamaz. Strip'ten sonra bile ikilide kalanlar:
  - **String sabitleri** — arayüz metinleri (`i18n_tr.rs`'deki Türkçe/İngilizce metinler
    dahil), hata mesajları, dosya format imzaları. Bunlar `strings` ile okunur.
  - **Program mantığı** — kararlı bir tersine mühendis zamanla algoritmaları çıkarabilir.
    NURBS/brep çekirdeği asıl değerli kısım; buna karşı tek gerçek koruma onu istemciye hiç
    vermemektir (bkz. §4.3).

### 4.2 Katman katman seçenekler (değer/maliyet)

1. **Temel (ücretsiz, öneri — hemen yap):** §3.3'teki strip + remap + LTO. Sembolleri ve
   ev-dizini izlerini siler. Çoğu ürün için yeterli caydırıcılık.
2. **Orta (düşük maliyet):** Rust için `cargo-obfuscate` benzeri araçlar olgun değil; pratik
   olan, hassas string sabitlerini (varsa lisans anahtarı doğrulama metni gibi) çalışma
   zamanında çözülen bir biçimde saklamak. Nurbix'te şu an saklanacak sır yok.
3. **Yüksek (yüksek maliyet, kırılgan):** Ticari paketleyiciler/koruyucular (VMProtect,
   Themida — Windows), anti-debug. Bunlar antivirüs yanlış-pozitifi, çökme ve bakım yükü
   getirir; genelde ancak lisans/DRM zorlaması gereken ürünlerde değer. Nurbix için şu
   aşamada **önerilmez**.

### 4.3 Asıl koruma: değerli mantığı istemciden ayır

Tersine mühendisliğe karşı en sağlam yol, korunması istenen kısmı kullanıcının eline hiç
vermemektir. Nurbix'te bunu mümkün kılan yapı zaten var:

- **MCP sunucusu** (`nurbix mcp`) ve **`convert`/`info` komutları** çekirdeği baş-sız
  (headless) çalıştırabiliyor. İstenirse çekirdek bir **sunucu/servis** olarak çalıştırılıp
  masaüstü uygulama ince bir istemciye dönüştürülebilir; brep/NURBS algoritmaları
  kullanıcının makinesine hiç inmez. Bu, lisans-anahtarı DRM'inden çok daha güçlü bir
  korumadır ama mimari ve altyapı (barındırma, gecikme, çevrimdışı çalışmama) maliyeti
  yüksektir. Bir sonraki büyük iş kalemi olarak değerlendirilebilir; bugünkü kapsamda değil.

### 4.4 Lisans anahtarı / aktivasyon (ayrı bir iş)

"Kopyalanmaya karşı koruma" eğer "lisanssız çalışmasın" demekse, bu tersine mühendislikten
ayrı bir konudur ve ayrı bir iş kalemidir: çevrimiçi aktivasyon ya da imzalı lisans dosyası
(ör. Ed25519 ile imzalı, uygulamaya gömülü açık anahtarla doğrulanan bir `.lic`).
İstenirse planlanır; mevcut kodda hiç yok.

---

## 5. Kısa yol haritası

1. **Lisans kararı** (§2.1) — senin tercihin. Kapalıysa `Cargo.toml` + EULA.
2. **Sertleştirilmiş `[profile.release]` + CI `RUSTFLAGS`** (§3.3) — tek seferlik, ölçülmüş
   kazanç (41→26 MB, sızıntı yok).
3. **`THIRD-PARTY-NOTICES.md`** (`cargo about`) + release paketine lisans dosyaları (§2.3).
4. İsteğe bağlı: ikili imzalama (macOS/Windows), SHA-256 özetleri (§3.4).
5. İleride, isteğe bağlı ve büyük: çekirdeği servis olarak ayırma (§4.3) ya da lisans
   aktivasyonu (§4.4).

Adım 2 ve 3 bu depoda hemen uygulanabilir; adım 1 karar bekliyor; 4 ve 5 ayrı iş kalemleri.
