# Yayın süreci: ilk genel sürümden lansmana

Bu belge Nurbix'in ilk genel (özgür ve açık kaynak, GPL-3.0-or-later; 2026-12-03 kararı) sürümünün baştan sona nasıl çıkacağını
tasarlar: hangi işler var, hangisi kimde, neyin neye bağlı olduğu, hangi sırayla. Kalemlerin
numaraları `PLAN.md`'deki "Yayın" bölümüyle aynıdır.

İşaretler: **[ben]** kodda / dosyada yapabileceğim, **[sen]** hesap, ödeme, hukuk ya da gerçek
makine gerektiren, **[ikimiz]** benim hazırlayıp senin onaylayacağın ya da yayına alacağın.

---

## Faz A — Yayın öncesi olmazsa olmazlar (kod) — hemen başlanabilir

Denetimde (2026-11-26) bulunan, kullanıcıya ulaşan ilk sürümde olması şart olanlar.

| # | İş | Neden şart | Kim |
|---|----|-----------|-----|
| 135 | Windows'ta konsol penceresi açılmaması (`windows_subsystem`); komut satırı (`convert`, `info`, `mcp`) için terminale bağlanma | Bugün GUI'nin arkasında siyah bir konsol açılıyor | ben |
| 136 | Çökme yönetimi: panik yakalayıcı, çökme raporu dosyası, kullanıcıya "şu dosyayı gönderin" iletişim kutusu; oturum günlüğü | Bugün Windows'ta program iz bırakmadan kapanır | ben |
| 137 | GPU yedeği: donanım bağdaştırıcısı bulunamazsa yazılım bağdaştırıcısıyla (Windows WARP, Linux llvmpipe) yeniden deneme; o da olmazsa açıklayıcı ileti | Sanal makine, uzak masaüstü, eski kartlarda program açılmıyor | ben |
| 138 | Linux uyumluluğu: eski glibc'li derleme (Ubuntu 22.04 tabanı), AppImage paketi | Bugünkü ikili Ubuntu 22.04 / Debian 12 / Mint 21'de çalışmaz (glibc 2.39 istiyor) | ben |
| 139 | macOS evrensel ikili (Intel + Apple Silicon) | Bugün yalnızca Apple Silicon | ben |
| 140 | Yardım menüsü: Kullanım kılavuzu, Klavye kısayolları penceresi, Sorun bildir (sürüm ve sistem bilgisi hazır), Web sitesi | Kullanıcının yardım ve geri bildirim yolu yok | ben (site adresi 146'ya bağlı) |
| 141 | Örnek dosyalar ve karşılama kartında "Örnek aç" | Yeni kullanıcı boş ekranla kalıyor; eğitimler de bunlara dayanacak | ben |
| 142 | Windows kurulum programı (Başlat menüsü kısayolu, `.nbx` ilişkilendirme, kaldırma) + taşınabilir zip; her paket için SHA-256 özeti | Zip içindeki tek exe, son kullanıcı için profesyonel değil | ben |
| 143 | Sürüm süreci: sürüm adı (öneri `0.1.0-beta.1`), sürüm notları, adım adım yayın kontrol listesi, VirusTotal kontrolü | İmzasız ikililer antivirüs uyarısına takılabilir; her sürüm aynı adımlardan geçmeli | ben |
| 144 | Güncelleme kontrolünü kendi siteye taşıma (`https://<alan-adı>/latest.json`) | Bugün özel GitHub deposunu soruyor ve cevap alamıyor | ben (146–148'e bağlı) |
| 145 | Yayın öncesi kalite turu: tüm demoların ekran görüntüsü, dosya derlemi, Türkçe karakterli/uzun yollar, yüksek DPI, açık/koyu tema, iki dil; ardından gerçek makinelerde test | Kullanıcıya ilk izlenim | ben + sen (gerçek Windows / macOS / Linux makineleri, birkaç beta testçi) |

## Faz B — Hukuk, ad ve hesaplar — Faz A ile paralel

| # | İş | Kim |
|---|----|-----|
| 146 | Ad ve marka araştırması: "Nurbix" TÜRKPATENT, EUIPO, USPTO'da tescilli mi; alan adı seçimi ve alımı (öneri: `.com` ya da `.app`, Cloudflare Registrar maliyet fiyatına satar) | sen (araştırma listesini ben hazırlarım) |
| 147 | Sözleşmenin (LICENSE) avukat incelemesi; gizlilik politikası (KVKK ve GDPR: site, güncelleme kontrolü, sorun bildirme) | sen (taslakları ben yazarım) |
| 148 | Barındırma kararı: site için statik barındırma (Cloudflare Pages / Netlify, ücretsiz); indirme dosyaları için Cloudflare R2 ya da herkese açık bir sürüm deposu (Pages tek dosyada 25 MB sınırı koyar, ikililer ~30 MB); destek e-posta adresi | sen karar ve hesap, ben kurulum adımları |
| 149 | (İsteğe bağlı, ücretli) Kod imzalama: Windows sertifikası (SmartScreen uyarısını kaldırır), Apple Developer (yıllık 99 $, Gatekeeper uyarısını kaldırır) | sen |

## Faz C — Web sitesi

| # | İş | Kim |
|---|----|-----|
| 150 | Site: ana sayfa, özellikler, ekran görüntüleri, indirme sayfası (işletim sistemini tanır, SHA-256 ve sürüm notlarıyla), sürüm geçmişi, lisans (GPL 3), gizlilik, iletişim; Türkçe + İngilizce; SEO (başlıklar, OpenGraph görselleri, site haritası); hızlı ve hafif statik site; çerezsiz | ben |
| 151 | Yayın otomasyonu: sürüm etiketi → üç platformda derleme → dosyaların indirme sunucusuna yüklenmesi → `latest.json` ve indirme sayfasının güncellenmesi | ben (hesap erişimi sende) |

## Faz D — Belgeler, görseller, eğitimler

| # | İş | Kim |
|---|----|-----|
| 152 | Kullanım kılavuzu web'de: Türkçe + İngilizce, görselli, aranabilir; KULLANIM.md'den yeniden düzenlenmiş, başlangıç → ileri | ben |
| 153 | Görseller: yüksek çözünürlüklü ekran görüntüleri (açık/koyu tema, iki dil), tanıtım görselleri, sosyal medya kartları | ben (uygulamanın kendi ekran görüntüsü aracıyla) |
| 154 | Başlangıç eğitimleri, adım adım metin + görsel: ilk parça, sketch → extrude, fillet ve pah, delik ve desen, montaj, teknik resim, CAM, 3B baskı, yapay zekâ (MCP) ve Python | ben |
| 155 | Video eğitimler: senaryolar ve çekim listesi | ben senaryo, sen ekran kaydı ve seslendirme |

## Faz E — Lansman ve sonrası

| # | İş | Kim |
|---|----|-----|
| 156 | Lansman: duyuru metinleri (Reddit r/cad, r/hobbycnc, r/3Dprinting, r/rust; Hacker News "Show HN"; Türk mühendislik ve maker toplulukları; LinkedIn; YouTube), Product Hunt; lansman günü kontrol listesi | ben metinler, sen paylaşım |
| 157 | Sonrası: sorun bildirme kanalı, SSS, yol haritası sayfası; ilk hafta hata düzeltme sürümleri (`beta.2`, …) | ikimiz |

---

## Sıra ve bağımlılıklar

```
Faz A (135–143, 145 ilk tur) ──────────────┐
Faz B (146–149, sen) ──┬───────────────────┤
                       └─► 144, 140'taki site bağlantısı
                       └─► 150–151 (site ve yayın) ──► 152–154 (belgeler, görseller, eğitimler)
                                                        └─► 145 son tur (gerçek makineler)
                                                             └─► 156 lansman ──► 157
```

1. **Şimdi:** Faz A (135 → 143) bende; sen aynı anda Faz B'ye başlarsın (ad/marka araştırması,
   alan adı, barındırma kararı, avukat).
2. Alan adı ve barındırma belli olunca: 144 ve 140'ın site bağlantıları, sonra 150–151.
3. Site ayağa kalkınca: 152–154 (kılavuz, görseller, eğitimler), 155 senaryoları.
4. 145'in son turu (gerçek makinelerde ve beta testçilerle), sonra lansman (156).
5. Lansmandan sonra: 157, ardından teknik yol haritası (133 tam ayna, 125b, 126b, çekirdek
   sağlamlığı bloğu).

## Benden değil senden gerekenler (özet)

- Alan adı ve barındırma hesapları (ödeme senin; kurulumu birlikte yaparız).
- Ad/marka araştırmasının sonucu ve gerekirse tescil.
- Sözleşme ve gizlilik politikası için avukat.
- Destek e-posta adresi.
- Gerçek Windows, macOS ve Linux makinelerinde deneme (ya da birkaç beta testçi).
- İstersen kod imzalama sertifikaları.
- Video eğitimlerin ekran kaydı ve seslendirmesi.

## Açık kaynak depo (PLAN 169, 2026-12-03)

Nurbix GPL-3.0-or-later ile yayımlanır. Herkese açık depo geçmişsiz, tek commit'le başlar;
bu özel depo arşiv olarak kalır ve geliştirme burada sürer.

1. Bu özel deponun adını değiştir (ör. `serhatBilal/Nurbix-archive`; GitHub eski adresi
   yönlendirir, yerelde `git remote set-url origin` ile yeni adı ver), sonra **boş** yeni bir
   herkese açık `serhatBilal/Nurbix` aç (README/LICENSE ekleme). Ad önemli: uygulamanın
   güncelleme denetimi (`crates/app/src/update.rs` `LATEST_API`) ve sitenin kaynak bağlantısı
   (`site/src/config.json` `source_url`) bu adresi okur.
2. `scripts/public_export.sh ../nurbix-public` — HEAD'in izlenen dosyaları, gizli bilgi /
   e-posta / oturum bağlantısı denetimi, GitHub noreply adresiyle tek commit.
3. `cd ../nurbix-public && git remote add origin <url> && git push -u origin master`, sonra
   depoyu herkese açık yap.
4. Sonraki sürümler: özel depoda geliştir; açık deponun klonunu (`~/Projects/nurbix-public`)
   aynı betiğe ver: `scripts/public_export.sh ../nurbix-public "<ileti>"` dosyaları HEAD'in
   ağacıyla değiştirir, aynı denetimlerden geçirir ve farkı tek düz commit olarak ekler;
   sonra `cd ../nurbix-public && git push`.

**Durum (2026-12-03):** yapıldı. Özel depo `serhatBilal/Nurbix-archive` (yerel `origin`),
herkese açık depo https://github.com/serhatBilal/Nurbix (GPL-3.0, tek ilk commit, yazar
GitHub noreply adresi).

