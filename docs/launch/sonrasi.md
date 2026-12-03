# Yayından sonra: geri bildirim ve düzeltme süreci (157)

## Kanallar
- **E-posta (ana kanal):** destek adresi (kalem 148'de alınacak). Program, Yardım ▸ Sorun bildir…
  raporunu bu adrese hazır gönderir (`crates/app/src/links.rs` içindeki `SUPPORT_EMAIL`
  doldurulunca).
- **Herkese açık sorun listesi (isteğe bağlı, önerilir):** kaynak kod gizli kalırken yalnızca
  bildirimler için herkese açık bir GitHub deposu (`nurbix-feedback` gibi). Herkes başkasının
  bildirdiğini görür, aynı sorun iki kez yazılmaz. Sürümler de aynı depodan yayımlanırsa
  güncelleme bildirimi (kalem 144) oradan çalışır.
- **Topluluk:** lansmanda kullanılan forum ve gruplar; oradan gelenler de aynı listeye taşınır.

## Ayıklama (her gün 15 dakika)
Her bildirim bir etiket alır:
| Etiket | Ne | Ne zaman |
|---|---|---|
| **kritik** | çökme, veri kaybı, yanlış G-code, dosya açılmıyor/kaydedilmiyor | hemen; düzeltme sürümü |
| **hata** | bir özellik yanlış çalışıyor | bir sonraki beta |
| **istek** | yeni özellik | yol haritasına; çok istenen öne |
| **soru** | nasıl yapılır | yanıt + gerekirse kılavuza ekleme |
| **tekrar** | daha önce bildirilmiş | asıl bildirime bağlanır |

Dosyayla gelen hatalar en değerlisidir: dosya (izin verilirse) sınama derlemine
(`~/Projects/nurbix_probes/corpus`) eklenir, böylece `scripts/qa.sh` onu her sürümde açar.

## Hazır yanıtlar
**Teşekkür, inceleniyor (TR):**
> Merhaba, bildiriminiz için çok teşekkürler. Sorunu inceliyorum; düzeltildiğinde size haber vereceğim. Mümkünse sorunun olduğu dosyayı da gönderebilir misiniz? Yalnızca bu sorunu bulmak için kullanılır, kimseyle paylaşılmaz.

**Thanks, looking into it (EN):**
> Hi, thank you very much for the report. I'm looking into it and will let you know when it's fixed. If you can, please send the file it happens with — it's used only to find this problem and shared with no one.

**Düzeltildi (TR):**
> Bildirdiğiniz sorun `<sürüm>` sürümünde düzeltildi; program açılışta yeni sürümü haber verecek (ya da indirme sayfası: `<SİTE>/tr/download.html`). Tekrar teşekkürler!

**Fixed (EN):**
> The problem you reported is fixed in `<version>`; the program will tell you about it at start (or see `<SITE>/en/download.html`). Thanks again!

**İstek alındı (TR):**
> Güzel fikir, teşekkürler. Yol haritasına ekledim (`<SİTE>/tr/roadmap.html`); ne kadar çok istenirse o kadar öne alınır.

## Düzeltme sürümü
1. Hatayı yeniden üreten bir test yazılır (önce kırmızı), sonra düzeltilir.
2. `docs/SURUM.md` adımları: `python3 scripts/release.py prepare 0.1.0-beta.2`, denetimler,
   `sh scripts/qa.sh`, etiket.
3. Değişiklik günlüğündeki satır kullanıcının diliyle yazılır ("Delik açarken çökme düzeltildi").
4. Bildirenlere "Düzeltildi" yanıtı.

## Ölçüler (ayda bir bakılır)
- İndirme sayısı (barındırma panelinden), sistem dağılımı.
- Gelen bildirim sayısı ve etiketlere göre dağılımı; kritiklerin düzelme süresi.
- En çok istenen beş özellik: yol haritasının sırası buna göre güncellenir.
Program kullanım verisi toplamaz; bu ölçüler yalnızca indirmelerden ve bildirimlerden gelir.
