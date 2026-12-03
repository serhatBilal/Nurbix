# Video eğitim senaryoları (155)

Beş kısa video. Her biri sahne sahne: ekranda ne yapılacağı ve okunacak metin (Türkçe ve İngilizce).
Her videonun iki dilde ayrı kaydı önerilir; arayüz dili de kayda göre seçilir (Yardım ▸ Dil).

## Kayıt ayarları (hepsi için)
- **Araç:** OBS Studio (ücretsiz). Çözünürlük 1920×1080, 60 kare/sn, MP4 (H.264), ses 48 kHz.
- **Nurbix:** pencere 1920×1080 tam ekran; Görünüm ▸ Ayarlar'da arayüz ölçeği **%125** (videoda yazılar okunur); koyu tema; Ayarlar'da güncelleme bildirimi kapalı (kayıtta şerit düğmesi çıkmasın).
- **Temiz başlangıç:** son açılanlar listesinde kişisel dosya adı görünmesin. Ayrı bir ayar dosyasıyla açın: `NURBIX_PREFS=/tmp/kayit/prefs.json nurbix`.
- **İmleç:** OBS'te imleç vurgusu (sarı halka) ve tıklama sesi açık. Klavye kısayolları ekranda gösterilsin (ör. "Screenkey" Linux, "KeyCastr" macOS, "Carnac" Windows).
- **Ses:** yaka mikrofonu ya da USB mikrofon; sessiz oda; metin önceden yüksek sesle bir kez okunur. Hata olursa cümlenin başından yeniden okunur, kurguda kesilir.
- **Kurgu:** başta 2 saniyelik logo, sonda "nurbix.<alan-adı> · ücretsiz indir" kartı. Altyazı dosyası (SRT) eklenir: hem erişilebilirlik hem arama için.

---

## Video 1 — Tanıtım (60 saniye)
**Amaç:** Nurbix'in ne olduğunu bir dakikada göstermek. Lansman gönderilerinde ve sitenin başında kullanılır.
**Küçük resim:** karanlık zeminde parlak bir plastik kutu modeli + "Ücretsiz CAD · Windows · macOS · Linux".

| Süre | Ekranda | Metin (TR) | Metin (EN) |
|---|---|---|---|
| 0:00–0:05 | Logo, sonra boş program ve karşılama kartı | Nurbix: tek küçük bir indirmeye sığan CAD. | Nurbix: CAD that fits in one small download. |
| 0:05–0:15 | Sketch: dikdörtgen, iki daire, ölçüler; Sketch'i bitir | Sketch çizin, ölçü verin, katıya çevirin. | Sketch it, size it, make it solid. |
| 0:15–0:22 | Kenar seç, radyus; Geçmiş'te ölçüyü değiştir | Radyuslar ve pahlar sonradan da düzenlenir. | Fillets and chamfers stay editable. |
| 0:22–0:30 | Örnek montajı aç, görünüm küpüyle çevir | Parçaları eşleşmelerle bir araya getirin. | Put parts together with mates. |
| 0:30–0:38 | Teknik resim penceresi, kesit görünüşü | Teknik resmini PDF ya da DXF olarak alın. | Get the drawing as PDF or DXF. |
| 0:38–0:48 | CAM kaba işleme, takım yolları, stok simülasyonu | Takım yollarını üretin, G-code'u kaydedin. | Make toolpaths and save the G-code. |
| 0:48–0:55 | Yapay zekâ asistanının parçayı adım adım kurduğu terminal | Ya da bir yapay zekâ asistanına yaptırın. | Or let an AI assistant build it. |
| 0:55–1:00 | Bitiş kartı | Windows, macOS ve Linux için ücretsiz. | Free for Windows, macOS and Linux. |

---

## Video 2 — İlk parçanız (3 dakika)
**Amaç:** sitedeki 1. eğitimi (iki delikli plaka) birebir göstermek.
**Hazırlık:** boş program.

1. **(0:00)** "Bu videoda ölçülü bir sketch'ten delikli bir plaka yapacağız." — Oluştur ▸ Düzlemde sketch ▸ XY.
2. **(0:15)** Dikdörtgen sürükle. "Önce kabaca çiziyoruz; ölçüleri sonra veriyoruz."
3. **(0:30)** Alt çizgi ▸ Ölçü ▸ 80; yan çizgi ▸ Ölçü ▸ 50. "Ölçü düğmesi değeri sağdaki listeye ekler, oraya yazarız."
4. **(0:55)** İki daire; ilkine Ölçü ▸ 8; ikisini seç ▸ "="; merkezleri seç ▸ H. "Eşit yarıçap ve yatay hizalama."
5. **(1:30)** Kenardan 30, alttan 25, aralarında 30. "Tam kısıtlı yazınca sketch'te hiçbir şey kıpırdamaz."
6. **(2:05)** Ekstrüzyon, Derinlik 12, Sketch'i bitir. "Daireler kendiliğinden delik oldu."
7. **(2:25)** E, kenar seç, radyus 4. "Köşeleri yuvarlatıyoruz."
8. **(2:45)** Ctrl+S, STEP dışa aktar. "Her CAD programının açtığı STEP dosyası hazır."

---

## Video 3 — Montaj ve teknik resim (4 dakika)
1. İki kutu oluştur, ölçüleri ver. "Bir taban ve üstüne bir parça."
2. F2 ile tabanın üst yüzü ▸ Değiştir ▸ Eşleme: yüzü çapa yap. "Çapa, yerinde kalan parçadır."
3. Üst kutunun alt yüzü ▸ Eşleme: seçili yüzü çapaya koy. Tabanı kaydır, kutu izlesin.
4. Görünüm ▸ Girişim kontrolü ve Malzeme listesi.
5. Dosya ▸ Teknik resim dışa aktar: görünüşler, kesit A-A, toleranslar; PDF kaydet. "Ölçüler ve antet hazır gelir."

---

## Video 4 — Parçadan G-code'a (4 dakika)
1. Delikli blok örneğini aç. "Bu parçayı frezede işleyeceğiz."
2. CAM ▸ 2,5 eksen kaba işleme: takım çapı, paso, ilerleme, devir. "Değerleri kendi takımınıza göre girin."
3. Post-processor: GRBL (ya da kendi denetleyiciniz). Üret.
4. Stok simülasyonu: kalan malzeme, uyarılar. "Oyuk ya da stok içinden hızlı hareket varsa burada görürsünüz."
5. Delme ekle; İşi tek G-code olarak kaydet. **Uyarı ekranda yazılı:** "Tezgâhta çalıştırmadan önce programı kendi yazılımınızda kontrol edin."

---

## Video 5 — Yapay zekâyla modelleme (3 dakika)
1. Terminal: `claude mcp add nurbix -- nurbix mcp`. "Nurbix'i bir kez ekliyoruz."
2. İstek: "80 × 50, 12 kalınlıkta plaka; iki 16 mm delik, aralarında 30; köşeler 4 mm yuvarlak; plate.step kaydet."
3. Asistanın araçları sırayla çağırdığı görülür; render ile resim. "Her adım görünür; isterseniz geri alırsınız."
4. plate.step'i Nurbix'te aç. "Sonuç gerçek bir katı: düzenlenebilir, ölçülebilir."

## Yayın
- YouTube başlığı kısa ve aranan sözcüklerle: "Nurbix: ücretsiz CAD ile ilk parçanız (3 dk)".
- Açıklamada indirme bağlantısı, bölüm zamanları (0:00 Sketch, 0:55 Ölçüler…) ve eğitim sayfasının bağlantısı.
- Videolar sitedeki ilgili eğitimin başına eklenir (YouTube'u sayfaya gömmek üçüncü taraf istek yapar; gizlilik sayfasıyla çelişmemek için gömmek yerine küçük resim + bağlantı kullanın).
