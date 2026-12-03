# Nurbix kullanım kılavuzu

## Hoş geldiniz
Nurbix kesin katı modeller için bir CAD programıdır. Bir sketch çizer, onu katıya çevirir, radyuslar ve delersiniz; parçaları bir araya getirir, teknik resimlerini çıkarır ve tezgâh için takım yolları üretirsiniz — hepsi tek programda, Windows, macOS ve Linux'ta.

Bu kılavuz programı ilk açılıştan bitmiş dosyalara kadar anlatır. Menü yolları **Değiştir ▸ Kenara radyus…** biçiminde yazılır. Her komut adıyla da bulunur: **Ctrl+K**'ye basıp birkaç harf yazın.

Nurbix özgür ve açık kaynak bir yazılımdır, beta aşamasındadır. Bir şey çalışmazsa **Yardım ▸ Sorun bildir…** sizin için bir rapor hazırlar.

## Pencere
- **Menü çubuğu** en üstte: Dosya, Düzen, Oluştur, Değiştir, CAM, Eklentiler, FEA, Görünüm, Yardım.
- **Şerit** onun altında: komutlar sekmelerde düğme olarak (Model, Ağ, Analiz, Teknik resim, CAM, Görünüm). Geniş pencerede her düğmenin altında adı yazar; dar pencerede ad, üzerine gelince görünür. Şeridin sağında: geri al, yinele, panel düğmeleri, komut arama ve açık/koyu tema düğmesi.
- **Model ağacı** solda: her gövde; göz simgesiyle gösterilir ya da gizlenir, sağ tıkta menü açılır (Yeniden adlandır, Yalıt, Çoğalt, Sil). Seçili gövdenin özellikleri altında listelenir.
- **Özellikler** sağda: seçili gövdenin ölçüleri, yerleşimi, geçmişi, ölçümleri ve malzemesi; katlanabilen bölümlerde.
- **Görünüm alanı** ortada: model. Sağ üstteki **görünüm küpü** bakışı çevirir — bir yüzüne, kenarına ya da köşesine tıklayın. Alttaki **görünüm çubuğu**: sığdır, gölgeleme, kenarlar, ızgara, izdüşüm, kesit, ölçüm, yüz ve kenar seçimi.
- **Durum çubuğu** en altta: az önce ne olduğu, gövde ve üçgen sayısı.

Dar pencerede yan paneller kendiliğinden katlanır; şeridin sağındaki iki panel düğmesiyle ya da kenarlarını sürükleyerek geri getirilir.

### Gezinme
| Yapın | Ne olur |
|---|---|
| Sol tuşla sürükleme | döndürme |
| Orta ya da sağ tuşla sürükleme, Shift + sol tuşla sürükleme | kaydırma |
| Tekerlek | yakınlaştırma |
| F | her şeyi sığdırma |
| 0, 1, 3, 7 | izometrik, önden, sağdan, üstten |

**Yardım ▸ Klavye kısayolları** bütün kısayolları listeler.

### Ayarlar
**Görünüm ▸ Ayarlar…** temayı (koyu ya da açık), vurgu rengini, arayüz ölçeğini, dili (English ya da Türkçe) ve açılışta yeni sürüm çıktığında haber verilip verilmeyeceğini seçer. Seçimler bir sonraki açılış için saklanır.

## İlk parçanız
Delikli ve köşeleri yuvarlatılmış bir plaka:

1. **Oluştur ▸ Düzlemde sketch ▸ XY (üst)**. Sketch tuvali açılır.
2. **Dikdörtgen**'i seçip bir köşeden öbürüne sürükleyin.
3. Ölçü verin: alt çizgiyi seçin, **Ölçü**'ye basın ve `80` yazın; bir yan çizgiyi seçin, **Ölçü**, `50`. Sketch tam tanımlanınca yeşile döner.
4. **Daire**'yi seçip ortaya tıklayın ve bir daire açın; ona `12` **Ölçü** verin.
5. Üstten **Ekstrüzyon**'u seçin ve **Derinlik**'i `8` yapın.
6. **Sketch'i bitir**'e basın. Plaka belirir; daire delik oldu.
7. **E**'ye basın (ya da **Görünüm ▸ Kenar seç**) ve dört düşey köşe kenarından birine tıklayın. Sonra **Değiştir ▸ Kenara radyus…**, yarıçap `4`, uygulayın. Öbür köşeler için de aynısını yapın.
8. **Dosya ▸ Kaydet** (Ctrl+S) bir `.nbx` projesi yazar. **Dosya ▸ STEP dışa aktar…** her CAD programının açtığı bir dosya yazar.

Karşılama kartındaki (ve **Dosya ▸ Örnek aç**'taki) **örnek projeler**, incelenip parçalarına ayrılabilecek hazır modellerdir.

## Sketch
Sketch bir düzlem üzerindeki çizimdir. Ana düzlemlerden birinde (**Oluştur ▸ Düzlemde sketch**), bir referans düzlemde (**Oluştur ▸ Referans geometri…**) ya da bir gövdenin düz yüzünde (**Değiştir ▸ Yüzde sketch (kesme)…** gövdeden oyar, **(çıkıntı)…** gövdeye ekler) başlatılır.

- **Araçlar:** Çizgi, Dikdörtgen, Daire, Yay, Çokgen, Kanal, Spline, Elips, Yazı, Kırp, Ofset, Ayna, Desen, köşede Radyus ve Pah.
- **Kısıtlar** (sağ panel): yatay, düşey, çakışık, dik, paralel, teğet, eşit, simetrik, doğrusal ve daha fazlası. **Ölçü** bir uzunluğu, yarıçapı, açıyı ya da uzaklığı sabitler. Değer, parametrelerden bir ifade olabilir (bkz. Parametreler).
- **İnşa** düğmesi çizgileri yardımcı (inşa geometrisi) yapar: kısıtları taşır ama katıya girmez.
- **Model kenarlarını kullan**, bir yüzün dış hattını ve seçili kenarları sketch'e getirir.

### Sketch'ten katıya
| İşlem | Ne yapar | Sketch'te ne olmalı |
|---|---|---|
| Ekstrüzyon | derinliği olan bir katı | kapalı döngüler |
| Draft açılı ekstrüzyon | eğimli yan duvarlar | kapalı döngüler |
| Döndür | bir eksen çevresinde dönen katı | eksenin bir yanında profil |
| Loft (konik/burgulu) | daralma ya da burulma | kapalı döngüler |
| Kabuk (açık kutu) | açık bir kap | kapalı döngüler |
| Boru | yol boyunca bir boru | tek açık çizgi ya da yay zinciri |
| Süpürme | yol boyunca ilerleyen profil | açık bir yol ve başında kapalı bir profil |
| Helis | yay ve bobin | sketch'in Y ekseninin yanında bir profil |
| Nervür | iki duvar arasında bir takviye | duvardan duvara tek açık çizgi |

## Düzenleme
- Bir gövde seçince ölçüleri **Özellikler ▸ Parametreler**'de görünür; değiştirince gövde yeniden kurulur.
- **Geçmiş** özellikleri sırayla listeler: birini kaldırın, öne alın ya da **Özellikleri düzenle** altında bir radyusun ya da pahın ölçüsünü değiştirin. Model ağacında bir özelliğe tıklamak gövdeyi o özelliğin hemen sonrasına geri sarar.
- **Düzen ▸ Parametreler…** adlı değerleri ve denklemleri tutar (`genislik = 80`, `delik = genislik / 6`). Özellikler'deki bir değere sağ tıklayıp bir ifadeye bağlayabilirsiniz.
- **Geri al** (Ctrl+Z) ve **Yinele** (Ctrl+Shift+Z) her yerde çalışır.

## Gövdeyi değiştirme
- **Radyus ve pah:** **E**'ye basın, bir kenara tıklayın, sonra **Değiştir ▸ Kenara radyus…** ya da **Kenara pah…**. Teğet devam eden kenarlar birlikte yuvarlanır; yarıçap kenar boyunca değişebilir de.
- **Köşe yuvarlatma:** bir kenara köşesine yakın tıklayın, sonra **Değiştir ▸ Köşeyi yuvarlat…**.
- **Kabuk:** **Değiştir ▸ Kabuk…** gövdeyi bir duvar kalınlığıyla oyar; **F2** ile seçilen yüz açık kalır.
- **Delik:** düz bir yüz seçin (**F2**), sonra **Değiştir ▸ Delik…**: düz, havşa başlı, konik havşalı ya da dişli; M1.6'dan M24'e metrik ölçüler; boydan boya ya da bir derinliğe.
- **Diş:** bir milin ya da deliğin ucundaki dairesel kenarı seçin, sonra **Değiştir ▸ Diş**.
- **Desen, ayna, boolean, bölme:** **Değiştir ▸ Desen…** (sıra hâlinde ya da bir eksen çevresinde kopyalar), **Özellik deseni…**, **Ayna kopyası**, **Boolean…** (birleşim, çıkarma, kesişim), **Gövdeyi böl…**.
- **Standart parçalar:** **Oluştur ▸ Standart parça…** cıvata, somun ve pul ekler.

## Montajlar
Bir projedeki gövdeler bir montaj oluşturur. Eşleşmeler onları yerleştirir:

1. Yerinde kalacak parçanın bir yüzünü seçin (**F2**) ve **Değiştir ▸ Eşleme: yüzü çapa yap**'ı seçin.
2. Yerleştirilecek parçanın bir yüzünü seçin ve **Eşleme: seçili yüzü çapaya koy**'u seçin (ya da ekseni hizalayın, menteşe, kayma, açı, küresel mafsal…).
3. **Eşleme: seçili gövdeyi serbest bırak** onu yeniden serbest yapar.

**Görünüm ▸ Girişim kontrolü** gövdelerin nerede çakıştığını, **Görünüm ▸ Malzeme listesi** parçaları gösterir; hareket etüdü ve patlatılmış görünüş montajın nasıl hareket ettiğini ve nasıl söküldüğünü gösterir.

## Teknik resim
**Dosya ▸ Teknik resim dışa aktar (PDF / SVG / DXF)…** teknik resmi açar: ölçülü ön, üst, yan ve izometrik görünüşler, antet, kesitler (kademeli ve açılı da), detay ve yardımcı görünüşler, GD&T. Toleranslar orada girilir ve projeyle saklanır. Teknik resim PDF, SVG ya da DXF olarak kaydedilir.

## CAM
- Cepler ve dış hatlar için **CAM ▸ 2,5 eksen kaba işleme…** ve **2,5 eksen bitirme…**; eğri yüzeyler için **3 eksen bitirme…**; **Delme…** delikleri kendisi bulur.
- Freze, lazer, plazma ve bıçak için **CAM ▸ 2B kesim…**; gravür için **V-oyma…**.
- **CAM ▸ Takım kütüphanesi…** takımlarınızı saklar; **Stok simülasyonu…** sanal bir bloğu keser, kalan malzemeyi ve varsa oyukları gösterir.
- G-code GRBL, LinuxCNC, Mach3, Fanuc ya da Haas için yazılır. **CAM ▸ İşi tek G-code olarak kaydet…** bütün işlemleri takım değişimleriyle tek dosyaya yazar.

Tezgâhı çalıştırmadan önce takım yollarını ve G-code'u her zaman kontrol edin.

## Analiz ve simülasyon
- **Görünüm ▸ Ölç** (M): uzaklık ve açı için noktalara, kenarlara ve yüzlere tıklayın.
- **Görünüm ▸ Kesit düzlemi** görünümü keserek açar; **Zebra çizgileri** ve **Yüzey analizi** yüzey kalitesini ve eğimi gösterir.
- **FEA ▸ Statik / modal analiz…**: yüzleri sabitleyin, başkalarına yük koyun; yer değiştirmeyi ve gerilmeyi görün. Doğal frekanslar, burkulma ve ısı akışı da var.

Analiz sonuçları tasarım için tahminlerdir, onaylı hesaplar değildir: önemli parçaları başka yollarla da doğrulayın.

## Dosyalar
- **Dosya ▸ İçe aktar…** STEP, IGES, Parasolid XT, JT, Rhino 3dm, STL, OBJ, 3MF, DXF ve DWG okur. Dosyayı pencerenin üstüne bırakmak da olur.
- **Dosya ▸ … dışa aktar** STEP (PMI ile), IGES, STL, OBJ, 3MF, glTF ve 3D PDF yazar.
- Projeler `.nbx` dosyalarıdır. **Dosya ▸ Son açılanlar** en son açılanları listeler.
- Kaydedilmemiş iş arka planda iki dakikada bir saklanır; bir çökme ya da elektrik kesintisinden sonraki açılışta geri getirilmek üzere sunulur.
- **Dosya ▸ Revizyonlar…** bir projenin notlu, numaralı kopyalarını tutar ve karşılaştırır.

## Yapay zekâ asistanları ve komut satırı
Nurbix'in içinde bir Model Context Protocol sunucusu vardır; bir yapay zekâ asistanı onunla modelleyebilir. Claude Code'da: `claude mcp add nurbix -- nurbix mcp`. Asistan profilden katı yapabilir, delebilir, yuvarlatabilir, birleştirebilir, desenleyip aynalayabilir, kütle ve kesit ölçebilir, girişimi denetleyebilir, bir görüntü üretebilir, STEP, teknik resim ve G-code yazabilir ve bir adımı geri alabilir.

Komut satırında: `nurbix convert model.step model.stl` biçimler arasında dönüştürür, `nurbix info model.step` bir dosyayı özetler, `nurbix --help` gerisini listeler.

## Bir şey ters giderse
- **Pencere açılmıyor ya da yanlış çiziyor:** ekran kartı sürücüsünü güncelleyin. Sanal makinede ya da uzak masaüstünde Nurbix'i `NURBIX_SOFTWARE_GPU=1` ortam değişkeniyle başlatın.
- **Program bir hatayla kapandı:** bir rapor yazıldı; bir sonraki açılış onu gösterir. **Yardım ▸ Sorun bildir…** ile gönderin.
- **Günlükler** ayarların yanındaki `nurbix/logs` klasöründedir (Windows `%APPDATA%\nurbix\logs`, macOS `~/Library/Application Support/nurbix/logs`, Linux `~/.config/nurbix/logs`).
- **Hiçbir şey kendiliğinden gönderilmez.** Raporlar bilgisayarınızdan ancak siz gönderince çıkar.

## Lisans ve gizlilik
Nurbix, GNU Genel Kamu Lisansı sürüm 3 ya da sonrası altında özgür yazılımdır: kişisel ve ticari işlerde kullanabilir, kodunu inceleyip değiştirebilir ve paylaşabilirsiniz (tam metin `LICENSE` dosyasında; garanti verilmez). Kullanım verisi toplamaz. Tek ağ kullanımı, Ayarlar'dan kapatılabilen günlük yeni sürüm denetimidir.
