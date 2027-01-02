# Nurbix kullanım kılavuzu

## Hoş geldiniz
Nurbix kesin katı modeller için bir CAD programıdır. Bir sketch çizer, onu katıya çevirir, radyuslar ve delersiniz; parçaları bir araya getirir, teknik resimlerini çıkarır ve tezgâh için takım yolları üretirsiniz — hepsi tek programda, Windows, macOS ve Linux'ta.

Bu kılavuz programı ilk açılıştan bitmiş dosyalara kadar anlatır. Menü yolları **Değiştir ▸ Kenara radyus…** biçiminde yazılır. Her komut adıyla da bulunur: **Ctrl+K**'ye basıp birkaç harf yazın.

Nurbix özgür ve açık kaynak bir yazılımdır, beta aşamasındadır. Bir şey çalışmazsa **Yardım ▸ Sorun bildir…** sizin için bir rapor hazırlar.

### Başlangıç kartı
Boş bir modelde başlangıç kartı görünür. Solunda yeni sketch, ilk gövde, açma ve içe aktarma ile son projeler durur. Sağında:
- **Dersler:** programın içinde yapılan yedi kısa ders. Bir kart ne yapılacağını söyler, basılacak düğme çerçevelenir, adım yapılınca ders kendiliğinden ilerler. "İki delikli plaka" ile başlayın. **Yardım ▸ Dersler**'de de bulunurlar.
- **Örnek projeler:** incelenip parçalarına ayrılabilecek hazır modeller; **Dosya ▸ Örnek aç**'ta da vardır. **Dişli redüktör**, tek projeye sığan her şeyi gösterir: eşlemeli 68 parça, hareket benzetimi, dayanım hesabı, tolerans zinciri, teknik resimler, bir frezeleme ve bir tornalama işi.
- **Şablonlar:** teknik resim sayfaları, anteti ve toleransları hazır yeni modeller; **Dosya ▸ Şablondan yeni**'de de vardır. **Dosya ▸ Şablonlar…** açık projeyi kendi şablonunuz olarak saklar ve her yeni modelin neyle başlayacağını seçer.

### Aynı anda birkaç proje
Bir proje açıkken açtığınız ya da başlattığınız her şey onun yanında bir sekmeye gelir. Birinden öbürüne sekmeye tıklayarak ya da Ctrl+Tab ile geçin; her biri geri alma adımlarını, görünümünü ve kaydedilmemiş işini kendisi tutar, değişikliği olanı bir nokta gösterir. ×, farenin orta tuşu ya da Ctrl+W kapatır: kaydedilmemiş değişiklik varsa Nurbix ne yapılacağını sorar.

**Projeler arasında kopyalama:** gövdeleri ya da bileşenleri seçip Ctrl+C'ye basın, öbür projeye geçip Ctrl+V'ye basın. Özelliklerini korurlar ve durdukları yere gelirler; kendi projelerinde asıllarının yanına konurlar. Parametrelerin yönettiği değerler olduğu gibi kalır, artık yönetilmez.

## Pencere
- **Menü çubuğu** en üstte: Dosya, Düzen, Oluştur, Değiştir, Montaj, CAM, Analiz, Eklentiler, Görünüm, Yardım. Sağında: komut arama, açık/koyu tema düğmesi ve iki yan panelin düğmeleri.
- **Şerit** onun altında: komutlar sekmelerde düğme olarak (Model, Montaj, Yüzey, Ağ, Analiz, Teknik resim, CAM, Görünüm), her birinin altında adı yazar; dar pencerede son gruplar birer düğmeye katlanır. Ne yaptığını ve neye gerek duyduğunu okumak için düğmenin üstüne gelin. Şeridin sağında: yeni, aç, kaydet, içe aktar, dışa aktar, geri al ve yinele. Sketch çizerken şeritte sketch araçları durur.
- **Model ağacı** solda: her gövde; göz simgesiyle gösterilir ya da gizlenir, sağ tıkta menü açılır (Yeniden adlandır, Yalıt, Çoğalt, Sil); Ctrl+tık birkaçını seçer. Seçili gövdenin özellikleri altında listelenir. Boolean ile kullanılmış gövdeler en altta katlanmış durur.
- **Özellikler** sağda: seçili gövdenin ölçüleri, yerleşimi, ölçümleri ve malzemesi; katlanabilen bölümlerde. Açtığınız araç (delik, desen, takım yolu…) yanında bir sekme olarak gelir, model görünür kalır.
- **Görünüm alanı** ortada: model. Sağ üstteki **görünüm küpü** bakışı çevirir — bir yüzüne, kenarına ya da köşesine tıklayın. Alttaki **görünüm çubuğu**: sığdır, gölgeleme, kenarlar, ızgara, izdüşüm, kesit, ölçüm, yüz ve kenar seçimi.
- **Durum çubuğu** en altta: az önce ne olduğu, gövde ve üçgen sayısı. Uzun süren işler (gövdelerin hesabı, dışa aktarma, takım yolları, teknik resim, analiz, render…) arka planda sürer ve burada süresi ve ilerlemesiyle görünür; **İptal** durdurur. Bir değişikliğin hesabını iptal etmek o değişikliği geri alır.

Dar pencerede yan paneller kendiliğinden katlanır; menü çubuğunun sağındaki iki panel düğmesiyle ya da kenarlarını sürükleyerek geri getirilir.

### Gezinme
| Yapın | Ne olur |
|---|---|
| Sol tuşla sürükleme | döndürme |
| Orta ya da sağ tuşla sürükleme, Shift + sol tuşla sürükleme | kaydırma |
| Tekerlek | yakınlaştırma |
| F | her şeyi sığdırma |
| 0, 1, 3, 7 | izometrik, önden, sağdan, üstten |

**Yardım ▸ Klavye kısayolları** bütün kısayolları listeler ve değiştirir: bir komutun tuşlarına tıklayıp yenilerine basın. **F4** son komutu tekrarlar, **Boşluk** en çok kullanılan komutları imlecin çevresinde halka olarak açar.

### Ayarlar
**Düzen ▸ Ayarlar…** temayı (koyu ya da açık), vurgu rengini, arayüz ölçeğini, dili (English ya da Türkçe) ve açılışta yeni sürüm çıktığında haber verilip verilmeyeceğini seçer. Seçimler bir sonraki açılış için saklanır.

**3B fare:** SpaceMouse modeli kapağıyla taşır, yakınlaştırır ve çevirir. Hızı ve yönleri ayarlarda, düğmeleri **Yardım ▸ Klavye kısayolları**'ndadır. Linux'ta `spacenavd` paketini kurun.

## İlk parçanız
Delikli ve köşeleri yuvarlatılmış bir plaka:

1. **Oluştur ▸ Düzlemde sketch ▸ XY (üst)**. Sketch tuvali açılır.
2. **Dikdörtgen**'i seçip karşılıklı iki köşeye tıklayın.
3. Ölçü verin: **Esc**'e basıp alt çizgiyi seçin, **D**'ye (Ölçü) basın, `80` yazıp Enter'layın; bir yan çizgiyi seçin, **D**, `50`. Bir ölçüyü sonradan değiştirmek için çift tıklayın. Hâlâ oynayabilen çizgiler mavidir; tam tanımlananlar yazı rengine döner.
4. **Daire**'yi seçip ortaya, sonra büyüklüğü için bir daha tıklayın; daireyi seçip `6` **Ölçü** verin (yarıçap).
5. Sağdaki panelde **Ekstrüzyon** kalsın, **Derinlik**'i `8` yapın.
6. **Sketch'i bitir**'e basın. Plaka belirir; daire delik oldu.
7. **E**'ye basın (ya da **Görünüm ▸ Kenar seç**) ve dört düşey köşe kenarından birine tıklayın. Sonra **Değiştir ▸ Kenara radyus…**, öbür üçüne de tıklayın, yarıçap `4`, uygulayın.
8. **Dosya ▸ Kaydet** (Ctrl+S) bir `.nbx` projesi yazar. **Dosya ▸ Dışa aktar ▸ STEP dışa aktar…** her CAD programının açtığı bir dosya yazar.

## Sketch
Sketch bir düzlem üzerindeki çizimdir. Ana düzlemlerden birinde (**Oluştur ▸ Düzlemde sketch**), bir referans düzlemde (**Oluştur ▸ Referans geometri…**) ya da bir gövdenin düz yüzünde (**Değiştir ▸ Yüzde sketch (kesme)…** gövdeden oyar, **(çıkıntı)…** gövdeye ekler, **(yüzü böl)…** yalnız yüzlerini böler) başlatılır. Eğri bir yüzde (silindir, koni, küre) aynı komutlar sketch'i yüzün açılmış hâli üzerinde açar; çizdikleriniz, yazı da, yüze sarılır: yükseltilir, gömülür ya da yalnızca üzerine çizilir. Yüze ya da referans düzleme çizilen sketch, onlar yer değiştirince birlikte gider; düzlem bir yüzden belli bir uzaklıkta kurulabilir, uzaklık bir parametre olabilir.

- **Araçlar:** Çizgi, Dikdörtgen, Daire, Yay, Çokgen, Kanal, Spline, Elips, Yazı, Kırp, Ofset, Ayna, Desen, Taşı (döndürür ve ölçekler de), köşede Radyus ve Pah.
- **Çizimler:** açık sketch'in üstüne bırakılan bir DXF, DWG ya da SVG dosyası (örneğin bir logo) ona eklenir ve seçili kalır; **Taşı** onu yerine ve boyutuna getirir.
- **Seçme:** tıklayın, eklemek için Shift+tık, ya da kutu çizin: sağa doğru, tümü içinde kalanları; sola doğru, değdiği her şeyi seçer.
- **Çizme:** yataya ya da düşeye yakın çizgi oturur ve öyle kalır; başlangıç noktasına ya da başka bir noktaya yakın nokta onun üstüne düşer. Esc önce çizgiyi, sonra aracı bitirir.
- **Kısıtlar** (şeritte; seçilene uyanlar etkin olur, işaretleri çizimin üstünde durur, tıklayınca seçilir, Delete siler): yatay, düşey, çakışık, dik, paralel, teğet, eşit, simetrik, doğrusal ve daha fazlası. **Ölçü** bir uzunluğu, yarıçapı, açıyı ya da uzaklığı sabitler. Değer, parametrelerden bir ifade olabilir (bkz. Parametreler).
- **İnşa** düğmesi çizgileri yardımcı (inşa geometrisi) yapar: kısıtları taşır ama katıya girmez.
- Modelin kenarları sketch'in arkasında görünür; düzlemindeki bir kenarın yakınına çizdiğiniz ona oturur.
- **Model kenarlarını kullan**, bir yüzün dış hattını ve seçili kenarları sketch'e getirir.
- **Resim** (**Daha** altında, ya da PNG veya JPEG dosyasını sketch'in üstüne bırakın) çizimin altına üzerinden çizilecek bir fotoğraf, tarama ya da katalog sayfası koyar. **Gerçek boyut** üstünde iki nokta ve aralarındaki mesafeyi, **Doğrult** yatay ya da dik olması gereken bir çizgide iki noktayı, **Merkez burası** başlangıç noktasına gelecek noktayı ister.

### Sketch'ten katıya
| İşlem | Ne yapar | Sketch'te ne olmalı |
|---|---|---|
| Ekstrüzyon | bir derinliğe, iki yana, gövde boyunca ya da bir yüze kadar katı (**Bitiş**) | kapalı döngüler |
| Draft açılı ekstrüzyon | eğimli yan duvarlar | kapalı döngüler |
| Döndür | bir eksen çevresinde dönen katı | eksenin bir yanında profil |
| Loft (konik/burgulu) | daralma ya da burulma | kapalı döngüler |
| Düz yüz | **Oluştur ▸ Kesitlerden loft…** için bir kesit | kapalı döngüler |
| Kabuk (açık kutu) | açık bir kap | kapalı döngüler |
| Boru | yol boyunca bir boru | tek açık çizgi ya da yay zinciri |
| Süpürme | yol boyunca ilerleyen profil | açık bir yol ve başında kapalı bir profil |
| Helis | yay ve bobin | sketch'in Y ekseninin yanında bir profil |
| Nervür | iki duvar arasında bir takviye | duvardan duvara tek açık çizgi |

## Düzenleme
- Bir gövde seçince ölçüleri **Özellikler ▸ Parametreler**'de görünür; değiştirince gövde yeniden kurulur.
- **Model ağacı** seçili gövdenin özelliklerini sırayla listeler; birine sağ tıklayıp gövdeyi oraya geri sarabilir, özelliği öne alabilir ya da kaldırabilirsiniz. Radyus ya da pah ölçüsü **Özellikler ▸ Özellikleri düzenle** altında değişir.
- **Düzen ▸ Parametreler…** adlı değerleri ve denklemleri tutar (`genislik = 80`, `delik = genislik / 6`). Özellikler'deki bir değere, boyuta ya da konuma, sağ tıklayıp bir ifadeye bağlayabilirsiniz.
- **Geri al** (Ctrl+Z) ve **Yinele** (Ctrl+Shift+Z) her yerde çalışır.

## Gövdeyi değiştirme
- **Radyus ve pah:** **E**'ye basın, bir kenara tıklayın, sonra **Değiştir ▸ Kenara radyus…** ya da **Kenara pah…**. Araç açıkken tıkladığınız her kenar aynı adıma eklenir (ikinci tıklama çıkarır); seçili bir yüzle başlatılırsa o yüzün bütün kenarlarını alır. Teğet devam eden kenarlar birlikte yuvarlanır; yarıçap kenar boyunca değişebilir de. Yansımaların radyusun sınırlarından kırılmadan geçmesi gereken yerde **Eğriliği sürekli (G2)** kutusunu işaretleyin. Pahın **iki mesafesi** ya da bir mesafesi ve bir **açısı** olabilir: ikisi de kenarın üstünde çizilir, **Yüzleri değiştir** onların yerini değiştirir.
- **Köşe yuvarlatma:** bir kenara köşesine yakın tıklayın, sonra **Değiştir ▸ Köşeyi yuvarlat…**.
- **Tam yuvarlatma:** dar bir yüze tıklayın (kaburga sırtı, disk kenarı, kanal dibi), sonra **Değiştir ▸ Tam yuvarlatma**: yüzün yerini tek bir yuvarlatma alır, yarıçapı kendiliğinden bulunur.
- **Kabuk:** **Değiştir ▸ Kabuk…** gövdeyi bir duvar kalınlığıyla oyar; **F2** ile seçilen yüz açık kalır.
- **Delik:** düz bir yüz seçin (**F2**), sonra **Değiştir ▸ Delik…**: düz, havşa başlı, konik havşalı ya da dişli; metrik (M1.6'dan M36'ya, ince dişler de), inç (UNC, UNF) ve boru (G, NPT) ölçülerinde; boydan boya ya da bir derinliğe.
- **Diş:** bir milin ya da deliğin ucundaki dairesel kenarı seçin, sonra **Değiştir ▸ Diş**.
- **Ölçek:** **Değiştir ▸ Ölçekle…** gövdeyi büyütür ya da küçültür: bir çarpanla, eksen eksen ayrı çarpanlarla ya da yazdığınız boyuta.
- **Bükme, burma, daraltma, uzatma:** **Değiştir ▸ Bük, bur, daralt, uzat…** gövdeyi boyunun tamamında ya da bir bölümünde esnetir; kalanı yerinde durur ya da onunla gider. Yeni biçim siz seçerken çizilir.
- **Serbest biçimler:** **Oluştur ▸ Serbest biçim…** bir kafesin içinde kutu, küre, silindir ya da halka olarak pürüzsüz bir gövde başlatır. Kafesin yüzlerine, kenarlarına ya da noktalarına tıklayın (Ctrl ile birden çok), onları ya da bir oku sürükleyin; **Dışarı çek**, **İçe al** ve **Boruyla birleştir** ağız, çukur ve kulp yapar, **Keskin** keskin kenar. Kenara çift tıklamak bütün çizgiyi seçer. **İki yanı aynı** simetriyi korur. Kabuk, delik ve radyuslar her gövdedeki gibi sonradan eklenir; Özellikler'deki **Kafesi düzenle…** kafesi yeniden ele alır.
- **Örgü dolgu:** **Değiştir ▸ Örgü dolgu…** gövdeyi 3B baskı için hafifletir: hücreyi resminden seçin (jiroit, petek, oktet çubuklar…), boyunu ve kalınlığını ya da ne kadar dolacağını, kabuğun ne kadar kalın kalacağını verin. Bir yüze tıklayınca orası açık kalır; toz ya da reçine oradan çıkar. Delik ve radyusları önce gövdede yapın; örgü onu izler.
- **Boya ve kaplama:** **Değiştir ▸ Boya ve kaplama…** gövdeleri yapıldıkları malzeme gibi gösterir. Bir gövdeye ya da onun bir yüzüne tıklayın; çelik, plastik, cam, meşe, lamba… resminden seçin; altında rengi, pürüzlülüğü ve deseni değiştirin. **Resim yapıştır…** tıkladığınız yere etiket ya da tabela koyar; sürükleyince yer değiştirir. **Görünüm ▸ Saydam göster** seçili gövdeleri cama çevirir, içi görünür.
- **Modelin fotoğrafı:** **Görünüm ▸ Render…** bulunduğunuz görünümden fotoğraf üretir. Işığı resminden seçin: gün ışığı, akşam güneşi, stüdyo; ya da **Işık bir resimden…** ile gerçek bir çevrenin fotoğrafını kullanın. Zemini ve arkasında ne olacağını seçin; *hiçbir şey (saydam)* sayfa üstüne konabilecek bir PNG verir. *Netlik dışı* değerini artırınca resimde net olmasını istediğiniz yere tıklayın. Resim siz bakarken iyileşir; **Resmi kaydet…** dosyaya yazar.
- **Film:** **Görünüm ▸ Film yap…** sahnelerden oluşan bir film kurar: model döner, sökülür, yeniden takılır ya da hareket eder; kamera durur, çevresinde döner ya da başka bir görünüme gider. Hazır bir filmle başlayın (**Çevresinde dönme**, **Sökülüp takılma**, **Hareket**), istediğinizi değiştirin ve oynatın: görünüm filmi gösterir. **Filmi yap…** onu MP4, AVI ya da GIF olarak yazar. Neyin nasıl söküleceği **Montaj ▸ Patlatılmış görünüş**'te kurulur.
- **Borular:** **Oluştur ▸ Borular…** dirsekleri, teleri ve flanşlarıyla boru döşer: başlayacağı ağza, sonra biteceği ağza tıklayın. Geçeceği başka noktalara tıklayıp onları sürükleyin; **+** bir ayrım başlatır. **Gövdelerin çevresinden yol bul** engelsiz bir yol arar. Parça listesi ve tek parçadan bükülen borunun büküm tablosu Özellikler'dedir.
- **Hortum:** **Oluştur ▸ Hortum…**: başladığı boruya ya da dişe, sonra bittiği yere tıklayın. Oraya uyan boyu ve rakorları, biçim olarak da gerçek bir hortumun alacağı biçimi alır: hiçbir yerde fazla dar bükülmeyen en kısa hortum, ya da elinizdeki boyda olan. Geçeceği noktalara ya da tutuculara da tıklayabilirsiniz.
- **Kablo demeti:** **Oluştur ▸ Kablo demeti…**: konnektörlerin oturacağı yerlere tıklayın, **Demetler** altında **Konnektörler arasına döşe**ye basın, **Teller** altında hangi pinlerin bağlanacağını söyleyin (ya da listeyi okutun). Her telin kesim boyu, her demetin kalınlığı çıkar; **Pano resmi…** demeti gerçek boylarıyla düz serer.
- **Formülle eğri:** **Oluştur ▸ Uzayda eğriler ▸ Denklem eğrisi…** helis, sarmal, dalga ve yazabildiğiniz her eğriyi çizer; yay ya da kablo için boyunca bir kesit süpürün. Düz ve kapalı olanı **Eğrilerden yüzey ▸ Eğrileri uzat…** ile katıya dönüşür.
- **Taramalar:** **Değiştir ▸ Taramalar…** bir 3B tarayıcının ölçtüklerini açar (E57, PLY, PCD, PTX, XYZ). **Başıboş noktaları at** temizler, **Taramaları birbirine oturt** birkaç taramayı kendiliğinden bir araya getirir, **üzerine oturt** onları modelin üzerine taşır. Sonra **Gövdeyle karşılaştır** parçanın nerede farklı olduğunu renklerle gösterir, **Ağı yap** noktalardan kapalı bir gövde yapar. Bir tarama yerini bulamazsa üzerinde üç yere, ötekilerde de aynı üç yere tıklayın.
- **Taramadan modele:** ağ seçiliyken **Değiştir ▸ Taramanın yüzleri…** ve **Yüzleri bul** ağdaki düzlemleri, delikleri ve öbür yüzeyleri gösterir; her biri kendi renginde, ölçüsüyle. **Ölçüleri yuvarla**'yı açın, **Taramayı eksenlere oturt**'a basın; sonra ya **Kesitten sketch** alıp parçayı ondan kurun ya da **Katıyı yap**'a basın. Taramada az yuvarlatılmış görünen kenarlar bundan sonra **Yuvarlatılmış kenarlar** altında ölçüleriyle sıralanır; **Bu kenarları yuvarlat** onları yuvarlatma yapar. Tutamak ya da yontulmuş bir biçim için **Serbest biçimli gövdeyi yap**'a basın: çekip biçimlendirmeyi sürdürebileceğiniz pürüzsüz bir gövde çıkar. Pencere taramanın yapılandan ne kadar uzak olduğunu söyler.
- **Desen, ayna, boolean, bölme:** **Değiştir ▸ Desen…** (sıra hâlinde ya da bir eksen çevresinde kopyalar), **Özellik deseni…** (delik, kesim ve çıkıntıların sırayla, eksen çevresinde, kenar boyunca, noktalarda ya da bütün bir yüze kopyaları; bir kopyayı atlamak için noktasına tıklayın), **Ayna…** (görüntü gövdeyle birleşik ya da onu izleyen ayrı bir gövde), **Boolean…** (birleşim, çıkarma, kesişim), **Gövdeyi böl…** (bir düzlemle ikiye), **Yüzleri böl…** (gövde tek kalır: yüzün bir kısmı kendi yükünü ya da eğimini alır).
- **Standart parçalar:** **Oluştur ▸ Standart parça…** cıvata, vida, setskur, saplama, somun, pul ve pim ekler: ISO ve DIN'e göre milimetre, ASME'ye göre inç ölçülerinde. Önce bir delik seçerseniz (**F2**) parça ölçüsünü ve boyunu ondan alır. **Ayrıntı** ne kadarının çizileceğini söyler: yalnız dış ölçüler, tam biçim ya da dişi de açılmış.
- **Dişliler:** **Oluştur ▸ Dişliler…** birbirine uyan iki dişli yapar: diş sayılarını, modülü ve genişliği verin. Güç ve devir girilirse dayanımlarını denetler. **Ekle** ikisini birbirine geçmiş ve biri ötekini döndürecek biçimde yerleştirir.
- **Rulman, kama, segman, pim ve keçe:** bir mil ya da delik seçin (**F2**), sonra **Oluştur ▸ Makine elemanı…**. Uyan boyutlar önerilir, kama yuvası ya da kanal sizin için açılır.

## Montajlar
Bir projedeki gövdeler bir montaj oluşturur. Eşleşmeler onları yerleştirir:

1. **Montaj ▸ Eşle…**'yi seçin; yerinde kalacak parçanın bir yüzüne, sonra yerleştirilecek parçanın bir yüzüne tıklayın.
2. Panel o iki yüzün izin verdiği eşlemeleri sunar: yüz yüze, aynı düzlemde, paralel, açılı; yuvarlak yüzler için menteşe, kızak ya da ortak eksen; küreler için küresel mafsal. Birini seçin.
3. **Montaj ▸ Eşlemeleri çöz** seçili gövdeyi yeniden serbest bırakır.

Birden çok yerde kullanılan parça bir bileşendir: gövdelerini seçip **Montaj ▸ Bileşen yap**'ı seçin, sonra Ctrl+D ya da desenle çoğaltın. Birinde yapılan değişiklik hepsine yansır; bileşeni yerinde düzenlemek için ağaçta çift tıklayın.

Birden çok projede kullanılan parçanın kendi dosyası olabilir: **Özellikler ▸ Bileşen ▸ Parça dosyası olarak kaydet…** onu yazar, **Montaj ▸ Parça dosyası ekle…** başka bir projeye koyar. Dosya yeniden kaydedildiğinde parça hepsinde değişir.

Eşlemeler, dört çubuk mekanizmasında olduğu gibi kapalı bir döngü kurabilir: Özellikler'de krankın **Dönüş** değerini değiştirin ya da hareket etüdü çalıştırın, öteki parçalar onu izler.

**Montaj ▸ Hareket benzetimi…** mekanizmanın zaman içinde nasıl hareket ettiğini hesaplar. Listeden bir bağlantı seçip ona bir motor verin (örneğin bir hız), tahrik edilen mile yükünü fren olarak girin, kuvvet ve yay ekleyin, sonra **Hesapla**'yı seçin. Hareket görünümün altında oynatılır; bağlantılardaki kuvvetler ok olarak, hızlar, kuvvetler, motorun torku ve gücü eğri olarak görünür. Bir eğrinin üzerine gelince değeri okunur, **CSV kaydet…** tablo yazar. Dişli, kayış, kremayer ve vida bağları Özellikler'de kurulur: izleyen menteşe ya da kızakta **Bağlı**'yı işaretleyin. Gövdeler burada birbirine çarpmaz: onları yalnızca eşlemeler ve bağlar tutar.

**Analiz ▸ Tolerans zinciri…** her parça kendi toleransında kaldığında montajdaki bir boşluğun ne kadar değiştiğini söyler: boşluğun iki yüzünü seçin, aradaki parçaları program bulur. Boşluğun ne kadar olabileceğini yazarsanız tutup tutmadığını ve en çok hangi parçanın etkilediğini de söyler.

**Montaj ▸ Girişim kontrolü** gövdelerin nerede çakıştığını, **Montaj ▸ Malzeme listesi** parçaları gösterir ve numaraları, açıklamaları ve kendi alanlarınız orada doldurulur (**Özellikler ▸ Parça bilgisi** bölümünde de; teknik resmin parça listesi ve STEP dosyaları bunları alır); hareket etüdü ve patlatılmış görünüş montajın nasıl hareket ettiğini ve nasıl söküldüğünü gösterir.

## Teknik resim
**Dosya ▸ Teknik resim dışa aktar (PDF / SVG / DXF / DWG)…** teknik resmi modelin yerinde açar, ayarları sağdaki panelde durur: ölçülü ön, üst, yan ve izometrik görünüşler, antet, kesitler (kademeli, açılı ve yarım da), sayfada çizilen kısmi kesitler, detay ve yardımcı görünüşler, delik ve revizyon tabloları, hareket edenin öbür konumları, GD&T. Toleranslar orada girilir ve projeyle saklanır. Teknik resim PDF, SVG, DXF ya da DWG olarak kaydedilir ya da yazdırılır (**Dosya ▸ Teknik resmi yazdır…**, Ctrl+P). **Denetle** eksik ya da iki kez verilmiş ne varsa sıralar: ölçüsü ya da yeri olmayan delikler, üst üste binen yazılar, boş alanlar; tıklayınca yeri sayfada gösterilir.

## CAM
- **CAM ▸ İşleme işi…** parçayı kütükten bitmiş hâline getirir. **İşlem öner** düğmesine basın: parçayı üstten ve alttan bağlar, kütüphanenizden takım seçer ve her şeyi hesaplar. Kırmızı satırlar neyin nerede çarpacağını söyler. **▶** kesimi oynatır, **G-code kaydet…** programı, **Ayar sayfası…** tezgâh operatörü için bir sayfa yazar. **Tezgâh** bölümünde döner eksen seçilirse dört ve beş eksenli işlemler de açılır: eğik takımla yüzey, takımın yanıyla duvar, eksen çevresinde işleme ve her yönden delik. Aşağıdaki komutlar tek tek takım yolu yapar.
- **CAM ▸ Tornalama…** çubuktan tornada mil ve burç yapar. **İşi öner** düğmesi çubuğu, bir ya da iki bağlamayı ve işlemleri seçer: alın, delme, kaba, finiş, kanal, diş ve kesme.
- Cepler ve dış hatlar için **CAM ▸ 2,5 eksen kaba işleme…** ve **2,5 eksen bitirme…**; eğri yüzeyler için **3 eksen bitirme…**; **Delme…** delikleri kendisi bulur.
- Freze, lazer, plazma ve bıçak için **CAM ▸ 2B kesim…**; gravür için **V-oyma…**.
- **CAM ▸ Takım kütüphanesi…** takımlarınızı saklar; **Stok simülasyonu…** sanal bir bloğu keser, kalan malzemeyi ve varsa oyukları gösterir.
- G-code GRBL, LinuxCNC, Mach3, Fanuc ya da Haas için yazılır. **CAM ▸ İşi tek G-code olarak kaydet…** bütün işlemleri takım değişimleriyle tek dosyaya yazar.

Tezgâhı çalıştırmadan önce takım yollarını ve G-code'u her zaman kontrol edin.

## Analiz ve simülasyon
- **Görünüm ▸ Ölç** (M): uzaklık ve açı için noktalara, kenarlara ve yüzlere tıklayın.
- **Görünüm ▸ Kesit düzlemi** görünümü keserek açar; **Zebra çizgileri** ve **Yüzey analizi** yüzey kalitesini ve eğimi gösterir.
- **Analiz ▸ Dayanım etüdü…**: yüzleri tutun, başkalarına yük koyun ve **Hesapla** ile gerilmeyi, sehimi ve emniyet katsayısını görün.
  Aynı pencere doğal frekansları, burkulmayı, ısı akışını, malzeme akınca ne olduğunu ve gelip giden yük altında parçanın ömrünü de bulur.
  Sac parçaları ve tankları **İnce cidar**, çerçeveleri **Kiriş** olarak alın: hemen hesaplanır.

Analiz sonuçları tasarım için tahminlerdir, onaylı hesaplar değildir: önemli parçaları başka yollarla da doğrulayın.

## Dosyalar
- **Dosya ▸ İçe aktar…** STEP, IGES, SAT, Parasolid XT, JT, Rhino 3dm, STL, OBJ, 3MF ile DXF, DWG ve SVG çizimlerini (sketch olarak) okur. Dosyayı pencerenin üstüne bırakmak da olur.
- **Dosya ▸ … dışa aktar** STEP (PMI ile), IGES, SAT, STL, OBJ, 3MF, glTF ve 3D PDF yazar.
- **Dosya ▸ Dışa aktar ▸ Web sayfası…** modeli her tarayıcıda, telefonda da gösteren tek bir dosya yapar: döndürülür, kesiti alınır, ölçülür, parçalara ayrılır, hareket eder. CAD programı olmayan birine gönderin. İçinde yalnızca üçgenler vardır, modelin nasıl yapıldığı yoktur; kütlelerin ve ölçmenin gidip gitmeyeceğini siz seçersiniz.
- Projeler `.nbx` dosyalarıdır. **Dosya ▸ Son açılanlar** en son açılanları listeler.
- Kaydedilmemiş iş arka planda iki dakikada bir saklanır; bir çökme ya da elektrik kesintisinden sonraki açılışta geri getirilmek üzere sunulur.
- **Makrolar:** **Eklentiler ▸ Makro kaydet** yaptıklarınızı adım adım kaydeder; **Makrolar…** bunları seçili gövdelerde, işaretlediğiniz değerleri sorarak oynatır. **Dosya ▸ Toplu dosya işleme…** aynısını bir dosya listesinin tamamında yapar ve başka biçimde yazar.
- **Birkaç kişi, tek klasör:** başkasında açık olan bir projeyi açan uyarılır; başkasının kaydettiği dosyanın üzerine sorulmadan yazılmaz. **Dosya ▸ Birlikte çalışma…** modele yazılan yorumları (görünümün üstüne çizilen oklar ve yazılarla) ve çizimlerin antetinde de görünen onayı gösterir.
- **Dosya ▸ Revizyonlar…** bir projenin notlu, numaralı kopyalarını tutar ve karşılaştırır. **Analiz ▸ Biçimleri karşılaştır…** hangi yüzlerin değiştiğini renkle gösterir; iki gövdeyi de karşılaştırır.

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
