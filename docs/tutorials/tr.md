# Eğitimler

Kısa, uygulamalı dersler. Her biri birkaç dakika sürer ve sonunda kaydedebileceğiniz, basabileceğiniz ya da işleyebileceğiniz bir şey çıkar. Görüntüler Nurbix'in kendisinden alındı. İlk konular programın içinde de, düğmeler çerçevelenerek adım adım yapılabilir: **Yardım ▸ Dersler**.

## 1. İki delikli bir plaka
Ölçülü ve kısıtlı bir sketch çizip onu katıya çevireceksiniz.

1. **Oluştur ▸ Düzlemde sketch ▸ XY (üst)**.
2. **Dikdörtgen**'i seçip karşılıklı iki köşeye tıklayın.
3. **Esc**'e basıp alt çizgisini seçin ve **D**'ye (Ölçü) basın: uzunluğunun belirdiği yere `80` yazıp Enter'layın. Bir yan çizgi için de aynısını `50` ile yapın.
4. **Daire**'yi seçin: boyun üçte biri kadar içeri, sonra büyüklüğü için bir daha tıklayın. Daha sağa ikinci, daha küçük bir daire çizin.
5. İlk daireyi seçip **Ölçü**'ye basın: bu onun yarıçapıdır; `8` yazın. İki daireyi seçip şeritteki **Eşit**'e basın, aynı yarıçapta olsunlar. İki merkezi seçip **H**'ye (yatay) basın.
6. Delikleri yine **Ölçü** ile yerleştirin: ilk merkez ile sol çizgi kenardan uzaklığı (`30`), ilk merkez ile alt çizgi yüksekliği (`25`), iki merkez aralarındaki uzaklığı (`30`) verir. Tuvalin sol altındaki kart **Tam kısıtlı** dediğinde sketch'te artık hiçbir şey kıpırdayamaz.
7. Sağdaki panelde **Ekstrüzyon** kalsın, **Derinlik**'i `12` yapın ve **Sketch'i bitir**'e basın.

![Ölçüleri ve kısıtlarıyla sketch](t-sketch)

![Sketch'i bitir'den sonra plaka](t-plate)

Bir ölçüyü sonradan değiştirmek için: plakayı seçin ve Özellikler'de **Sketch'i düzenle…**'ye basın.

## 2. Yuvarlatmak ve fikir değiştirmek
Radyuslar ve pahlar düzenlenebilir kalır: istediğiniz zaman değiştirebilir ya da kaldırabilirsiniz.

1. Kenar seçmek için **E**'ye basın ve plakanın düşey bir kenarına tıklayın.
2. **Değiştir ▸ Kenara radyus…**, yarıçap `4`, uygulayın. Teğet devam eden kenarlar da onunla yuvarlanır.
3. Bir üst kenarı seçip **Değiştir ▸ Kenara pah…**'ı seçin, mesafe `1`.
4. Gövdeyi seçin: **Özellikler ▸ Özellikleri düzenle**'de radyusun yarıçapını değiştirin; model yeniden kurulur. Model ağacında bir özelliğe sağ tık onu kaldırır ya da öne alır.

![Radyuslar ve bir pah; ölçüleri Özellikleri düzenle'de](g-part)

## 3. Eşleşmelerle duran iki parça
Montaj tek projedeki birkaç gövdedir; eşleşmeler birbirinin üstünde nasıl durduklarını söyler.

1. Düz bir taban yapın: **Oluştur ▸ Kutu**, ölçülerini Özellikler'de verin.
2. İkinci bir kutu ekleyin ve **Yerleşim**'iyle tabanın üstüne alın.
3. **Montaj ▸ Eşle…**'yi seçin ve tabanın üst yüzüne tıklayın: duran odur.
4. İkinci kutunun alt yüzüne tıklayıp **Yüz yüze**'yi seçin. Kutu artık tabanın üstünde durur.
5. Tabanı kaydırın: kutu onu izler. **Montaj ▸ Eşlemeleri çöz** onu serbest bırakır.

![Bir eşleşmeyle tabanın üstünde duran kutu](g-assembly)

**Montaj ▸ Girişim kontrolü** varsa çakışmayı, **Montaj ▸ Malzeme listesi** parçaları gösterir.

## 4. Bir teknik resim
1. Bir parça açın ya da yapın, sonra **Dosya ▸ Teknik resim dışa aktar (PDF / SVG / DXF / DWG)…**.
2. Teknik resim ölçülü ön, üst, yan ve izometrik görünüşleri ve anteti gösterir.
3. Ortadan bir kesit için **Kesit görünüşü A-A**'yı işaretleyin; küçük bir ayrıntı gerekiyorsa bir detay görünüşü seçin.
4. Toleransları girin (projeyle saklanır) ve PDF, SVG, DXF ya da DWG olarak kaydedin.

![Kesit görünüşlü teknik resim penceresi](g-drawing)

## 5. Parçadan G-code'a
1. Parçayı açıp **CAM ▸ 2,5 eksen kaba işleme…**'yi seçin.
2. Takım çapını, paso derinliğini ve yana kaymayı, ilerlemeleri ve devri girin.
3. **Post-processor** altında denetleyicinizi seçin (GRBL, LinuxCNC, Mach3, Fanuc ya da Haas).
4. **Üret**'e basın: takım yolları parçanın üstünde belirir.
5. **Stok simülasyonu…** sanal bir bloğu keser: kalan malzemeyi gösterir; oyuk, stok içinden geçen hızlı hareket ve kesici boyundan derin kesim varsa uyarır.
6. **G-code kaydet…** programı yazar. Bitirme ya da delme ekleyip hepsini **CAM ▸ İşi tek G-code olarak kaydet…** ile kaydedin.

![Bir parça üzerinde kaba işleme takım yolları](g-cam)

![Stok simülasyonu ve raporu](t-sim)

Kesmeden önce programı her zaman tezgâhınızın kendi yazılımında kontrol edin.

## 6. 3B baskıya hazır
1. Parçayı yapın ya da açın.
2. **Dosya ▸ 3MF dışa aktar…** (ya da **STL dışa aktar…**) dilimleyicinin istediği üçgenleri yazar; 3MF birimleri ve renkleri korur.
3. Dosyayı dilimleyicinizde (PrusaSlicer, Cura, Bambu Studio…) açıp basın.

İçi boş parçalar daha hızlı basılır: önce alt yüzü **F2** ile seçip **Değiştir ▸ Kabuk…** ile 2 mm duvar verin; alt yüz açık kalır.

## 7. Yapay zekâ asistanıyla modelleme
Nurbix bir yapay zekâ asistanıyla Model Context Protocol üzerinden yönetilebilir.

1. Claude Code kuruluyken bir kez çalıştırın: `claude mcp add nurbix -- nurbix mcp` (Windows'ta `nurbix.exe`'nin tam yolunu verin).
2. Bir parçayı düz sözcüklerle isteyin, örneğin: "80 × 50, 12 kalınlıkta bir plaka; aralarında 30 mm olan iki 16 mm delik; köşeler 4 mm yuvarlak; plate.step olarak kaydet".
3. Asistan Nurbix'in araçlarını adım adım kullanır: katıyı yapar, deler, yuvarlatır, ölçer ve dosyayı yazar. Kontrol için bir görüntü üretmesini ya da bir adımı geri almasını isteyebilirsiniz.

Asistan Nurbix üzerinden sizin bilgisayarınızda çalışır; modelleriniz sizde kalır.
