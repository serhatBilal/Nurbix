# Lansman metinleri ve lansman günü (156)

Metinler hazır; `<SİTE>` yerine alan adı, `<İNDİR>` yerine indirme sayfası konur. Her metin
olduğu gibi kullanılabilir ama en iyisi kendi sesinizle küçük değişiklikler yapmaktır:
topluluklar şablon kokan gönderiyi sezer.

## Genel kurallar
- **Dürüst olun:** "beta", "tek geliştirici", "CATIA değil" demek güven kazandırır. Abartı (en iyi, devrim, SolidWorks katili) karşılık bulmaz.
- **Her topluluğun kurallarını önce okuyun.** Reddit alt forumlarının çoğu kendi ürününü tanıtmayı kısıtlar (hafta içi belli bir gün, "flair", bire dokuz kuralı). Kural dışı gönderi silinir ve hesap işaretlenir.
- **Aynı gün her yere atmayın.** Bir gün Hacker News, ertesi gün Reddit, sonra diğerleri: gelen sorulara yetişebilmek için.
- **İlk saatlerde orada olun:** her soruya hızlı ve teşekkürle yanıt verin; eleştiriyi tartışmadan not alın.
- **Saat:** Hacker News ve Reddit için Türkiye saatiyle 16:00–18:00 (ABD sabahı), hafta içi salı–perşembe.

---

## Hacker News — Show HN
**Başlık:** `Show HN: Nurbix – a CAD program on its own NURBS kernel, in Rust`

**Metin:**
> I've been building Nurbix, a CAD program with its own NURBS/B-rep kernel written in Rust (no OpenCASCADE, no Parasolid). It's one small download per platform (Windows, macOS, Linux), no installer needed.
>
> What works today: constrained sketches, extrude/revolve/loft/sweep/helix, B-rep booleans that keep exact surfaces, fillets and chamfers (including tangent chains), shells, hole wizard, assemblies with mates, technical drawings with sections and GD&T, 2.5D/3-axis CAM with G-code for several controllers, and linear FEA. It reads STEP (with PMI), IGES, Parasolid XT, JT, DWG and Rhino 3dm.
>
> It also has a built-in MCP server, so an AI assistant can model with it: make solids from profiles, drill, round, measure, check interference and write files.
>
> It's a free beta. The kernel has known limits (general fillets between free-form faces, shells of complex free-form parts), listed in the docs. I'd love feedback, especially files that break it.
>
> <SİTE>

## Reddit
### r/cad
**Başlık:** `I made a free CAD program with its own NURBS kernel – looking for feedback (beta)`
> Nurbix is a free CAD program for Windows, macOS and Linux. Parametric sketches and solids, fillets/chamfers/shells/holes, assemblies with mates, technical drawings (PDF/SVG/DXF), CAM and simple FEA. Opens STEP, IGES, Parasolid XT, JT, DWG, 3dm.
>
> It's a beta built by one person, so it's not a CATIA replacement — but I'd really value feedback from people who use CAD every day: what's missing, what's confusing, which files fail.
>
> Download and guide: <SİTE>

### r/hobbycnc
**Başlık:** `Free CAD/CAM with stock simulation and G-code for GRBL, LinuxCNC, Mach3 (beta)`
> I've been working on Nurbix, a free CAD/CAM program. On the CAM side: 2.5D roughing (with rest roughing), 2.5D and 3-axis finishing, drilling, laser/plasma/knife 2D cutting, V-carve, a tool library, and a stock simulation that warns about gouges, rapids through stock and cuts deeper than the flutes. Post-processors for GRBL, LinuxCNC, Mach3, Fanuc and Haas.
>
> It's a beta — please check every program in your controller's software before cutting. Feedback on the G-code is very welcome.
>
> <SİTE>

### r/3Dprinting
**Başlık:** `Free parametric CAD for designing printable parts – Windows/macOS/Linux (beta)`
> Nurbix is a free CAD program: sketch with constraints, extrude, fillet, shell, add holes and threads, and export 3MF or STL for your slicer. Seven sample projects and step-by-step tutorials are on the site. Free, no account.
>
> <SİTE>

### r/rust
**Başlık:** `Nurbix: a CAD application with its own NURBS/B-rep kernel in Rust`
> The kernel (NURBS after Piegl & Tiller's "The NURBS Book"), B-rep booleans, fillets, a constraint solver, STEP/IGES/Parasolid XT/JT/DWG readers, CAM, tetrahedral meshing and FEA are all Rust; the UI is egui + wgpu. One static binary per platform, plus a Python module (PyO3) and an MCP server.
>
> Happy to talk about the parts that were hard: robust booleans on tessellations, tangent-chain fillets, the shell of free-form solids. The program is free and open source (GPL-3.0-or-later), in beta: <SİTE> · source: https://github.com/serhatBilal/Nurbix

## Product Hunt
- **Ad:** Nurbix
- **Slogan (60 karakter):** `Free CAD on its own NURBS kernel – model, draw, machine`
- **Açıklama:** `Nurbix is a free CAD program for Windows, macOS and Linux: parametric solids, assemblies, technical drawings, CAM with G-code and FEA in one small download. A built-in MCP server lets AI assistants model with it.`
- **İlk yorum (sizden):** neden yaptığınızı, kimin için olduğunu, beta olduğunu ve geri bildirim istediğinizi anlatan 4–5 cümle.
- **Görseller:** `site/src/assets/img/en/` altındaki hero ve galeri görüntüleri; Video 1 (tanıtım).

## X (Twitter) dizisi (EN)
1. `Meet Nurbix: a free CAD program on its own NURBS kernel. Sketch, solids, assemblies, drawings, CAM and FEA — Windows, macOS, Linux. Beta. 🧵` + tanıtım videosu
2. `Fillets and chamfers stay editable in the history. Change a radius, the model rebuilds.` + görsel
3. `From a part to G-code for GRBL, LinuxCNC, Mach3, Fanuc or Haas — with a stock simulation that warns about gouges.` + görsel
4. `And an AI assistant can model with it through MCP.` + kısa video
5. `Free, no account: <SİTE>. Feedback welcome!`

## LinkedIn (TR)
> Uzun süredir üzerinde çalıştığım projeyi paylaşmak istiyorum: **Nurbix**, kendi NURBS çekirdeği üzerine yazılmış bir CAD programı. Parametrik modelleme, montaj, teknik resim, CAM ve FEA tek ve küçük bir programda; Windows, macOS ve Linux'ta, Türkçe ve İngilizce.
>
> Özgür ve açık kaynak (GPL 3), şu an beta aşamasında. Mühendis, tasarımcı, CNC ve 3B baskı kullanıcılarından geri bildirim çok değerli: neyin eksik olduğunu, neyin kafa karıştırdığını ve hangi dosyaların açılmadığını duymak isterim.
>
> İndirme ve kılavuz: <SİTE>
>
> #CAD #mühendislik #CNC #3Dbaskı #yazılım

## LinkedIn (EN)
> I'm sharing the project I've been building: **Nurbix**, a CAD program on its own NURBS kernel. Parametric modelling, assemblies, technical drawings, CAM and FEA in one small program for Windows, macOS and Linux. It's free and open source (GPL 3), in beta — feedback from engineers, designers and makers is very welcome. <SİTE>

## Türk toplulukları (forum, Discord, Telegram, Facebook grupları)
> Merhaba, kendi geliştirdiğim ücretsiz bir CAD programını tanıtmak istedim: **Nurbix**. Sketch, parametrik katı, radyus/pah/kabuk/delik, montaj, teknik resim (PDF/DXF), CAM (GRBL, LinuxCNC, Mach3 için G-code, stok simülasyonu) ve basit FEA var. Arayüzü tamamen Türkçe. STEP, IGES, DWG, Parasolid ve Rhino dosyalarını açıyor.
>
> Henüz beta; denerseniz ve aksayan bir şey görürseniz (Yardım ▸ Sorun bildir) çok sevinirim. İndirme ve Türkçe kılavuz: <SİTE>

Önerilen yerler: CNC ve maker grupları, üniversitelerin makine/endüstriyel tasarım toplulukları, 3B baskı grupları, Teknofest ekipleri.

---

## Lansman günü kontrol listesi
**Bir hafta önce**
- [ ] Sürüm `docs/SURUM.md`'ye göre çıktı; üç sistemde gerçek makinede denendi.
- [ ] Site yayında; indirme bağlantıları ve SHA-256 değerleri doğru; `latest.json` güncel.
- [ ] Gizlilik sayfası ve sözleşme avukattan geçti; destek e-postası çalışıyor (kendinize bir deneme yazın).
- [ ] Tanıtım videosu ve görseller hazır.
- [ ] Birkaç kişiye önceden denetin; ilk izlenimi onlardan alın.

**Lansman günü**
- [ ] Gönderi ana platformda (önce Hacker News ya da Reddit); bağlantılar çalışıyor mu bir kez tıklayın.
- [ ] İlk 3–4 saat sorulara yanıt.
- [ ] Gelen sorunları tek bir listeye yazın (ne, kimde, hangi sistem).
- [ ] Sunucu ve indirme sayısını izleyin (barındırma panelinden).

**Ertesi gün ve hafta**
- [ ] Diğer platformlar, birer gün arayla.
- [ ] Ciddi bir hata varsa düzeltme sürümü (`0.1.0-beta.2`) ve kısa bir "teşekkürler, şunları düzelttik" notu.
- [ ] Sık gelen sorular sitedeki "Sorular" bölümüne eklenir.
